import asyncio
import hid
import struct
import time
import threading
import json
import os  # 新增这一行
from fastapi import FastAPI, WebSocket, WebSocketDisconnect
from fastapi.staticfiles import StaticFiles
from fastapi.responses import RedirectResponse
import uvicorn
from contextlib import asynccontextmanager

@asynccontextmanager
async def lifespan(app: FastAPI):
    loop = asyncio.get_running_loop()
    t = threading.Thread(target=hid_worker, args=(loop,), daemon=True)
    t.start()
    yield

app = FastAPI(lifespan=lifespan)

# --- 修改这里 ---
# 这样写，无论你在哪里运行这个脚本，它都会直接去上面你给的那个绝对路径里找 static 文件夹
STATIC_DIR = r"D:\吴湘芮\灵巧手\低自由度灵巧手三指五自由度\低自由度灵巧手各模块\low_3\host_app\backend\static"

app.mount("/static", StaticFiles(directory=STATIC_DIR), name="static")

@app.get("/")
def read_root():
    return RedirectResponse(url='/static/index.html?v=20260903_4')

# HID Constants
USB_VID = 0x0483
USB_PID = 0x5750

PROTOCOL_HEADER = 0x55AA
CMD_SYS_CTRL        = 0x01
CMD_TARGET_CTRL     = 0x02
CMD_ZERO_CALIB      = 0x04
CMD_STATUS_FEEDBACK = 0x12

SYS_CTRL_DISABLE     = 0x00
SYS_CTRL_ENABLE      = 0x01
SYS_CTRL_CLEAR_FAULT = 0x02
CTRL_MODE_POSITION = 0x01

ACK_STATUS_PAYLOAD_SIZE = 23
ACK_FRAME_MIN_LEN = 29

# Connection states
hid_device = None
is_connected = False
connected_websockets = []

def calc_crc16(data: bytes) -> int:
    crc = 0xFFFF
    for pos in data:
        crc ^= pos
        for _ in range(8):
            if (crc & 1) != 0:
                crc >>= 1
                crc ^= 0xA001
            else:
                crc >>= 1
    return crc

def pack_frame(command: int, payload: bytes) -> bytes:
    head = struct.pack('<HBB', PROTOCOL_HEADER, len(payload), command)
    frame_without_crc = head + payload
    crc = calc_crc16(frame_without_crc)
    frame = frame_without_crc + struct.pack('<H', crc)
    return frame.ljust(64, b'\x00')

def cmd_sys_ctrl(sys_ctrl: int) -> bytes:
    return pack_frame(CMD_SYS_CTRL, struct.pack('<B', sys_ctrl))

def cmd_target_ctrl(mode: int, targets: list) -> bytes:
    return pack_frame(CMD_TARGET_CTRL, struct.pack('<Bhhhhh', mode, *targets))

def cmd_zero_calib(node_id: int = 0) -> bytes:
    return pack_frame(CMD_ZERO_CALIB, struct.pack('<B', node_id))

def parse_status_feedback(raw: bytes):
    if len(raw) < ACK_FRAME_MIN_LEN: return None
    header_val, length, command = struct.unpack('<HBB', raw[0:4])
    if header_val != PROTOCOL_HEADER or command != CMD_STATUS_FEEDBACK or length != ACK_STATUS_PAYLOAD_SIZE:
        return None
    frame_body  = raw[0 : 4 + length]
    recv_crc    = struct.unpack('<H', raw[4 + length : 6 + length])[0]
    if recv_crc != calc_crc16(frame_body): return None

    fmt = '<BH5h5h'
    sys_state, err_code, *joints = struct.unpack(fmt, raw[4 : 4 + length])
    cur_p = joints[:5]
    cur_i = joints[5:]

    state_map = {0x00: "Disabled", 0x01: "Running", 0xFF: "Fault"}
    return {
        "type": "feedback",
        "sys_state": state_map.get(sys_state, f"Unknown(0x{sys_state:02X})"),
        "sys_state_raw": sys_state,
        "err_code": f"0x{err_code:04X}",
        "angles_deg": [p / 100.0 for p in cur_p],
        "currents_raw": list(cur_i)
    }

async def broadcast_message(message: dict):
    text = json.dumps(message)
    dead_sockets = []
    for ws in connected_websockets:
        try:
            await ws.send_text(text)
        except Exception:
            dead_sockets.append(ws)
    for ws in dead_sockets:
        connected_websockets.remove(ws)

def hid_worker(loop):
    global hid_device, is_connected
    while True:
        try:
            if hid_device is None:
                hid_device = hid.device()
                hid_device.open(USB_VID, USB_PID)
                hid_device.set_nonblocking(0)
                is_connected = True
                print("Hardware Connected.")
                asyncio.run_coroutine_threadsafe(broadcast_message({"type": "status", "connected": True}), loop)
            
            data = hid_device.read(64, timeout_ms=50)
            if data:
                raw = bytes(data)
                if len(raw) > 0 and raw[0] == 0x00:
                    raw = raw[1:]
                result = parse_status_feedback(raw)
                if result:
                    asyncio.run_coroutine_threadsafe(broadcast_message(result), loop)
        except OSError:
            if is_connected:
                print("Hardware Disconnected.")
                asyncio.run_coroutine_threadsafe(broadcast_message({"type": "status", "connected": False}), loop)
            is_connected = False
            if hid_device:
                hid_device.close()
                hid_device = None
            time.sleep(1)
        except Exception as e:
            time.sleep(0.1)

@app.websocket("/ws")
async def websocket_endpoint(websocket: WebSocket):
    await websocket.accept()
    connected_websockets.append(websocket)
    await websocket.send_text(json.dumps({"type": "status", "connected": is_connected}))
    try:
        while True:
            data = await websocket.receive_text()
            cmd_data = json.loads(data)
            cmd_type = cmd_data.get('type')
            
            if hid_device and is_connected:
                frame = None
                if cmd_type == 'enable': frame = cmd_sys_ctrl(SYS_CTRL_ENABLE)
                elif cmd_type == 'disable': frame = cmd_sys_ctrl(SYS_CTRL_DISABLE)
                elif cmd_type == 'clear_fault': frame = cmd_sys_ctrl(SYS_CTRL_CLEAR_FAULT)
                elif cmd_type == 'target': frame = cmd_target_ctrl(CTRL_MODE_POSITION, cmd_data.get('targets', [0]*5))
                elif cmd_type in ('zero_offset', 'zero', 'zero_calib'):
                    node_id = cmd_data.get('node_id', 0)
                    frame = cmd_zero_calib(node_id)
                
                if frame:
                    try:
                        hid_device.write(b'\x00' + frame)
                    except Exception as e:
                        print("Write error", e)
    except WebSocketDisconnect:
        if websocket in connected_websockets:
            connected_websockets.remove(websocket)

if __name__ == '__main__':
    uvicorn.run(app, host="0.0.0.0", port=5000, log_level="info")
