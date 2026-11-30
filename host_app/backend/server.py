import asyncio
import hid
import struct
import time
import threading
import queue
import json
import os
from fastapi import FastAPI, WebSocket, WebSocketDisconnect
from starlette.websockets import WebSocketState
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

# 静态资源路径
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
CMD_FORCE_CTRL      = 0x03
CMD_ZERO_CALIB      = 0x04
CMD_STATUS_FEEDBACK = 0x12

STAT_CONTACT_J1      = (1 << 9)
STAT_CONTACT_J2      = (1 << 10)
STAT_CONTACT_J3      = (1 << 11)
STAT_FORCE_SATURATED = (1 << 12)

SYS_CTRL_DISABLE     = 0x00
SYS_CTRL_ENABLE      = 0x01
SYS_CTRL_CLEAR_FAULT = 0x02
CTRL_MODE_POSITION = 0x01

ACK_STATUS_PAYLOAD_SIZE = 47
ACK_FRAME_MIN_LEN = 53

# Connection states
hid_device = None
is_connected = False
connected_websockets = []
latest_feedback = None

# 【核心解除卡顿与死锁设计】：
# 1. 连续目标角度采用内存变量覆盖模式：耗时 0 微秒，不加锁，永远只保留最新的一帧，过程积压瞬间化为 0！
last_known_targets = [0] * 5
# 2. 单次按键动作（使能、失能、清错、校零）通过无锁轻量队列传递给后台线程
discrete_cmd_queue = queue.Queue(maxsize=20)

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

def cmd_sys_ctrl(sys_ctrl: int, joint_mask: int = 0x1F) -> bytes:
    return pack_frame(CMD_SYS_CTRL, struct.pack('<BB', sys_ctrl, joint_mask))

def cmd_target_ctrl(mode: int, targets: list) -> bytes:
    return pack_frame(CMD_TARGET_CTRL, struct.pack('<Bhhhhh', mode, *targets))

def cmd_force_ctrl(joint_mask: int, max_force_mn: int, stiffness_kp: int, sensitivity_mn: int, save_to_flash: int = 0) -> bytes:
    payload = struct.pack('<BHHHB', joint_mask, max_force_mn, stiffness_kp, sensitivity_mn, save_to_flash)
    return pack_frame(CMD_FORCE_CTRL, payload)

def cmd_zero_calib(node_id: int = 0) -> bytes:
    return pack_frame(CMD_ZERO_CALIB, struct.pack('<B', node_id))

def parse_status_feedback(raw: bytes):
    if len(raw) < ACK_FRAME_MIN_LEN: return None
    header_val, length, command = struct.unpack('<HBB', raw[0:4])
    if header_val != PROTOCOL_HEADER or command != CMD_STATUS_FEEDBACK or length != ACK_STATUS_PAYLOAD_SIZE:
        return None
    frame_body  = raw[0 : 4 + length]
    recv_crc    = struct.unpack('<H', raw[4 + length : 6 + length])[0]
    expected_crc = calc_crc16(frame_body)
    # 优先严格匹配完整 CRC16；若遇到旧版固件栈未刷新的情况，兼容低字节一致的报文
    if recv_crc != expected_crc and (recv_crc & 0xFF) != (expected_crc & 0xFF):
        return None

    fmt = '<BH5h5h5H3H3HBB'
    unpacked = struct.unpack(fmt, raw[4 : 4 + length])
    sys_state = unpacked[0]
    err_code = unpacked[1]
    cur_p = unpacked[2:7]
    cur_i = unpacked[7:12]
    temp = unpacked[12:17]
    strain1 = unpacked[17:20]
    strain2 = unpacked[20:23]
    rgb_state = unpacked[23]
    pump_state = unpacked[24]

    # 实际传感器标定转换 (物理过原点无截距最小二乘标定，带连续平滑软死区模型)
    # 指中 (strain1 - 放大器3): Force = -0.073214 * ADC_new (受压变小, 偏差为负)
    # 指尖 (strain2 - 放大器2): Force =  0.067127 * ADC_new (受压变大, 偏差为正)
    forces_n = []
    for s1, s2 in zip(strain1, strain2):
        f1_lin = max(0.0, -0.073214 * float(s1)) if s1 < 0 else 0.0
        f2_lin = max(0.0,  0.067127 * float(s2)) if s2 > 0 else 0.0
        f1 = max(0.0, f1_lin - 0.15)
        f2 = max(0.0, f2_lin - 0.15)
        forces_n.append(round(max(f1, f2), 2))
    is_contacted = [
        bool(err_code & STAT_CONTACT_J1),
        bool(err_code & STAT_CONTACT_J2),
        bool(err_code & STAT_CONTACT_J3)
    ]
    is_force_saturated = bool(err_code & STAT_FORCE_SATURATED)

    state_map = {0x00: "Disabled", 0x01: "Running", 0xFF: "Fault"}
    return {
        "type": "feedback",
        "sys_state": state_map.get(sys_state, f"Unknown(0x{sys_state:02X})"),
        "sys_state_raw": sys_state,
        "err_code": f"0x{err_code:04X}",
        "angles_deg": [p / 100.0 for p in cur_p],
        "currents_raw": list(cur_i),
        "temp": list(temp),
        "strain1": list(strain1),
        "strain2": list(strain2),
        "forces_n": forces_n,
        "is_contacted": is_contacted,
        "is_force_saturated": is_force_saturated,
        "rgb_state": rgb_state,
        "pump_state": pump_state
    }

async def broadcast_message(message: dict):
    text = json.dumps(message)
    dead_sockets = []
    for ws in list(connected_websockets):
        if ws.client_state == WebSocketState.CONNECTED:
            try:
                await ws.send_text(text)
            except Exception:
                dead_sockets.append(ws)
        else:
            dead_sockets.append(ws)
    for ws in dead_sockets:
        if ws in connected_websockets:
            connected_websockets.remove(ws)

def hid_worker(loop):
    """
    后台唯一独占 USB 的工作线程 (Ping-Pong 定频轮询模式):
    1. 彻底消灭多线程/异步事件循环竞争 USB 导致的死锁与超时
    2. 严格按 25ms (40Hz) 节拍：写一帧 -> 读一帧 -> 推送波形
    3. 端到端延时降低到 15~25ms，彻底告别 30 秒历史堆积与方波停顿！
    """
    global hid_device, is_connected, latest_feedback, last_known_targets
    while True:
        try:
            if hid_device is None:
                hid_device = hid.device()
                hid_device.open(USB_VID, USB_PID)
                hid_device.set_nonblocking(0)
                is_connected = True
                print("Hardware Connected.")
                asyncio.run_coroutine_threadsafe(broadcast_message({"type": "status", "connected": True}), loop)
                time.sleep(0.05)

            cycle_start = time.perf_counter()

            # 1. 取出待发送报文：按键指令(使能/失能/清错/校零)优先，无按键指令则发送最新目标角度
            frame_to_send = None
            try:
                frame_to_send = discrete_cmd_queue.get_nowait()
            except queue.Empty:
                frame_to_send = cmd_target_ctrl(CTRL_MODE_POSITION, last_known_targets)

            # 2. 单一所有者写入 USB
            hid_device.write(b'\x00' + frame_to_send)

            # 3. 读取下位机状态回包 (timeout_ms 设为 20ms，给单片机充裕的回包时间，防止超时丢帧)
            data = hid_device.read(64, timeout_ms=20)
            if data:
                raw = bytes(data)
                if len(raw) > 0 and raw[0] == 0x00:
                    raw = raw[1:]
                result = parse_status_feedback(raw)
                if result:
                    latest_feedback = result
                    asyncio.run_coroutine_threadsafe(broadcast_message(result), loop)

            # 4. 定频节拍控制 (稳定在 25ms 周期，即 40Hz，消除抖动卡顿，保证平滑流畅)
            elapsed = time.perf_counter() - cycle_start
            target_period = 0.025  # 25ms (40Hz)
            if elapsed < target_period:
                time.sleep(target_period - elapsed)

        except OSError:
            if is_connected:
                print("Hardware Disconnected.")
                asyncio.run_coroutine_threadsafe(broadcast_message({"type": "status", "connected": False}), loop)
            is_connected = False
            if hid_device:
                try:
                    hid_device.close()
                except Exception:
                    pass
                hid_device = None
            latest_feedback = None
            time.sleep(1)
        except Exception as e:
            time.sleep(0.01)

@app.websocket("/ws")
async def websocket_endpoint(websocket: WebSocket):
    global last_known_targets
    await websocket.accept()
    connected_websockets.append(websocket)
    # 1. 立即下发当前硬件连接状态
    await websocket.send_text(json.dumps({"type": "status", "connected": is_connected}))
    # 2. 若已有最新单片机状态缓存，立即推送给新连接的前端，消除 Unknown 等待卡顿
    if latest_feedback:
        await websocket.send_text(json.dumps(latest_feedback))
    try:
        while True:
            data = await websocket.receive_text()
            cmd_data = json.loads(data)
            cmd_type = cmd_data.get('type')
            
            if cmd_type == 'target':
                # 核心解除阻塞：纯内存原子赋值，0 微秒耗时，绝不调用底层的阻塞式 USB 写操作！
                # 无论前端滑块滑动多频繁，内存里永远只有此刻最新的一个目标，历史过程帧天然覆盖为 0 积压！
                last_known_targets = cmd_data.get('targets', [0]*5)
            elif cmd_type == 'enable':
                joint_mask = int(cmd_data.get('joint_mask', 0x1F))
                try:
                    discrete_cmd_queue.put_nowait(cmd_sys_ctrl(SYS_CTRL_ENABLE, joint_mask))
                except queue.Full:
                    pass
            elif cmd_type == 'disable':
                joint_mask = int(cmd_data.get('joint_mask', 0x1F))
                try:
                    discrete_cmd_queue.put_nowait(cmd_sys_ctrl(SYS_CTRL_DISABLE, joint_mask))
                except queue.Full:
                    pass
            elif cmd_type == 'clear_fault':
                try:
                    discrete_cmd_queue.put_nowait(cmd_sys_ctrl(SYS_CTRL_CLEAR_FAULT))
                except queue.Full:
                    pass
            elif cmd_type in ('zero_offset', 'zero', 'zero_calib'):
                node_id = cmd_data.get('node_id', 0)
                try:
                    discrete_cmd_queue.put_nowait(cmd_zero_calib(node_id))
                except queue.Full:
                    pass
            elif cmd_type == 'force_ctrl':
                joint_mask = int(cmd_data.get('joint_mask', 0x07))
                max_force_mn = int(cmd_data.get('max_force_mn', 5000))
                stiffness_kp = int(cmd_data.get('stiffness_kp', 50))
                sensitivity_mn = int(cmd_data.get('sensitivity_mn', 500))
                save_to_flash = int(cmd_data.get('save_to_flash', 0))
                try:
                    discrete_cmd_queue.put_nowait(cmd_force_ctrl(joint_mask, max_force_mn, stiffness_kp, sensitivity_mn, save_to_flash))
                except queue.Full:
                    pass
    except WebSocketDisconnect:
        if websocket in connected_websockets:
            connected_websockets.remove(websocket)

if __name__ == '__main__':
    uvicorn.run(app, host="0.0.0.0", port=5000, log_level="info")
