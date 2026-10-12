#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
灵巧手手指持续往复弯曲测试脚本 (auto_bend.py)
---------------------------------------------------------
功能：
  控制灵巧手手指在 -90° 到 +90° 之间持续进行往复弯曲运动。
  默认控制 J1 (Bend 1 弯曲手指 1)，亦可指定 J2, J3 或所有弯曲手指同时运动。
  
核心特性：
  1. 运动模式：
     - sine (正弦平滑往复，默认推荐)：在极限角度 (±90°) 平滑减速降速，保护机械指节与电机齿轮。
     - triangle (匀速三角波)：以恒定角速度在 -90° 与 +90° 之间往复。
     - step (阶跃极限往复)：交替在 -90° 和 +90° 之间切换并停留。
  2. 双通道自动感知切换：
     - 若本地 server.py 正在运行，自动通过 WebSocket (ws://127.0.0.1:5000/ws) 控制
       （此时可在浏览器 http://localhost:5000 观察 3D 手指模型与实时示波器）；
     - 若 server.py 未运行，自动直接通过 USB HID (VID: 0x0483, PID: 0x5750) 硬件直连。
  3. 安全退出保护：
     - 按 Ctrl+C 中断时，程序自动执行平滑回零流程（平滑减速回到 0° 零位），
       随后向主控下发失能指令（Disable）切断电机电源，杜绝电机持续堵转或发热。
"""

import sys
import os
import time
import math
import struct
import socket
import argparse
import threading
import json
import asyncio
from typing import Optional, List, Dict, Any

# 保证在 Windows GBK 控制台下不因编码问题报错
if sys.platform.startswith('win'):
    try:
        sys.stdout.reconfigure(encoding='utf-8', errors='replace')
        sys.stderr.reconfigure(encoding='utf-8', errors='replace')
    except Exception:
        pass

# ==============================================================================
# HID 通信协议常量定义 (与 low_master 协议对齐)
# ==============================================================================
USB_VID = 0x0483
USB_PID = 0x5750

PROTOCOL_HEADER     = 0x55AA
CMD_SYS_CTRL        = 0x01
CMD_TARGET_CTRL     = 0x02
CMD_ZERO_CALIB      = 0x04
CMD_STATUS_FEEDBACK = 0x12

SYS_CTRL_DISABLE     = 0x00
SYS_CTRL_ENABLE      = 0x01
SYS_CTRL_CLEAR_FAULT = 0x02
CTRL_MODE_POSITION   = 0x01

ACK_STATUS_PAYLOAD_SIZE = 47
ACK_FRAME_MIN_LEN       = 53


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


def parse_status_feedback(raw: bytes) -> Optional[Dict[str, Any]]:
    if len(raw) < ACK_FRAME_MIN_LEN:
        return None
    header_val, length, command = struct.unpack('<HBB', raw[0:4])
    if header_val != PROTOCOL_HEADER or command != CMD_STATUS_FEEDBACK or length != ACK_STATUS_PAYLOAD_SIZE:
        return None
    frame_body = raw[0 : 4 + length]
    recv_crc = struct.unpack('<H', raw[4 + length : 6 + length])[0]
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
        "rgb_state": rgb_state,
        "pump_state": pump_state
    }


# ==============================================================================
# 底层通信控制器抽象 (HID 直连 / WebSocket 转发)
# ==============================================================================
class BaseHandController:
    """控制器基类"""
    def __init__(self):
        self.latest_feedback: Dict[str, Any] = {
            "sys_state": "Disconnected",
            "err_code": "0x0000",
            "angles_deg": [0.0] * 5,
            "currents_raw": [0] * 5
        }
        self.is_connected = False

    def connect(self) -> bool:
        raise NotImplementedError

    def send_enable(self, joint_mask: int = 0x1F):
        raise NotImplementedError

    def send_disable(self, joint_mask: int = 0x1F):
        raise NotImplementedError

    def send_clear_fault(self):
        raise NotImplementedError

    def send_zero(self, node_id: int = 0):
        raise NotImplementedError

    def send_targets(self, targets: List[int]):
        raise NotImplementedError

    def get_feedback(self) -> Dict[str, Any]:
        return self.latest_feedback

    def close(self):
        raise NotImplementedError


class DirectHIDHandController(BaseHandController):
    """直接通过 USB HID (0x0483:0x5750) 与硬件通信"""
    def __init__(self):
        super().__init__()
        self.dev = None
        self._rx_thread = None
        self._running = False

    def connect(self) -> bool:
        try:
            import hid
            self.dev = hid.device()
            self.dev.open(USB_VID, USB_PID)
            self.dev.set_nonblocking(0)
            self.is_connected = True
            self._running = True

            # 启动后台接收线程
            self._rx_thread = threading.Thread(target=self._rx_loop, daemon=True)
            self._rx_thread.start()
            return True
        except Exception:
            self.is_connected = False
            return False

    def _rx_loop(self):
        while self._running and self.dev:
            try:
                data = self.dev.read(64, timeout_ms=30)
                if data:
                    raw = bytes(data)
                    if len(raw) > 0 and raw[0] == 0x00:
                        raw = raw[1:]
                    result = parse_status_feedback(raw)
                    if result:
                        self.latest_feedback = result
            except Exception:
                break

    def _write_frame(self, frame: bytes):
        if self.dev and self.is_connected:
            try:
                # Windows 上 hidapi 写入需要 Report ID (0x00) 作为第 1 字节
                self.dev.write(b'\x00' + frame)
            except Exception:
                pass

    def send_enable(self, joint_mask: int = 0x1F):
        frame = pack_frame(CMD_SYS_CTRL, struct.pack('<BB', SYS_CTRL_ENABLE, joint_mask))
        self._write_frame(frame)

    def send_disable(self, joint_mask: int = 0x1F):
        frame = pack_frame(CMD_SYS_CTRL, struct.pack('<BB', SYS_CTRL_DISABLE, joint_mask))
        self._write_frame(frame)

    def send_clear_fault(self):
        frame = pack_frame(CMD_SYS_CTRL, struct.pack('<B', SYS_CTRL_CLEAR_FAULT))
        self._write_frame(frame)

    def send_zero(self, node_id: int = 0):
        frame = pack_frame(CMD_ZERO_CALIB, struct.pack('<B', node_id))
        self._write_frame(frame)

    def send_targets(self, targets: List[int]):
        clamped = [max(-9000, min(9000, int(t))) for t in targets]
        while len(clamped) < 5:
            clamped.append(0)
        frame = pack_frame(CMD_TARGET_CTRL, struct.pack('<Bhhhhh', CTRL_MODE_POSITION, *clamped[:5]))
        self._write_frame(frame)

    def close(self):
        self._running = False
        if self.dev:
            try:
                self.send_disable()
                time.sleep(0.05)
                self.dev.close()
            except Exception:
                pass
            self.dev = None
        self.is_connected = False


class WebSocketHandController(BaseHandController):
    """通过本地 server.py 的 WebSocket 转发通信"""
    def __init__(self, ws_url: str = "ws://127.0.0.1:5000/ws"):
        super().__init__()
        self.ws_url = ws_url
        self._loop = None
        self._thread = None
        self._ws = None
        self._running = False
        self._send_queue = None

    def connect(self) -> bool:
        try:
            self._loop = asyncio.new_event_loop()
            self._send_queue = asyncio.Queue()
            self._running = True
            ready_event = threading.Event()
            success_box = [False]

            self._thread = threading.Thread(
                target=self._run_async_loop,
                args=(ready_event, success_box),
                daemon=True
            )
            self._thread.start()
            ready_event.wait(timeout=1.5)
            self.is_connected = success_box[0]
            return self.is_connected
        except Exception:
            self.is_connected = False
            return False

    def _run_async_loop(self, ready_event: threading.Event, success_box: list):
        asyncio.set_event_loop(self._loop)
        try:
            self._loop.run_until_complete(self._async_client(ready_event, success_box))
        except Exception:
            pass

    async def _async_client(self, ready_event: threading.Event, success_box: list):
        import websockets
        try:
            async with websockets.connect(self.ws_url, open_timeout=1.0) as ws:
                self._ws = ws
                success_box[0] = True
                ready_event.set()

                async def sender():
                    while self._running:
                        try:
                            msg = await asyncio.wait_for(self._send_queue.get(), timeout=0.1)
                            await ws.send(msg)
                        except asyncio.TimeoutError:
                            continue
                        except Exception:
                            break

                async def receiver():
                    while self._running:
                        try:
                            msg = await ws.recv()
                            data = json.loads(msg)
                            if data.get("type") == "feedback":
                                self.latest_feedback = data
                        except Exception:
                            break

                await asyncio.gather(sender(), receiver(), return_exceptions=True)
        except Exception:
            success_box[0] = False
            ready_event.set()

    def _queue_cmd(self, cmd_dict: dict):
        if self.is_connected and self._loop and self._send_queue:
            text = json.dumps(cmd_dict)
            self._loop.call_soon_threadsafe(self._send_queue.put_nowait, text)

    def send_enable(self, joint_mask: int = 0x1F):
        self._queue_cmd({"type": "enable", "joint_mask": joint_mask})

    def send_disable(self, joint_mask: int = 0x1F):
        self._queue_cmd({"type": "disable", "joint_mask": joint_mask})

    def send_clear_fault(self):
        self._queue_cmd({"type": "clear_fault"})

    def send_zero(self, node_id: int = 0):
        self._queue_cmd({"type": "zero_calib", "node_id": node_id})

    def send_targets(self, targets: List[int]):
        clamped = [max(-9000, min(9000, int(t))) for t in targets]
        while len(clamped) < 5:
            clamped.append(0)
        self._queue_cmd({"type": "target", "targets": clamped[:5]})

    def close(self):
        self._running = False
        try:
            self.send_disable()
            time.sleep(0.1)
        except Exception:
            pass
        self.is_connected = False


def is_port_open(host: str, port: int, timeout: float = 0.2) -> bool:
    """快速探测指定 TCP 端口是否处于监听状态"""
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        s.settimeout(timeout)
        result = s.connect_ex((host, port))
        s.close()
        return result == 0
    except Exception:
        return False


def create_controller(conn_mode: str = "auto", ws_url: str = "ws://127.0.0.1:5000/ws") -> BaseHandController:
    """根据模式自动探测或创建通信控制器"""
    if conn_mode == "ws":
        print(f"[通信模式] 强制使用 WebSocket 通信 ({ws_url})...")
        ctrl = WebSocketHandController(ws_url)
        if not ctrl.connect():
            raise RuntimeError(f"无法连接至 WebSocket 服务 ({ws_url})，请确保 server.py 已启动！")
        return ctrl

    if conn_mode == "hid":
        print(f"[通信模式] 强制使用 USB HID 硬件直连 (VID: 0x{USB_VID:04X}, PID: 0x{USB_PID:04X})...")
        ctrl = DirectHIDHandController()
        if not ctrl.connect():
            raise RuntimeError("无法打开 USB HID 设备！请检查 USB 线缆是否连接，或确认是否有其他进程（如 server.py）占用了设备。")
        return ctrl

    # Auto 模式：先快速探测 5000 端口
    print("[通信探测] 正在检测本地上位机服务与硬件设备...")
    if is_port_open("127.0.0.1", 5000):
        ws_ctrl = WebSocketHandController(ws_url)
        if ws_ctrl.connect():
            print(f"  -> 已成功连接本地 server.py WebSocket 服务 ({ws_url})")
            print("  -> 提示：您可同时在浏览器打开 http://localhost:5000 观察 3D 手指模型与曲线示波器！")
            return ws_ctrl

    # 若 WebSocket 未运行，直接打开 USB HID
    print(f"  -> 未检测到运行中的 server.py，正在直接打开 USB HID 设备 (VID: 0x{USB_VID:04X}, PID: 0x{USB_PID:04X})...")
    hid_ctrl = DirectHIDHandController()
    if hid_ctrl.connect():
        print("  -> 已成功直连 USB HID 硬件设备！")
        return hid_ctrl

    raise RuntimeError(
        "【连接失败】既无法连接到本地 WebSocket 服务，也无法打开 USB HID 硬件！\n"
        "排查建议：\n"
        "  1. 仿生手主控板 USB 是否插好并已上电？\n"
        "  2. 设备管理器中是否有 VID: 0483, PID: 5750 的 HID 兼容设备？\n"
        "  3. 若正在调试网页，也可先运行 `python server.py` 启动服务。"
    )


# ==============================================================================
# 轨迹生成与平滑插值
# ==============================================================================
def calc_angle(
    t: float,
    min_deg: float,
    max_deg: float,
    period: float,
    mode: str = "sine"
) -> float:
    """计算 t 时刻的目标角度 (度)"""
    center = (max_deg + min_deg) / 2.0
    amp = (max_deg - min_deg) / 2.0

    if mode == "sine":
        # 正弦波平滑运动：t=0 时从中心 (0°) 开始向上运动，在 ±90° 处速度平滑降为 0
        return center + amp * math.sin(2.0 * math.pi * (t / period))

    elif mode == "triangle":
        # 匀速三角波往复
        phase = (t % period) / period
        if phase < 0.25:
            return center + 4.0 * amp * phase
        elif phase < 0.75:
            return center + amp - 4.0 * amp * (phase - 0.25)
        else:
            return center - amp + 4.0 * amp * (phase - 0.75)

    elif mode == "step":
        # 极限阶跃交替停留
        half_period = period / 2.0
        phase = t % period
        if phase < half_period:
            return max_deg
        else:
            return min_deg

    return center


def parse_joints_arg(joint_arg: str) -> List[int]:
    """解析控制的关节列表 (1~5)"""
    val = joint_arg.strip().lower()
    if val in ("all", "bend", "all_bend"):
        return [0, 1, 2]  # J1, J2, J3 均为弯曲关节 (Bend)
    if val in ("all5", "all_joints"):
        return [0, 1, 2, 3, 4]
    try:
        parts = [int(p.strip()) for p in val.split(",") if p.strip()]
        indices = []
        for p in parts:
            if 1 <= p <= 5:
                indices.append(p - 1)
            else:
                print(f"[警告] 关节编号 {p} 超出有效范围 (1~5)，已忽略")
        return indices if indices else [2]
    except Exception:
        print(f"[警告] 无法解析关节参数 '{joint_arg}'，默认使用 J3 (Bend 3)")
        return [2]


# ==============================================================================
# 主控制程序
# ==============================================================================
def main():
    parser = argparse.ArgumentParser(
        description="灵巧手手指持续往复弯曲测试脚本 (-90° ~ +90°)",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""使用示例：
  python auto_bend.py                        # 默认让 J1 (Bend 1) 在 -90°~90° 之间正弦往复弯曲
  python auto_bend.py --joint 2              # 让 J2 (Bend 2) 往复弯曲
  python auto_bend.py --joint all            # 让 J1, J2, J3 (三根弯曲手指) 同步往复弯曲
  python auto_bend.py --period 6.0           # 较缓慢运动（单周期 6 秒）
  python auto_bend.py --mode triangle        # 匀速三角波往复
  python auto_bend.py --min -60 --max 60     # 限制运动角度范围为 -60° ~ +60°
  python auto_bend.py --conn hid             # 强制使用 USB HID 直连
  python auto_bend.py --zero                 # 启动前先对关节执行零位标定清零
        """
    )
    parser.add_argument("--joint", type=str, default="3",
                        help="目标关节编号: 1(Bend 1), 2(Bend 2), 3(Bend 3), 4(Wave 1), 5(Wave 2), 或 'all' (1~3全选), 默认: 3")
    parser.add_argument("--min", type=float, default=-60.0,
                        help="最小摆动角度 (度)，默认: -60.0")
    parser.add_argument("--max", type=float, default=60.0,
                        help="最大摆动角度 (度)，默认: 60.0")
    parser.add_argument("--period", type=float, default=8.0,
                        help="往复一个完整周期耗时 (秒)，默认: 8.0 (平稳放缓)")
    parser.add_argument("--rate", type=float, default=50.0,
                        help="控制帧发送频率 (Hz)，默认: 50.0")
    parser.add_argument("--mode", choices=["sine", "triangle", "step"], default="sine",
                        help="运动轨迹类型: sine(正弦平滑, 默认), triangle(匀速三角波), step(极限阶跃)")
    parser.add_argument("--conn", choices=["auto", "ws", "hid"], default="auto",
                        help="通信模式: auto(自动探测, 默认), ws(仅WebSocket), hid(仅USB HID直连)")
    parser.add_argument("--ws-url", type=str, default="ws://127.0.0.1:5000/ws",
                        help="WebSocket 后端地址，默认: ws://127.0.0.1:5000/ws")
    parser.add_argument("--zero", action="store_true",
                        help="启动运动前先下发零点标定指令")

    args = parser.parse_args()

    # 若命令行未显式传入 --joint 参数，提供交互式菜单供用户选择手指
    if not any(arg.startswith("--joint") or arg == "-j" for arg in sys.argv[1:]):
        print("=" * 68)
        print("             灵巧手手指持续往复弯曲测试程序")
        print("=" * 68)
        print("请选择要测试的目标手指关节:")
        print("  [1] J1 (Bend 1, 弯曲手指 1)")
        print("  [2] J2 (Bend 2, 弯曲手指 2)")
        print("  [3] J3 (Bend 3, 弯曲手指 3) <--- [默认推荐]")
        print("  [4] J4 (Wave 1, 侧摆关节 1)")
        print("  [5] J5 (Wave 2, 侧摆关节 2)")
        print("  [all] 1~3 全部弯曲手指同步摆动")
        print("-" * 68)
        try:
            choice = input("请输入关节编号 [1/2/3/4/5/all] (直接回车默认选择 3): ").strip()
            if choice:
                args.joint = choice
            else:
                args.joint = "3"
        except (EOFError, KeyboardInterrupt):
            args.joint = "3"
        print()

    active_indices = parse_joints_arg(args.joint)
    joint_names = ["J1(Bend 1)", "J2(Bend 2)", "J3(Bend 3)", "J4(Wave 1)", "J5(Wave 2)"]
    active_names = [joint_names[i] for i in active_indices]

    print("=" * 68)
    print("             灵巧手手指持续往复弯曲测试程序")
    print("=" * 68)
    print(f"  * 控制关节:     {', '.join(active_names)}")
    print(f"  * 角度范围:     [{args.min:.1f} 度 ~ {args.max:.1f} 度]")
    print(f"  * 往复周期:     {args.period:.1f} 秒 / 完整周期")
    print(f"  * 轨迹曲线:     {args.mode}")
    print(f"  * 发送频率:     {args.rate:.0f} Hz (周期 {1000.0/args.rate:.1f} ms)")
    print("=" * 68)

    # 1. 建立通信
    try:
        controller = create_controller(conn_mode=args.conn, ws_url=args.ws_url)
    except Exception as e:
        print(f"\n[错误] {e}")
        sys.exit(1)

    # 2. 零位校准 (可选)
    if args.zero:
        print("\n[零位校准] 正在执行零位清零标定...")
        for idx in active_indices:
            controller.send_zero(idx + 1)
        time.sleep(0.3)

    # 3. 清除故障并使能
    print("\n[系统使能] 发送清除故障 (Clear Fault) 与系统使能 (Enable) 指令...")
    controller.send_clear_fault()
    time.sleep(0.1)
    controller.send_enable()
    time.sleep(0.2)

    print("\n[开始运行] 手指开始往复弯曲运动！")
    print("           随时可按 【Ctrl + C】 安全停止并平滑回归零位。")
    print("-" * 68)

    start_time = time.time()
    dt = 1.0 / max(10.0, args.rate)
    cycle_count = 0
    last_phase = 0.0
    current_target_angle = 0.0

    try:
        while True:
            t = time.time() - start_time
            current_target_angle = calc_angle(
                t=t,
                min_deg=args.min,
                max_deg=args.max,
                period=args.period,
                mode=args.mode
            )

            # 统计完整往复周期数
            current_phase = math.sin(2.0 * math.pi * (t / args.period))
            if last_phase < 0 and current_phase >= 0:
                cycle_count += 1
            last_phase = current_phase

            # 组装 5 个关节的目标指令 (单位: 0.01 度)
            # 未选中的关节保持在 0 度
            target_val_units = int(round(current_target_angle * 100))
            targets = [0] * 5
            for idx in active_indices:
                targets[idx] = target_val_units

            # 下发目标指令
            controller.send_targets(targets)

            # 读取状态反馈
            fb = controller.get_feedback()
            angles = fb.get("angles_deg", [0.0] * 5)
            currents = fb.get("currents_raw", [0] * 5)
            sys_state = fb.get("sys_state", "Unknown")

            # 若主控进入故障态 (Fault)，自动清除故障并重新使能
            if sys_state == "Fault":
                controller.send_clear_fault()
                time.sleep(0.05)
                controller.send_enable()

            # 显示主受控关节的状态
            primary_idx = active_indices[0]
            actual_ang = angles[primary_idx] if primary_idx < len(angles) else 0.0
            actual_cur = currents[primary_idx] if primary_idx < len(currents) else 0

            # 实时单行刷新控制状态
            sys.stdout.write(
                f"\r[{sys_state:^7}] 周期:#{cycle_count:<3} | "
                f"目标:{current_target_angle:+6.1f}° | "
                f"实际:{actual_ang:+6.1f}° | "
                f"电流:{actual_cur:+5d}mA | "
                f"关节:{joint_names[primary_idx]}"
            )
            sys.stdout.flush()

            time.sleep(dt)

    except KeyboardInterrupt:
        print("\n\n" + "-" * 68)
        print("[检测到用户中断 Ctrl+C] 正在执行平滑回零位安全程序...")

        # 平滑过渡回 0 度 (在 0.8 秒内分 40 步平滑回归 0 度)
        steps = 40
        ramp_dt = 0.02
        start_ang = current_target_angle
        for s in range(1, steps + 1):
            alpha = s / float(steps)
            ramp_ang = start_ang * (1.0 - alpha)
            ramp_val = int(round(ramp_ang * 100))
            targets = [0] * 5
            for idx in active_indices:
                targets[idx] = ramp_val
            controller.send_targets(targets)
            sys.stdout.write(f"\r  -> 正在安全减速回零: {ramp_ang:+6.1f}° -> 0.0° ...")
            sys.stdout.flush()
            time.sleep(ramp_dt)

        print("\n  -> 已安全回归 0° 初始零位。")
        print("  -> 正在下发失能指令 (Disable) 切断电机动力...")
        controller.send_disable()
        time.sleep(0.1)
        controller.close()
        print("[完成] 系统已安全断电失能，退出成功。")
        print("=" * 68)


if __name__ == "__main__":
    main()
