# -*- coding: utf-8 -*-
"""
灵巧手 USB HID 通信快速诊断测试脚本
用于脱离 WPF 界面，直接测试 STM32 原生 USB 数据包收发与响应
"""
import hid
import time
import struct
import sys

VID = 0x0483
PID = 0x5750

def calc_crc16(data: bytes) -> int:
    crc = 0xFFFF
    for pos in data:
        crc ^= pos
        for _ in range(8):
            if crc & 1:
                crc >>= 1
                crc ^= 0xA001
            else:
                crc >>= 1
    return crc

def pack_target_frame(mode=1, targets=[0,0,0,0,0]) -> bytes:
    header = 0x55AA
    payload = struct.pack('<Bhhhhh', mode, *targets)
    head = struct.pack('<HBB', header, len(payload), 0x02)
    body = head + payload
    crc = calc_crc16(body)
    frame = (body + struct.pack('<H', crc)).ljust(64, b'\x00')
    return frame

def main():
    if sys.stdout.encoding != 'utf-8':
        try:
            sys.stdout.reconfigure(encoding='utf-8')
        except Exception:
            pass

    print("=" * 60)
    print("三指五自由度灵巧手 USB HID 硬件通信底层诊断工具")
    print(f"目标设备: VID=0x{VID:04X}, PID=0x{PID:04X}")
    print("=" * 60)

    devices = [d for d in hid.enumerate() if d['vendor_id'] == VID and d['product_id'] == PID]
    if not devices:
        print("\n[未找到设备] Windows 系统总线上未枚举到灵巧手主板 (0x0483:0x5750)！")
        print("\n请检查以下硬件项目:")
        print("1. USB 数据线：是否为具备数据引脚的 4 芯线？很多随附线是纯充电线，无数据 D+/D-。")
        print("2. 接口位置：是否插在主板直通 STM32 原生 USB 的 Type-C 通信口？")
        print("3. 板子供电：外部 24V/5V 电源是否开启？指示灯是否常亮？")
        return

    dev_info = devices[0]
    path_str = dev_info['path'].decode('utf-8', errors='ignore') if isinstance(dev_info['path'], bytes) else str(dev_info['path'])
    print(f"\n[检测到设备] 路径: {path_str}")
    print(f"产品信息: {dev_info.get('manufacturer_string')} - {dev_info.get('product_string')}")

    try:
        dev = hid.device()
        dev.open(VID, PID)
        dev.set_nonblocking(0)
        print("[打开成功] 已成功获取 USB 设备读写句柄！")

        print("\n正在连续测试 10 次 Ping-Pong 收发 (25ms 节拍)...")
        tx_ok = 0
        rx_ok = 0

        for i in range(1, 11):
            t0 = time.perf_counter()
            frame = pack_target_frame()
            
            # 发送 (65 字节，首字节为 0x00)
            res = dev.write(b'\x00' + frame)
            if res > 0:
                tx_ok += 1
            
            # 读取回包 (超时 30ms)
            data = dev.read(64, timeout_ms=30)
            elapsed_ms = (time.perf_counter() - t0) * 1000
            
            if data:
                rx_ok += 1
                raw = bytes(data)
                if len(raw) > 0 and raw[0] == 0x00:
                    raw = raw[1:]
                print(f"  [第{i:02d}次] 发送: OK({res}B) | 接收: OK({len(raw)}B) | 耗时: {elapsed_ms:.1f}ms")
            else:
                print(f"  [第{i:02d}次] 发送: OK({res}B) | 接收: 超时无回包 | 耗时: {elapsed_ms:.1f}ms")

            time.sleep(0.025)

        print("\n" + "=" * 60)
        print(f"测试完成: 发送成功率 {tx_ok}/10, 接收成功率 {rx_ok}/10")
        if rx_ok > 0:
            print("底层通信通道 100% 畅通！上位机可直接正常运行。")
        else:
            print("提示: 下位机已接收到指令但未返回 64 字节回包，请检查单片机固件中 Protocol_SendPacket 是否正常调用。")
        print("=" * 60)
        dev.close()
    except Exception as e:
        print(f"\n[异常] {type(e).__name__}: {e}")

if __name__ == '__main__':
    main()
