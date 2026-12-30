# low_3 上位机与下位机通信协议详尽规范

> **适用工程**：`low_3`（低自由度三指灵巧手主控 `low_master` + 上位机 `host_app_csharp` / Python / ROS）  
> **基准来源**：本文档以当前仓库实际代码实现为准，交叉核对以下源码与规范：
> - 主控协议头文件与实现：`low_master/Core/Inc/protocol.h`、`low_master/Core/Src/protocol.c`
> - USB HID 描述符与回调：`low_master/USB_Device/App/usbd_desc.c`、`usbd_custom_hid_if.c`
> - 故障与错误码定义：`low_master/Core/Inc/fault_error.h`
> - 参数持久化默认值：`low_master/Core/Src/flash_storage.c`
> - C# 上位机编解码与驱动：`host_app_csharp/Protocols/ProtocolConstants.cs`、`ProtocolCodec.cs`、`Communication/HidDeviceService.cs`
> - 历史规范文档：`usb_communication_specification.md`

---

## 目录

1. [系统通信拓扑与角色定位](#1-系统通信拓扑与角色定位)
2. [物理层、USB Custom HID 与操作系统适配](#2-物理层usb-custom-hid-与操作系统适配)
3. [通用帧结构与 CRC16-Modbus 校验](#3-通用帧结构与-crc16-modbus-校验)
4. [命令功能码总览](#4-命令功能码总览)
5. [下行控制与查询指令详解（Host → Master）](#5-下行控制与查询指令详解host--master)
6. [通用参数表（Param ID 全量定义）](#6-通用参数表param-id-全量定义)
7. [上行遥测与应答帧详解（Master → Host）](#7-上行遥测与应答帧详解master--host)
8. [故障码、错误码与状态位体系](#8-故障码错误码与状态位体系)
9. [交互时序、安全保护与并发架构](#9-交互时序安全保护与并发架构)
10. [典型报文帧 Hex 示例（含精确 CRC16）](#10-典型报文帧-hex-示例含精确-crc16)
11. [现行固件与历史规范文档差异对照表](#11-现行固件与历史规范文档差异对照表)

---

## 1. 系统通信拓扑与角色定位

在 `low_3` 系统中，主控板（`low_master`，STM32G474，170 MHz）担任通信网关与实时路由核心：
- **上行（面向 PC / ROS / 工控机）**：通过 **USB 2.0 Full-Speed Custom HID** 通信，接收运动目标、力控参数、系统控制、标定、参数读写与故障查询指令，并回传关节状态、原始传感器数据及应答包。
- **下行（面向执行器）**：通过 **CAN FD 总线** 驱动并采集 5 个关节节点：
  - **节点 1~3（`J1 ~ J3`）**：弯曲手指节点（`low_finger_bend_1..3`），每指配 KTH7823 磁编码器、TMC6460 驱动及 2 路指尖/指中应变片。
  - **节点 4~5（`J4 ~ J5`）**：侧摆手指节点（`low_finger_wave_4..5`），配霍尔角度传感器与 NTC 温度传感器。

```mermaid
flowchart LR
    Host["上位机 (PC / C# / Python / ROS)"]
    Master["主控板 low_master (STM32G474)"]
    B1["J1 弯曲指 (Node 1)"]
    B2["J2 弯曲指 (Node 2)"]
    B3["J3 弯曲指 (Node 3)"]
    W4["J4 侧摆指 (Node 4)"]
    W5["J5 侧摆指 (Node 5)"]

    Host <== "USB 2.0 FS Custom HID\n64B 定长中断报告 (1kHz轮询)" ==> Master
    Master <== "CAN FD 总线" ==> B1
    Master <== "CAN FD 总线" ==> B2
    Master <== "CAN FD 总线" ==> B3
    Master <== "CAN FD 总线" ==> W4
    Master <== "CAN FD 总线" ==> W5
```

---

## 2. 物理层、USB Custom HID 与操作系统适配

### 2.1 USB 设备与端点参数

| 参数项 | 配置值 | 说明 |
| :--- | :--- | :--- |
| **物理层标准** | USB 2.0 Full-Speed (FS) | 标称位速率 `12.0 Mbps`，位时间 `83.33 ns` |
| **设备类** | USB Custom HID (`Vendor Page 0xFF00`) | Windows / Linux / macOS 原生免驱，无虚拟串口号漂移 |
| **厂商 ID (VID)** | `0x0483`（十进制 `1155`） | `STMicroelectronics` |
| **产品 ID (PID)** | `0x5750`（十进制 `22352`） | `STM32 Custom Human interface` |
| **传输端点** | 双向中断端点（EP1 IN / EP1 OUT） | 独立硬件 FIFO |
| **物理报告包长** | **固定 64 字节**（`REPORT_COUNT = 64`） | 见 `CUSTOM_HID_ReportDesc_FS`，单包最大 `wMaxPacketSize = 64` |
| **端点轮询间隔** | `bInterval = 1 ms` | 主机硬件最高以 `1000 Hz` 轮询 |
| **字节序** | **小端序（Little-Endian）** | 所有 `int16_t`、`uint16_t`、`int32_t`、`uint32_t` 均低字节在前 |

### 2.2 Windows / HID 库 65 字节 Report ID 适配规定

`CUSTOM_HID_ReportDesc_FS` 中未显式声明非零 `Report ID`，但在 Windows HID 栈（如 `HidSharp`、`hidapi`、Python `hid`）中收发报告时必须注意：
1. **主机发送（Write）**：必须在 64 字节协议帧前拼接 1 字节 Report ID **`0x00`**，组成 **65 字节** 写入缓冲区：
   `[0x00] + [64-Byte 协议帧]`。底层驱动会剥离该 `0x00`，使 STM32 在 `hhid->Report_buf` 中精确收到 64 字节。
2. **主机接收（Read）**：Windows 读取缓冲区同样可能是 **65 字节**（`Byte 0 == 0x00`，`Byte 1..2 == 0xAA 0x55`）。解析前需判断：
   - 若首字节为 `0x00` 且后续为 `0xAA 0x55`（或总长 ≥ 65 且首字节为 `0x00`），先跳过首字节 `0x00`，再按 64 字节协议帧解析。
3. **超时与断连区分**（参考 `HidDeviceService.cs`）：
   - 单次读超时（推荐 `20 ms`）或写超时（推荐 `50 ms`）属于总线暂忙，**不应关闭设备句柄**；
   - 仅当抛出物理断连错误（如 `IOException`）时才关闭句柄并触发重连。

---

## 3. 通用帧结构与 CRC16-Modbus 校验

### 3.1 64 字节物理帧布局

由于 Windows 等 OS 会丢弃与 HID 报告描述符长度不匹配的短包，所有上行与下行报文**必须严格填满 64 字节**：

```text
Offset:   0      1       2        3       4 .. (3+N)          (4+N)  (5+N)    (6+N) .. 63
        +------+------+--------+-------+--------------------+-------+-------+-------------+
Field:  | 0xAA | 0x55 | Length |  CMD  | Payload (N Bytes)  | CRC_L | CRC_H | Padding(00) |
        +------+------+--------+-------+--------------------+-------+-------+-------------+
         └── Header ──┘ (有效长) (功能码)   (业务数据载荷)     └─ CRC16-Modbus ─┘ (0x00补齐)
```

| 字节偏移 | 字段名 | 长度 | 类型 | 详细说明 |
| :---: | :--- | :---: | :---: | :--- |
| `0..1` | `header` | 2 B | `uint16_t` | 固定帧头 `0x55AA`（小端字节序：`Byte 0 = 0xAA`, `Byte 1 = 0x55`） |
| `2` | `length` | 1 B | `uint8_t` | 有效载荷字节数 `N`（不含 Header、Length、CMD 和 CRC16；范围 `0 ~ 58`） |
| `3` | `command` | 1 B | `uint8_t` | 指令/反馈功能码 |
| `4 .. 3+N` | `payload` | `N` B | `uint8_t[]` | 业务数据载荷（`N = 0` 时该段为空） |
| `4+N .. 5+N` | `crc16` | 2 B | `uint16_t` | CRC16-Modbus 校验码（低字节在前：`CRC_L`, `CRC_H`） |
| `6+N .. 63` | `padding` | `58 - N` B | `uint8_t[]` | 补零填充 `0x00`，凑满 64 字节 |

### 3.2 CRC16-Modbus 算法规范

* **计算范围**：`Byte 0` 至 `Byte (3 + N)`（共 `4 + N` 字节，包含 `Header`、`Length`、`CMD` 和 `Payload`）。
* **参数**：多项式 `0x8005`（低位优先反转多项式 `0xA001`），初始值 `0xFFFF`，结果异或 `0x0000`。
* **校验失败处理**：下位机丢弃该帧，上报警告错误码 `ERR_CRC_CHECK_FAIL (0x0603)` 与故障码 `FAULT_PACKET_CRC_ERR (0x0202)`；当后续收到合法帧时自动清除该告警。

```c
/* C 语言参考实现 (同 low_master/Core/Src/protocol.c) */
uint16_t CRC16_Modbus(const uint8_t *data, uint16_t length) {
    uint16_t crc = 0xFFFF;
    for (uint16_t i = 0; i < length; i++) {
        crc ^= data[i];
        for (uint8_t j = 0; j < 8; j++) {
            if (crc & 1) {
                crc = (crc >> 1) ^ 0xA001;
            } else {
                crc >>= 1;
            }
        }
    }
    return crc;
}
```

### 3.3 下位机字节流状态机解析

下位机在 USB 中断回调 `CUSTOM_HID_OutEvent_FS` 中调用 `Protocol_ParseBuffer(buf, 64)`，内部通过 7 态状态机逐字节解析：
`STATE_WAIT_HEADER_1 (0xAA)` → `STATE_WAIT_HEADER_2 (0x55)` → `STATE_WAIT_LENGTH` → `STATE_WAIT_COMMAND` → `STATE_WAIT_PAYLOAD`（若 `Length == 0` 则跳过） → `STATE_WAIT_CRC_1` → `STATE_WAIT_CRC_2`（校验通过后立即执行 `Process_Command`，随后状态机复位等待下一帧，后面的 `Padding` 字节被自然忽略）。

---

## 4. 命令功能码总览

| 功能码 | 宏名称 | 方向 | 载荷长度 `N` | 固件实现状态 | 核心用途 |
| :---: | :--- | :---: | :---: | :---: | :--- |
| **`0x01`** | `CMD_SYS_CTRL` | Host → Master | 1~3 B | ✅ 已实现 | 使能、失能、清错、急停、故障屏蔽 |
| **`0x02`** | `CMD_TARGET_CTRL` | Host → Master | 11 B / 17 B | ✅ 已实现 | 5 关节位置/柔顺控制（支持单阶段与双阶段） |
| **`0x03`** | `CMD_FORCE_CTRL` | Host → Master | 8 B | ✅ 已实现 | 弯曲关节最大力、虚拟刚度、微力阈值配置 |
| **`0x04`** | `CMD_ZERO_CALIB` | Host → Master | 1~2 B | ✅ 已实现 | 霍尔机械置零 / 应变片去皮标定 |
| **`0x05`** | `CMD_GRASP_CTRL` | Host → Master | 5 B | ⚠️ 仅预留 | 预设抓取手势（固件 `Process_Command` 暂未实现分支） |
| **`0x06`** | `CMD_PARAM_READ` | Host → Master | 1 B | ✅ 已实现 | 读取系统/力控/限位/标定/滤波参数 |
| **`0x07`** | `CMD_PARAM_WRITE` | Host → Master | 5 B | ✅ 已实现 | 写入参数、恢复默认或固化至 Flash |
| **`0x10`** | `CMD_VERSION_QUERY` | 双向 | 下行 0~1 B<br>上行 41 B | ✅ 已实现 | 查询 Master 或节点 1~5 的软硬件版本与芯片 UID |
| **`0x11`** | `CMD_CALIB_ACK` | Master → Host | 15 B | ⚠️ 仅预留 | 标定结果异步应答（当前应变片标定通过 `0x16` 主动推送） |
| **`0x12`** | `CMD_STATUS_FEEDBACK` | Master → Host | **58 B**（实发） | ✅ 已实现 | 实时状态与传感器数据遥测 |
| **`0x13`** | `CMD_FAULT_LIST_REPORT` | 双向 | 下行 0 B<br>上行 32 B | ✅ 已实现 | 查询/上报当前激活的多故障并发列表 |
| **`0x14`** | `CMD_FAULT_SNAPSHOT_READ` | 双向 | 下行 1~2 B<br>上行 24 B | ✅ 已实现 | 读取历史故障快照（环形日志，最多 32 条） |
| **`0x15`** | `CMD_RAW_DEBUG_FEEDBACK` | Master → Host | **52 B** | ✅ 已实现 | 科研调试原始裸数据遥测 |
| **`0x16`** | `CMD_PARAM_ACK` | Master → Host | 6 B | ✅ 已实现 | 参数读写应答与标定结果推送 |

---

## 5. 下行控制与查询指令详解（Host → Master）

> 说明：以下偏移均指 **Payload 内部偏移**（整帧中的实际偏移为 `4 + Payload偏移`）。

### 5.1 系统伺服控制 `CMD_SYS_CTRL (0x01)`

* **载荷长度**：`1 ~ 3` 字节（建议发 `2` 或 `3` 字节）
* **固件回包**：立即调用 `Protocol_SendTelemetry()` 返回一帧遥测（`0x12` / `0x15` / `0x16`）。

| Payload 偏移 | 字段 | 类型 | 必填 | 定义与取值 |
| :---: | :--- | :---: | :---: | :--- |
| `0` | `sys_ctrl` | `uint8_t` | 是 | 控制子命令：<br>• `0x00` (`SYS_CTRL_DISABLE`)：失能卸力，允许退出急停态<br>• `0x01` (`SYS_CTRL_ENABLE`)：伺服使能，进入闭环控制<br>• `0x02` (`SYS_CTRL_CLEAR_FAULT`)：清除全部故障（含超限与急停锁死复位）<br>• `0x03` (`SYS_CTRL_ESTOP`)：急停停机并锁死（上报 `ERR_HW_EMERGENCY_STOP`）<br>• `0x04` (`SYS_CTRL_CLEAR_NON_FATAL`)：仅清除非严重告警，不影响手部运行<br>• `0x05` (`SYS_CTRL_SET_FAULT_OVERRIDE`)：故障码屏蔽与单指调试模式（同步广播至 CAN） |
| `1` | `joint_mask` | `uint8_t` | 否 | 关节掩码（未传或传 `0x00` 时默认 `0x1F`）：<br>`Bit 0..4` 分别对应 `J1 ~ J5`；`0x1F` 表示全部 5 关节 |
| `2` | `stop_mode` | `uint8_t` | 否 | 缺省 `0x00`：<br>• 当 `sys_ctrl == 0x03`（急停）：`0x00` 减速平稳停机 (`STOP_MODE_SMOOTH`)；`0x01` 快速抱死停机 (`STOP_MODE_FAST`)<br>• 当 `sys_ctrl == 0x05`（屏蔽）：`0` 关闭屏蔽恢复严格保护；非 `0` 启用屏蔽（内部写入 `0x80 \| (joint_mask & 0x1F)`） |

**重要安全行为**：收到 `ENABLE`、`DISABLE` 或 `ESTOP` 时，固件会将对应使能位未激活（或正在失能/急停）的关节目标位置同步为当前实际角度 `cur_p[i]`，防止使能或急停瞬间因历史残留目标导致冲位。

---

### 5.2 多轴目标运动控制 `CMD_TARGET_CTRL (0x02)`

* **载荷长度**：
  * **标准单阶段模式**：`11` 字节
  * **双阶段控制模式**：`17` 字节（额外携带 3 个弯曲指的指中蜷缩目标）
* **固件回包**：立即调用 `Protocol_SendTelemetry()`。

| Payload 偏移 | 字段 | 类型 | 单位 / 含义 |
| :---: | :--- | :---: | :--- |
| `0` | `ctrl_mode` | `uint8_t` | `0x01`：位置控制模式；`0x02`：柔顺控制模式 |
| `1..2` | `target_val0` | `int16_t` | `J1`（弯曲 1）目标角度，单位 `0.01°` |
| `3..4` | `target_val1` | `int16_t` | `J2`（弯曲 2）目标角度，单位 `0.01°` |
| `5..6` | `target_val2` | `int16_t` | `J3`（弯曲 3）目标角度，单位 `0.01°` |
| `7..8` | `target_val3` | `int16_t` | `J4`（侧摆 4）目标角度，单位 `0.01°`（例：`3500` = `35.00°`） |
| `9..10` | `target_val4` | `int16_t` | `J5`（侧摆 5）目标角度，单位 `0.01°` |
| `11..12` | `target_mid0` | `int16_t` | *(仅 17B)* `J1` 指中第二阶段蜷缩目标，单位 `0.01°` |
| `13..14` | `target_mid1` | `int16_t` | *(仅 17B)* `J2` 指中第二阶段蜷缩目标，单位 `0.01°` |
| `15..16` | `target_mid2` | `int16_t` | *(仅 17B)* `J3` 指中第二阶段蜷缩目标，单位 `0.01°` |

**校验与拒绝规则**：
1. 若系统处于急停态（`g_estop_active == 1`），拒绝执行并上报 `ERR_HW_EMERGENCY_STOP (0x0203)`。
2. 软限位校验：
   - `J1 ~ J3` 弯曲关节默认范围：`[-11000, +3000]`（即 `-110.00° ~ +30.00°`），实际生效范围为动态配置与硬默认值的并集更宽边界。
   - `J4 ~ J5` 侧摆关节默认范围：`[-500, +9000]`（即 `-5.00° ~ +90.00°`）。
   - 任意关节超限时**整帧拒绝执行**，置位 `USB_ERR_TARGET_OUT_OF_RANGE (Bit 7)`，上报 `ERR_JOINT_OUT_LIMIT (0x0102)` 与 `FAULT_JOINT_POS_OVERLIMIT (0x0401)`；当后续下发合法目标时自动清除该超限故障。
3. 仅更新已使能关节（`g_joint_enable[i] == 1`）的目标值；未使能关节自动对齐当前物理角度 `cur_p[i]`。

---

### 5.3 力控参数配置 `CMD_FORCE_CTRL (0x03)`

* **载荷长度**：`8` 字节
* **固件回包**：`Protocol_SendTelemetry()`（若长度不足 8B，上报 `ERR_INVALID_ARG (0x0101)`）。

| Payload 偏移 | 字段 | 类型 | 固件限幅范围 | 单位与说明 |
| :---: | :--- | :---: | :---: | :--- |
| `0` | `joint_mask` | `uint8_t` | `0x00 ~ 0x07` | Bit 0..2 对应 J1..J3；`0x00` 等效 `0x07`（全部弯曲指） |
| `1..2` | `max_force_mN` | `uint16_t` | `200 ~ 20000` | 最大夹持力上限，单位 `mN`（`0.2 N ~ 20.0 N`） |
| `3..4` | `stiffness_Kp` | `uint16_t` | `10 ~ 500` | 虚拟力控刚度，单位 `0.01 N/°`（`0.10 ~ 5.00 N/°`） |
| `5..6` | `sensitivity_mN` | `uint16_t` | `50 ~ 3000` | 微力接触响应阈值，单位 `mN`（`0.05 N ~ 3.00 N`） |
| `7` | `save_to_flash` | `uint8_t` | `0` 或 `1` | 预留持久化标志（*注：当前 `CMD_FORCE_CTRL` 分支仅更新内存，持久化请发送 `CMD_PARAM_WRITE(0xFF, 1)`*） |

---

### 5.4 零位与去皮标定 `CMD_ZERO_CALIB (0x04)`

* **载荷长度**：`1 ~ 2` 字节
* **固件回包**：`Protocol_SendTelemetry()`；当应变片去皮完成后，会在后续遥测机会通过 `CMD_PARAM_ACK (0x16)` 主动推送最新基准与 DAC 补偿值。

| Payload 偏移 | 字段 | 类型 | 必填 | 定义与取值 |
| :---: | :--- | :---: | :---: | :--- |
| `0` | `node_id` | `uint8_t` | 是 | `0x00`：全部节点广播标定（J1~J5 或 J1~J3）；`1 ~ 5`：指定单个关节 |
| `1` | `calib_type` | `uint8_t` | 否 | 缺省或 `0x00` 均按 `0x01` 处理：<br>• `0x01` (`CALIB_TYPE_HALL_ZERO`)：霍尔机械零点标定（同时将对应目标角清零并清除 `FAULT_HALL_ZERO_OFFSET`）<br>• `0x02` (`CALIB_TYPE_STRAIN_TARE`)：应变片 100 次采样去皮标定（不重置霍尔和电机零点，清除 `FAULT_STRAIN_ZERO_DRIFT`） |

---

### 5.5 通用参数读取 `CMD_PARAM_READ (0x06)` 与写入 `CMD_PARAM_WRITE (0x07)`

* **读指令 `0x06`**（`N = 1`）：`Byte 0 = param_id (uint8_t)`。
* **写指令 `0x07`**（`N = 5`）：`Byte 0 = param_id (uint8_t)`，`Byte 1..4 = param_val (int32_t, 小端)`。
* **固件回包**：均返回 `CMD_PARAM_ACK (0x16, N = 6)`（详见 [7.3 节](#73-参数读写应答-cmd_param_ack-0x16)）。

---

### 5.6 版本查询 `CMD_VERSION_QUERY (0x10)`

* **载荷长度**：`0` 字节（默认查询 Master）或 `1` 字节（`Byte 0 = target_node`：`0` = Master，`1~3` = Bend，`4~5` = Wave）。
* **固件回包**：返回同功能码 `0x10`，载荷 `41` 字节（详见 [7.4 节](#74-软硬件版本应答-cmd_version_query-0x10)）。

---

### 5.7 故障列表查询 `CMD_FAULT_LIST_REPORT (0x13)` 与历史快照读取 `CMD_FAULT_SNAPSHOT_READ (0x14)`

* **`0x13` 多故障并发列表查询**：下行 `N = 0`；固件回包同功能码 `0x13`，载荷 `32` 字节（详见 [7.5 节](#75-多故障并发列表回包-cmd_fault_list_report-0x13)）。
* **`0x14` 历史故障快照读取**：下行 `N = 1`（`uint8_t index`）或 `N = 2`（`uint16_t index`，小端，缺省 `0`）；固件回包同功能码 `0x14`，载荷 `24` 字节（详见 [7.6 节](#76-历史故障快照回包-cmd_fault_snapshot_read-0x14)）。若索引无效，载荷全填 `0x00`。

---

## 6. 通用参数表（Param ID 全量定义）

| Param ID | 宏名称 | 读写 | 单位 / 换算 | 默认值 | 写入范围 / 校验 | 特殊行为 |
| :---: | :--- | :---: | :--- | :---: | :--- | :--- |
| **`0x01`** | `PARAM_ID_TELEMETRY_PERIOD` | R/W | `ms` | `25` | `10 ~ 1000`（超限返回 status=2） | 控制上报周期 |
| **`0x02`** | `PARAM_ID_TELEMETRY_MODE` | R/W | 枚举 | `3` | `1`: 仅观看(`0x12`)<br>`2`: 仅调试(`0x15`)<br>`3`: 交替上报 | 超限返回 status=2 |
| **`0x03`** | `PARAM_ID_COMM_TIMEOUT_LIMIT` | R/W | `ms` | `1000` | `100 ~ 10000` | 通信离线超时判定阈值 |
| **`0x04`** | `PARAM_ID_TIMEOUT_POLICY` | R/W | 枚举 | `1` | `0`: 失能释放；非`0`: 保持当前姿态锁死 | 超时安全策略 |
| **`0x05`** | `PARAM_ID_STRAIN_FAULT_POLICY` | R/W | 枚举 | `0` | `0`: 停止力控退回位置模式；非`0`: 保持力控 | 应变片故障策略 |
| **`0x06`** | `PARAM_ID_FAULT_OVERRIDE_MASK` | R/W | Bitmask | `0` | Bit0~4: J1~J5屏蔽；Bit7: 全局使能 | 写入时 CAN 广播同步 |
| **`0x10`** | `PARAM_ID_FORCE_LIMIT_ALL` | R/W | `mN` | `5000` | 限幅 `200 ~ 20000` | 同步作用于 J1~J3 |
| **`0x11`** | `PARAM_ID_FORCE_KP_ALL` | R/W | `0.01 N/°` | `50` | 限幅 `10 ~ 500` | 同步作用于 J1~J3 |
| **`0x12`** | `PARAM_ID_FORCE_SENS_ALL` | R/W | `mN` | `500` | 限幅 `50 ~ 3000` | 同步作用于 J1~J3 |
| **`0x13`** | `PARAM_ID_FORCE_DAMP_ALL` | R/W | `0.0001 N·s/°` | 见 `ADM_DEFAULT_DAMP_B` | 限幅 `50 ~ 10000` | 导纳虚拟阻尼 B |
| **`0x14`** | `PARAM_ID_FORCE_MASS_ALL` | R/W | `1e-6 N·s²/°` | 见 `ADM_DEFAULT_MASS_M` | 限幅 `100 ~ 20000` | 导纳虚拟质量 M |
| **`0x15`** | `PARAM_ID_ADM_ENABLE` | R/W | 布尔 | `1` | `0`: 禁用；非`0`: 启用 | 导纳控制开关 |
| **`0x16`** | `PARAM_ID_ADM_MAX_OFFSET` | R/W | `0.01°` | 见 `ADM_DEFAULT_MAX_OFFSET` | 限幅 `100 ~ 3000` | 导纳最大退让角度 |
| **`0x20`** | `PARAM_ID_BEND_LIMIT_MIN` | R/W | `0.01°` | `-11000` (`-110°`) | `int16_t` | 同步设 J1~J3 最小限位 |
| **`0x21`** | `PARAM_ID_BEND_LIMIT_MAX` | R/W | `0.01°` | `3000` (`+30°`) | `int16_t` | 同步设 J1~J3 最大限位 |
| **`0x22`** | `PARAM_ID_WAVE_LIMIT_MIN` | R/W | `0.01°` | `-500` (`-5°`) | `int16_t` | 同步设 J4~J5 最小限位 |
| **`0x23`** | `PARAM_ID_WAVE_LIMIT_MAX` | R/W | `0.01°` | `9000` (`+90°`) | `int16_t` | 同步设 J4~J5 最大限位 |
| **`0x24`** | `PARAM_ID_BEND_MAX_VEL` | R/W | `pulse/s` | `1000000` | `uint32_t` | 弯曲最大速度 |
| **`0x25`** | `PARAM_ID_WAVE_PID_KP` | R/W | `0.01` | `120` (`1.20`) | `uint16_t` | 写入时 CAN 广播同步 |
| **`0x30`** | `PARAM_ID_STRAIN_ZERO_OFFSET` | R | `ADC count` | `2048` | 只读（写入忽略） | 上电/去皮自动标定 |
| **`0x31`** | `PARAM_ID_STRAIN_SCALE` | R/W | `0.0001 N/ct` | `671` (恢复默认 `85`) | `uint16_t` | 仅主控换算，不广播从机 |
| **`0x32..0x37`** | `PARAM_ID_STRAIN_CALIB_J1_S1 .. J3_S2` | R / 推送 | 位打包 `uint32` | — | 低16位: 100次采样基准ADC<br>高16位: DAC补偿值 | 标定后主动通过 `0x16` 推送 |
| **`0x40..0x44`** | `PARAM_ID_HALL_ZERO_J1 .. J5` | R/W | `count` | `0` | `uint16_t` | 写入时 CAN 广播同步 |
| **`0x50`** | `PARAM_ID_FILTER_ALPHA_WAVE` | R/W | `0.01` | `35` (`0.35`) | `uint8_t` | 侧摆霍尔低通滤波 Alpha |
| **`0x51`** | `PARAM_ID_FILTER_ALPHA_KTH` | R/W | `0.01` | `30` (`0.30`) | `uint8_t` | 弯曲磁编码平滑滤波 Alpha |
| **`0x52`** | `PARAM_ID_FILTER_ALPHA_TEMP` | R/W | `0.01` | `15` (`0.15`) | `uint8_t` | 温度滤波 Alpha |
| **`0x53`** | `PARAM_ID_FILTER_EKF_Q` | R | `0.001` | `50` (`0.050`) | 固件常量（写入忽略） | TinyEKF 过程噪声 Q |
| **`0x54`** | `PARAM_ID_FILTER_EKF_R` | R | `0.01` | `1012` (`10.12`) | 固件常量（写入忽略） | TinyEKF 测量噪声 R |
| **`0xF0`** | `PARAM_ID_RESTORE_DEFAULT` | W | 动作指令 | — | 任意值 | 恢复默认并保存 Flash + CAN 广播 |
| **`0xFF`** | `PARAM_ID_SAVE_TO_FLASH` | W | 动作指令 | — | 任意值（常用 `1`） | 主控保存 Flash（带 CRC32）+ CAN 广播 |

---

## 7. 上行遥测与应答帧详解（Master → Host）

### 7.1 实时状态反馈 `CMD_STATUS_FEEDBACK (0x12)`

当前 `low_master` 固件实际封包为 **`N = 58` 字节**（`4B Header + 58B Payload + 2B CRC16 = 64B`，无补零，满帧利用）：

| 整帧偏移 | Payload 偏移 | 字段名 | 类型 | 长度 | 物理量换算与含义 |
| :---: | :---: | :--- | :---: | :---: | :--- |
| `4` | `0` | `sys_state` | `uint8_t` | 1 B | `0x00`: 停止待机；`0x01`: 正常运行；`0xFF`: 保护故障锁死 |
| `5..6` | `1..2` | `err_code` | `uint16_t` | 2 B | 16 位故障与状态 Bitfield（详见 [8.1 节](#81-实时状态帧-16-位-err_code-bitfield)） |
| `7..16` | `3..12` | `cur_p[5]` | `int16_t[5]` | 10 B | 5 关节实时角度，单位 `0.01°`（`deg = raw / 100.0`） |
| `17..26` | `13..22` | `cur_i[5]` | `int16_t[5]` | 10 B | 5 关节相电流，单位 `mA` |
| `27..36` | `23..32` | `temp[5]` | `uint16_t[5]` | 10 B | 5 关节温度，单位 `0.1℃`（`℃ = raw / 10.0`） |
| `37..42` | `33..38` | `strain1[3]` | `int16_t[3]` | 6 B | J1~J3 应变片 1 去皮滤波值（指中，受压变小；上位机参考换算 `k = -0.073214 N/ct`，死区 `0.15 N`） |
| `43..48` | `39..44` | `strain2[3]` | `int16_t[3]` | 6 B | J1~J3 应变片 2 去皮滤波值（指尖，受压变大；上位机参考换算 `k = +0.067127 N/ct`，死区 `0.15 N`） |
| `49` | `45` | `rgb_state` | `uint8_t` | 1 B | 主控板 RGB 状态指示模式 |
| `50` | `46` | `pump_state` | `uint8_t` | 1 B | 主控板水泵 / 散热风扇状态 |
| `51..60` | `47..56` | `mag_raw[5]` | `uint16_t[5]` | 10 B | `0..2`: 弯曲指 KTH7823 磁编码原始 16 位值（`0~65535` 对应 `0~360°`）；`3..4`: 侧摆角度（有符号 `0.01°`） |
| `61` | `57` | `stage_mask` | `uint8_t` | 1 B | 双阶段运动状态：`Bit 0..2` 对应 `J1..J3`（`0`: 基节闭环，`1`: 指中蜷缩） |
| `62..63` | — | `crc16` | `uint16_t` | 2 B | CRC16-Modbus |

> **上位机多版本兼容提示**（见 `ProtocolCodec.cs`）：上位机解析 `0x12` 时依据 `Length` 自动区分版本：
> - `N == 47`：历史 V1 基础帧（至 `pump_state` 结束）；
> - `N == 57`：V1 扩展帧（含 `mag_raw[5]`）；
> - `N == 58`：**当前固件实际格式**（含 `mag_raw[5]` + `stage_mask`）；
> - `N == 55`：历史文档 V2 格式（`Byte 4 = data_type(0x01)`、`Byte 5 = reserved`、含 `target_p[5]`、`contact_force[3]`、`board_temp`，当前固件未启用）。

---

### 7.2 科研调试原始裸数据 `CMD_RAW_DEBUG_FEEDBACK (0x15)`

* **载荷长度**：**`N = 52` 字节**（`4B Header + 52B Payload + 2B CRC16 + 6B Padding = 64B`）

| 整帧偏移 | Payload 偏移 | 字段名 | 类型 | 长度 | 物理含义 |
| :---: | :---: | :--- | :---: | :---: | :--- |
| `4` | `0` | `data_type` | `uint8_t` | 1 B | 固定 `0x02`（`DATA_TYPE_RAW_DEBUG`） |
| `5` | `1` | `reserved` | `uint8_t` | 1 B | 预留 `0x00` |
| `6..15` | `2..11` | `raw_hall[5]` | `uint16_t[5]` | 10 B | 5 路原始霍尔 / 磁编码计数值（0..2: KTH7823，3..4: Wave） |
| `16..21` | `12..17` | `raw_strain1[3]` | `int16_t[3]` | 6 B | J1~J3 应变片 S1 裸 ADC 值（`ZeroOffset + strain1`，默认基线 2048） |
| `22..27` | `18..23` | `raw_strain2[3]` | `int16_t[3]` | 6 B | J1~J3 应变片 S2 裸 ADC 值（`ZeroOffset + strain2`，默认基线 2048） |
| `28..39` | `24..35` | `motor_pos[3]` | `int32_t[3]` | 12 B | J1~J3 弯曲指 TMC6460 32 位内部位置脉冲 |
| `40..45` | `36..41` | `motor_tqe[3]` | `int16_t[3]` | 6 B | J1~J3 弯曲指 TMC6460 原始力矩电流 `Iq` |
| `46..55` | `42..51` | `raw_temp[5]` | `uint16_t[5]` | 10 B | 5 关节温度传感器 12 位原始裸 ADC 值 |
| `56..57` | — | `crc16` | `uint16_t` | 2 B | CRC16-Modbus |

---

### 7.3 参数读写应答 `CMD_PARAM_ACK (0x16)`

* **载荷长度**：`N = 6` 字节

| 整帧偏移 | Payload 偏移 | 字段名 | 类型 | 说明 |
| :---: | :---: | :--- | :---: | :--- |
| `4` | `0` | `param_id` | `uint8_t` | 对应的参数 ID |
| `5` | `1` | `status` | `uint8_t` | `0x00`: 成功；`0x01`: 参数 ID 不支持；`0x02`: 参数值超限 |
| `6..9` | `2..5` | `param_val` | `int32_t` | 读取到的当前值或写入后的回显值（小端） |

---

### 7.4 软硬件版本应答 `CMD_VERSION_QUERY (0x10)`

* **载荷长度**：`N = 41` 字节（`sizeof(Ack_Version_Payload_t)`）

| 整帧偏移 | Payload 偏移 | 字段名 | 类型 | 长度 | 说明 |
| :---: | :---: | :--- | :---: | :---: | :--- |
| `4..6` | `0..2` | `hw_ver[3]` | `uint8_t[3]` | 3 B | 硬件版本 `[Major, Minor, Patch]`（Master 当前 `1.0.0`） |
| `7..9` | `3..5` | `fw_ver[3]` | `uint8_t[3]` | 3 B | 固件版本 `[Major, Minor, Patch]`（Master 当前 `2.2.0`） |
| `10` | `6` | `dev_type` | `uint8_t` | 1 B | `0x01`: Master；`0x02`: Bend；`0x03`: Wave |
| `11..22` | `7..18` | `build_date[12]` | `char[12]` | 12 B | 编译日期 ASCII（`"Mmm dd yyyy\0"`） |
| `23..31` | `19..27` | `build_time[9]` | `char[9]` | 9 B | 编译时间 ASCII（`"hh:mm:ss\0"`） |
| `32` | `28` | `node_id` | `uint8_t` | 1 B | 节点 ID（`0`: Master，`1~5`: 从节点） |
| `33..44` | `29..40` | `chip_uid[12]` | `uint8_t[12]` | 12 B | STM32 96 位硬件唯一标识 UID |

---

### 7.5 多故障并发列表回包 `CMD_FAULT_LIST_REPORT (0x13)`

* **载荷长度**：`N = 32` 字节（`CAN_MultiFault_Frame_t`，按 `FATAL > FAULT > WARN > INFO` 降序排列）

| Payload 偏移 | 字段名 | 类型 | 说明 |
| :---: | :--- | :---: | :--- |
| `0` | `active_count` | `uint8_t` | 当前激活故障总条数 |
| `1` | `highest_level` | `uint8_t` | 当前最高致命等级（`0`: INFO, `1`: WARN, `2`: FAULT, `3`: FATAL） |
| `2..3` | `primary_err` | `uint16_t` | 当前主全局错误码 |
| `4..31` | `items[7]` | `Fault_ListItem_t[7]` | 最多 7 条故障，每条 4B：`uint16_t code` + `uint8_t fault_level` + `uint8_t joint_ch_id` |

---

### 7.6 历史故障快照回包 `CMD_FAULT_SNAPSHOT_READ (0x14)`

* **载荷长度**：`N = 24` 字节（`Fault_Snapshot_Log_t`）

| Payload 偏移 | 字段名 | 类型 | 说明 |
| :---: | :--- | :---: | :--- |
| `0..1` | `error_code` | `uint16_t` | 关联全局错误码 |
| `2..3` | `fault_code` | `uint16_t` | 关联全局故障码 |
| `4` | `fault_level` | `uint8_t` | 致命等级 (`0..3`) |
| `5` | `joint_ch_id` | `uint8_t` | 触发关节/通道 ID（`0`: 整机，`1~5`: J1~J5） |
| `6` | `is_cleared` | `uint8_t` | `0`: 激活中；`1`: 已清除 |
| `7` | `auto_clearable` | `uint8_t` | `1`: 条件恢复可自动清除；`0`: 需人工复位 |
| `8..11` | `trigger_tick` | `uint32_t` | 故障触发时间戳（`ms`） |
| `12..15` | `clear_tick` | `uint32_t` | 故障清除时间戳（`ms`） |
| `16..17` | `snap_angle` | `int16_t` | 触发时刻角度快照（`0.01°`） |
| `18..19` | `snap_current` | `int16_t` | 触发时刻电流快照（`mA`） |
| `20..21` | `snap_strain` | `uint16_t` | 触发时刻应变片力值快照 |
| `22..23` | `snap_temp` | `uint16_t` | 触发时刻温度快照（`℃`） |

---

## 8. 故障码、错误码与状态位体系

### 8.1 实时状态帧 16 位 `err_code` Bitfield（`0x12`）

| Bit | 掩码 | 类别 | 含义 | 是否属于致命硬件故障 (`FaultMask`) |
| :---: | :---: | :---: | :--- | :---: |
| `0` | `0x0001` | 故障 | 母线过压（>28V） | 是 |
| `1` | `0x0002` | 故障 | 母线欠压（<20V） | 是 |
| `2..6` | `0x0004 ~ 0x0040` | 故障 | 关节 J1~J5 相电流过流/堵转 | 是 |
| `7` | `0x0080` | 告警 | 目标角度超出软件限位 | 否（仅拒绝本次指令） |
| `8` | `0x0100` | 故障 | 系统急停锁止（E-STOP） | 是 |
| `9..11` | `0x0200 ~ 0x0800` | 状态 | J1~J3 指尖微力接触触发 | 否（状态位） |
| `12` | `0x1000` | 状态 | 夹持力达上限，进入恒力柔顺锁存 | 否（状态位） |
| `13` | `0x2000` | 故障 | 指尖应变片传感故障（断路/短路/饱和） | 是 |
| `14` | `0x4000` | 故障 | 腔体超温保护（>65℃） | 是 |
| `15` | `0x8000` | 故障 | USB 离线通信超时保护（默认 >1000ms） | 是 |

### 8.2 全局错误码（`Global_ErrorCode_t`，用于 `0x13`/`0x14`）

* `0x0000`：`ERR_OK` 正常
* **参数类 (`0x01XX`)**：`0x0101` 参数非法、`0x0102` 关节超软限位、`0x0103` 力矩超硬上限、`0x0104` 超时/周期配置非法、`0x0105` 标定数据无效
* **模式/状态类 (`0x02XX`)**：`0x0201` 模式冲突、`0x0202` 设备故障锁止、`0x0203` 急停触发、`0x0204` 非 OTA 模式、`0x0205` 故障复位失败
* **电机硬件类 (`0x03XX`)**：`0x0301` 过流/堵转、`0x0302` 三级超温切断、`0x0303` 一级温度告警、`0x0304` 驱动芯片故障、`0x0305` 使能失败
* **传感器类 (`0x04XX`)**：`0x0401` 霍尔断线、`0x0402` 应变片断线、`0x0403` 应变片饱和、`0x0404` 温度传感异常、`0x0407` 力控超限位置锁存
* **散热类 (`0x05XX`)**：`0x0501` 风扇无转速、`0x0502` 水冷散热异常降额
* **通信类 (`0x06XX`)**：`0x0601` CAN 总线离线、`0x0602` 指令/通信超时、`0x0603` CRC 校验失败、`0x0604` 帧格式非法
* **OTA / 存储类 (`0x07XX ~ 0x09XX`)**：`0x0701~0x0705` OTA 升级异常、`0x0801` Flash 读写异常、`0x0802` ESD/浪涌检测、`0x0803` 未知异常、`0x0901` 无调试权限

### 8.3 全局故障码（`Global_FaultCode_t`，用于 `0x13`/`0x14`）

| 编码 | 宏定义 | 等级 | 含义 |
| :---: | :--- | :---: | :--- |
| `0x0101` | `FAULT_HALL_OPEN_CIRCUIT` | P0 严重 | 单轴霍尔断路 |
| `0x0102` | `FAULT_HALL_ZERO_OFFSET` | P1 一般 | 霍尔零点偏移超限 |
| `0x0103` | `FAULT_STRAIN_OPEN_SHORT` | P0 严重 | 应变片断路/短路 |
| `0x0104` | `FAULT_STRAIN_ZERO_DRIFT` | P1 一般 | 应变片零点漂移超标 |
| `0x0201` | `FAULT_CAN_COMM_TIMEOUT` | P1 一般 | CAN/USB 通信超时 |
| `0x0202` | `FAULT_PACKET_CRC_ERR` | 告警 | 报文 CRC 校验错误 |
| `0x0301~0x0303` | `FAULT_MOTOR_TEMP_WARN / DERATE / CUTOFF` | 告警/P0/P0 | 电机预警(≥110℃)/降额(≥120℃)/切断(≥130℃) |
| `0x0304` | `FAULT_BUS_VOLTAGE_ABNORMAL` | P1 一般 | 母线电压异常 |
| `0x0401` | `FAULT_JOINT_POS_OVERLIMIT` | P0 严重 | 关节正向超程限位 |
| `0x0402` | `FAULT_MOTOR_STALL_OVERLOAD` | P0 严重 | 电机堵转过载 |
| `0x0501~0x0502` | `FAULT_CALIB_CRC_INVALID / NVM_RW_FAIL` | P1 一般 | 标定校验失效 / 非易失存储读写失败 |
| `0x0601~0x0602` | `FAULT_OTA_ABORT_FAIL / SYS_ABNORMAL_RESET` | P0 / P1 | OTA 中断失败 / 系统异常复位 |

---

## 9. 交互时序、安全保护与并发架构

### 9.1 典型周期交互时序

```mermaid
sequenceDiagram
    participant Host as 上位机 (Host)
    participant ISR as Master USB 中断
    participant Task as Master FreeRTOS 任务

    Host->>ISR: CMD_SYS_CTRL (0x01, ENABLE, 0x1F)
    ISR->>ISR: 同步当前角度防冲位 + 原子发布 g_cmd_buf
    ISR-->>Host: 遥测回包 (0x12 状态帧)

    loop 稳态控制周期 (如 40~200 Hz)
        Host->>ISR: CMD_TARGET_CTRL (0x02, 5关节目标)
        ISR->>ISR: 校验急停与软限位 + 原子发布 g_cmd_buf
        Note over ISR: 交替模式(默认): 奇数帧发 0x12, 偶数帧发 0x15<br/>若存在待推送标定结果则优先发 0x16
        ISR-->>Host: 遥测回包 (0x12 / 0x15 / 0x16)
        Task->>Task: 无锁读取 g_cmd_buf -> 规划 & 下发 CAN FD
        Task->>Task: 汇总 5 节点 CAN 反馈 -> 原子发布 g_fb_buf
    end
```

### 9.2 无锁双缓冲并发模型（Lock-Free Double Buffering）

- **方向 A（Host → MCU）**：USB 中断写入 `g_cmd_buf[1 - g_cmd_read_idx]`，写完后执行单字节赋值 `g_cmd_read_idx = write_idx`（Cortex-M4 单周期 `STRB` 原子指令）；控制任务通过 `Protocol_GetCmd()` 零锁读取完整快照。
- **方向 B（MCU → Host）**：CAN 路由任务通过 `Protocol_UpdateFeedback()` 写入 `g_fb_buf[1 - g_fb_read_idx]` 后原子切换 `g_fb_read_idx`；USB 中断打包发送时读取完整快照，杜绝跨上下文数据撕裂与互斥锁优先级反转。

### 9.3 通信超时与物理带宽指标

- **通信超时守护**：任意关节使能期间，若 `HAL_GetTick() - g_last_host_cmd_tick > g_comm_timeout_limit_ms`（默认 `1000 ms`），主控自动切入 `PROTECT_COMM_LOSS` 并执行 `g_comm_timeout_policy`（默认就地保持姿态锁死，可配失能释放）。因此**使能状态下上位机必须以高于超时阈值的频率持续发送心跳/控制帧**（建议 ≥ 20 Hz）。
- **物理总线性能**：
  - 单次 64B USB FS 中断事务纯总线占用约 `51.4 µs`（总位长约 `617 bits`）；
  - 200 Hz 双向稳态工况下总线负载率约 **`2.06%`**；
  - 1000 Hz 极限双向并发工况下总线负载率约 **`10.28%`**（远低于 USB-IF 规定的 90% 周期性带宽上限）。

---

## 10. 典型报文帧 Hex 示例（含精确 CRC16）

> 下表中仅列出有效字节，实际通过 USB 发送时需在末尾补 `0x00` 至 **64 字节**；在 Windows HID API 写入时需在最前面再加 1 字节 Report ID **`0x00`**（共 65 字节）。

| 场景说明 | 有效报文 Hex（含小端 CRC16） | CRC16 值 |
| :--- | :--- | :---: |
| **全关节伺服使能** (`0x01`, `ENABLE`, `0x1F`) | `AA 55 02 01 01 1F 04 3D` | `0x3D04` |
| **全关节失能卸力** (`0x01`, `DISABLE`, `0x1F`) | `AA 55 02 01 00 1F 05 AD` | `0xAD05` |
| **全关节快速急停** (`0x01`, `ESTOP`, `0x1F`, `FAST`) | `AA 55 03 01 03 1F 01 61 03` | `0x0361` |
| **位置控制** (`0x02`, J1=`+30.00°`(3000), J4=`+35.00°`(3500), 其余 `0°`) | `AA 55 0B 02 01 B8 0B 00 00 00 00 AC 0D 00 00 9D 7B` | `0x7B9D` |
| **全手霍尔机械标零** (`0x04`, `node=0`, `HALL_ZERO`) | `AA 55 02 04 00 01 95 A4` | `0xA495` |
| **J1 应变片去皮标定** (`0x04`, `node=1`, `STRAIN_TARE`) | `AA 55 02 04 01 02 D4 35` | `0x35D4` |
| **读取当前遥测模式** (`0x06`, `PARAM_ID=0x02`) | `AA 55 01 06 02 FE 75` | `0x75FE` |
| **保存所有参数至 Flash** (`0x07`, `PARAM_ID=0xFF`, `val=1`) | `AA 55 05 07 FF 01 00 00 00 08 0B` | `0x0B08` |
| **查询主控板版本** (`0x10`, `N=0`) | `AA 55 00 10 30 20` | `0x2030` |
| **查询多故障并发列表** (`0x13`, `N=0`) | `AA 55 00 13 70 21` | `0x2170` |

---

## 11. 现行固件与历史规范文档差异对照表

联调第三方上位机或编写 SDK 时，请特别注意以下与旧版 `usb_communication_specification.md` 的差异：

| 差异项 | 旧版文档描述 | 当前 `low_master` 固件实际行为 |
| :--- | :--- | :--- |
| **`0x12` 状态帧载荷结构** | `N = 55`（含 `data_type`、`reserved`、`target_p[5]`、`contact_force[3]`、`board_temp`） | **实际发 `N = 58`**（`sys_state` 直接在 `Byte 4`，发送 `strain1/2[3]`、`mag_raw[5]` 及末尾 `stage_mask`） |
| **`0x15` 调试帧长度** | 4.4 节标题写 `N = 46` | **实际发 `N = 52`**（已包含 5 路 `raw_temp[5]` 共 10 字节） |
| **`0x02` 目标控制双阶段** | 仅列出 `N = 11` | 实际同时支持 `N = 11`（单阶段）与 `N = 17`（附带 3 路 `target_mid`） |
| **`0x05` 抓取控制指令** | 列在命令表中（`N = 5`） | 固件 `Process_Command()` **暂未实现该 case**，下发会触发 `ERR_FRAME_PARSE_ERR` |
| **`0x11` 标定应答帧** | 列为标定结果回传通道 | 应变片标定结果当前通过 **`0x16` (`CMD_PARAM_ACK`)** 主动推送（Param ID `0x32 ~ 0x37`） |
| **弯曲关节目标单位** | 文档 4.2.2 节写“脉冲/标定单位” | 固件实际统一使用 **`0.01°`** 并按 `[-11000, +3000]` 做角度软限位检查 |
| **默认遥测模式与周期** | 文档 5.1 节描述为 200 Hz（5 ms） | 固件默认 `g_telemetry_period_ms = 25`（40 Hz），`g_telemetry_mode = 3`（`0x12`/`0x15` 交替），且实际为**收到主机指令后触发回包** |
