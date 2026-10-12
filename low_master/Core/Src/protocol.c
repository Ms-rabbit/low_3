#include "protocol.h"
#include "string.h"
#include "main.h"
/* ============================================================
 * 方向 A 双缓冲：USB中断写，主循环读
 * 保护内容：target_val[5]、ctrl_mode、sys_ctrl（非原子的多字节写）
 * ============================================================
 *
 * 安全性：
 *   - USB中断是唯一的写方，不会被自身打断（单核无并发写）
 *   - 中断写完整个 write_buf 后，才做一次 STRB 切换索引（原子）
 *   - 主循环在切换完成后的下一次读取才看到新索引
 *   - 切换瞬间：若主循环正被中断打断，则主循环暂停，不存在同时读写
 * ============================================================ */
static Cmd_Snapshot_t   g_cmd_buf[2];           /* 双缓冲区                    */
static volatile uint8_t g_cmd_read_idx = 0;     /* 主循环从此索引读取（中断写） */

/* ============================================================
 * 方向 B 双缓冲：主循环写，USB中断读
 * 保护内容：cur_p[5]、cur_i[5]、err_code、sys_state
 * ============================================================
 *
 * 安全性：
 *   - 主循环是唯一的写方
 *   - 主循环写完整个 write_buf 后，才做一次 STRB 切换索引（原子）
 *   - 中断在切换完成后的下一次读取才看到新索引
 *   - 切换瞬间：中断只能在主循环的指令边界触发；切换本身是单条 STRB，
 *     不会被打断；中断此时若恰好触发，它读到的是新索引指向的刚写完的数据
 * ============================================================ */
static Fb_Snapshot_t    g_fb_buf[2];            /* 双缓冲区                    */
static volatile uint8_t g_fb_read_idx  = 0;    /* USB中断从此索引读取（主循环写）*/

volatile uint8_t g_zero_calib_trigger = 0;
volatile uint8_t g_zero_calib_node = 0;
volatile uint32_t g_sys_ctrl_seq = 0;
volatile uint8_t g_target_out_of_range_err = 0;

/* ============================================================
 * 解析器私有状态
 * ============================================================ */
static Protocol_State_t rx_state          = STATE_WAIT_HEADER_1;
static uint8_t          rx_buffer[256];
static uint16_t         rx_index          = 0;
static uint8_t          rx_expected_length = 0;
static uint8_t          rx_command        = 0;
static uint16_t         rx_crc            = 0;

/* ============================================================
 * CRC16 Modbus（多项式 0x8005，初始值 0xFFFF）
 * ============================================================ */
static uint16_t CRC16_Modbus(const uint8_t *data, uint16_t length)
{
    uint16_t crc = 0xFFFF;
    for (uint16_t i = 0; i < length; i++) {
        crc ^= data[i];
        for (uint8_t j = 0; j < 8; j++) {
            if (crc & 1) {
                crc >>= 1;
                crc ^= 0xA001;
            } else {
                crc >>= 1;
            }
        }
    }
    return crc;
}

/* ============================================================
 * 初始化
 * ============================================================ */
void Protocol_Init(void)
{
    rx_state = STATE_WAIT_HEADER_1;
    rx_index = 0;

    /* 初始化命令双缓冲区：默认失能，位置模式，目标角度全零 */
    for (int b = 0; b < 2; b++) {
        g_cmd_buf[b].sys_ctrl   = SYS_CTRL_DISABLE;
        g_cmd_buf[b].joint_mask = 0x1F;
        g_cmd_buf[b].ctrl_mode  = CTRL_MODE_POSITION;
        for (int i = 0; i < 5; i++) {
            g_cmd_buf[b].target_val[i] = 0;
        }
    }
    g_cmd_read_idx = 0;

    /* 初始化反馈双缓冲区：系统停止，无故障，角度/电流全零 */
    for (int b = 0; b < 2; b++) {
        g_fb_buf[b].sys_state = 0x00;
        g_fb_buf[b].err_code  = 0;
        for (int i = 0; i < 5; i++) {
            g_fb_buf[b].cur_p[i] = 0;
            g_fb_buf[b].cur_i[i] = 0;
        }
    }
    g_fb_read_idx = 0;

    g_zero_calib_trigger = 0;
    g_zero_calib_node    = 0;
    g_target_out_of_range_err = 0;
}

/* ============================================================
 * 方向 A 读接口（主循环调用）
 * ============================================================ */

/**
 * @brief 读取最新指令快照（线程安全）
 *
 * 调用时机：主循环每个控制周期开始时
 * 实现原理：读取当前 read_idx 对应的缓冲区（中断只写另一个）
 *
 * 注意：g_cmd_read_idx 由中断写，STRB 原子；
 *       主循环读 read_idx 后，用该值整个周期内访问 g_cmd_buf，
 *       即使中断在此期间切换了 read_idx，影响的也是"下一次"读，
 *       本次读取的仍是切换前那份完整数据，不会撕裂。
 */
void Protocol_GetCmd(Cmd_Snapshot_t *out)
{
    /* 捕获索引一次，后续全程用 idx，防止 read_idx 被中断改变后影响本次读 */
    uint8_t idx = g_cmd_read_idx;
    *out = g_cmd_buf[idx];  /* 结构体整体拷贝到调用者的本地变量 */
}

/* ============================================================
 * 方向 B 写接口（主循环调用）
 * ============================================================ */

/**
 * @brief 更新反馈快照（线程安全）
 *
 * 调用时机：主循环每次读完编码器 / ADC 后
 * 实现原理：
 *   1. 始终写入"非读取侧"缓冲区（与中断当前正在读的那个不同）
 *   2. 写完后执行一次 STRB 原子切换索引，发布新数据
 *   3. 中断下次执行时会看到新索引，读到刚写完的完整数据
 */
void Protocol_UpdateFeedback(const Fb_Snapshot_t *snapshot)
{
    /* 写方永远写"非读取侧"，中断读方在写的过程中不会碰这里 */
    uint8_t write_idx = 1u - g_fb_read_idx;
    g_fb_buf[write_idx] = *snapshot;   /* 结构体整体赋值（等价于 memcpy） */

    /* 发布：ARM Cortex-M4 的 STRB 为单周期原子指令，
       中断不会在此指令"中间"触发，切换操作本身绝对安全 */
    g_fb_read_idx = write_idx;
}

/* ============================================================
 * 发送状态回包（USB中断上下文调用）
 * ============================================================ */
void Protocol_SendStatusFeedback(void)
{
    static uint8_t  tx_buf[64];
    memset(tx_buf, 0, sizeof(tx_buf));
    uint16_t tx_len     = 0;

    Protocol_Header_t *header = (Protocol_Header_t *)tx_buf;
    header->header  = PROTOCOL_HEADER_VALUE;
    header->length  = sizeof(Ack_Status_Payload_t);
    header->command = CMD_STATUS_FEEDBACK;

    /* 读取反馈缓冲区：
       此函数在 USB 中断中执行，执行过程中主循环被暂停，
       主循环无法修改 g_fb_read_idx，因此本次读全程使用同一份完整数据 */
    uint8_t idx = g_fb_read_idx;  /* 捕获索引一次，保证整个打包过程一致 */
    const Fb_Snapshot_t *fb = &g_fb_buf[idx];

    Ack_Status_Payload_t *payload =
        (Ack_Status_Payload_t *)&tx_buf[sizeof(Protocol_Header_t)];
    payload->sys_state = fb->sys_state;
    payload->err_code  = fb->err_code;
    for (int i = 0; i < 5; i++) {
        payload->cur_p[i] = fb->cur_p[i];
        payload->cur_i[i] = fb->cur_i[i];
        payload->temp[i]  = fb->temp[i];
    }
    for (int i = 0; i < 3; i++) {
        payload->strain1[i] = fb->strain1[i];
        payload->strain2[i] = fb->strain2[i];
    }
    payload->rgb_state = fb->rgb_state;
    payload->pump_state = fb->pump_state;

    tx_len = sizeof(Protocol_Header_t) + header->length;

    /* CRC16 Modbus */
    uint16_t crc  = CRC16_Modbus(tx_buf, tx_len);
    tx_buf[tx_len++] = crc & 0xFF;
    tx_buf[tx_len++] = (crc >> 8) & 0xFF;

    /* 始终发满 64 字节：HID 报告描述符声明 REPORT_COUNT=64，
       Windows 会丢弃长度不匹配的短包 */
    Protocol_SendPacket(tx_buf, 64);
}

/* ============================================================
 * 指令处理（USB中断上下文调用）
 * ============================================================ */
uint32_t g_last_host_cmd_tick = 0;

static void Process_Command(uint8_t cmd, const uint8_t *payload, uint8_t length)
{
    g_last_host_cmd_tick = HAL_GetTick();
    switch (cmd) {

        case CMD_SYS_CTRL:
            if (length >= 1) {
                const Cmd_SysCtrl_Payload_t *p = (const Cmd_SysCtrl_Payload_t *)payload;
                uint8_t sys_ctrl = p->sys_ctrl;
                uint8_t joint_mask = (length >= 2 && p->joint_mask != 0) ? p->joint_mask : 0x1F;

                if (sys_ctrl == SYS_CTRL_CLEAR_FAULT) {
                    g_target_out_of_range_err = 0;
                }

                /* 写入"非读取侧"命令缓冲区 */
                uint8_t write_idx = 1u - g_cmd_read_idx;
                /* 先把当前读侧的内容复制过来，保持其他字段不变 */
                g_cmd_buf[write_idx] = g_cmd_buf[g_cmd_read_idx];
                /* 更新本次指令涉及的字段 */
                g_cmd_buf[write_idx].sys_ctrl = sys_ctrl;
                g_cmd_buf[write_idx].joint_mask = joint_mask;
                /* 原子发布 */
                g_cmd_read_idx = write_idx;

                g_sys_ctrl_seq++;

                Protocol_SendStatusFeedback();
            }
            break;

        case CMD_TARGET_CTRL:
            if (length == sizeof(Cmd_TargetCtrl_Payload_t)) {
                const Cmd_TargetCtrl_Payload_t *p = (const Cmd_TargetCtrl_Payload_t *)payload;

                /* 校验 5 个关节的目标角度是否在固件内置软件限位范围内:
                 * J1~J3 弯曲关节: [-45.00°, +45.00°] (单位 0.01°, 即 [-4500, 4500])
                 * J4~J5 侧摆关节: [  0.00°, +90.00°] (单位 0.01°, 即 [    0, 9000])
                 */
                const int16_t targets[5] = {
                    p->target_val0,
                    p->target_val1,
                    p->target_val2,
                    p->target_val3,
                    p->target_val4
                };

                uint8_t out_of_limit = 0;
                /* J1~J3 弯曲关节限位检查 */
                for (int i = 0; i < 3; i++) {
                    if (targets[i] < JOINT_BEND_MIN_LIMIT_0_01DEG || targets[i] > JOINT_BEND_MAX_LIMIT_0_01DEG) {
                        out_of_limit = 1;
                        break;
                    }
                }
                /* J4~J5 侧摆关节限位检查 */
                if (!out_of_limit) {
                    for (int i = 3; i < 5; i++) {
                        if (targets[i] < JOINT_WAVE_MIN_LIMIT_0_01DEG || targets[i] > JOINT_WAVE_MAX_LIMIT_0_01DEG) {
                            out_of_limit = 1;
                            break;
                        }
                    }
                }

                if (out_of_limit) {
                    /* 当目标角度超出限位范围，拒绝执行运动指令，防止机构超程损伤 */
                    g_target_out_of_range_err = 1;

                    /* 在反馈中置位超限故障码并立即回包，保持当前电机运动目标不变 */
                    uint8_t fb_idx = 1u - g_fb_read_idx;
                    g_fb_buf[fb_idx] = g_fb_buf[g_fb_read_idx];
                    g_fb_buf[fb_idx].err_code |= ERR_TARGET_OUT_OF_RANGE;
                    g_fb_read_idx = fb_idx;

                    Protocol_SendStatusFeedback();
                    break;
                }

                /* 目标角度合法，清除超限标志 */
                g_target_out_of_range_err = 0;

                /* 写入"非读取侧"命令缓冲区 */
                uint8_t write_idx = 1u - g_cmd_read_idx;
                g_cmd_buf[write_idx] = g_cmd_buf[g_cmd_read_idx];  /* 保持其他字段 */
                g_cmd_buf[write_idx].ctrl_mode   = p->ctrl_mode;
                g_cmd_buf[write_idx].target_val[0] = p->target_val0;
                g_cmd_buf[write_idx].target_val[1] = p->target_val1;
                g_cmd_buf[write_idx].target_val[2] = p->target_val2;
                g_cmd_buf[write_idx].target_val[3] = p->target_val3;
                g_cmd_buf[write_idx].target_val[4] = p->target_val4;
                /* 原子发布 */
                g_cmd_read_idx = write_idx;

                Protocol_SendStatusFeedback();
            }
            break;

        case CMD_FORCE_CTRL:
            /* 预留：力控指令，待后续实现 */
            break;

        case CMD_ZERO_CALIB: {
            uint8_t target_node = 0;
            if (length >= sizeof(Cmd_ZeroCalib_Payload_t)) {
                const Cmd_ZeroCalib_Payload_t *p = (const Cmd_ZeroCalib_Payload_t *)payload;
                target_node = p->node_id;
            }

            /* 清零当前命令快照中的目标值，避免置零后电机驱动回旧目标 */
            uint8_t write_idx = 1u - g_cmd_read_idx;
            g_cmd_buf[write_idx] = g_cmd_buf[g_cmd_read_idx];
            for (int i = 0; i < 5; i++) {
                if (target_node == 0 || target_node == (i + 1)) {
                    g_cmd_buf[write_idx].target_val[i] = 0;
                }
            }
            g_cmd_read_idx = write_idx;

            /* 触发置零动作 */
            g_zero_calib_node = target_node;
            g_zero_calib_trigger = 1;

            Protocol_SendStatusFeedback();
            break;
        }

        default:
            break;
    }
}

/* ============================================================
 * 解析器
 * ============================================================ */
void Protocol_ParseByte(uint8_t data)
{
    switch (rx_state) {
        case STATE_WAIT_HEADER_1:
            if (data == (PROTOCOL_HEADER_VALUE & 0xFF)) {
                rx_buffer[0] = data;
                rx_state = STATE_WAIT_HEADER_2;
            }
            break;

        case STATE_WAIT_HEADER_2:
            if (data == ((PROTOCOL_HEADER_VALUE >> 8) & 0xFF)) {
                rx_buffer[1] = data;
                rx_state = STATE_WAIT_LENGTH;
            } else {
                rx_state = STATE_WAIT_HEADER_1;
                /* 重新判断当前字节是否是帧头第一字节 */
                if (data == (PROTOCOL_HEADER_VALUE & 0xFF)) {
                    rx_buffer[0] = data;
                    rx_state = STATE_WAIT_HEADER_2;
                }
            }
            break;

        case STATE_WAIT_LENGTH:
            rx_expected_length = data;
            rx_buffer[2] = data;
            rx_state = STATE_WAIT_COMMAND;
            break;

        case STATE_WAIT_COMMAND:
            rx_command = data;
            rx_buffer[3] = data;
            rx_index = 0;
            rx_state = (rx_expected_length > 0) ? STATE_WAIT_PAYLOAD : STATE_WAIT_CRC_1;
            break;

        case STATE_WAIT_PAYLOAD:
            rx_buffer[4 + rx_index] = data;
            rx_index++;
            if (rx_index >= rx_expected_length) {
                rx_state = STATE_WAIT_CRC_1;
            }
            break;

        case STATE_WAIT_CRC_1:
            rx_crc = data;
            rx_buffer[4 + rx_expected_length] = data;
            rx_state = STATE_WAIT_CRC_2;
            break;

        case STATE_WAIT_CRC_2: {
            rx_crc |= (uint16_t)data << 8;
            rx_buffer[5 + rx_expected_length] = data;

            uint16_t calc_crc = CRC16_Modbus(rx_buffer, 4 + rx_expected_length);
            if (calc_crc == rx_crc) {
                Process_Command(rx_command, &rx_buffer[4], rx_expected_length);
            }

            rx_state = STATE_WAIT_HEADER_1;
            break;
        }
    }
}

void Protocol_ParseBuffer(uint8_t *buf, uint16_t len)
{
    for (uint16_t i = 0; i < len; i++) {
        Protocol_ParseByte(buf[i]);
    }
}
