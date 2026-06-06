#include "zf_common_headfile.h"
#include "art_uart.h"

// ==========================================
// 串口协议参数
// ==========================================
#define MAP_CONFIRM_SKIP_FRAMES 2u      // 地图确认需跳过的帧数 (防首帧不完整)
#define VISION_POS_SMALL_DEADBAND_PX 2u // 位置微小抖动死区 (像素)
#define VISION_POS_LARGE_JUMP_PX     30u // 位置跳变判定阈值 (像素)
#define VISION_POS_JUMP_CONFIRM_PX   5u  // 跳变确认容差 (像素)

// ==========================================
// 视觉位置数据 (OpenMV → 底盘)
// ==========================================
volatile uint16 Vision_Pos_X = 0;            // 滤波后视觉位置 X (像素)
volatile uint16 Vision_Pos_Y = 0;            // 滤波后视觉位置 Y (像素)
volatile uint16 Vision_Raw_Pos_X = 0;        // 原始视觉位置 X
volatile uint16 Vision_Raw_Pos_Y = 0;        // 原始视觉位置 Y
volatile uint32 Vision_Last_Update_Time = 0; // 最后更新时间戳

// ==========================================
// UART1 模式与地图状态
// ==========================================
volatile uint8 uart1_mode = UART1_MODE_SUSPEND; // UART1 当前工作模式
volatile uint8 vision_map_ready = 0;             // 地图就绪标志
volatile uint8 vision_map_failed = 0;            // 地图失败标志
volatile uint8 vision_pos_ready = 0;             // 位置就绪标志
volatile uint8 vision_map_retry_count = 0;       // 地图重试计数

// ==========================================
// 地图空洞与接收统计
// ==========================================
volatile uint8 map_hole[MAP_ROWS][MAP_COLS] = {0}; // 空洞标记 (1=该格为 '?')
volatile uint16 hole_count = 0;                    // 当前帧空洞数
volatile uint16 vision_map_rx_cell_count = 0;      // 接收格子累计
volatile uint16 vision_map_last_cell_count = 0;    // 上帧格子数
volatile uint16 vision_map_last_hole_count = 0;    // 上帧空洞数
volatile uint16 vision_map_frame_count = 0;        // 地图帧计数
volatile uint16 vision_map_bad_byte_count = 0;     // 无效字节计数
volatile uint16 vision_map_head_count = 0;         // 帧头 'M' 计数
volatile uint32 vision_map_last_rx_time = 0;       // 最后地图接收时间
volatile uint16 vision_uart1_rx_byte_count = 0;    // UART1 总接收字节数
volatile uint16 vision_uart1_map_request_count = 0;// 地图请求发送次数
volatile uint16 vision_uart1_pos_request_count = 0;// 位置请求发送次数

// ==========================================
// 位置接收统计
// ==========================================
volatile uint16 vision_pos_rx_byte_count = 0;      // 位置模式接收字节数
volatile uint16 vision_pos_head_count = 0;         // 位置帧头 'P' 计数
volatile uint16 vision_pos_frame_count = 0;        // 位置帧计数
volatile uint16 vision_pos_accept_count = 0;       // 位置接受次数
volatile uint16 vision_pos_small_ignore_count = 0; // 微小抖动忽略次数
volatile uint16 vision_pos_jump_ignore_count = 0;  // 跳变忽略次数
volatile uint16 vision_pos_bad_tail_count = 0;     // 错误尾字节计数
volatile uint16 vision_pos_stray_byte_count = 0;   // 游离字节计数
volatile uint32 vision_pos_last_rx_time = 0;       // 最后位置接收时间

// ==========================================
// 通用状态
// ==========================================
volatile uint8  retry_count = 0;  // 重试计数
volatile uint8  buzzer_flag = 0;  // 蜂鸣器触发标志

// ==========================================
// FIFO 缓冲区
// ==========================================
uint8 uart1_get_data[256];   // UART1 FIFO 数据区
uint8 fifo1_get_data[256];   // UART1 FIFO 读出缓冲
uint8 uart4_get_data[64];    // UART4 FIFO 数据区
uint8 fifo4_get_data[64];    // UART4 FIFO 读出缓冲

uint8 uart1_data = 0;        // UART1 当前字节
uint8 uart4_data = 0;        // UART4 当前字节

uint32 fifo1_data_count = 0; // UART1 FIFO 数据量
uint32 fifo4_data_count = 0; // UART4 FIFO 数据量

uint8 uart1_rx_state;        // UART1 接收状态
uint8 uart4_rx_state;        // UART4 接收状态

fifo_struct uart1_data_fifo; // UART1 FIFO 结构体
fifo_struct uart4_data_fifo; // UART4 FIFO 结构体

extern volatile uint32 System_Run_Ms;

// ==========================================
// 协议解析内部状态
// ==========================================
static volatile uint8 rx_mode = 0;            // 接收模式: 0=空闲 1=地图 2=位置
static uint8 rx_step = 0;                     // 接收步骤 (位置模式字节计数)
static uint8 rx_row = 0;                      // 当前接收行
static uint8 rx_col = 0;                      // 当前接收列
static uint8 pos_buffer[4];                   // 位置帧数据缓冲 [XH, XL, YH, YL]
static volatile uint8 map_request_sent = 0;   // 地图请求已发送标志
static uint8 vision_pos_has_valid = 0;        // 已有有效视觉位置
static uint8 vision_pos_has_pending_jump = 0; // 存在待确认跳变
static uint16 vision_pos_pending_x = 0;       // 待确认跳变 X
static uint16 vision_pos_pending_y = 0;       // 待确认跳变 Y

// ==========================================
// 函数名称：abs_diff_u16
// 函数功能：计算两个 uint16 的绝对差值
// ==========================================
static uint16 abs_diff_u16(uint16 a, uint16 b)
{
    return (a > b) ? (a - b) : (b - a);
}

// ==========================================
// 函数名称：max_diff_pos
// 函数功能：计算两个像素坐标的最大轴差值
// ==========================================
static uint16 max_diff_pos(uint16 x1, uint16 y1, uint16 x2, uint16 y2)
{
    uint16 dx = abs_diff_u16(x1, x2);
    uint16 dy = abs_diff_u16(y1, y2);
    return (dx > dy) ? dx : dy;
}

// ==========================================
// 函数名称：vision_pos_should_accept
// 函数功能：判断视觉位置是否应该被接受
//           滤波策略：
//           1. 微小抖动 (<2px) → 忽略 (去噪)
//           2. 大幅跳变 (>30px) → 需连续确认才接受
//           3. 正常变化 → 直接接受
// 返回参数：1=接受  0=忽略
// ==========================================
static uint8 vision_pos_should_accept(uint16 raw_x, uint16 raw_y)
{
    uint16 delta;

    // 首次接收 → 无条件接受
    if (!vision_pos_has_valid)
    {
        return 1;
    }

    // 微小抖动检测
    delta = max_diff_pos(raw_x, raw_y, Vision_Pos_X, Vision_Pos_Y);
    if (delta <= VISION_POS_SMALL_DEADBAND_PX)
    {
        vision_pos_has_pending_jump = 0;
        vision_pos_small_ignore_count++;
        return 0;
    }

    // 大幅跳变检测
    if (delta >= VISION_POS_LARGE_JUMP_PX)
    {
        if (vision_pos_has_pending_jump &&
            max_diff_pos(raw_x, raw_y,
                         vision_pos_pending_x,
                         vision_pos_pending_y) <= VISION_POS_JUMP_CONFIRM_PX)
        {
            // 跳变确认通过 (连续两帧位置一致)
            vision_pos_has_pending_jump = 0;
            return 1;
        }

        // 记录待确认跳变
        vision_pos_pending_x = raw_x;
        vision_pos_pending_y = raw_y;
        vision_pos_has_pending_jump = 1;
        vision_pos_jump_ignore_count++;
        return 0;
    }

    // 正常变化 → 接受
    vision_pos_has_pending_jump = 0;
    return 1;
}

// ==========================================
// 函数名称：uart1_reset_parser
// 函数功能：复位 UART1 协议解析器
// ==========================================
static void uart1_reset_parser(void)
{
    rx_mode = 0;
    rx_step = 0;
    rx_row = 0;
    rx_col = 0;
}

// ==========================================
// 函数名称：uart1_reset_map_session
// 函数功能：复位地图会话的所有状态与统计
// ==========================================
static void uart1_reset_map_session(void)
{
    retry_count = 0;
    vision_map_retry_count = 0;
    hole_count = 0;
    vision_map_rx_cell_count = 0;
    vision_map_last_cell_count = 0;
    vision_map_last_hole_count = 0;
    vision_map_frame_count = 0;
    vision_map_bad_byte_count = 0;
    vision_map_head_count = 0;
    vision_map_last_rx_time = 0;
    vision_uart1_rx_byte_count = 0;
    vision_pos_rx_byte_count = 0;
    vision_pos_head_count = 0;
    vision_pos_frame_count = 0;
    vision_pos_accept_count = 0;
    vision_pos_small_ignore_count = 0;
    vision_pos_jump_ignore_count = 0;
    vision_pos_bad_tail_count = 0;
    vision_pos_stray_byte_count = 0;
    vision_pos_last_rx_time = 0;
    Vision_Pos_X = 0;
    Vision_Pos_Y = 0;
    Vision_Raw_Pos_X = 0;
    Vision_Raw_Pos_Y = 0;
    Vision_Last_Update_Time = 0;
    vision_pos_has_valid = 0;
    vision_pos_has_pending_jump = 0;
    vision_pos_ready = 0;
    buzzer_flag = 0;
    vision_map_ready = 0;
    vision_map_failed = 0;
    memset((uint8 *)map_hole, 0, sizeof(map_hole)); // 清空洞标记
    uart1_reset_parser();
}

// ==========================================
// 函数名称：my_uart_init
// 函数功能：初始化 UART1 和 UART4
//           UART1: 115200bps, B12(TX)/B13(RX) — 连接 OpenMV
//           UART4: 115200bps, C16(TX)/C17(RX) — 调试/无线
// ==========================================
void my_uart_init(void)
{
    // ---- UART1: 连接 OpenMV (地图+位置数据) ----
    fifo_init(&uart1_data_fifo, FIFO_DATA_8BIT, uart1_get_data, 256);
    uart_init(UART_1, 115200, UART1_TX_B12, UART1_RX_B13);

    // ---- UART4: 调试/无线串口 ----
    fifo_init(&uart4_data_fifo, FIFO_DATA_8BIT, uart4_get_data, 64);
    uart_init(UART_4, 115200, UART4_TX_C16, UART4_RX_C17);

    // 初始化全局地图
    map_init();
}

// ==========================================
// 函数名称：vision_uart_request_map
// 函数功能：请求 OpenMV 发送地图帧
//           切换 UART1 为地图模式，发送 '%' 指令
// ==========================================
void vision_uart_request_map(void)
{
    uart1_mode = UART1_MODE_MAP;
    uart1_reset_map_session();
    map_request_sent = 1;
    uart1_send_percent();   // 发送 %
}

// ==========================================
// 函数名称：vision_uart_poll_map_request
// 函数功能：轮询发送地图请求 (用于超时重试)
//           仅在地图模式且解析器空闲时发送
// ==========================================
void vision_uart_poll_map_request(void)
{
    if (uart1_mode == UART1_MODE_MAP && rx_mode == 0)
    {
        uart1_send_percent();
        map_request_sent = 1;
    }
}

// ==========================================
// 函数名称：vision_uart_enable_position_rx
// 函数功能：启用/禁用位置接收模式
//           启用时发送 '&' 指令通知 OpenMV 切换
// ==========================================
void vision_uart_enable_position_rx(uint8 enable)
{
    uart1_reset_parser();
    vision_pos_ready = 0;
    uart1_mode = enable ? UART1_MODE_POS : UART1_MODE_SUSPEND;
    if (enable)
    {
        uart1_send_and();   // 发送 &
    }
}

// ==========================================
// 函数名称：vision_uart_consume_map_ready
// 函数功能：消费地图就绪信号 (读取后自动清零)
// 返回参数：1=地图就绪  0=未就绪
// ==========================================
uint8 vision_uart_consume_map_ready(void)
{
    uint8 ready = vision_map_ready;
    vision_map_ready = 0;
    return ready;
}

// ==========================================
// 函数名称：vision_uart_is_map_failed
// 函数功能：查询地图接收是否失败
// ==========================================
uint8 vision_uart_is_map_failed(void)
{
    return vision_map_failed;
}

// ==========================================
// 函数名称：vision_uart_consume_pos_ready
// 函数功能：消费位置就绪信号 (读取后自动清零)
// ==========================================
uint8 vision_uart_consume_pos_ready(void)
{
    uint8 ready = vision_pos_ready;
    vision_pos_ready = 0;
    return ready;
}

// ==========================================
// 函数名称：uart1_handle_mode_transition
// 函数功能：处理 UART1 模式切换
//           切到地图模式时自动复位会话并发送请求
// ==========================================
static void uart1_handle_mode_transition(void)
{
    static uint8 last_mode = UART1_MODE_SUSPEND;

    if (last_mode != uart1_mode)
    {
        uart1_reset_parser();
        if (uart1_mode == UART1_MODE_MAP)
        {
            uart1_reset_map_session();
            if (!map_request_sent)
            {
                uart1_send_percent();
            }
            map_request_sent = 1;
        }
    }

    last_mode = uart1_mode;
}

// ==========================================
// 函数名称：uart1_start_map_frame
// 函数功能：开始接收新地图帧
//           收到 'M' 帧头时调用，重置接收状态
// ==========================================
static void uart1_start_map_frame(void)
{
    rx_mode = 1;          // 进入地图接收模式
    rx_row = 0;
    rx_col = 0;
    hole_count = 0;
    vision_map_rx_cell_count = 0;
    vision_map_head_count++;
    vision_map_last_rx_time = System_Run_Ms;
    memset((uint8 *)map_hole, 0, sizeof(map_hole));
    map_init();           // 清空上一帧地图
}

// ==========================================
// 函数名称：uart1_finish_map_frame
// 函数功能：完成地图帧接收
//           收到 'N' 帧尾时调用
//           帧完整 + 无空洞 → 标记就绪并切到位置模式
//           否则 → 重试
// ==========================================
static void uart1_finish_map_frame(void)
{
    uint8 frame_complete = (rx_row >= MAP_ROWS); // 检查是否接收了完整行数
    uint8 can_confirm_frame;

    rx_mode = 0;
    vision_map_last_cell_count = vision_map_rx_cell_count;
    vision_map_last_hole_count = hole_count;
    vision_map_frame_count++;
    can_confirm_frame = (vision_map_frame_count > MAP_CONFIRM_SKIP_FRAMES); // 跳过前几帧

    if (can_confirm_frame && frame_complete && hole_count == 0)
    {
        // 地图完整无空洞 → 成功
        vision_map_ready = 1;
        vision_map_failed = 0;
        map_request_sent = 0;
        uart1_mode = UART1_MODE_POS;  // 自动切换到位置模式
        uart1_send_and();             // 通知 OpenMV 切换
        return;
    }

    // 不完整或有空洞 → 重试
    retry_count++;
    vision_map_retry_count = retry_count;
}

// ==========================================
// 函数名称：uart1_is_map_cell
// 函数功能：判断字节是否为有效地图字符
//           有效字符: # @ $ . - ?
// ==========================================
static uint8 uart1_is_map_cell(uint8 data)
{
    return (data == '#' || data == '@' || data == '$' ||
            data == '.' || data == '-' || data == '?');
}

// ==========================================
// 函数名称：uart1_handle_map_byte
// 函数功能：处理地图数据字节
//           逐格写入全局地图，遇到 '?' 标记空洞
//           自动换行 (rx_col 超过 MAP_COLS 时)
// ==========================================
static void uart1_handle_map_byte(uint8 data)
{
    // 帧尾 'N' → 完成本帧
    if (data == 'N')
    {
        vision_map_last_rx_time = System_Run_Ms;
        uart1_finish_map_frame();
        return;
    }

    // 无效字符或行数超限 → 忽略
    if (!uart1_is_map_cell(data) || rx_row >= MAP_ROWS)
    {
        vision_map_bad_byte_count++;
        return;
    }

    // 标记空洞
    if (data == '?')
    {
        map_hole[rx_row][rx_col] = 1;
        hole_count++;
    }
    else
    {
        map_hole[rx_row][rx_col] = 0;
    }

    // 写入全局地图
    map_set_grid(rx_row, rx_col, data);
    vision_map_rx_cell_count++;
    vision_map_last_rx_time = System_Run_Ms;

    // 列递增，满列换行
    rx_col++;
    if (rx_col >= MAP_COLS)
    {
        rx_col = 0;
        rx_row++;
    }
}

// ==========================================
// 函数名称：uart1_handle_pos_byte
// 函数功能：处理位置数据字节
//           协议格式: P + XH + XL + YH + YL + Q (共6字节)
//           4 字节数据 + 'Q' 尾字节
//           解析后经过抖动/跳变滤波才写入全局变量
// ==========================================
static void uart1_handle_pos_byte(uint8 data)
{
    vision_pos_last_rx_time = System_Run_Ms;

    // 前 4 字节：位置数据
    if (rx_step < 4)
    {
        pos_buffer[rx_step++] = data;
        return;
    }

    // 尾字节 'Q' → 位置帧完整
    if (data == 'Q')
    {
        Vision_Raw_Pos_X = (uint16)((pos_buffer[0] << 8) | pos_buffer[1]);
        Vision_Raw_Pos_Y = (uint16)((pos_buffer[2] << 8) | pos_buffer[3]);
        vision_pos_frame_count++;

        // 抖动/跳变滤波
        if (vision_pos_should_accept(Vision_Raw_Pos_X, Vision_Raw_Pos_Y))
        {
            Vision_Pos_X = Vision_Raw_Pos_X;
            Vision_Pos_Y = Vision_Raw_Pos_Y;
            Vision_Last_Update_Time = System_Run_Ms;
            vision_pos_has_valid = 1;
            vision_pos_ready = 1;
            vision_pos_accept_count++;
        }
    }
    else
    {
        vision_pos_bad_tail_count++; // 尾字节错误
    }

    rx_mode = 0; // 帧结束，回到空闲
}

// ==========================================
// 函数名称：my_uart1_callback
// 函数功能：UART1 接收中断回调
//           自动识别帧头 'M' (地图) / 'P' (位置)
//           分发到对应的处理函数
//           调用周期：每收到 1 个字节触发 1 次
// ==========================================
void my_uart1_callback(void)
{
    uart1_handle_mode_transition(); // 先处理模式切换

    if (uart1_mode == UART1_MODE_SUSPEND)
    {
        return; // 挂起态不接收
    }

    // 读取一个字节
    if (uart_query_byte(UART_1, &uart1_data) == 0)
    {
        return; // 无数据
    }
    vision_uart1_rx_byte_count++;

    // 位置模式下额外计数
    if (uart1_mode == UART1_MODE_POS)
    {
        vision_pos_rx_byte_count++;
        vision_pos_last_rx_time = System_Run_Ms;
    }

    // ---- 帧头识别 ----
    if (rx_mode == 0)
    {
        if (uart1_data == 'M' && uart1_mode == UART1_MODE_MAP)
        {
            uart1_start_map_frame(); // 地图帧开始
        }
        else if (uart1_data == 'P' && uart1_mode == UART1_MODE_POS)
        {
            rx_mode = 2;             // 进入位置接收模式
            rx_step = 0;
            vision_pos_head_count++;
            vision_pos_last_rx_time = System_Run_Ms;
        }
        else if (uart1_mode == UART1_MODE_POS)
        {
            vision_pos_stray_byte_count++; // 位置模式下的游离字节
        }
        return;
    }

    // ---- 数据分发 ----
    if (rx_mode == 1 && uart1_mode == UART1_MODE_MAP)
    {
        uart1_handle_map_byte(uart1_data); // 地图数据
    }
    else if (rx_mode == 2 && uart1_mode == UART1_MODE_POS)
    {
        uart1_handle_pos_byte(uart1_data); // 位置数据
    }
    else
    {
        rx_mode = 0; // 状态异常 → 复位
    }
}

// ==========================================
// 函数名称：my_uart4_callback
// 函数功能：UART4 接收中断回调 (透传转发的调试串口)
//           收到数据后写入 FIFO，再转发到 DEBUG_UART
// ==========================================
void my_uart4_callback(void)
{
    // 读取数据到 FIFO
    if(uart_query_byte(UART_4, &uart4_data) != 0)
    {
        fifo_write_buffer(&uart4_data_fifo, &uart4_data, 1);
    }

    // 检查 FIFO 并转发
    fifo4_data_count = fifo_used(&uart4_data_fifo);
    if(fifo4_data_count != 0)
    {
        fifo_read_buffer(&uart4_data_fifo, fifo4_get_data, &fifo4_data_count, FIFO_READ_AND_CLEAN);
        uart_write_buffer(DEBUG_UART_INDEX, fifo4_get_data, fifo4_data_count);
    }
}

// ==========================================
// 函数名称：uart1_send_percent
// 函数功能：发送 '%' 指令 (请求 OpenMV 开始传输地图)
// ==========================================
void uart1_send_percent(void)
{
    uint8 ch = '%';
    vision_uart1_map_request_count++;
    uart_write_buffer(UART_1, &ch, 1);
}

// ==========================================
// 函数名称：uart1_send_and
// 函数功能：发送 '&' 指令 (通知 OpenMV 切换到位置传输)
// ==========================================
void uart1_send_and(void)
{
    uint8 ch = '&';
    vision_uart1_pos_request_count++;
    uart_write_buffer(UART_1, &ch, 1);
}
