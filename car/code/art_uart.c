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
volatile uint16 hole_count = 0;                    // 当前帧空洞数 (本帧 '?' 数量, 诊断用)
volatile uint16 persistent_hole_count = 0;         // 累积未填充格子数 (跨帧持久, 0=全部填充完毕)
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
// UART4 接收数据存储 (数字编号解析)
// ==========================================
#define UART4_MAX_VALID_NUM 21
volatile uint8  uart4_received_number   = 0xFF;
volatile uint8  uart4_last_byte         = 0;
volatile uint8  uart4_last_number       = 0xFF;
volatile uint16 uart4_rx_byte_count     = 0;
volatile uint16 uart4_valid_frame_count = 0;
volatile uint16 uart4_bad_frame_count   = 0;
volatile uint32 uart4_last_rx_time      = 0;

// ==========================================
// 通用状态
// ==========================================
volatile uint8  retry_count = 0;  // 重试计数
volatile uint8  buzzer_flag = 0;  // 蜂鸣器触发标志

// ==========================================
// FIFO 缓冲区 (已移除无效的 UART1 软件FIFO占用的 512 Bytes)
// ==========================================
uint8 uart4_get_data[64];    // UART4 FIFO 数据区
uint8 fifo4_get_data[64];    // UART4 FIFO 读出缓冲

uint8 uart1_data = 0;        // UART1 当前字节
uint8 uart4_data = 0;        // UART4 当前字节

uint32 fifo4_data_count = 0; // UART4 FIFO 数据量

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
// ==========================================
static uint16 abs_diff_u16(uint16 a, uint16 b)
{
    return (a > b) ? (a - b) : (b - a);
}

// ==========================================
// 函数名称：max_diff_pos
// ==========================================
static uint16 max_diff_pos(uint16 x1, uint16 y1, uint16 x2, uint16 y2)
{
    uint16 dx = abs_diff_u16(x1, x2);
    uint16 dy = abs_diff_u16(y1, y2);
    return (dx > dy) ? dx : dy;
}

// ==========================================
// 函数名称：vision_pos_should_accept
// ==========================================
static uint8 vision_pos_should_accept(uint16 raw_x, uint16 raw_y)
{
    uint16 delta;

    if (!vision_pos_has_valid) return 1;

    delta = max_diff_pos(raw_x, raw_y, Vision_Pos_X, Vision_Pos_Y);
    if (delta <= VISION_POS_SMALL_DEADBAND_PX)
    {
        vision_pos_has_pending_jump = 0;
        vision_pos_small_ignore_count++;
        return 0;
    }

    if (delta >= VISION_POS_LARGE_JUMP_PX)
    {
        if (vision_pos_has_pending_jump &&
            max_diff_pos(raw_x, raw_y, vision_pos_pending_x, vision_pos_pending_y) <= VISION_POS_JUMP_CONFIRM_PX)
        {
            vision_pos_has_pending_jump = 0;
            return 1;
        }
        vision_pos_pending_x = raw_x;
        vision_pos_pending_y = raw_y;
        vision_pos_has_pending_jump = 1;
        vision_pos_jump_ignore_count++;
        return 0;
    }

    vision_pos_has_pending_jump = 0;
    return 1;
}

// ==========================================
// 函数名称：uart1_reset_parser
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
    memset((uint8 *)map_hole, 1, sizeof(map_hole)); 
    persistent_hole_count = MAP_ROWS * MAP_COLS;    
    uart1_reset_parser();
}

// ==========================================
// 函数名称：my_uart_init
// ==========================================
void my_uart_init(void)
{
    // UART1 仅配置硬件，直接查询寄存器，剥离多余的软件 FIFO
    uart_init(UART_1, 115200, UART1_TX_B12, UART1_RX_B13);

    // UART4 保留 FIFO 供透传使用
    fifo_init(&uart4_data_fifo, FIFO_DATA_8BIT, uart4_get_data, 64);
    uart_init(UART_4, 115200, UART4_TX_C16, UART4_RX_C17);

    map_init();
}

// ==========================================
// 对外接口指令
// ==========================================
void vision_uart_request_map(void)
{
    uart1_mode = UART1_MODE_MAP;
    uart1_reset_map_session();
    map_request_sent = 1;
    uart1_send_percent(); 
}

void vision_uart_poll_map_request(void)
{
    if (uart1_mode == UART1_MODE_MAP && rx_mode == 0)
    {
        uart1_send_percent();
        map_request_sent = 1;
    }
}

void vision_uart_enable_position_rx(uint8 enable)
{
    uart1_reset_parser();
    vision_pos_ready = 0;
    uart1_mode = enable ? UART1_MODE_POS : UART1_MODE_SUSPEND;
    if (enable) uart1_send_and(); 
}

uint8 vision_uart_consume_map_ready(void)
{
    uint8 ready = vision_map_ready;
    vision_map_ready = 0;
    return ready;
}

uint8 vision_uart_is_map_failed(void)
{
    return vision_map_failed;
}

uint8 vision_uart_consume_pos_ready(void)
{
    uint8 ready = vision_pos_ready;
    vision_pos_ready = 0;
    return ready;
}

// ==========================================
// 地图/位置状态机底层动作
// ==========================================
static void uart1_start_map_frame(void)
{
    rx_mode = 1;          
    rx_row = 0;
    rx_col = 0;
    hole_count = 0;
    vision_map_rx_cell_count = 0;
    vision_map_head_count++;
    vision_map_last_rx_time = System_Run_Ms;
}

static void uart1_finish_map_frame(void)
{
    uint8 can_confirm_frame;

    rx_mode = 0;
    vision_map_last_cell_count = vision_map_rx_cell_count;
    vision_map_last_hole_count = hole_count;
    vision_map_frame_count++;
    can_confirm_frame = (vision_map_frame_count > MAP_CONFIRM_SKIP_FRAMES); 

    if (can_confirm_frame && persistent_hole_count == 0)
    {
        vision_map_ready = 1;
        vision_map_failed = 0;
        map_request_sent = 0;
        uart1_mode = UART1_MODE_POS;  
        uart1_send_and();             
        return;
    }

    retry_count++;
    vision_map_retry_count = retry_count;
}

static uint8 uart1_is_map_cell(uint8 data)
{
    return (data == '#' || data == '@' || data == '$' ||
            data == '.' || data == '-' || data == '?' || data == '*');
}

static void uart1_handle_map_byte(uint8 data)
{
    if (data == 'N')
    {
        vision_map_last_rx_time = System_Run_Ms;
        uart1_finish_map_frame();
        return;
    }

    if (!uart1_is_map_cell(data) || rx_row >= MAP_ROWS)
    {
        vision_map_bad_byte_count++;
        rx_mode = 0; // 发生误码丢弃整帧，防止几何错位
        return;
    }

    if (data == '?') hole_count++;

    // 统一写入全量数据，并一键清除空洞状态，剥离分支冗余
    map_set_grid(rx_row, rx_col, data);
    if (map_hole[rx_row][rx_col] == 1)
    {
        map_hole[rx_row][rx_col] = 0;
        persistent_hole_count--;
    }

    vision_map_rx_cell_count++;
    vision_map_last_rx_time = System_Run_Ms;

    rx_col++;
    if (rx_col >= MAP_COLS)
    {
        rx_col = 0;
        rx_row++;
    }
}

static void uart1_handle_pos_byte(uint8 data)
{
    vision_pos_last_rx_time = System_Run_Ms;

    if (rx_step < 4)
    {
        pos_buffer[rx_step++] = data;
        return;
    }

    if (data == 'Q')
    {
        Vision_Raw_Pos_X = (uint16)((pos_buffer[0] << 8) | pos_buffer[1]);
        Vision_Raw_Pos_Y = (uint16)((pos_buffer[2] << 8) | pos_buffer[3]);
        vision_pos_frame_count++;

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
        vision_pos_bad_tail_count++; 
    }

    rx_mode = 0; 
}

// ==========================================
// 函数名称：my_uart1_callback
// ==========================================
void my_uart1_callback(void)
{
    // 内联模式检测，彻底消除 ISR 内频繁调用的函数进出栈开销
    static uint8 last_mode = UART1_MODE_SUSPEND;
    if (last_mode != uart1_mode)
    {
        uart1_reset_parser();
        if (uart1_mode == UART1_MODE_MAP)
        {
            uart1_reset_map_session();
            if (!map_request_sent) uart1_send_percent();
            map_request_sent = 1;
        }
        last_mode = uart1_mode;
    }

    if (uart1_mode == UART1_MODE_SUSPEND) return; 

    if (uart_query_byte(UART_1, &uart1_data) == 0) return; 

    vision_uart1_rx_byte_count++;

    if (uart1_mode == UART1_MODE_POS)
    {
        vision_pos_rx_byte_count++;
        vision_pos_last_rx_time = System_Run_Ms;
    }

    if (rx_mode == 0)
    {
        if (uart1_data == 'M' && uart1_mode == UART1_MODE_MAP)
        {
            uart1_start_map_frame(); 
        }
        else if (uart1_data == 'P' && uart1_mode == UART1_MODE_POS)
        {
            rx_mode = 2;             
            rx_step = 0;
            vision_pos_head_count++;
            vision_pos_last_rx_time = System_Run_Ms;
        }
        else if (uart1_mode == UART1_MODE_POS)
        {
            vision_pos_stray_byte_count++; 
        }
        return;
    }

    if (rx_mode == 1 && uart1_mode == UART1_MODE_MAP)
    {
        uart1_handle_map_byte(uart1_data); 
    }
    else if (rx_mode == 2 && uart1_mode == UART1_MODE_POS)
    {
        uart1_handle_pos_byte(uart1_data); 
    }
    else
    {
        rx_mode = 0; 
    }
}

// ==========================================================
// UART4 回调 — 包头$ / 数据(ASCII数字) / 包尾! 状态机
// ==========================================================
void my_uart4_callback(void)
{
    static uint8 rx_state = 0;
    static uint8 rx_value = 0;
    static uint8 has_digit = 0;

    // 保留透传逻辑前提下的状态机解析
    if (uart_query_byte(UART_4, &uart4_data) != 0)
    {
        // 🔴 物理层统计 (每收到一个字节就更新)
        uart4_rx_byte_count++;
        uart4_last_byte = uart4_data;
        uart4_last_rx_time = System_Run_Ms;

        // 透传队列写入
        fifo_write_buffer(&uart4_data_fifo, &uart4_data, 1);

        if (rx_state == 0)
        {
            if (uart4_data == '$')
            {
                rx_state  = 1;
                rx_value  = 0;
                has_digit = 0;
            }
            // 非'$'的游离字节不计入 bad_frame (可能是噪声)
        }
        else
        {
            if (uart4_data >= '0' && uart4_data <= '9')
            {
                if (rx_value <= 25)
                {
                    rx_value = rx_value * 10 + (uart4_data - '0');
                    has_digit = 1;
                }
                else
                {
                    rx_state = 0;
                    uart4_bad_frame_count++;  // 🔴 数值溢出
                }
            }
            else if (uart4_data == '!')
            {
                if (has_digit && rx_value <= UART4_MAX_VALID_NUM)
                {
                    uart4_received_number = rx_value;
                    uart4_last_number     = rx_value;  // 🔴 最后成功解析的数字
                    uart4_valid_frame_count++;          // 🔴 成功帧计数
                }
                else
                {
                    uart4_bad_frame_count++;  // 🔴 无效帧 (无数值或超范围)
                }
                rx_state = 0;
            }
            else
            {
                rx_state = 0;
                uart4_bad_frame_count++;  // 🔴 非法字符中断帧
            }
        }
    }

    // 执行透传
    fifo4_data_count = fifo_used(&uart4_data_fifo);
    if(fifo4_data_count != 0)
    {
        fifo_read_buffer(&uart4_data_fifo, fifo4_get_data, &fifo4_data_count, FIFO_READ_AND_CLEAN);
        uart_write_buffer(DEBUG_UART_INDEX, fifo4_get_data, fifo4_data_count);
    }
}

// ==========================================
// 函数名称：uart1_send_percent
// ==========================================
void uart1_send_percent(void)
{
    uint8 ch = '%';
    vision_uart1_map_request_count++;
    uart_write_buffer(UART_1, &ch, 1);
}

// ==========================================
// 函数名称：uart1_send_and
// ==========================================
void uart1_send_and(void)
{
    uint8 ch = '&';
    vision_uart1_pos_request_count++;
    uart_write_buffer(UART_1, &ch, 1);
}