#include "zf_common_headfile.h"
#include "art_uart.h"

// ==========================================
// 串口协议参数
// ==========================================
#define MAP_CONFIRM_SKIP_FRAMES 8u      // 地图确认需跳过的帧数 (防首帧不完整)

// ==========================================
// 视觉位置数据 (OpenMV → 底盘)
// ==========================================
volatile uint16 Vision_Pos_X = 0;            
volatile uint16 Vision_Pos_Y = 0;            
volatile uint16 Vision_Raw_Pos_X = 0;        
volatile uint16 Vision_Raw_Pos_Y = 0;        
volatile uint32 Vision_Last_Update_Time = 0; 

// ==========================================
// UART1 模式与地图状态
// ==========================================
volatile uint8 uart1_mode = UART1_MODE_SUSPEND; 
volatile uint8 vision_map_ready = 0;             
volatile uint8 vision_map_failed = 0;            
volatile uint8 vision_pos_ready = 0;             
volatile uint8 vision_map_retry_count = 0;       

// ==========================================
// 地图空洞与接收统计
// ==========================================
volatile uint8 map_hole[MAP_ROWS][MAP_COLS] = {0}; 
volatile uint16 hole_count = 0;                    
volatile uint16 persistent_hole_count = 0;         
volatile uint16 vision_map_rx_cell_count = 0;      
volatile uint16 vision_map_last_cell_count = 0;    
volatile uint16 vision_map_last_hole_count = 0;    
volatile uint16 vision_map_frame_count = 0;        
volatile uint16 vision_map_bad_byte_count = 0;     
volatile uint16 vision_map_head_count = 0;         
volatile uint32 vision_map_last_rx_time = 0;       
volatile uint16 vision_uart1_rx_byte_count = 0;    
volatile uint16 vision_uart1_map_request_count = 0;
volatile uint16 vision_uart1_pos_request_count = 0;

// ==========================================
// 位置接收统计
// ==========================================
volatile uint16 vision_pos_rx_byte_count = 0;      
volatile uint16 vision_pos_head_count = 0;         
volatile uint16 vision_pos_frame_count = 0;        
volatile uint16 vision_pos_accept_count = 0;       
volatile uint16 vision_pos_small_ignore_count = 0; 
volatile uint16 vision_pos_jump_ignore_count = 0;  
volatile uint16 vision_pos_bad_tail_count = 0;     
volatile uint16 vision_pos_stray_byte_count = 0;   
volatile uint32 vision_pos_last_rx_time = 0;       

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
volatile uint8  retry_count = 0;  
volatile uint8  buzzer_flag = 0;  

// ==========================================
// FIFO 缓冲区 
// ==========================================
uint8 uart4_get_data[64];    
uint8 fifo4_get_data[64];    

uint8 uart1_data = 0;        
uint8 uart4_data = 0;        

uint32 fifo4_data_count = 0; 

fifo_struct uart4_data_fifo; 

extern volatile uint32 System_Run_Ms;

// ==========================================
// 协议解析内部状态
// ==========================================
static volatile uint8 rx_mode = 0;
static volatile uint8 rx_step = 0;            // 🔴 修复: ISR内修改,须volatile防编译器优化
static volatile uint8 rx_row = 0;             // 🔴 修复: ISR内修改,须volatile防编译器优化
static volatile uint8 rx_col = 0;             // 🔴 修复: ISR内修改,须volatile防编译器优化
static volatile uint8 pos_buffer[4];          // 🔴 修复: ISR内修改,须volatile防编译器优化
static volatile uint8 map_request_sent = 0;

// 🔴 新增：影子缓冲区，隔离未校验的脏数据
static uint8 temp_map_buf[MAP_ROWS][MAP_COLS];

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
    vision_pos_ready = 0;
    buzzer_flag = 0;
    vision_map_ready = 0;
    vision_map_failed = 0;
    map_init();  
    memset((uint8 *)map_hole, 1, sizeof(map_hole));
    persistent_hole_count = MAP_ROWS * MAP_COLS;    
    uart1_reset_parser();
}

// ==========================================
// 函数名称：my_uart_init
// ==========================================
void my_uart_init(void)
{
    uart_init(UART_1, 115200, UART1_TX_B12, UART1_RX_B13);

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
    // 移除此处的 hole_count = 0，移至提交阶段计算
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

// 🔴 影子缓冲区校验通过后，提交到真实地图
static void uart1_commit_map_frame(void)
{
    hole_count = 0; // 重新统计本帧的空洞数

    // 🔴 修复: @ 不应被特征锁存保留旧位置 (多帧叠加导致多个绿色起点)
    //   每次提交前清除旧 @, 只保留本帧的 @ 位置
    for (uint8 r = 0; r < MAP_ROWS; r++)
        for (uint8 c = 0; c < MAP_COLS; c++)
            if (map_get_grid(r, c) == '@')
                map_set_grid(r, c, '-');

    for (uint8 r = 0; r < MAP_ROWS; r++)
    {
        for (uint8 c = 0; c < MAP_COLS; c++)
        {
            uint8 data = temp_map_buf[r][c];
            uint8 old_val = map_get_grid(r, c);

            if (data == '?')
            {
                hole_count++;
                if (map_hole[r][c] == 1)
                {
                    map_set_grid(r, c, '?');
                }
            }
            else
            {
                // 特征锁存机制：由影子缓冲区向真实地图合并
                if (map_hole[r][c] == 1 || (data != '-' && old_val == '-'))
                {
                    map_set_grid(r, c, data);
                    if (map_hole[r][c] == 1)
                    {
                        map_hole[r][c] = 0;
                        persistent_hole_count--;
                    }
                }
            }
        }
    }

    // 合并完成后，执行帧结算
    uart1_finish_map_frame();
}

static uint8 uart1_is_map_cell(uint8 data)
{
    return (data == '#' || data == '@' || data == '$' ||
            data == '.' || data == '-' || data == '?' || data == MAP_CELL_BOMB);
}

static void uart1_handle_map_byte(uint8 data)
{
    if (data == 'N')
    {
        vision_map_last_rx_time = System_Run_Ms;

        // 🔴 核心修复：必须是精准的 192 字节（MAP_ROWS * MAP_COLS）才提交
        if (vision_map_rx_cell_count == (MAP_ROWS * MAP_COLS))
        {
            uart1_commit_map_frame();
        }
        else
        {
            // 长度不匹配（发生丢包错位），直接抛弃这帧数据，防止污染地图
            vision_map_bad_byte_count++;
            rx_mode = 0;
        }
        return;
    }

    if (!uart1_is_map_cell(data) || rx_row >= MAP_ROWS)
    {
        vision_map_bad_byte_count++;
        rx_mode = 0;
        return;
    }

    // 🔴 暂存入影子缓冲区，不直接干涉真实地图
    temp_map_buf[rx_row][rx_col] = data;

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

        Vision_Pos_X = Vision_Raw_Pos_X;
        Vision_Pos_Y = Vision_Raw_Pos_Y;
        Vision_Last_Update_Time = System_Run_Ms;
        vision_pos_ready = 1;
        vision_pos_accept_count++;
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
// UART4 回调 — 修复：鲁棒的状态机
// ==========================================================
void my_uart4_callback(void)
{
    static uint8 rx_state = 0;
    static uint8 rx_value = 0;
    static uint8 has_digit = 0;

    if (uart_query_byte(UART_4, &uart4_data) != 0)
    {
        uart4_rx_byte_count++;
        uart4_last_byte = uart4_data;
        uart4_last_rx_time = System_Run_Ms;

        // 🔴 修复：强制截断拦截 '$'，防止被内部状态机意外吞噬导致连续帧丢失
        if (uart4_data == '$')
        {
            rx_state  = 1;
            rx_value  = 0;
            has_digit = 0;
        }
        else if (rx_state == 1)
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
                    uart4_bad_frame_count++;  
                }
            }
            else if (uart4_data == '!')
            {
                if (has_digit && rx_value <= UART4_MAX_VALID_NUM)
                {
                    uart4_received_number = rx_value;
                    uart4_last_number     = rx_value;  
                    uart4_valid_frame_count++;          
                }
                else
                {
                    uart4_bad_frame_count++;  
                }
                rx_state = 0;
            }
            else
            {
                rx_state = 0;
                uart4_bad_frame_count++;  
            }
        }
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