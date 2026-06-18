#ifndef __ART_UART_H__
#define __ART_UART_H__

#include "zf_common_typedef.h"
#include "map_unify.h"

// ==========================================
// UART1 工作模式枚举
// ==========================================
typedef enum {
    UART1_MODE_SUSPEND  = 0, // 挂起 (不接收)
    UART1_MODE_MAP      = 1, // 地图接收模式
    UART1_MODE_POS      = 2  // 坐标接收模式
} UART1_MODE;

// ==========================================
// UART1 当前工作模式
// ==========================================
extern volatile uint8 uart1_mode;

// ==========================================
// 地图接收状态 (用于 car_control 流程调度)
// ==========================================
extern volatile uint8 vision_map_ready;          // 地图识别完成，可进入规划
extern volatile uint8 vision_map_failed;         // 地图接收失败标志
extern volatile uint8 vision_pos_ready;          // 位置接收完成标志
extern volatile uint8 vision_map_retry_count;    // 地图重试次数
extern volatile uint8 retry_count;               // 全局重试总计数

// ==========================================
// 地图接收统计计数器 (用于诊断与显示)
// ==========================================
extern volatile uint16 vision_map_rx_cell_count;     // 地图接收格子数
extern volatile uint16 vision_map_last_cell_count;   // 上一帧地图格子数
extern volatile uint16 vision_map_last_hole_count;   // 上一帧未知格子数
extern volatile uint16 vision_map_frame_count;       // 地图帧计数
extern volatile uint16 vision_map_bad_byte_count;    // 无效字节计数
extern volatile uint16 vision_map_head_count;        // 帧头 'M' 计数
extern volatile uint32 vision_map_last_rx_time;      // 最后一帧地图时间戳
extern volatile uint16 vision_uart1_rx_byte_count;   // UART1 总接收字节数
extern volatile uint16 vision_uart1_map_request_count; // 地图请求次数
extern volatile uint16 vision_uart1_pos_request_count; // 位置请求次数

// ==========================================
// 地图空洞标记与计数
// ==========================================
extern volatile uint8 map_hole[MAP_ROWS][MAP_COLS];  // 1=该格尚未收到过有效的非'?'识别结果
extern volatile uint16 hole_count;                   // 当前帧 '?' 数量，仅用于诊断显示
extern volatile uint16 persistent_hole_count;        // 跨帧仍未完成识别的格子数，0=地图识别完成，可用于规划

// ==========================================
// 位置接收统计计数器
// ==========================================
extern volatile uint16 vision_pos_rx_byte_count;      // 位置接收字节数
extern volatile uint16 vision_pos_head_count;         // 位置帧头 'P' 计数
extern volatile uint16 vision_pos_frame_count;        // 位置帧计数
extern volatile uint16 vision_pos_accept_count;       // 位置接受次数
extern volatile uint16 vision_pos_small_ignore_count; // 微小抖动忽略次数
extern volatile uint16 vision_pos_jump_ignore_count;  // 跳变忽略次数
extern volatile uint16 vision_pos_bad_tail_count;     // 错误尾字节计数
extern volatile uint16 vision_pos_stray_byte_count;   // 游离字节计数
extern volatile uint32 vision_pos_last_rx_time;       // 最后位置接收时间

// ==========================================
// 视觉定位数据 (全局可读)
// ==========================================
extern volatile uint16 Vision_Pos_X;            // 视觉位置 X (像素)
extern volatile uint16 Vision_Pos_Y;            // 视觉位置 Y (像素)
extern volatile uint16 Vision_Raw_Pos_X;        // 视觉原始位置 X (未经滤波)
extern volatile uint16 Vision_Raw_Pos_Y;        // 视觉原始位置 Y (未经滤波)
extern volatile uint32 Vision_Last_Update_Time; // 最后视觉更新时间戳

// ==========================================
// UART4 透传与解析数据
// ==========================================
extern volatile uint8  uart4_received_number;    // UART4 解析出的有效数字 (0xFF=无数据)
extern volatile uint8  uart4_last_byte;          // 最后收到的原始字节
extern volatile uint8  uart4_last_number;        // 最后一次成功解析的数字
extern volatile uint16 uart4_rx_byte_count;      // UART4 总接收字节数
extern volatile uint16 uart4_valid_frame_count;  // 成功解析 $数字! 的次数
extern volatile uint16 uart4_bad_frame_count;    // 协议错误次数
extern volatile uint32 uart4_last_rx_time;       // 最后收到 UART4 字节的时间戳

// ==========================================
// 蜂鸣器触发标志
// ==========================================
extern volatile uint8 buzzer_flag;

// ==========================================
// 串口 API 接口
// ==========================================

// 初始化 UART1 & UART4
void my_uart_init(void);

// UART1 接收回调 (放在中断服务函数中)
void my_uart1_callback(void);

// UART4 接收回调 (放在中断服务函数中)
void my_uart4_callback(void);

// 发送地图请求指令 '%' (启动地图传输)
void uart1_send_percent(void);

// 发送坐标请求指令 '&' (切换到位置传输)
void uart1_send_and(void);

// 请求 OpenMV 发送地图帧
void vision_uart_request_map(void);

// 轮询发送地图请求 (用于主循环超时重试)
void vision_uart_poll_map_request(void);

// 启用/禁用位置接收
void vision_uart_enable_position_rx(uint8 enable);

// 消费地图就绪信号 (读取后自动清零)
uint8 vision_uart_consume_map_ready(void);

// 查询地图接收是否失败
uint8 vision_uart_is_map_failed(void);

// 消费位置就绪信号 (读取后自动清零)
uint8 vision_uart_consume_pos_ready(void);

#endif