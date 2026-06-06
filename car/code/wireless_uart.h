#ifndef __WIRELESS_UART_H__
#define __WIRELESS_UART_H__

#include "zf_common_headfile.h"

// =======================================================================
// 核心 API 接口
// =======================================================================

/**
 * @brief 初始化无线转串口与虚拟示波器
 * @note  必须在系统初始化阶段调用 (main 函数 while 循环之前)
 */
void my_wireless_uart_init(void);

/**
 * @brief 更新示波器通道数据并上传至上位机
 * @note  属于发信函数，建议放在 10ms 或 20ms 的软定时任务中调用，避免占用过多总线资源
 */
void wireless_uart_update(void);

/**
 * @brief 轮询解析上位机(逐飞助手)发来的动态调参数据包
 * @note  属于收信函数，必须放在主循环 while(1) 中高频调用，保证调参指令的实时响应
 */
void wireless_turn_para(void);

#endif /* __WIRELESS_UART_H__ */