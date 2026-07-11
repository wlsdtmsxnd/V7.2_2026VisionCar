#include "zf_common_headfile.h"
#include "art_uart.h"
#include "car_control.h"
#include "map_unify.h"
#include "encoder.h"
#include "motor_control.h"
#include "imu.h"


// 定义虚拟示波器的通道数量 最大支持 8 通道
#define OSCILLOSCOPE_CHANNEL_NUM    ( 8 )

seekfree_assistant_oscilloscope_struct oscilloscope_config;
seekfree_assistant_debug_param_struct debug_para; // 定义接收参数的变量
float oscilloscope_buffer[OSCILLOSCOPE_CHANNEL_NUM];

// --- 外部变量声明 ---
extern float Filtered_Encoder[4];
extern float Motor_PWM_Out[4];

// ==========================================
// 函数名称：my_wireless_uart_init
// 函数功能：初始化无线串口与虚拟示波器
// ==========================================
void my_wireless_uart_init(void)
{
    // 初始化无线转串口 (使用逐飞助手传输数据时打开,但会和wifi冲突)
    wireless_uart_init();

    // 设置逐飞助手使用无线转串口进行收发
    seekfree_assistant_interface_init(SEEKFREE_ASSISTANT_WIRELESS_UART);

    // 初始化逐飞助手示波器的结构体
    seekfree_assistant_oscilloscope_config(&oscilloscope_config, OSCILLOSCOPE_CHANNEL_NUM, oscilloscope_buffer);

    // 清空缓冲数组
    for(int i = 0; i < OSCILLOSCOPE_CHANNEL_NUM; i++) {
        oscilloscope_buffer[i] = 0.0f;
    }
}

// ==========================================
// 函数名称：wireless_uart_update
// 函数功能：更新示波器通道数据并上传
//           Ch0~3=四轮编码器, Ch4~7=四轮PWM
// ==========================================
void wireless_uart_update(void)
{
    // 四轮编码器 + PWM 示波器
    oscilloscope_buffer[0] = Filtered_Encoder[MOTOR_LR_IDX];
    oscilloscope_buffer[1] = Filtered_Encoder[MOTOR_RR_IDX];
    oscilloscope_buffer[2] = Filtered_Encoder[MOTOR_RF_IDX];
    oscilloscope_buffer[3] = Filtered_Encoder[MOTOR_LF_IDX];
    oscilloscope_buffer[4] = Motor_PWM_Out[MOTOR_LR_IDX];
    oscilloscope_buffer[5] = Motor_PWM_Out[MOTOR_RR_IDX];
    oscilloscope_buffer[6] = Motor_PWM_Out[MOTOR_RF_IDX];
    oscilloscope_buffer[7] = Motor_PWM_Out[MOTOR_LF_IDX];

    seekfree_assistant_oscilloscope_send(&oscilloscope_config);
}

// ==========================================
// 函数名称：wireless_turn_para
// 函数功能：解析无线串口接收到的调参数据包 (暂未启用)
// ==========================================
void wireless_turn_para(void)
{
    // 调用解析函数，解析上位机发来的调参数据包
    seekfree_assistant_debug_param_analysis(&debug_para);

    // 遍历检查哪些通道的参数被上位机更新了
    for(uint8 i = 0; i < SEEKFREE_ASSISTANT_DEBUG_PARAM_MAX; i++)
    {
        // 如果对应通道的 update_flag 被置 1，说明收到了新的参数
        if(debug_para.update_flag[i])
        {
            debug_para.update_flag[i] = 0; // 手动清除标志位，防止重复处理

            // 正常导航: 无线调参暂不使用
        }
    }
}
