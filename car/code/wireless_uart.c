#include "zf_common_headfile.h"
#include "art_uart.h"
#include "car_control.h"
#include "map_unify.h"
#include "encoder.h"


// 定义虚拟示波器的通道数量 最大支持 8 通道
#define OSCILLOSCOPE_CHANNEL_NUM    ( 8 )

seekfree_assistant_oscilloscope_struct oscilloscope_config;
seekfree_assistant_debug_param_struct debug_para; // 定义接收参数的变量
float oscilloscope_buffer[OSCILLOSCOPE_CHANNEL_NUM];

// --- 外部变量声明 ---
extern uint8 Run;
extern float Global_Vel_X;
extern float Global_Vel_Y;
extern float Encoder_Pos_X;
extern float Encoder_Pos_Y;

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
//           通道分配 (编码器调参专用):
//           Ch0: Encoder_Pos_X  — 车体X轴全局位置
//           Ch1: Encoder_Pos_Y  — 车体Y轴全局位置
//           Ch2: Active_Pos_X   — 当前X位置
//           Ch3: Active_Pos_Y   — 当前Y位置
//           Ch4: Target_Pos_X   — 目标X位置
//           Ch5: Target_Pos_Y   — 目标Y位置
//           Ch6: Global_Vel_X   — 全局X速度
//           Ch7: Global_Vel_Y   — 全局Y速度
// ==========================================
void wireless_uart_update(void)
{
    oscilloscope_buffer[0] = Encoder_Pos_X;
    oscilloscope_buffer[1] = Encoder_Pos_Y;
    oscilloscope_buffer[2] = Active_Pos_X;
    oscilloscope_buffer[3] = Active_Pos_Y;
    oscilloscope_buffer[4] = Target_Pos_X;
    oscilloscope_buffer[5] = Target_Pos_Y;
    oscilloscope_buffer[6] = Global_Vel_X;
    oscilloscope_buffer[7] = Global_Vel_Y;

    seekfree_assistant_oscilloscope_send(&oscilloscope_config);
}

// ==========================================
// 函数名称：wireless_turn_para
// 函数功能：解析无线串口接收到的调参数据包，并更新对应变量
//           通道映射:
//           Ch3: Max_Vel_X            — X轴最大速度
//           Ch4: Max_Acc_X            — X轴最大加速度
//           Ch5: Max_Vel_Y            — Y轴最大速度
//           Ch6: Max_Acc_Y            — Y轴最大加速度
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

            switch (i)
            {
                // Ch3: X轴最大速度
                case 3:
                    Max_Vel_X = debug_para.data[3];
                    break;

                // Ch4: X轴最大加速度
                case 4:
                    Max_Acc_X = debug_para.data[4];
                    break;

                // Ch5: Y轴最大速度
                case 5:
                    Max_Vel_Y = debug_para.data[5];
                    break;

                // Ch6: Y轴最大加速度
                case 6:
                    Max_Acc_Y = debug_para.data[6];
                    break;

                default:
                    break;
            }
        }
    }
}
