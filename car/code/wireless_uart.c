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
extern uint8  Motor_Test_Mode;
extern float Motor_Test_PWM[4];
extern float Motor_Test_Target[4];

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
//           通道分配 (电机调试专用):
//           Ch0: Filtered_Encoder[LR]  — 左后编码器
//           Ch1: Filtered_Encoder[RR]  — 右后编码器
//           Ch2: Filtered_Encoder[RF]  — 右前编码器
//           Ch3: Filtered_Encoder[LF]  — 左前编码器
//           Ch4: Motor_PWM_Out[LR]     — 左后PWM
//           Ch5: Motor_PWM_Out[RR]     — 右后PWM
//           Ch6: Motor_PWM_Out[RF]     — 右前PWM
//           Ch7: Motor_PWM_Out[LF]     — 左前PWM
// ==========================================
void wireless_uart_update(void)
{
    // 🔴 角速度环测试模式3: 示波器通道重映射
    if (Motor_Test_Mode == 3) {
        // Ch0: 目标角速度 (°/s)
        oscilloscope_buffer[0] = Motor_Test_PWM[MOTOR_LR_IDX];
        // Ch1: 实际角速度 (°/s) — IMU陀螺仪Z轴
        oscilloscope_buffer[1] = IMU_Gyro_Z_deg_s;
        // Ch2: gyro_pid 输出
        oscilloscope_buffer[2] = gyro_pid.Out;
        // Ch3: gyro_pid 当前误差
        oscilloscope_buffer[3] = gyro_pid.Error0;
        // Ch4~7: 四轮PWM输出 (保留, 观察速度环响应)
        oscilloscope_buffer[4] = Motor_PWM_Out[MOTOR_LR_IDX];
        oscilloscope_buffer[5] = Motor_PWM_Out[MOTOR_RR_IDX];
        oscilloscope_buffer[6] = Motor_PWM_Out[MOTOR_RF_IDX];
        oscilloscope_buffer[7] = Motor_PWM_Out[MOTOR_LF_IDX];
    } else {
        oscilloscope_buffer[0] = Filtered_Encoder[MOTOR_LR_IDX];
        oscilloscope_buffer[1] = Filtered_Encoder[MOTOR_RR_IDX];
        oscilloscope_buffer[2] = Filtered_Encoder[MOTOR_RF_IDX];
        oscilloscope_buffer[3] = Filtered_Encoder[MOTOR_LF_IDX];
        oscilloscope_buffer[4] = Motor_PWM_Out[MOTOR_LR_IDX];
        oscilloscope_buffer[5] = Motor_PWM_Out[MOTOR_RR_IDX];
        oscilloscope_buffer[6] = Motor_PWM_Out[MOTOR_RF_IDX];
        oscilloscope_buffer[7] = Motor_PWM_Out[MOTOR_LF_IDX];
    }

    seekfree_assistant_oscilloscope_send(&oscilloscope_config);
}

// ==========================================
// 函数名称：wireless_turn_para
// 函数功能：解析无线串口接收到的调参数据包
//           通道映射:
//           Ch0: Motor_Test_PWM[LR]     — 左后 直驱PWM
//           Ch1: Motor_Test_PWM[RR]     — 右后 直驱PWM
//           Ch2: Motor_Test_PWM[RF]     — 右前 直驱PWM
//           Ch3: Motor_Test_PWM[LF]     — 左前 直驱PWM
//           Ch4: Motor_Test_Target[LR]  — 左后 PID跟随目标脉冲
//           Ch5: Motor_Test_Target[RR]  — 右后 PID跟随目标脉冲
//           Ch6: Motor_Test_Target[RF]  — 右前 PID跟随目标脉冲
//           Ch7: Motor_Test_Target[LF]  — 左前 PID跟随目标脉冲
//           调参开关: 上位机Widget控制 Motor_Test_Mode
//           0=正常PID, 1=直驱PWM(Ch0~3), 2=PID跟随(Ch4~7)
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
                // ---- 直驱PWM测试 (Motor_Test_Mode=1) ----
                case 0:
                    Motor_Test_PWM[MOTOR_LR_IDX] = debug_para.data[0];
                    break;

                case 1:
                    Motor_Test_PWM[MOTOR_RR_IDX] = debug_para.data[1];
                    break;

                case 2:
                    Motor_Test_PWM[MOTOR_RF_IDX] = debug_para.data[2];
                    break;

                case 3:
                    Motor_Test_PWM[MOTOR_LF_IDX] = debug_para.data[3];
                    break;

                // ---- PID跟随测试 (Motor_Test_Mode=2) ----
                case 4:
                    Motor_Test_Target[MOTOR_LR_IDX] = debug_para.data[4];
                    break;

                case 5:
                    Motor_Test_Target[MOTOR_RR_IDX] = debug_para.data[5];
                    break;

                case 6:
                    Motor_Test_Target[MOTOR_RF_IDX] = debug_para.data[6];
                    break;

                case 7:
                    Motor_Test_Target[MOTOR_LF_IDX] = debug_para.data[7];
                    break;

                default:
                    break;
            }
        }
    }
}
