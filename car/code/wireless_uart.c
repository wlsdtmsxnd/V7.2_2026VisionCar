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

// ---- 旋转角度环调试 (Motor_Test_Mode==1) ----
extern PID_t Rotation_Pid;
extern float Angle_Test_Target;
extern PID_t gyro_pid;
extern float IMU_Gyro_Z_deg_s;
extern float IMU_Yaw_360;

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
//           Mode 0: Ch0~3=四轮编码器, Ch4~7=四轮PWM
//           Mode 1: Ch0=目标角度, Ch1=实际角度, Ch2=角度误差,
//                   Ch3=外环输出, Ch4=实际角速度, Ch5=内环输出,
//                   Ch6=内环误差, Ch7=LR_PWM
// ==========================================
void wireless_uart_update(void)
{
    // 🔴 旋转角度环调试模式: 完整级联观测
    if (Motor_Test_Mode == 1) {
        oscilloscope_buffer[0] = Angle_Test_Target;          // 目标角度 (阶跃输入)
        oscilloscope_buffer[1] = IMU_Yaw_360;                // 实际角度 (阶跃响应)
        oscilloscope_buffer[2] = Rotation_Pid.Error0;        // 角度误差
        oscilloscope_buffer[3] = Rotation_Pid.Out;           // 外环输出 (角速度指令, °/s)
        oscilloscope_buffer[4] = IMU_Gyro_Z_deg_s;           // 实际角速度 (内环反馈)
        oscilloscope_buffer[5] = gyro_pid.Out;               // 内环输出
        oscilloscope_buffer[6] = gyro_pid.Error0;            // 内环角速度误差
        oscilloscope_buffer[7] = Motor_PWM_Out[MOTOR_LR_IDX]; // 左后轮PWM (执行器观测)
    } else {
        // Mode 0: 四轮编码器 + PWM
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
//           Mode 0: 无调参 (正常导航)
//           Mode 1: 旋转角度环调试
//             Ch0=Angle_Test_Target, Ch1=Kp, Ch2=Ki, Ch3=Kd,
//             Ch4=OutMax, Ch5=gyro_pid.Kp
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

            // ---- 旋转角度环调试模式 ----
            if (Motor_Test_Mode == 1)
            {
                switch (i)
                {
                    case 0: Angle_Test_Target = debug_para.data[0]; break;  // 目标偏航角
                    case 1: Rotation_Pid.Kp = debug_para.data[1]; break;     // 外环Kp
                    case 2: Rotation_Pid.Ki = debug_para.data[2]; break;     // 外环Ki
                    case 3: Rotation_Pid.Kd = debug_para.data[3]; break;     // 外环Kd
                    case 4:                                                    // 外环OutMax (对称)
                        Rotation_Pid.OutMax =  fabsf(debug_para.data[4]);
                        Rotation_Pid.OutMin = -Rotation_Pid.OutMax;
                        break;
                    case 5: gyro_pid.Kp = debug_para.data[5]; break;         // 内环Kp
                    case 6: break;  // 预留
                    case 7: break;  // 预留
                    default: break;
                }
            }
            // Mode 0: 正常导航, 无线调参不生效
        }
    }
}
