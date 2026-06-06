#include "zf_common_headfile.h"
#include "motor_control.h"
#include "motor.h"
#include "pid.h"
#include "encoder.h"

// ====================== 电机核心配置 ======================
#define MOTOR_SPEED_DEAD_ZONE    2.0f    // 速度死区（编码器脉冲）
#define MIN_MOVE_THRESHOLD       0.1f   // 最小运动指令阈值

// 专门为浮点数设计的限幅宏，防止精度丢失
#define FLOAT_LIMIT(val, max_val)  ((val) > (max_val) ? (max_val) : ((val) < -(max_val) ? -(max_val) : (val)))
#define MAX_TARGET_PULSE 180.0f

// 四轮独立死区补偿：实测的每个电机启动最小PWM值
const float MOTOR_DEAD_BAND_COMP[4] = {
	373.0f,   // 0号电机：左后
    402.0f,   // 1号电机：右后
    418.0f,   // 2号电机：右前
    408.0f    // 3号电机：左前
};

extern uint8 Run;
extern float Filtered_Encoder[4];

uint8 Motor_Map[4] = {MOTOR1, MOTOR2, MOTOR3, MOTOR4};
  
PID_t motor_speed_pid[4] = {
    { .Kp = 0.5f, .Ki = 0.3f, .Kd = 0, .OutMax = 9000.0f, .OutMin = -9000.0f },
    { .Kp = 0.5f, .Ki = 0.3f, .Kd = 0, .OutMax = 9000.0f, .OutMin = -9000.0f },
    { .Kp = 0.5f, .Ki = 0.3f, .Kd = 0, .OutMax = 9000.0f, .OutMin = -9000.0f },
    { .Kp = 0.5f, .Ki = 0.3f, .Kd = 0, .OutMax = 9000.0f, .OutMin = -9000.0f }
};


// =======================================================================
// 底层电机控制
// =======================================================================
void motor_control(void)
{    
    float final_out[4] = {0}; 
    float temp_ki = 0;
	
    for(int i = 0; i < 4; i++)
    {
        motor_speed_pid[i].Target = Target_Encoder[i];
        motor_speed_pid[i].Actual = Filtered_Encoder[i];

        // ====================== 静止状态：冻结积分（防漂移） ======================
        if(fabsf(motor_speed_pid[i].Target) < MIN_MOVE_THRESHOLD && 
           fabsf(motor_speed_pid[i].Actual) <= MOTOR_SPEED_DEAD_ZONE) 
        { 
            temp_ki = motor_speed_pid[i].Ki;
            motor_speed_pid[i].Ki = 0.0f;
        }

        // 执行增量式PID
        incremental_pid_update(&motor_speed_pid[i]);

        // 恢复积分
        if(fabsf(motor_speed_pid[i].Target) < MIN_MOVE_THRESHOLD && 
           fabsf(motor_speed_pid[i].Actual) <= MOTOR_SPEED_DEAD_ZONE) 
        {
            motor_speed_pid[i].Ki = temp_ki;
        }

        // ====================== 核心：四轮独立死区补偿（实测的专属值） ======================
        final_out[i] = motor_speed_pid[i].Out;

        // 仅对【小指令/启动阶段】进行死区补偿，高速时不补偿
        if(fabsf(motor_speed_pid[i].Target) > MIN_MOVE_THRESHOLD)
        {
            // 正向输出：叠加对应电机的死区，突破阈值
            if(final_out[i] > 0)
            {
                final_out[i] += MOTOR_DEAD_BAND_COMP[i];
            }
            // 反向输出：叠加对应电机的死区，突破阈值
            else if(final_out[i] < 0)
            {
                final_out[i] -= MOTOR_DEAD_BAND_COMP[i];
            }
        }

        // 电机输出
        motor_set_duty(Motor_Map[i], final_out[i]);
		//motor_set_duty(MOTOR3,430);

    }
}