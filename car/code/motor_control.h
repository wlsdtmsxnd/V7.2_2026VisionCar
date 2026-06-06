#ifndef __MOTOR_CONTROL_H__
#define __MOTOR_CONTROL_H__

#include "zf_common_headfile.h"

// ==========================================
// 电机编号映射表
// Motor_Map[0]=MOTOR1 (左后), [1]=MOTOR2 (右后)
//         [2]=MOTOR3 (右前), [3]=MOTOR4 (左前)
// ==========================================
extern uint8 Motor_Map[4];

// ==========================================
// 核心 API：四轮独立速度闭环控制
// 调用周期：5ms (在 PIT 中断中调用)
// 内部完成：增量式 PID → 死区补偿 → PWM 输出
// ==========================================
void motor_control(void);

#endif
