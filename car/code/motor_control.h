#ifndef __MOTOR_CONTROL_H__
#define __MOTOR_CONTROL_H__

#include "zf_common_headfile.h"

// ==========================================
// 电机数组索引常量 (Motor_Map / Filtered_Encoder / Target_Encoder 共用)
// ==========================================
#define MOTOR_LR_IDX  0   // 左后轮 (Left Rear)
#define MOTOR_RR_IDX  1   // 右后轮 (Right Rear)
#define MOTOR_RF_IDX  2   // 右前轮 (Right Front)
#define MOTOR_LF_IDX  3   // 左前轮 (Left Front)

// ==========================================
// 电机编号映射表 (索引 → 硬件编号)
// Motor_Map[MOTOR_LR_IDX]=MOTOR_LR, Motor_Map[MOTOR_RR_IDX]=MOTOR_RR
// Motor_Map[MOTOR_RF_IDX]=MOTOR_RF, Motor_Map[MOTOR_LF_IDX]=MOTOR_LF
// ==========================================
extern uint8 Motor_Map[4];
extern float Motor_PWM_Out[4];    // 四轮当前PWM输出 (供无线示波器读取)

// ==========================================
// 电机测试模式
// ==========================================
extern uint8  Motor_Test_Mode;      // 0=正常控制, 1=角度环调试

// ==========================================
// 核心 API：四轮独立速度闭环控制
// 调用周期：5ms (在 PIT 中断中调用)
// 内部完成：查表前馈 + 位置式 PID + PWM 限幅 + 斜率限制
// ==========================================
void motor_control(void);

#endif
