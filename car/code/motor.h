#ifndef __MOTOR_H__
#define __MOTOR_H__

#include "zf_common_headfile.h"

// ==========================================
// 电机引脚定义 — 四个麦克纳姆轮的电机接口
// ==========================================
#define MOTOR_LR_DIR               (C7 )             // 左后轮 方向引脚 (Left Rear)
#define MOTOR_LR_PWM               (PWM2_MODULE0_CHA_C6) // 左后轮 PWM 引脚

#define MOTOR_RR_DIR               (C9 )             // 右后轮 方向引脚 (Right Rear)
#define MOTOR_RR_PWM               (PWM2_MODULE1_CHA_C8) // 右后轮 PWM 引脚

#define MOTOR_RF_DIR               (D2 )             // 右前轮 方向引脚 (Right Front)
#define MOTOR_RF_PWM               (PWM2_MODULE3_CHB_D3) // 右前轮 PWM 引脚

#define MOTOR_LF_DIR               (C10 )             // 左前轮 方向引脚 (Left Front)
#define MOTOR_LF_PWM               (PWM2_MODULE2_CHB_C11) // 左前轮 PWM 引脚

// ==========================================
// 电机编号枚举
// ==========================================
typedef enum
{
	MOTOR_LR = 1,   // 左后轮 (Left Rear)
	MOTOR_RR,       // 右后轮 (Right Rear)
	MOTOR_RF,       // 右前轮 (Right Front)
	MOTOR_LF        // 左前轮 (Left Front)
} motor_num_enum;

// ==========================================
// 电机 API 接口
// ==========================================

// 初始化四个电机的 GPIO 与 PWM
void my_motor_init(void);

// 设置指定电机的占空比 (含方向控制)
// motor_num: 电机编号  duty: 占空比 (-8000 ~ 8000)
void motor_set_duty(motor_num_enum motor_num, int16 duty);

#endif
