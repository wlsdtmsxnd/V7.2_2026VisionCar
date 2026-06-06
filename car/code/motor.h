#ifndef __MOTOR_H__
#define __MOTOR_H__

#include "zf_common_headfile.h"

// ==========================================
// 电机引脚定义 — 四个麦克纳姆轮的电机接口
// ==========================================
#define MOTOR1_DIR               (C7 )             // 电机1 方向引脚 (左后轮)
#define MOTOR1_PWM               (PWM2_MODULE0_CHA_C6) // 电机1 PWM 引脚

#define MOTOR2_DIR               (C9 )             // 电机2 方向引脚 (右后轮)
#define MOTOR2_PWM               (PWM2_MODULE1_CHA_C8) // 电机2 PWM 引脚

#define MOTOR3_DIR               (D2 )             // 电机3 方向引脚 (右前轮)
#define MOTOR3_PWM               (PWM2_MODULE3_CHB_D3) // 电机3 PWM 引脚

#define MOTOR4_DIR               (C10 )             // 电机4 方向引脚 (左前轮)
#define MOTOR4_PWM               (PWM2_MODULE2_CHB_C11) // 电机4 PWM 引脚

// ==========================================
// 电机编号枚举
// ==========================================
typedef enum
{
	MOTOR1 = 1, // 左后轮
	MOTOR2,     // 右后轮
	MOTOR3,     // 右前轮
	MOTOR4      // 左前轮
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
