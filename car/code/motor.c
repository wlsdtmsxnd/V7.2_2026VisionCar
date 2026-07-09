#include "zf_common_headfile.h"
#include "motor.h"

// ==========================================
// 函数名称：my_motor_init
// 函数功能：初始化四个麦克纳姆轮电机的 GPIO 方向与 PWM
//           每个电机需要：方向引脚 (GPIO) + 速度引脚 (PWM)
//           PWM 频率 17KHz (超声频，避免人耳听到)
//           默认上拉高电平输出 (电机静止)
// ==========================================
void my_motor_init()
{
    // ---- 左后轮 (Left Rear) ----
    gpio_init(MOTOR_LR_DIR, GPO, GPIO_HIGH, GPO_PUSH_PULL);  // GPIO 初始化为输出，默认上拉高
    pwm_init(MOTOR_LR_PWM, 17000, 0);                        // PWM 初始化频率 17KHz，占空比 0

    // ---- 右后轮 (Right Rear) ----
    gpio_init(MOTOR_RR_DIR, GPO, GPIO_HIGH, GPO_PUSH_PULL);
    pwm_init(MOTOR_RR_PWM, 17000, 0);

    // ---- 右前轮 (Right Front) ----
    gpio_init(MOTOR_RF_DIR, GPO, GPIO_HIGH, GPO_PUSH_PULL);
    pwm_init(MOTOR_RF_PWM, 17000, 0);

    // ---- 左前轮 (Left Front) ----
    gpio_init(MOTOR_LF_DIR, GPO, GPIO_HIGH, GPO_PUSH_PULL);
    pwm_init(MOTOR_LF_PWM, 17000, 0);
}

// ==========================================
// 函数名称：motor_set_duty
// 函数功能：设置指定电机的方向与占空比
// 入口参数：motor_num - 电机编号 (MOTOR_LR / MOTOR_RR / MOTOR_RF / MOTOR_LF)
//           duty      - 占空比 (-8000 ~ 8000)
//                      >0 正转  <0 反转
// 说明：
//   左后/右后 → 正转拉高，反转拉低
//   左前/右前 → 正转拉低，反转拉高 (机械安装方向相反)
// ==========================================
void motor_set_duty(motor_num_enum motor_num, int16 duty)
{
    // 限幅 ±8000
    duty = func_limit(duty, 8000);

    if(duty >= 0)   // ---- 正转 ----
    {
        if(MOTOR_LR == motor_num) { gpio_set_level(MOTOR_LR_DIR, GPIO_HIGH); pwm_set_duty(MOTOR_LR_PWM, (uint32)duty);}
        if(MOTOR_RR == motor_num) { gpio_set_level(MOTOR_RR_DIR, GPIO_HIGH); pwm_set_duty(MOTOR_RR_PWM, (uint32)duty);}
        if(MOTOR_RF == motor_num) { gpio_set_level(MOTOR_RF_DIR, GPIO_LOW);  pwm_set_duty(MOTOR_RF_PWM, (uint32)duty);}
        if(MOTOR_LF == motor_num) { gpio_set_level(MOTOR_LF_DIR, GPIO_LOW);  pwm_set_duty(MOTOR_LF_PWM, (uint32)duty);}
    }
    else           // ---- 反转 ----
    {
        if(MOTOR_LR == motor_num) { gpio_set_level(MOTOR_LR_DIR, GPIO_LOW);  pwm_set_duty(MOTOR_LR_PWM, (uint32)-duty);}
        if(MOTOR_RR == motor_num) { gpio_set_level(MOTOR_RR_DIR, GPIO_LOW);  pwm_set_duty(MOTOR_RR_PWM, (uint32)-duty);}
        if(MOTOR_RF == motor_num) { gpio_set_level(MOTOR_RF_DIR, GPIO_HIGH); pwm_set_duty(MOTOR_RF_PWM, (uint32)-duty);}
        if(MOTOR_LF == motor_num) { gpio_set_level(MOTOR_LF_DIR, GPIO_HIGH); pwm_set_duty(MOTOR_LF_PWM, (uint32)-duty);}
    }
}
