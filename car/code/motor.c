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
    // ---- 电机1：左后轮 ----
    gpio_init(MOTOR1_DIR, GPO, GPIO_HIGH, GPO_PUSH_PULL);  // GPIO 初始化为输出，默认上拉高
    pwm_init(MOTOR1_PWM, 17000, 0);                        // PWM 初始化频率 17KHz，占空比 0

    // ---- 电机2：右后轮 ----
    gpio_init(MOTOR2_DIR, GPO, GPIO_HIGH, GPO_PUSH_PULL);
    pwm_init(MOTOR2_PWM, 17000, 0);

    // ---- 电机3：右前轮 ----
    gpio_init(MOTOR3_DIR, GPO, GPIO_HIGH, GPO_PUSH_PULL);
    pwm_init(MOTOR3_PWM, 17000, 0);

    // ---- 电机4：左前轮 ----
    gpio_init(MOTOR4_DIR, GPO, GPIO_HIGH, GPO_PUSH_PULL);
    pwm_init(MOTOR4_PWM, 17000, 0);
}

// ==========================================
// 函数名称：motor_set_duty
// 函数功能：设置指定电机的方向与占空比
// 入口参数：motor_num - 电机编号 (MOTOR1~MOTOR4)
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
        if(MOTOR1 == motor_num) { gpio_set_level(MOTOR1_DIR, GPIO_HIGH); pwm_set_duty(MOTOR1_PWM, (uint32)duty);}
        if(MOTOR2 == motor_num) { gpio_set_level(MOTOR2_DIR, GPIO_HIGH); pwm_set_duty(MOTOR2_PWM, (uint32)duty);}
        if(MOTOR3 == motor_num) { gpio_set_level(MOTOR3_DIR, GPIO_LOW);  pwm_set_duty(MOTOR3_PWM, (uint32)duty);}
        if(MOTOR4 == motor_num) { gpio_set_level(MOTOR4_DIR, GPIO_LOW);  pwm_set_duty(MOTOR4_PWM, (uint32)duty);}
    }
    else           // ---- 反转 ----
    {
        if(MOTOR1 == motor_num) { gpio_set_level(MOTOR1_DIR, GPIO_LOW);  pwm_set_duty(MOTOR1_PWM, (uint32)-duty);}
        if(MOTOR2 == motor_num) { gpio_set_level(MOTOR2_DIR, GPIO_LOW);  pwm_set_duty(MOTOR2_PWM, (uint32)-duty);}
        if(MOTOR3 == motor_num) { gpio_set_level(MOTOR3_DIR, GPIO_HIGH); pwm_set_duty(MOTOR3_PWM, (uint32)-duty);}
        if(MOTOR4 == motor_num) { gpio_set_level(MOTOR4_DIR, GPIO_HIGH); pwm_set_duty(MOTOR4_PWM, (uint32)-duty);}
    }
}
