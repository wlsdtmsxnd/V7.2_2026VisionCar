#include "zf_common_headfile.h"
#include "motor_control.h"
#include "motor.h"
#include "pid.h"
#include "encoder.h"

// Bottom motor loop: position-form speed PID.
// Target_Encoder and Filtered_Encoder use the existing project unit:
// encoder pulses accumulated over the 20 ms filter window.
#define MOTOR_CTRL_PERIOD_S          0.005f
#define MOTOR_TARGET_ZERO_THRESHOLD  0.1f
#define MOTOR_ACTUAL_STOP_THRESHOLD  2.0f
#define MOTOR_INTEGRAL_ERR_LIMIT     25.0f
#define MOTOR_PWM_SLEW_STEP          2200.0f

#define FLOAT_LIMIT(val, max_val)  ((val) > (max_val) ? (max_val) : ((val) < -(max_val) ? -(max_val) : (val)))

// Wheel index → hardware ID:
//   MOTOR_LR_IDX(0)=左后, MOTOR_RR_IDX(1)=右后, MOTOR_RF_IDX(2)=右前, MOTOR_LF_IDX(3)=左前
uint8 Motor_Map[4] = {MOTOR_LR, MOTOR_RR, MOTOR_RF, MOTOR_LF};

#define MOTOR_START_DETECT_SPEED  2.0f

// ============ 🔴 KFF + 正反向死区补偿 (替代44点查表) ============
// KFF: 线性前馈斜率 = dPWM/dPulse, 从原FF表中速段提取
// LR=6.50  RR=6.33  RF=6.00  LF=4.56
#define MOTOR_KFF_LR   6.50f
#define MOTOR_KFF_RR   6.33f
#define MOTOR_KFF_RF   6.00f
#define MOTOR_KFF_LF   4.56f

// start_pwm: 静止起步补偿, 突破有载静摩擦 (正/反向独立)
// 值 = 实测突破死区PWM × 1.0
#define MOTOR_START_P_LR   550.0f   // 正向: 未实测, 暂用旧值
#define MOTOR_START_N_LR   550.0f   // 反向: 未实测, 暂用正向值
#define MOTOR_START_P_RR   580.0f   // 正向: 未实测, 暂用旧值
#define MOTOR_START_N_RR   810.0f   // 反向: 实测突破810
#define MOTOR_START_P_RF   500.0f   // 正向: 未实测, 暂用旧值
#define MOTOR_START_N_RF   640.0f   // 反向: 实测突破640
#define MOTOR_START_P_LF   560.0f   // 正向: 实测突破560
#define MOTOR_START_N_LF   560.0f   // 反向: 未实测, 暂用正向值

// run_deadzone: 运行中动摩擦补偿, 维持低速运动 (正/反向独立)
// 值 = 实测停转PWM + 余量20
#define MOTOR_RUN_DZ_P_LR  350.0f   // 正向: 未实测
#define MOTOR_RUN_DZ_N_LR  350.0f   // 反向: 未实测
#define MOTOR_RUN_DZ_P_RR  370.0f   // 正向: 未实测
#define MOTOR_RUN_DZ_N_RR  460.0f   // 反向: 实测停转440+余量20
#define MOTOR_RUN_DZ_P_RF  320.0f   // 正向: 未实测
#define MOTOR_RUN_DZ_N_RF  470.0f   // 反向: 实测停转450+余量20
#define MOTOR_RUN_DZ_P_LF  420.0f   // 正向: 实测停转400+余量20
#define MOTOR_RUN_DZ_N_LF  420.0f   // 反向: 未实测, 暂用正向值

static const float Motor_KFF[4]          = {MOTOR_KFF_LR, MOTOR_KFF_RR, MOTOR_KFF_RF, MOTOR_KFF_LF};
static const float Motor_Start_PWM_Pos[4] = {MOTOR_START_P_LR, MOTOR_START_P_RR, MOTOR_START_P_RF, MOTOR_START_P_LF};
static const float Motor_Start_PWM_Neg[4] = {MOTOR_START_N_LR, MOTOR_START_N_RR, MOTOR_START_N_RF, MOTOR_START_N_LF};
static const float Motor_Run_DZ_Pos[4]    = {MOTOR_RUN_DZ_P_LR, MOTOR_RUN_DZ_P_RR, MOTOR_RUN_DZ_P_RF, MOTOR_RUN_DZ_P_LF};
static const float Motor_Run_DZ_Neg[4]    = {MOTOR_RUN_DZ_N_LR, MOTOR_RUN_DZ_N_RR, MOTOR_RUN_DZ_N_RF, MOTOR_RUN_DZ_N_LF};

// ==========================================

// PID参数 — 由四轮 dPWM/dEncoder 斜率推算 (低速段7→15脉冲)
// LR: 斜率6.50  RR: 6.33  RF: 6.00  LF: 4.56
// Kp[i] = Kp_LR * 斜率[i] / 斜率[LR]
PID_t motor_speed_pid[4] = {
    // [MOTOR_LR_IDX] 左后  斜率6.50  Kp=10.0
    { .Kp = 80.0f, .Ki = 0.0f, .Kd = 0.0f, .OutMax = 8000.0f, .OutMin = -8000.0f },
    // [MOTOR_RR_IDX] 右后  斜率6.33  Kp≈10
    { .Kp = 80.0f, .Ki = 0.0f, .Kd = 0.0f, .OutMax = 8000.0f, .OutMin = -8000.0f },
    // [MOTOR_RF_IDX] 右前  斜率6.00  Kp≈9
    { .Kp = 80.0f, .Ki = 0.0f, .Kd = 0.0f, .OutMax = 8000.0f, .OutMin = -8000.0f },
    // [MOTOR_LF_IDX] 左前  斜率4.56  Kp≈7, Ki同比例缩小
    { .Kp = 80.0f, .Ki = 0.0f, .Kd = 0.0f, .OutMax = 8000.0f, .OutMin = -8000.0f }
};

static int8 motor_last_target_sign[4] = {0};
float Motor_PWM_Out[4] = {0.0f, 0.0f, 0.0f, 0.0f};   // 四轮当前PWM, 供无线示波器读取

// 电机测试模式: 无线调参
// 0=正常PID控制, 1=直驱PWM测试(Ch0~3), 2=PID跟随测试(Ch4~7目标值)
uint8  Motor_Test_Mode = 0;   // 完赛测试: 正常PID模式
float Motor_Test_PWM[4]    = {0.0f, 0.0f, 0.0f, 0.0f};  // Ch0~3: 直驱PWM
float Motor_Test_Target[4] = {0.0f, 0.0f, 0.0f, 0.0f};  // Ch4~7: PID跟随目标

static int8 motor_sign(float value)
{
    if (value > 0.0f) return 1;
    if (value < 0.0f) return -1;
    return 0;
}

// ==========================================
// 🔴 前馈曲线 v2: KFF线性前馈 + 两档死区补偿
// 替代原44点查表 (表为空载打点, 有载后绝对值不准)
// KFF从表中速段斜率提取, 保留四轮差异信息
// ==========================================
static float motor_ff_curve(uint8 idx, float target, float actual)
{
    float abs_target = fabsf(target);
    float abs_actual = fabsf(actual);
    int8  sign = motor_sign(target);
    uint8 is_pos = (sign >= 0);  // 正向/反向选择

    // 1. 零指令 → 零输出
    if (abs_target < MOTOR_TARGET_ZERO_THRESHOLD) {
        return 0.0f;
    }

    // 2. KFF 线性前馈: 目标越大→基础PWM越多 (永不返回0)
    float ff = Motor_KFF[idx] * abs_target;

    // 3. 死区补偿: 正反向独立, 物理分两档
    float deadzone;
    if (abs_actual < MOTOR_START_DETECT_SPEED) {
        deadzone = is_pos ? Motor_Start_PWM_Pos[idx] : Motor_Start_PWM_Neg[idx];
    } else {
        deadzone = is_pos ? Motor_Run_DZ_Pos[idx] : Motor_Run_DZ_Neg[idx];
    }

    return (float)sign * (ff + deadzone);
}

static void motor_speed_loop_reset(uint8 idx)
{
    PID_t *pid = &motor_speed_pid[idx];

    pid->Target = 0.0f;
    pid->Actual = 0.0f;
    pid->Out = 0.0f;
    pid->OutLast = 0.0f;
    pid->Error0 = 0.0f;
    pid->Error1 = 0.0f;
    pid->Error2 = 0.0f;
    pid->ErrorInt = 0.0f;

    motor_last_target_sign[idx] = 0;
    Motor_PWM_Out[idx] = 0.0f;
}

static float motor_apply_pwm_slew(uint8 idx, float pwm_target)
{
    float delta = pwm_target - Motor_PWM_Out[idx];

    if (delta > MOTOR_PWM_SLEW_STEP) {
        pwm_target = Motor_PWM_Out[idx] + MOTOR_PWM_SLEW_STEP;
    } else if (delta < -MOTOR_PWM_SLEW_STEP) {
        pwm_target = Motor_PWM_Out[idx] - MOTOR_PWM_SLEW_STEP;
    }

    Motor_PWM_Out[idx] = pwm_target;
    return pwm_target;
}

static float motor_position_speed_update(uint8 idx, float target, float actual)
{
    PID_t *pid = &motor_speed_pid[idx];
    int8 target_sign = motor_sign(target);

    if (fabsf(target) < MOTOR_TARGET_ZERO_THRESHOLD) {
        motor_speed_loop_reset(idx);
        return 0.0f;
    }

    if (target_sign != 0 &&
        motor_last_target_sign[idx] != 0 &&
        target_sign != motor_last_target_sign[idx]) {
        motor_speed_loop_reset(idx);
    }
    motor_last_target_sign[idx] = target_sign;

    pid->Target = target;
    pid->Actual = actual;

    pid->Error2 = pid->Error1;
    pid->Error1 = pid->Error0;
    pid->Error0 = target - actual;

    if (pid->Ki != 0.0f && fabsf(pid->Error0) < MOTOR_INTEGRAL_ERR_LIMIT) {
        pid->ErrorInt += pid->Error0 * MOTOR_CTRL_PERIOD_S;
        pid->ErrorInt = FLOAT_LIMIT(pid->ErrorInt, 120.0f);
    } else if (pid->Ki == 0.0f) {
        pid->ErrorInt = 0.0f;
    }

    float derivative = (pid->Error0 - pid->Error1) / MOTOR_CTRL_PERIOD_S;
    float base_pwm = motor_ff_curve(idx, target, actual);
    float raw_out = base_pwm
                  + pid->Kp * pid->Error0
                  + pid->Ki * pid->ErrorInt
                  + pid->Kd * derivative;

    raw_out = FLOAT_LIMIT(raw_out, pid->OutMax);
    raw_out = motor_apply_pwm_slew(idx, raw_out);

    pid->Out = raw_out;
    pid->OutLast = raw_out;
    return raw_out;
}

void motor_control(void)
{
    // ============ 测试模式1: 直驱PWM (无线调参Ch0~3) ============
    if (Motor_Test_Mode == 1) {
        for (uint8 i = 0; i < 4; i++) {
            motor_set_duty(Motor_Map[i], (int16)Motor_Test_PWM[i]);
        }
        return;
    }

    // ============ 正常模式 / 测试模式2: PID跟随 ============
    for (uint8 i = 0; i < 4; i++) {
        float target;
        if (Motor_Test_Mode == 2) {
            target = Motor_Test_Target[i];   // PID跟随测试: 目标来自无线Ch4~7
        } else {
            target = Target_Encoder[i];      // 正常模式: 来自上层运动控制
        }
        float actual = Filtered_Encoder[i];

        if (fabsf(target) < MOTOR_TARGET_ZERO_THRESHOLD &&
            fabsf(actual) <= MOTOR_ACTUAL_STOP_THRESHOLD) {
            motor_speed_loop_reset(i);
            motor_set_duty(Motor_Map[i], (int16)0);
            continue;
        }

        float final_out = motor_position_speed_update(i, target, actual);
        motor_set_duty(Motor_Map[i], (int16)final_out);
    }
}
