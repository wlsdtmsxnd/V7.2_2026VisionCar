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

// ============ 查表前馈: 每轮独立运行曲线表 ============
// 结构: 起步kick (突破静摩擦) + 运行查表 (维持速度)
// X = 目标脉冲绝对值 (Filtered_Encoder), PWM = 维持该速度所需PWM

#define MOTOR_FF_TABLE_N  44
#define MOTOR_FF_MAX_PWM  4500.0f

static const float Motor_FF_X[4][MOTOR_FF_TABLE_N] = {
    // ---- LR 实测 ----
    {
         7,   8,   9,  10,  11,  12,  13,  14,  15,  16,
        17,  18,  19,  20,  21,  23,  25,  28,  30,  33,
        35,  38,  42,  46,  50,  55,  60,  65,  70,  75,
        80,  85,  90,  95, 100, 105, 110, 115, 130, 140,
       150, 160, 170, 180
    },

    // ---- RR 实测 ----
    {
         6,   7,   8,   9,  10,  11,  12,  13,  14,  15,
        16,  17,  18,  19,  20,  21,  22,  25,  28,  30,
        33,  35,  38,  40,  45,  50,  55,  60,  65,  70,
        75,  80,  85,  90,  95, 100, 110, 120, 130, 140,
       150, 160, 170, 180
    },

    // ---- RF 实测 ----
    {
         7,   8,   9,  10,  11,  12,  13,  14,  15,  16,
        17,  18,  19,  20,  21,  22,  25,  26,  27,  28,
        29,  30,  31,  33,  35,  38,  40,  45,  50,  55,
        60,  65,  70,  75,  85,  90, 100, 110, 120, 130,
       140, 150, 160, 170
    },

    // ---- LF 实测 ----
    {
         6,   7,   8,   9,  10,  11,  12,  13,  14,  15,
        16,  17,  18,  20,  23,  27,  30,  33,  37,  40,
        43,  48,  53,  56,  60,  64,  67,  70,  73,  76,
        79,  82,  88,  95, 100, 105, 110, 120, 130, 140,
       150, 160, 170, 180
    }
};

static const float Motor_FF_PWM[4][MOTOR_FF_TABLE_N] = {
    // ---- LR 实测 ----
    {
       386, 392, 400, 405, 412, 418, 426, 433, 438, 445,
       454, 461, 470, 478, 483, 499, 515, 542, 559, 589,
       604, 626, 663, 698, 736, 786, 834, 883, 930, 982,
      1032,1077,1127,1174,1224,1273,1320,1370,1515,1610,
      1709,1802,1902,2000
    },

    // ---- RR 实测 ----
    {
       412, 418, 423, 427, 433, 436, 446, 452, 460, 469,
       476, 482, 493, 499, 505, 512, 522, 541, 567, 584,
       610, 627, 653, 673, 724, 775, 826, 879, 930, 982,
      1033,1084,1135,1186,1239,1291,1392,1497,1600,1702,
      1806,1911,2012,2115
    },

    // ---- RF 实测 ----
    {
       406, 408, 415, 424, 430, 437, 443, 448, 454, 463,
       471, 480, 486, 492, 500, 508, 531, 541, 550, 560,
       567, 574, 582, 597, 617, 642, 660, 711, 760, 810,
       860, 907, 953,1005,1106,1150,1252,1360,1452,1557,
      1651,1756,1848,1948
    },

    // ---- LF 实测 ----
    {
       374, 376, 378, 383, 388, 394, 397, 403, 410, 415,
       422, 428, 436, 453, 472, 502, 528, 552, 584, 608,
       637, 684, 734, 762, 800, 841, 870, 895, 923, 960,
       984,1016,1076,1139,1185,1232,1278,1375,1473,1565,
      1668,1768,1864,1958
    }
};

// ============ 起步kick参数 (突破静摩擦) ============
// kick只在轮子静止且目标非零时短暂生效 (1个5ms周期)
static const float Motor_Start_Kick_Pwm[4] = {
    470.0f,  // LR: 实测起步阈值
    499.0f,  // RR: 实测起步阈值
    430.0f,  // RF: 实测起步阈值
    397.0f   // LF: 实测起步阈值
};
#define MOTOR_START_DETECT_SPEED  2.0f
#define MOTOR_START_KICK_TICKS    1
static uint8 motor_start_kick_count[4] = {0};

// ==========================================

// PID参数 — 由四轮 dPWM/dEncoder 斜率推算 (低速段7→15脉冲)
// LR: 斜率6.50  RR: 6.33  RF: 6.00  LF: 4.56
// Kp[i] = Kp_LR * 斜率[i] / 斜率[LR]
PID_t motor_speed_pid[4] = {
    // [MOTOR_LR_IDX] 左后  斜率6.50  Kp=10.0
    { .Kp = 10.0f, .Ki = 1.0f, .Kd = 0.0f, .OutMax = 8000.0f, .OutMin = -8000.0f },
    // [MOTOR_RR_IDX] 右后  斜率6.33  Kp≈10
    { .Kp = 10.0f, .Ki = 1.0f, .Kd = 0.0f, .OutMax = 8000.0f, .OutMin = -8000.0f },
    // [MOTOR_RF_IDX] 右前  斜率6.00  Kp≈9
    { .Kp = 10.0f, .Ki = 1.0f, .Kd = 0.0f, .OutMax = 8000.0f, .OutMin = -8000.0f },
    // [MOTOR_LF_IDX] 左前  斜率4.56  Kp≈7, Ki同比例缩小
    { .Kp = 10.0f, .Ki = 1.0f, .Kd = 0.0f, .OutMax = 8000.0f, .OutMin = -8000.0f }
};

static int8 motor_last_target_sign[4] = {0};
float Motor_PWM_Out[4] = {0.0f, 0.0f, 0.0f, 0.0f};   // 四轮当前PWM, 供无线示波器读取

// 电机测试模式: 无线调参
// 0=正常PID控制, 1=直驱PWM测试(Ch0~3), 2=PID跟随测试(Ch4~7目标值)
uint8  Motor_Test_Mode = 2;
float Motor_Test_PWM[4]    = {0.0f, 0.0f, 0.0f, 0.0f};  // Ch0~3: 直驱PWM
float Motor_Test_Target[4] = {0.0f, 0.0f, 0.0f, 0.0f};  // Ch4~7: PID跟随目标

static int8 motor_sign(float value)
{
    if (value > 0.0f) return 1;
    if (value < 0.0f) return -1;
    return 0;
}

// 查表线性插值: 低于最小可稳定速度返回0, 高于最大表值线性外推
static float motor_interp_ff(uint8 idx, float target_abs)
{
    if (target_abs <= Motor_FF_X[idx][0]) {
        return 0.0f;   // 低于最低可稳定速度, 不直接给PWM, 靠kick+PID
    }

    for (uint8 i = 0; i < MOTOR_FF_TABLE_N - 1; i++) {
        float x0 = Motor_FF_X[idx][i];
        float x1 = Motor_FF_X[idx][i + 1];

        if (target_abs <= x1) {
            float y0 = Motor_FF_PWM[idx][i];
            float y1 = Motor_FF_PWM[idx][i + 1];
            float t = (target_abs - x0) / (x1 - x0);
            return y0 + t * (y1 - y0);
        }
    }

    // 大于最大表值: 尾段线性外推
    {
        uint8 n = MOTOR_FF_TABLE_N;
        float x0 = Motor_FF_X[idx][n - 2];
        float x1 = Motor_FF_X[idx][n - 1];
        float y0 = Motor_FF_PWM[idx][n - 2];
        float y1 = Motor_FF_PWM[idx][n - 1];

        float slope = (y1 - y0) / (x1 - x0);
        float y = y1 + (target_abs - x1) * slope;

        if (y > MOTOR_FF_MAX_PWM) y = MOTOR_FF_MAX_PWM;
        return y;
    }
}

// 前馈曲线: 起步kick + 运行查表
static float motor_ff_curve(uint8 idx, float target, float actual)
{
    float abs_target = fabsf(target);
    float abs_actual = fabsf(actual);
    int8 sign = motor_sign(target);

    if (abs_target < MOTOR_TARGET_ZERO_THRESHOLD) {
        motor_start_kick_count[idx] = 0;
        return 0.0f;
    }

    // 静止起步: 短暂kick突破静摩擦
    if (abs_actual < MOTOR_START_DETECT_SPEED &&
        motor_start_kick_count[idx] < MOTOR_START_KICK_TICKS) {
        motor_start_kick_count[idx]++;
        return (float)sign * Motor_Start_Kick_Pwm[idx];
    }

    // 运行: 查表插值
    return (float)sign * motor_interp_ff(idx, abs_target);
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
    motor_start_kick_count[idx] = 0;   // 清kick计数, 下次起步重新kick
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
