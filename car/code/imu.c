#include "zf_common_headfile.h"
#include "imu.h"
#include "pid.h"
#include "function.h"

#define IMU_CTRL_PERIOD   0.005f  // IMU 解算周期 5ms (200Hz)
#define GYRO_LSB_2000_INV 0.06097561f  // 1.0f / 16.4f (优化浮点除法)
#define ACC_LSB_8G_INV    0.00024414f  // 1.0f / 4096.0f (优化浮点除法)
#define LPF_ALPHA         0.3f    // 加速度计低通滤波系数

// 陀螺仪 Z 轴比例因子补偿 (360 / 357.85 ≈ 1.0060)
#define GYRO_Z_SCALE      1.0035f 

// =========================================================
// 基础参数配置与 PID 实例化
// =========================================================
// 基准 Kp 设为较小值，防日常行驶中的轻微震动
float ahrs_Kp_base = 0.15f;     
float ahrs_Ki_base = 0.001f;   

float GyroOffset_X = 0, GyroOffset_Y = 0, GyroOffset_Z = 0;

float IMU_Yaw_Angle = 0.0f;      // +-180 内绝对角度
float IMU_Yaw_Total = 0.0f;      // 累计航向角 (无界, 内部使用)
float IMU_Yaw_360  = 0.0f;       // 包装航向角 [0, 360), 供外部控制使用
float IMU_Gyro_Z_deg_s = 0.0f;   // 瞬时角速度

static float q0 = 1.0f, q1 = 0.0f, q2 = 0.0f, q3 = 0.0f; 
static float ex_int = 0.0f, ey_int = 0.0f, ez_int = 0.0f; 
static float acc_filt_x = 0, acc_filt_y = 0, acc_filt_z = 0;
static float yaw_old = 0.0f;

// =========================================================
// 1. 陀螺仪开机校准 
// =========================================================
void imu_gyroOffset_init(void) {
    long sum_x = 0, sum_y = 0, sum_z = 0;
    for (uint16_t i = 0; i < 1000; i++) {
        imu660ra_get_gyro();
        sum_x += imu660ra_gyro_x;
        sum_y += imu660ra_gyro_y;
        sum_z += imu660ra_gyro_z;
        system_delay_ms(2); 
    }
    GyroOffset_X = (float)sum_x / 1000.0f;
    GyroOffset_Y = (float)sum_y / 1000.0f;
    GyroOffset_Z = (float)sum_z / 1000.0f;
}

// 供 50ms 状态机使用的接口：清除累计误差
void imu_reset_yaw(void) {
    IMU_Yaw_Total = 0.0f;
    IMU_Yaw_360 = 0.0f; // 确保同步清零
}

// =========================================================
// 3. 5ms 极速姿态解算 
// =========================================================
void imu_update(void) {
    imu660ra_get_gyro();
    imu660ra_get_acc();

    // 1. 读取并转换为物理单位 (乘法指令替代耗时除法指令)
    float acc_raw_x = (float)imu660ra_acc_x * ACC_LSB_8G_INV;
    float acc_raw_y = (float)imu660ra_acc_y * ACC_LSB_8G_INV;
    float acc_raw_z = (float)imu660ra_acc_z * ACC_LSB_8G_INV;

    acc_filt_x = (acc_raw_x * LPF_ALPHA) + acc_filt_x * (1.0f - LPF_ALPHA);
    acc_filt_y = (acc_raw_y * LPF_ALPHA) + acc_filt_y * (1.0f - LPF_ALPHA);
    acc_filt_z = (acc_raw_z * LPF_ALPHA) + acc_filt_z * (1.0f - LPF_ALPHA);

    // 应用比例因子补偿
    float gyro_z_raw = (((float)imu660ra_gyro_z - GyroOffset_Z) * GYRO_LSB_2000_INV) * GYRO_Z_SCALE;
    
    // 陀螺仪 Z 轴极小底噪死区
    if(fabsf(gyro_z_raw) < 0.15f) {
        gyro_z_raw = 0.0f; 
    }
    IMU_Gyro_Z_deg_s = gyro_z_raw;

    // 动态加速度拒绝
    float acc_mag_sq = acc_filt_x * acc_filt_x + acc_filt_y * acc_filt_y + acc_filt_z * acc_filt_z;
    
    float current_Kp = ahrs_Kp_base;
    float current_Ki = ahrs_Ki_base;

    if(acc_mag_sq < 0.8f || acc_mag_sq > 1.2f) {
        current_Kp = 0.0f; 
        current_Ki = 0.0f;
        // 斩断积分拖尾
        ex_int = 0.0f; 
        ey_int = 0.0f; 
        ez_int = 0.0f; 
    }

    float gx = DEG2RAD(((float)imu660ra_gyro_x - GyroOffset_X) * GYRO_LSB_2000_INV);
    float gy = DEG2RAD(((float)imu660ra_gyro_y - GyroOffset_Y) * GYRO_LSB_2000_INV);
    float gz = DEG2RAD(IMU_Gyro_Z_deg_s); 

    float ax = acc_filt_x, ay = acc_filt_y, az = acc_filt_z;
    
    if((ax == 0.0f) && (ay == 0.0f) && (az == 0.0f)) return;

    float norm = invSqrt(ax * ax + ay * ay + az * az);
    ax *= norm; ay *= norm; az *= norm;

    float vx = 2.0f * (q1 * q3 - q0 * q2);
    float vy = 2.0f * (q0 * q1 + q2 * q3);
    float vz = q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3;

    float ex = ay * vz - az * vy;
    float ey = az * vx - ax * vz;
    float ez = ax * vy - ay * vx;

    ex_int += ex * current_Ki * IMU_CTRL_PERIOD;
    ey_int += ey * current_Ki * IMU_CTRL_PERIOD;
    ez_int += ez * current_Ki * IMU_CTRL_PERIOD;

    gx += current_Kp * ex + ex_int;
    gy += current_Kp * ey + ey_int;
    gz += current_Kp * ez + ez_int;

    float halfT = 0.5f * IMU_CTRL_PERIOD;
    float q0_tmp = q0 + (-q1 * gx - q2 * gy - q3 * gz) * halfT;
    float q1_tmp = q1 + ( q0 * gx + q2 * gz - q3 * gy) * halfT;
    float q2_tmp = q2 + ( q0 * gy - q1 * gz + q3 * gx) * halfT;
    float q3_tmp = q3 + ( q0 * gz + q1 * gy - q2 * gx) * halfT;

    norm = invSqrt(q0_tmp * q0_tmp + q1_tmp * q1_tmp + q2_tmp * q2_tmp + q3_tmp * q3_tmp);
    q0 = q0_tmp * norm; q1 = q1_tmp * norm; q2 = q2_tmp * norm; q3 = q3_tmp * norm;

    IMU_Yaw_Angle = atan2(2.0f * q1 * q2 + 2.0f * q0 * q3, -2.0f * q2 * q2 - 2.0f * q3 * q3 + 1.0f) * 180.0f / PI;

    float delta = IMU_Yaw_Angle - yaw_old;
    if (delta < -180.0f) delta += 360.0f;
    else if (delta > 180.0f) delta -= 360.0f;
    
    IMU_Yaw_Total += delta;
    yaw_old = IMU_Yaw_Angle;

    // 极速增量包装到 [0, 360)，替代耗时的 fmodf 函数
    IMU_Yaw_360 += delta;
    if (IMU_Yaw_360 >= 360.0f) {
        IMU_Yaw_360 -= 360.0f;
    } else if (IMU_Yaw_360 < 0.0f) {
        IMU_Yaw_360 += 360.0f;
    }
}

// =========================================================
// 角速度内环 PID (退化为纯 P 架构)
// =========================================================
PID_t gyro_pid = {
    .Kp = 0.5f,    // 仅保留 Kp 提供基础修正，具体值可基于 0.5 上下微调
    .Ki = 0.0f,    // 必须为 0，防止极小指令下与底层死区前馈发生冲突引起嗡声
    .Kd = 0.0f,    // 必须为 0，防止 5ms 周期下放大高频底噪
    .OutMax = 450.0f, 
    .OutMin = -450.0f
};

// =========================================================
// =========================================================
float gyro_control(float target_w)
{
    // 死区修正：略微扩大死区，避免底盘微震。
    // 因为底层具备大数值动静摩擦补偿，极小的速度差极易引发抽动。
    if(fabsf(target_w - IMU_Gyro_Z_deg_s) < 1.0f) {
        gyro_pid.Target = IMU_Gyro_Z_deg_s;
    } else {
        gyro_pid.Target = target_w;
    }

    // 传入当前真实角速度反馈
    gyro_pid.Actual = IMU_Gyro_Z_deg_s;

    // 更新 PID（纯 P 控制下，只需维持计算时间轴即可）
    position_pid_update(&gyro_pid);

    // 🔴 前馈 (Feedforward): 外环规划的目标速度直接成为基础输出, 内环仅做误差补偿
    // 没有前馈时, 纯P内环是对外环指令的衰减器, 车体永远达不到外环规划速度
    float final_out = target_w + gyro_pid.Out;

    // 🔴 小输出彻底冻结: 当上层不再请求旋转 (target_w < 2°/s),
    // 且实际物理角速度已掉入 18°/s 的底层死区以内时,
    // 强制切断内环输出, 把刹车交给物理地面摩擦。
    // 避免 P 控制产生微小反向扭矩与底层静摩擦补偿打架 (嗡嗡声)。
    if (fabsf(target_w) < 2.0f && fabsf(IMU_Gyro_Z_deg_s) < 18.0f) {
        gyro_pid.ErrorInt = 0.0f;
        gyro_pid.Out = 0.0f;
        return 0.0f;
    }

    return final_out;
}