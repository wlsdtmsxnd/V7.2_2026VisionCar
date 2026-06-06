#ifndef __IMU_H__
#define __IMU_H__

#include "zf_common_headfile.h"
#include "pid.h"            // PID_t

// --- 数学与角度转换宏 ---
#define DEG2RAD(x)      ((x) * (PI / 180.0f))   // 角度转弧度
#define RAD2DEG(x)      ((x) * (180.0f / PI))   // 弧度转角度

// 暴露给外部控制环的全局变量
extern float IMU_Yaw_Angle;    // 当前绝对航向角 (-180° 到 180°)
extern float IMU_Yaw_Total;    // 累计总航向角 (无界, 内部使用)
extern float IMU_Yaw_360;      // 包装航向角 [0, 360), 供外部控制使用
extern float IMU_Gyro_Z_deg_s; // Z轴实时角速度 (°/s，用于 5ms 内环 PID)

// 暴露角速度内环 PID 结构体，方便在主程序或上位机在线调参
extern PID_t gyro_pid; 

// API 接口
void imu_gyroOffset_init(void); // 开机静止零偏校准 (开机调用1次)
void imu_reset_yaw(void);       // 清除累计误差 (发车前调用)
void imu_update(void);     // 姿态更新算法 (放在 5ms 中断里调用)

// ★ 方案一新增：角速度内环执行接口
float gyro_control(float target_w); 

#endif