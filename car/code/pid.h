#ifndef __PID_H
#define __PID_H

// ==========================================
// PID 控制器结构体
// 同时支持增量式和位置式 PID
// ==========================================
typedef struct {
    float Target;       // 目标值 (期望值)
    float Actual;       // 实际值 (反馈值)
    float Out;          // 输出值 (控制量)

    float OutLast;      // 上次输出值 (增量式 PID 专用)

    // ---- PID 三参数 ----
    float Kp;           // 比例系数
    float Ki;           // 积分系数
    float Kd;           // 微分系数

    // ---- 误差历史 ----
    float Error0;       // 当前误差
    float Error1;       // 上次误差
    float Error2;       // 上上次误差 (增量式 PID 专用)

    float ErrorInt;     // 积分项累积误差 (位置式 PID 专用)

    // ---- 输出限幅 ----
    float OutMax;       // 输出上限
    float OutMin;       // 输出下限
} PID_t;

// ==========================================
// PID API 接口
// ==========================================

// 增量式 PID 更新 (速度环，高频 5ms)
void incremental_pid_update(PID_t *p);

// 位置式 PID 更新 (角度/位置环，低频 20ms)
// 含抗积分饱和 (Anti-Windup)
void position_pid_update(PID_t *p);

#endif
