#include "zf_common_headfile.h"
#include "pid.h"

// ==========================================
// PID 控制算法模块
// 提供两种 PID 实现：
// 1. 增量式 PID — 用于电机速度内环 (高频 5ms)
// 2. 位置式 PID — 用于角度/位置外环 (低频 20ms)
//    位置式加入了抗积分饱和 (Anti-Windup)
// ==========================================

// ==========================================
// 函数名称：incremental_pid_update
// 函数功能：增量式 PID 更新 (适用于速度环)
//           输出增量叠加到上一输出值
//           天然抗积分饱和，输出平滑
// ==========================================
void incremental_pid_update(PID_t *p)
{
    // 保存误差历史
    p->Error2 = p->Error1;    // 上上次误差
    p->Error1 = p->Error0;    // 上次误差

    // 计算当前误差
    p->Error0 = p->Target - p->Actual;

    // 计算控制量增量
    // deltaOut = Kp*(e0-e1) + Ki*e0 + Kd*(e0-2*e1+e2)
    float deltaOut = p->Kp * (p->Error0 - p->Error1)
                   + p->Ki * p->Error0
                   + p->Kd * (p->Error0 - 2 * p->Error1 + p->Error2);

    // 叠加增量到上一输出
    p->Out = p->OutLast + deltaOut;

    // 输出限幅
    if (p->Out > p->OutMax) {p->Out = p->OutMax;}
    if (p->Out < p->OutMin) {p->Out = p->OutMin;}

    // 保存本次输出供下次使用
    p->OutLast = p->Out;
}


// ==========================================
// 函数名称：position_pid_update
// 函数功能：位置式 PID 更新 (适用于角度/位置外环)
//           直接计算绝对控制量
//           包含抗积分饱和 (Anti-Windup)：
//           当积分累积超过输出限幅时冻结积分
// ==========================================
void position_pid_update(PID_t *p)
{
    // 保存上一次误差
    p->Error1 = p->Error0;

    // 计算当前误差
    p->Error0 = p->Target - p->Actual;

    // 累积积分项 + 抗积分饱和
    if (p->Ki != 0)
    {
        p->ErrorInt += p->Error0;

        // 动态积分限幅：限制积分贡献不超过总输出限幅
        // 防止撞墙/堵转后积分疯涨 (windup)
        float max_int = p->OutMax / p->Ki;
        if (p->ErrorInt > max_int) { p->ErrorInt = max_int; }
        if (p->ErrorInt < -max_int) { p->ErrorInt = -max_int; }
    }
    else
    {
        p->ErrorInt = 0;
    }

    // 完整控制量 = P + I + D
    p->Out = p->Kp * p->Error0             // 比例项：快速响应当前误差
           + p->Ki * p->ErrorInt           // 积分项：消除稳态误差
           + p->Kd * (p->Error0 - p->Error1); // 微分项：抑制超调与振荡

    // 输出限幅
    if (p->Out > p->OutMax) {p->Out = p->OutMax;}
    if (p->Out < p->OutMin) {p->Out = p->OutMin;}
}
