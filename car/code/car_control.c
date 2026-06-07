#include "zf_common_headfile.h"
#include "car_control.h"
#include "art_uart.h"
#include "pid.h"
#include "imu.h"
#include "encoder.h"
#include "motor_control.h"

// ---- 运动学常数 ----
#define K_PARAM          0.192f      // 麦克纳姆轮运动学参数 (宏, 内部使用)
#define PULSE_PER_METER  3025.58f    // 每米对应编码器脉冲数 (宏, 内部使用)

// ---- 控制周期 ----
#define CTRL_PERIOD_5MS    0.005f                                // 5ms 控制周期
#define CTRL_PERIOD_20MS    0.02f
#define POSITION_TOLERANCE    0.012f //到位容差
#define SPEED_ERR_THRESHOLD   10.0f    // 轮速误差阈值 (脉冲, 调试2~5)
#define ODOM_EFFICIENCY_X    0.95f    // 里程计效率补偿 X (横移)----//实测远了就改大
#define ODOM_EFFICIENCY_Y    0.98f    // 里程计效率补偿 Y (纵移)

// ---- 视觉快照融合参数 ----
#define VISION_COOLDOWN_MAX  5   // 快照间隔: 两次快照之间至少5个路点

// ---- 四个轮子的目标编码器值 ----
float Target_Encoder[4] = {0};

// ---- 麦克纳姆轮分解速度 ----
float V_Fl_Move, V_Fr_Move, V_Rl_Move, V_Rr_Move;

// ---- 车身坐标系目标速度与角速度 ----
// Target_V_X/Y = 车身系速度 (X=横移, Y=纵移), 直接用于麦轮运动学分解
float Target_V_X = 0.0f;
float Target_V_Y = 0.0f;
float Target_W = 0.0f;

// ---- 锁定航向角 (自旋到位后锁定的目标角度) ----
float Lock_Yaw_Angle = 0.0f;

// ---- 段起点、编码器相对位移 ----
float Segment_Start_X = 0.0f;
float Segment_Start_Y = 0.0f;

float Encoder_Pos_X = 0.0f;		//编码器积分出来的全局坐标
float Encoder_Pos_Y = 0.0f;

// ---- 初始位姿 (car_pose_init 使用) ----
float Car_Start_X   = 0.5f;             // 初始 X 坐标 (m)
float Car_Start_Y   = 1.1f;             // 初始 Y 坐标 (m)
float Car_Start_Yaw = 270.0f;           // 初始偏航角 (度)

// ---- 实时位置 ----
float Active_Pos_X = 0.0f;
float Active_Pos_Y = 0.0f;

// ---- 全局速度 ----
float Global_Vel_X = 0.0f;
float Global_Vel_Y = 0.0f;

// ---- 目标位置 ----
float Target_Pos_X = 0.0f, Target_Pos_Y = 0.0f;

// ---- 编码器锁位目标 ----
float Encoder_Lock_Pos_X = 0.0f;
float Encoder_Lock_Pos_Y = 0.0f;

// ---- 运动控制参数 ----
float Max_Vel_X   = 0.4f;               // X 轴最大速度 (m/s)
float Max_Acc_X   = 1.2f;               // X 轴最大加速度 (m/s²) — 无线调参用, move_position 走LUT
float Max_Dec_X   = 0.5f;               // X 轴最大减速度 (m/s²)
float Near_Kp_X   = 0.8f;               // X 轴逼近比例增益 — 无线调参用, move_position 走LUT

float Max_Vel_Y   = 0.3f;               // Y 轴最大速度 (m/s)
float Max_Acc_Y   = 0.5f;               // Y 轴最大加速度 (m/s²) — 无线调参用, move_position 走LUT
float Max_Dec_Y   = 0.5f;               // Y 轴最大减速度 (m/s²)
float Near_Kp_Y   = 0.8f;               // Y 轴逼近比例增益 — 无线调参用, move_position 走LUT

float Cross_Coupling_Gain = 0;//0.154f;       // 横移启动交叉耦合补偿 (加速段)----//实测车身x+方向移动，会y-偏移

// ---- 分段调参: 按网格步数查表 (0=默认, 1~5=走1~5格) ----
typedef struct {
    float max_vel;     // 最大速度 (m/s)
    float max_acc;     // 最大加速度 (m/s²)
    float max_dec;     // 最大减速度 (m/s²)
    float near_kp;     // P增益: V_cmd = kp*err, 与刹车曲线sqrt(2*a*err)取min
    float min_vel;     // 最低速度地板 (m/s): 防止末端龟速爬行, 刹车曲线下限
    float predict_dt;  // 机械延迟预判时间 (s)
} Grid_Step_Param_t;

Grid_Step_Param_t Step_Param_X[6] = {
    // max_vel, max_acc, max_dec, near_kp, min_vel, predict_dt
    {0.40f, 2.0f, 2.0f, 0.5f, 0.00f, 0.10f}, // [0] 默认 (steps=0: 无该轴移动, 但参数不可为0!)
    {0.40f, 3.8f, 1.7f, 1.0f, 0.10f, 0.00f}, // [1] 走1格 (短距→低速防超调)
    {0.40f, 3.2f, 1.5f, 1.5f, 0.10f, 0.10f}, // [2]
    {0.40f, 3.2f, 1.5f, 1.5f, 0.10f, 0.10f}, // [3]
    {0.40f, 3.2f, 1.5f, 1.5f, 0.10f, 0.10f}, // [4]
    {0.40f, 3.2f, 1.5f, 1.5f, 0.10f, 0.12f}  // [5] 走5格及以上 (长距→高速)
};

Grid_Step_Param_t Step_Param_Y[6] = {
    // max_vel, max_acc, max_dec, near_kp, min_vel, predict_dt
    {0.40f, 2.0f, 2.0f, 0.3f, 0.00f, 0.00f}, // [0] 默认 (steps=0: 无该轴移动, 但参数不可为0!)
    {0.40f, 2.5f, 2.5f, 4.0f, 0.06f, 0.00f}, // [1] 走1格
    {0.80f, 1.4f, 1.4f, 5.1f, 0.06f, 0.15f}, // [2]
    {0.50f, 2.0f, 2.5f, 4.0f, 0.06f, 0.10f}, // [3]
    {1.20f, 2.0f, 2.0f, 1.1f, 0.06f, 0.10f}, // [4]
    {0.80f, 1.4f, 0.5f, 1.3f, 0.06f, 0.10f}  // [5] 走5格及以上
};

// ---- 外部变量声明 ----
extern uint8 Run;
extern volatile uint32 System_Run_Ms;
extern float IMU_Yaw_360;
extern float IMU_Yaw_Total;             // car_pose_init 需同时初始化累加器
extern float Filtered_Encoder[4];
extern volatile uint8 beep_trigger;
extern volatile uint8 beep_count;             // 多声蜂鸣计数

// ---- 状态标志 ----
uint8 move_finish_flag = 1;           // 平移完成标志
uint8 rotate_finish_flag = 1;         // 旋转完成标志
float Rotation_Angle = 0.0f;          // 目标旋转角度

uint8 angle_ring_mode = 0;        // 0：锁yaw角度环   1：自转角度环
uint8 position_ring_mode = 0;     // 0：锁定位置环    1：移动位置环

uint8 action_state = 0;           // 路点状态机状态号 (0~4)
uint8 Nav_Curr_Waypoint = 0;      // 当前路点索引

// ---- 视觉快照融合状态 ----
uint8 Vision_Trim_Enable = 1;       // 视觉快照使能 (KEY_2切换, 默认开启)
uint8 vision_snapshot_cooldown = 0; // 快照冷却计数 (>0=冷却中, 0=允许快照)
uint8 vision_snapshot_count = 0;    // 快照生效次数 (调试用)

// ==========================================
// 函数名称：xy_speed_to_encoder
// 函数功能：将车身坐标系目标速度 (X, Y) 分解为四个麦克纳姆轮的期望速度
//           Target_V_X/Y 已是车身系速度，无需全局→局部旋转
//           按麦克纳姆轮逆运动学直接分配
// ==========================================
volatile uint8 car_flow_state = 0;
volatile uint8 car_error_code = 0;

void xy_speed_to_encoder(float Target_V_X, float Target_V_Y) {
    // 麦克纳姆轮逆运动学分配 (车身系速度 → 四轮速度)
    V_Fl_Move = Target_V_Y + Target_V_X;   // 左前 = Vy + Vx
    V_Fr_Move = Target_V_Y - Target_V_X;   // 右前 = Vy - Vx
    V_Rl_Move = Target_V_Y - Target_V_X;   // 左后 = Vy - Vx
    V_Rr_Move = Target_V_Y + Target_V_X;   // 右后 = Vy + Vx
}

// ==========================================
// 函数名称：w_speed_to_encoder
// 函数功能：将目标角速度叠加到四轮速度，并转为编码器脉冲目标值
//           自旋运动学：V_FL -= W*K, V_FR += W*K
//                       V_RL -= W*K, V_RR += W*K
// ==========================================
void w_speed_to_encoder(float Target_W) {
    // 将角速度叠加到四轮 (麦克纳姆轮自旋运动学)
    float V_Fl = V_Fl_Move - Target_W * K_PARAM;
    float V_Fr = V_Fr_Move + Target_W * K_PARAM;
    float V_Rl = V_Rl_Move - Target_W * K_PARAM;
    float V_Rr = V_Rr_Move + Target_W * K_PARAM;

    // 轮速 → 20ms 内的编码器脉冲目标值
    Target_Encoder[0] = V_Rl * PULSE_PER_METER * MAP_PERIOD_20MS;
    Target_Encoder[1] = V_Rr * PULSE_PER_METER * MAP_PERIOD_20MS;
    Target_Encoder[2] = V_Fr * PULSE_PER_METER * MAP_PERIOD_20MS;
    Target_Encoder[3] = V_Fl * PULSE_PER_METER * MAP_PERIOD_20MS;
}


// ==========================================
// ==========================================
// 函数名称：angle_diff
// 函数功能：计算两个 [0,360) 角度之间的最短距离
//           解决跨 0°/360° 边界时直接减法的错误
//           例如 angle_diff(350, 10) = -20 (非 340)
// 返回参数：最短角距离 ∈ [-180, 180]
// ==========================================
static float angle_diff(float target, float actual) {
    float diff = fmodf(target - actual, 360.0f);
    if (diff > 180.0f) diff -= 360.0f;
    else if (diff < -180.0f) diff += 360.0f;
    return diff;
}

// ==========================================
// 函数名称：lock_yaw_pid_update
// 函数功能：航向锁定 PID 控制器
//           持续修正 IMU 航向角到 Lock_Yaw_Angle
//           误差在容差内立即冻结输出 (单周期判定)
// 调用周期：每 20ms
// ==========================================
PID_t Angle_Pid = { 
	.Kp = 3.2f, 
	.Ki = 0.0f, 
	.Kd = 0.0f, 
	.OutMax = 40.0f, 
	.OutMin = -40.0f 
};
void lock_yaw_pid_update(void) {
    // 计算最短角距离 (解决 [0,360) 跨边界问题)
    float yaw_error = angle_diff(Lock_Yaw_Angle, IMU_Yaw_360);
    Angle_Pid.Target = 0.0f;
    Angle_Pid.Actual = -yaw_error;

    position_pid_update(&Angle_Pid);

    Angle_Pid.Ki = 0.0f;  // 保持纯P (正常导航不需要积分, 避免windup)

    // 误差在容差内 → 立即冻结 PID 输出 (单周期判定, 无需累积去抖)
    if(fabsf(yaw_error) < ANGLE_TOLERANCE) {
        Angle_Pid.Out = 0.0f;
    }
}


// ==========================================
// 函数名称：self_rotation_pid_update
// 函数功能：自旋 PID 控制器 (用于原地旋转)
//           达到目标角度后自动切回航向锁定模式
// ==========================================
PID_t Rotation_Pid = { 
	.Kp = 7.6f, 
	.Ki = 0.0f, 
	.Kd = 0.35f, 
	.OutMax = 220.0f, 
	.OutMin = -220.0f 
};

void self_rotation_pid_update(float Rotation_Angle) 
{
    // 计算最短角距离 (解决 [0,360) 跨边界问题)
    float yaw_error = angle_diff(Rotation_Angle, IMU_Yaw_360);
    Rotation_Pid.Target = 0.0f;
    Rotation_Pid.Actual = -yaw_error;
    position_pid_update(&Rotation_Pid);

    if(fabsf(yaw_error) < ROTATE_FINISH_ERR) {
        rotate_finish_flag = 1;                    // 标记旋转完成 (段间切换信号)
        Lock_Yaw_Angle = Rotation_Angle;           // 锁定当前角度
        angle_ring_mode = 0;                       // 退出角度环，切回锁定模式
    }
}

// ==========================================
// 函数名称：encoder_to_speed
// 函数功能：将编码器脉冲转为全局速度并积分相对位移
//           利用麦克纳姆轮运动学分解出车身速度
//           🔴 变换点①: 车身速度→全局速度 (IMU航向角旋转, 积分全局位移)
//           车身系效率补偿 (ODOM_EFFICIENCY_X/Y 宏, X/Y 独立) 在旋转前完成
// 调用周期：每 20ms
// ==========================================
void encoder_to_speed(void) {
    // 1. 将四个轮子的脉冲转换为轮速 (m/s)
    float V_Rl = (Filtered_Encoder[0] / PULSE_PER_METER) / MAP_PERIOD_20MS;
    float V_Rr = (Filtered_Encoder[1] / PULSE_PER_METER) / MAP_PERIOD_20MS;
    float V_Fr = (Filtered_Encoder[2] / PULSE_PER_METER) / MAP_PERIOD_20MS;
    float V_Fl = (Filtered_Encoder[3] / PULSE_PER_METER) / MAP_PERIOD_20MS;

    // 2. 麦克纳姆轮运动学 → 局部坐标系速度
    float Actual_Local_Vy = (V_Fl + V_Fr + V_Rl + V_Rr) / 4.0f;  // 局部 Y 速度
    float Actual_Local_Vx = (V_Fl - V_Fr - V_Rl + V_Rr) / 4.0f;  // 局部 X 速度

    // 3. 效率补偿 (ODOM_EFFICIENCY_X/Y 宏, X/Y 独立)
    Actual_Local_Vy *= ODOM_EFFICIENCY_Y;
    Actual_Local_Vx *= ODOM_EFFICIENCY_X;

    // 4. 局部→全局坐标系旋转 (CCW=正, M=[[cos,sin],[sin,-cos]])
    float Yaw_Rad = -IMU_Yaw_360 * (3.14159265f / 180.0f);
    Global_Vel_X =  Actual_Local_Vx * cosf(Yaw_Rad) + Actual_Local_Vy * sinf(Yaw_Rad);
    Global_Vel_Y =  Actual_Local_Vx * sinf(Yaw_Rad) - Actual_Local_Vy * cosf(Yaw_Rad);

    // 5. 积分相对位移
    Encoder_Pos_X += Global_Vel_X * CTRL_PERIOD_20MS;
    Encoder_Pos_Y += Global_Vel_Y * CTRL_PERIOD_20MS;
}


// =======================================================================
// 静态锁位PID（X/Y独立参数）
// =======================================================================
PID_t Lock_Pos_X_Pid = {
    .Kp = 1.45f, .Ki = 0.000001f, .Kd = 0.006f,
    .OutMax = 0.5f, .OutMin = -0.5f
};
PID_t Lock_Pos_Y_Pid = {
    .Kp = 1.50f, .Ki = 0.000001f, .Kd = 0.008f,
    .OutMax = 0.5f, .OutMin = -0.5f
};

void encoder_lock_position(void) {
    // ---- 1. 全局位置误差 (全局惯性系 → 编码器里程计为参考) ----
    float Err_X_Global = Encoder_Lock_Pos_X - Active_Pos_X;  // 全局X误差 (场地横向)
    float Err_Y_Global = Encoder_Lock_Pos_Y - Active_Pos_Y;  // 全局Y误差 (场地纵向)

    // ---- 2. 坐标旋转: 全局误差 → 车身系误差 (CCW=正, M=[[cos,sin],[sin,-cos]]) ----
    float Yaw_Rad = -IMU_Yaw_360 * (3.14159265f / 180.0f);
    float cos_y = cosf(Yaw_Rad), sin_y = sinf(Yaw_Rad);
    float Err_X_Local = Err_X_Global * cos_y + Err_Y_Global * sin_y;  // 车身X误差 (横向)
    float Err_Y_Local = Err_X_Global * sin_y - Err_Y_Global * cos_y;  // 车身Y误差 (纵向)

    float Out_V_X_Local = 0.0f, Out_V_Y_Local = 0.0f;

    // ---- 4. 车身Y轴 PID (纵向) — 死区+积分清零 ----
    if(fabsf(Err_Y_Local) < POSITION_TOLERANCE)		
	{
        Out_V_Y_Local = 0.0f; 
		Lock_Pos_Y_Pid.ErrorInt = 0.0f;
    } 
	else 
	{
        Lock_Pos_Y_Pid.Target = 0; 
		Lock_Pos_Y_Pid.Actual = -Err_Y_Local;
        position_pid_update(&Lock_Pos_Y_Pid); 
		Out_V_Y_Local = Lock_Pos_Y_Pid.Out;
    }

    // ---- 5. 车身X轴 PID (横向) — 死区+积分清零 ----
    if(fabsf(Err_X_Local) < POSITION_TOLERANCE) 
	{
        Out_V_X_Local = 0.0f; 
		Lock_Pos_X_Pid.ErrorInt = 0.0f;
    } 
	else 
	{
        Lock_Pos_X_Pid.Target = 0; 
		Lock_Pos_X_Pid.Actual = -Err_X_Local;
        position_pid_update(&Lock_Pos_X_Pid); 
		Out_V_X_Local = Lock_Pos_X_Pid.Out;
    }

    // ---- 7. 车身速度直接输出 (Target_V_X/Y 语义为车身系, 下游 xy_speed_to_encoder 直接使用) ----
    Target_V_X = Out_V_X_Local;   // 车身X速度 (横移)
    Target_V_Y = Out_V_Y_Local;   // 车身Y速度 (纵移)

}


// =======================================================================
// 🔴🔴🔴 视觉快照矫正 — 定期覆盖编码器基点 🔴🔴🔴
// =======================================================================

// ==========================================
// 函数名称：vision_snapshot_correct
// 函数功能：视觉快照矫正 — 用视觉绝对坐标覆盖编码器累计值
//           消除编码器长距离累积漂移
//           无PID，无车体移动，仅数据覆盖
// 调用时机：路点完全完成后，冷却计数归零时 (每 N 路点一次)
// 说明：car_pose_init 已覆盖 Segment_Start/Active_Pos/Encoder_Pos/
//       Target_Pos/Encoder_Lock_Pos。下一个 move_to_position()
//       会以矫正后的 Active_Pos 为新段起点，矫正自然继承。
// ==========================================
static void vision_snapshot_correct(void) {
    if (Vision_Last_Update_Time == 0) return;

    float vis_x, vis_y;
    map_px_to_meter(Vision_Pos_X, Vision_Pos_Y, &vis_x, &vis_y);
    car_pose_init(vis_x, vis_y, IMU_Yaw_360);

    vision_snapshot_cooldown = VISION_COOLDOWN_MAX;
    vision_snapshot_count++;
}


// =======================================================================
// 动态位置控制（坐标点到点移动，带轨迹规划）
// =======================================================================
void move_position(void)
{
    // ---- 🔴 变换②: 全局位置误差 → 车身系误差 (PID 输入) ----
    float Yaw_Rad = -IMU_Yaw_360 * (3.14159265f / 180.0f);
    float cos_y = cosf(Yaw_Rad), sin_y = sinf(Yaw_Rad);

    // ---- 单轴移动距离 → 查表取参数 (车身系, 0.2m步距离散) ----
    float seg_dx = Target_Pos_X - Segment_Start_X;
    float seg_dy = Target_Pos_Y - Segment_Start_Y;
    float body_dx = seg_dx * cos_y + seg_dy * sin_y;  // 车身X移动距离
    float body_dy = seg_dx * sin_y - seg_dy * cos_y;  // 车身Y移动距离
    uint8 steps_x = (uint8)(fabsf(body_dx) / 0.2f); if (steps_x > 5) steps_x = 5;
    uint8 steps_y = (uint8)(fabsf(body_dy) / 0.2f); if (steps_y > 5) steps_y = 5;
    Grid_Step_Param_t *px = &Step_Param_X[steps_x];
    Grid_Step_Param_t *py = &Step_Param_Y[steps_y];

    // 前馈预测补偿 (全局系)
    float Sim_Pos_X = Active_Pos_X + Global_Vel_X * px->predict_dt;
    float Sim_Pos_Y = Active_Pos_Y + Global_Vel_Y * py->predict_dt;

    float Err_X_Global = Target_Pos_X - Sim_Pos_X;
    float Err_Y_Global = Target_Pos_Y - Sim_Pos_Y;
    float Real_Err_X_Global = Target_Pos_X - Active_Pos_X;
    float Real_Err_Y_Global = Target_Pos_Y - Active_Pos_Y;

    // 全局误差 → 车身误差 (CCW=正, M=[[cos,sin],[sin,-cos]])
    float Err_X = Err_X_Global * cos_y + Err_Y_Global * sin_y;  // 车身X误差 (横向)
    float Err_Y = Err_X_Global * sin_y - Err_Y_Global * cos_y;  // 车身Y误差 (纵向)
    float Real_Err_X = Real_Err_X_Global * cos_y + Real_Err_Y_Global * sin_y;
    float Real_Err_Y = Real_Err_X_Global * sin_y - Real_Err_Y_Global * cos_y;

    // ---- 加速度/减速度限幅 (车身系, 查表, 非对称加减速) ----
    float Max_Acc_Dv_X = px->max_acc * CTRL_PERIOD_20MS;
    float Max_Dec_Dv_X = px->max_dec * CTRL_PERIOD_20MS;
    float Max_Acc_Dv_Y = py->max_acc * CTRL_PERIOD_20MS;
    float Max_Dec_Dv_Y = py->max_dec * CTRL_PERIOD_20MS;

    // ================== X轴速度规划 (车身系, 查表) ==================
    float Cmd_V_X = 0.0f;
    float Abs_Err_X = fabsf(Err_X);
    if (Abs_Err_X > GRID_TOLERANCE)
    {
        float P_Vel = px->near_kp * Abs_Err_X;
        float Sqrt_Vel = sqrtf(2.0f * px->max_dec * Abs_Err_X);  // 刹车曲线用 max_dec
        Cmd_V_X = (P_Vel < Sqrt_Vel) ? P_Vel : Sqrt_Vel;

        if (Cmd_V_X > px->max_vel) Cmd_V_X = px->max_vel;
        if (Cmd_V_X < px->min_vel) Cmd_V_X = px->min_vel;        // 最低速度地板: 防末端龟速
        if (Err_X < 0.0f) Cmd_V_X = -Cmd_V_X;
    }
    float Target_V_X_Prev = Target_V_X;     // 加速度检测用
    if (Max_Acc_Dv_X <= 0.0f && Max_Dec_Dv_X <= 0.0f) {
        Target_V_X = Cmd_V_X;  // 防御: 加减速均为0时跳过限幅
    } else if (Cmd_V_X > Target_V_X) {
        // 加速段: 用 max_acc 限幅
        if (Max_Acc_Dv_X <= 0.0f)                           Target_V_X = Cmd_V_X;
        else if (Cmd_V_X - Target_V_X > Max_Acc_Dv_X)        Target_V_X += Max_Acc_Dv_X;
        else                                                  Target_V_X = Cmd_V_X;
    } else if (Cmd_V_X < Target_V_X) {
        // 减速段: 用 max_dec 限幅
        if (Max_Dec_Dv_X <= 0.0f)                           Target_V_X = Cmd_V_X;
        else if (Target_V_X - Cmd_V_X > Max_Dec_Dv_X)        Target_V_X -= Max_Dec_Dv_X;
        else                                                  Target_V_X = Cmd_V_X;
    } else {
        Target_V_X = Cmd_V_X;
    }
    float accel_x = Target_V_X - Target_V_X_Prev; // X轴本周期加速度

    // ================== Y轴速度规划 (车身系, 查表) ==================
    float Cmd_V_Y = 0.0f;
    float Abs_Err_Y = fabsf(Err_Y);
    if (Abs_Err_Y > GRID_TOLERANCE)
    {
        float P_Vel = py->near_kp * Abs_Err_Y;
        float Sqrt_Vel = sqrtf(2.0f * py->max_dec * Abs_Err_Y);  // 刹车曲线用 max_dec
        Cmd_V_Y = (P_Vel < Sqrt_Vel) ? P_Vel : Sqrt_Vel;

        if (Cmd_V_Y > py->max_vel) Cmd_V_Y = py->max_vel;
        if (Cmd_V_Y < py->min_vel) Cmd_V_Y = py->min_vel;        // 最低速度地板: 防末端龟速
        if (Err_Y < 0.0f) Cmd_V_Y = -Cmd_V_Y;
    }
    if (Max_Acc_Dv_Y <= 0.0f && Max_Dec_Dv_Y <= 0.0f) {
        Target_V_Y = Cmd_V_Y;  // 防御: 加减速均为0时跳过限幅
    } else if (Cmd_V_Y > Target_V_Y) {
        // 加速段: 用 max_acc 限幅
        if (Max_Acc_Dv_Y <= 0.0f)                           Target_V_Y = Cmd_V_Y;
        else if (Cmd_V_Y - Target_V_Y > Max_Acc_Dv_Y)        Target_V_Y += Max_Acc_Dv_Y;
        else                                                  Target_V_Y = Cmd_V_Y;
    } else if (Cmd_V_Y < Target_V_Y) {
        // 减速段: 用 max_dec 限幅
        if (Max_Dec_Dv_Y <= 0.0f)                           Target_V_Y = Cmd_V_Y;
        else if (Target_V_Y - Cmd_V_Y > Max_Dec_Dv_Y)        Target_V_Y -= Max_Dec_Dv_Y;
        else                                                  Target_V_Y = Cmd_V_Y;
    } else {
        Target_V_Y = Cmd_V_Y;
    }

    // ---- 横移启动交叉耦合补偿 (Vx+→寄生Vy-, Vx-→寄生Vy+) ----
    // 补偿=反向抵消寄生漂移, 不撤回(撤回=倒回抵消量→净漂移不变)
    // 三条件注入: ①纯X移动 ②有轮子滞后 ③加速段(accel与Tv同向); 超时0.5s停补
    static uint32 comp_start_ms = 0;
    static uint8  comp_active   = 0;

    uint8 any_lag = 0;
    for (uint8 i = 0; i < 4; i++) {
        if (fabsf(Target_Encoder[i]) > 0.0f &&
            fabsf(Target_Encoder[i] - Filtered_Encoder[i]) > SPEED_ERR_THRESHOLD) {
            any_lag = 1; break;
        }
    }
    uint8 is_accel  = (accel_x * Target_V_X > 0.0f);
    uint8 should_comp = (fabsf(Cmd_V_Y) < 0.001f) && any_lag && is_accel;

    if (should_comp) {
        if (!comp_active) {
            comp_active = 1;
            comp_start_ms = System_Run_Ms;
        }
        if (System_Run_Ms - comp_start_ms < 800) {
            Target_V_Y += Cross_Coupling_Gain * Cmd_V_X;  // 注入, 不记账
        }
        // 超时: 停止注入, 由加速度平滑器自然衰减
    } else {
        comp_active = 0;  // 条件不满足→标记退出, Target_V_Y自然衰减
    }

    // ================== 到位判定 (单周期) ==================
    if (fabsf(Real_Err_X) <= GRID_TOLERANCE && fabsf(Real_Err_Y) <= GRID_TOLERANCE)
    {
        if (position_ring_mode == 1) {
            position_ring_mode = 0;          // 切回静态锁位 (encoder_lock_position 接管)
        }
        Encoder_Lock_Pos_X = Target_Pos_X;
        Encoder_Lock_Pos_Y = Target_Pos_Y;
        // 不强制清零 Target_V_X/Y — 让锁位 PID 在下一周期平滑接管
        move_finish_flag = 1;
    }
}
// ==========================================
// 函数名称：encoder_update_active_position
// 函数功能：将编码器里程计积分结果同步到 Active_Pos
//           🔴 纯编码器模式核心 — Active_Pos 的唯一数据来源
//           Active_Pos = Segment_Start + Encoder_Pos
//           每次 move_to_position() 重置 Segment_Start 和 Encoder_Pos
//           编码器漂移无外部校正，全程开环积分
// 调用周期：每 20ms (位置环之前)
// ==========================================
void encoder_update_active_position(void) {
    Active_Pos_X = Segment_Start_X + Encoder_Pos_X;
    Active_Pos_Y = Segment_Start_Y + Encoder_Pos_Y;
}

// ==========================================
// 函数名称：move_to_position
// 函数功能：启动向目标坐标的平移运动
//           重置里程计段起点，设置目标，进入位置环
// ==========================================
void move_to_position(float x, float y) {
    Segment_Start_X = Active_Pos_X;
    Segment_Start_Y = Active_Pos_Y;
    Encoder_Pos_X = 0.0f;                // 编码器位置清零
    Encoder_Pos_Y = 0.0f;
    Target_Pos_X = x;
    Target_Pos_Y = y;
    Encoder_Lock_Pos_X = x;              // 编码器锁位目标同步
    Encoder_Lock_Pos_Y = y;
    move_finish_flag = 0;                // 清零平移完成标志 → 新段开始
    position_ring_mode = 1;              // 进入动态移动模式
}

// ==========================================
// 函数名称：rotate_to_angle
// 函数功能：启动原地旋转到目标角度
//           清零 rotate_finish_flag 表示新旋转开始
// ==========================================
void rotate_to_angle(float angle) {
    Rotation_Angle = angle;
    rotate_finish_flag = 0;              // 清零段间切换信号 → 新旋转开始
    angle_ring_mode = 1;                 // 进入角度环 (旋转模式)
}

// ==========================================
// 函数名称：car_pose_init
// 函数功能：初始化小车全局位姿 (位置 + 偏航角)
//           纯编码器模式: 设置段起点=当前位置, 清零相对位移
//           Active_Pos 将完全由编码器里程计推导 (无视觉校正)
// 调用时机：发车前调用一次 (按键或上位机触发)
// ==========================================
void car_pose_init(float init_x_meter, float init_y_meter, float init_yaw_deg) {
    // ---- 全局位置初始化 ----
    Segment_Start_X = init_x_meter;
    Segment_Start_Y = init_y_meter;
    Active_Pos_X = init_x_meter;
    Active_Pos_Y = init_y_meter;
    Encoder_Pos_X = 0.0f;
    Encoder_Pos_Y = 0.0f;

    // ---- 目标位置同步 (初始无目标, 等于当前位置) ----
    Target_Pos_X = init_x_meter;
    Target_Pos_Y = init_y_meter;
    Encoder_Lock_Pos_X = init_x_meter;
    Encoder_Lock_Pos_Y = init_y_meter;

    // ---- 航向角初始化 ----
    // IMU_Yaw_360 在 imu_update() 中由 IMU_Yaw_Total 包装到 [0,360) 得到
    // 必须同时初始化累加器 IMU_Yaw_Total, 否则下一个 5ms 会被覆盖
    IMU_Yaw_Total = init_yaw_deg;        // 无界累加器初始化
    IMU_Yaw_360  = init_yaw_deg;         // 包装航向角 [0, 360)
    Lock_Yaw_Angle = init_yaw_deg;

    // ---- 状态复位 ----
    position_ring_mode = 0;
    angle_ring_mode = 0;
    move_finish_flag = 1;
    rotate_finish_flag = 1;
    Target_V_X = 0.0f;
    Target_V_Y = 0.0f;
}
// ==========================================
// 函数名称：waypoint_clear
// 函数功能：清空路点列表 (手动测试用)
// ==========================================
void waypoint_clear(void) {
    Global_Nav_Path.count = 0;
    Nav_Curr_Waypoint = 0;
}

// ==========================================
// 函数名称：waypoint_add
// 函数功能：手动添加一个路点 (测试用)
//           target_yaw = -1 表示跳过旋转
// ==========================================
void waypoint_add(float x, float y, float yaw) {
    if (Global_Nav_Path.count < MAX_WAYPOINTS) {
        uint8 i = Global_Nav_Path.count;
        Global_Nav_Path.points[i].target_x   = x;
        Global_Nav_Path.points[i].target_y   = y;
        Global_Nav_Path.points[i].target_yaw = yaw;
        Global_Nav_Path.count++;
    }
}

// ==========================================
// 函数名称：move_state_machine
// 函数功能：导航路点执行状态机 (平移→旋转→下一路点)
//           无视觉定位, 纯编码器里程计驱动
//           case 0: 空闲等待
//           case 1: 取路点并启动移动
//           case 2: 等待平移完成
//           case 3: 启动旋转 (target_yaw >= 0 时)
//           case 4: 等待旋转完成 → 下一路点
// 调用周期：每 20ms (system_1ms_interrupt_scheduler 末尾)
// ==========================================
void execute_global_path(void)
{
    if (Global_Nav_Path.count > 0)
    {
        Nav_Curr_Waypoint = 0;
        action_state = 1;
    }
}

// ==========================================
// 函数名称：car_control_main_task
// 函数功能：任务流程状态机 (主循环中调用, 非中断上下文)
//           IDLE → WAIT_MAP → PLAN_PATH → EXEC_PATH → FINISHED
//           WAIT_MAP: 等待摄像头传回地图 (art_uart.c)
//           PLAN_PATH: A*路径规划 (move_strategy.c)
//           EXEC_PATH: 路点执行 (move_state_machine, PIT中断驱动)
// 调用周期：主循环 while(1) 每次循环调用
// ==========================================
void car_control_main_task(void)
{
    // ---- Run=0 时复位到 IDLE ----
    if (!Run)
    {
        if (car_flow_state != CAR_FLOW_IDLE)
        {
            car_flow_state = CAR_FLOW_IDLE;
            car_error_code = CAR_ERROR_NONE;
        }
        return;
    }

    // ---- Run=1 时按状态机推进 ----
    switch (car_flow_state)
    {
        case CAR_FLOW_IDLE:
            // 启动流程: 先请求地图
            car_flow_state = CAR_FLOW_WAIT_MAP;
            car_error_code = CAR_ERROR_NONE;
            vision_uart_request_map();          // 发送 '%' 给摄像头
            break;

        case CAR_FLOW_WAIT_MAP:
            // 检查地图是否接收完成
            if (vision_uart_consume_map_ready())
            {
                car_flow_state = CAR_FLOW_PLAN_PATH;
            }
            else if (vision_uart_is_map_failed())
            {
                car_flow_state = CAR_FLOW_ERROR;
                car_error_code = CAR_ERROR_MAP_TIMEOUT;
                Run = 0;
            }
            // map_request_poll_task() 在主循环中并行轮询重试
            break;

        case CAR_FLOW_PLAN_PATH:
        {
            uint8 start_row, start_col, end_row, end_col;

            // 在地图中查找起点 '@' 和终点 '.'
            if (!map_find_symbol('@', &start_row, &start_col))
            {
                car_flow_state = CAR_FLOW_ERROR;
                car_error_code = CAR_ERROR_NO_START;
                Run = 0;
                break;
            }
            if (!map_find_symbol('.', &end_row, &end_col))
            {
                car_flow_state = CAR_FLOW_ERROR;
                car_error_code = CAR_ERROR_NO_TARGET;
                Run = 0;
                break;
            }

            // A* 路径规划 (智能模式: 对比自由/正交两种方案)
            if (plan_navigation_on_global_map(start_row, start_col,
                                              end_row, end_col,
                                              NAV_PLAN_SMART))
            {
                car_flow_state = CAR_FLOW_EXEC_PATH;
                execute_global_path();          // 启动路点执行
            }
            else
            {
                car_flow_state = CAR_FLOW_ERROR;
                car_error_code = CAR_ERROR_PLAN_FAILED;
                Run = 0;
            }
            break;
        }

        case CAR_FLOW_EXEC_PATH:
            // 检测所有路点是否执行完毕
            if (Nav_Curr_Waypoint >= Global_Nav_Path.count
                && action_state == 0)
            {
                car_flow_state = CAR_FLOW_FINISHED;
                Run = 0;
                beep_count = 2;                 // 完成提示: 蜂鸣2声
            }
            break;

        case CAR_FLOW_FINISHED:
        case CAR_FLOW_ERROR:
            // 停留在此状态, 等待 Run=0 后回到 IDLE (函数开头处理)
            break;

        default:
            car_flow_state = CAR_FLOW_IDLE;
            break;
    }
}

void move_state_machine(void)
{
    if (!Run)
    {
        action_state = 0;   // 未运行 → 强制空闲
        return;
    }

    switch (action_state)
    {
        case 0: // IDLE — 等待启动
            break;

        case 1: // START_MOVE — 取路点并发起平移
            if (Nav_Curr_Waypoint < Global_Nav_Path.count) {
                Waypoint_t *wp = &Global_Nav_Path.points[Nav_Curr_Waypoint];
                move_to_position(wp->target_x, wp->target_y);
                action_state = 2; // 进入移动等待
            } else {
                action_state = 0; // 路点耗尽 → 空闲
            }
            break;

        case 2: // WAIT_MOVE — 等平移完成
            if (move_finish_flag)
            {
                // 检查是否需要旋转
                float yaw = Global_Nav_Path.points[Nav_Curr_Waypoint].target_yaw;
                if (yaw >= 0.0f && fabsf(angle_diff(yaw, IMU_Yaw_360)) > ANGLE_TOLERANCE)
                {
                    action_state = 3; // 进入旋转 (路点未完成, 快照在case4处理)
                }
                else
                {
                    // === 路点完全完成 (平移完成 + 无需旋转) ===
                    if (vision_snapshot_cooldown > 0) {
                        vision_snapshot_cooldown--;
                    } else if (Vision_Trim_Enable && Vision_Last_Update_Time > 0) {
                        beep_count = 1;               // 一声: 快照矫正
                        vision_snapshot_correct();    // 视觉绝对坐标覆盖编码器
                    }
                    Nav_Curr_Waypoint++;
                    action_state = 1; // 下一路点
                }
            }
            break;

        case 3: // START_ROTATE — 发起旋转
            {
                float yaw = Global_Nav_Path.points[Nav_Curr_Waypoint].target_yaw;
                rotate_to_angle(yaw);
                action_state = 4;
            }
            break;

        case 4: // WAIT_ROTATE — 等旋转完成
            if (rotate_finish_flag)
            {
                // === 路点完全完成 (平移+旋转) ===
                if (vision_snapshot_cooldown > 0) {
                    vision_snapshot_cooldown--;
                } else if (Vision_Trim_Enable && Vision_Last_Update_Time > 0) {
                    beep_count = 1;               // 一声: 快照矫正
                    vision_snapshot_correct();    // 视觉绝对坐标覆盖编码器
                }
                Nav_Curr_Waypoint++;
                action_state = 1; // 下一个路点
            }
            break;

        default:
            action_state = 0;
            break;
    }
}

// ==========================================
// 函数名称：system_1ms_interrupt_scheduler
// 函数功能：1ms 中断调度器 (放在 PIT 定时中断中)
//           5ms 时隙：IMU、编码器、里程计积分、角速度内环、电机控制
//           20ms 时隙：Active_Pos更新→位置外环→轮速分解→航向锁定
//           通过时隙分配实现多任务分频调度
// ==========================================
void system_1ms_interrupt_scheduler(void)
{
    // ==========================================
    // 5ms 任务：高频实时闭环
    // ==========================================
    if (System_Run_Ms % 5 == 0)
    {
        imu_update();                          // IMU 姿态更新 (200Hz)
        encoder_get();                         // 编码器数据采集

        // Run=0 → 停机
        if (!Run)
        {
            Target_W = 0.0f;
            V_Fl_Move = 0.0f; V_Fr_Move = 0.0f; V_Rl_Move = 0.0f; V_Rr_Move = 0.0f;
            for (uint8 i = 0; i < 4; i++) { Target_Encoder[i] = 0.0f; }
            motor_control();
            return;
        }

        // 角速度内环：选择锁定模式或旋转模式的输出
        if(angle_ring_mode == 0) Target_W = gyro_control(Angle_Pid.Out) * (3.14159265f / 180.0f);
        else                     Target_W = gyro_control(Rotation_Pid.Out) * (3.14159265f / 180.0f);

        w_speed_to_encoder(Target_W);          // 角速度 → 四轮编码器目标
        motor_control();                       // 电机控制输出
    }

    // ==========================================
    // 20ms 任务：低频外环控制
    // ==========================================
    if (System_Run_Ms % 20 == 2)
    {
		if (!Run)
        {
            return; // Run=0 → 跳过位置控制，保留 Target_V_X/Y
        }
		encoder_to_speed();                    // 编码器 → 速度 + 位移积分

        // 🔴 编码器里程计 → Active_Pos 同步 (必须在位置控制之前)
        encoder_update_active_position();
		
        // ---- 位置环 (二选一: 动态 > 静态) ----
        if (position_ring_mode == 1) {
            move_position();                     // 动态移动 (梯形速度曲线)
        } else {
            encoder_lock_position();             // 编码器静态锁位
        }
           
        xy_speed_to_encoder(Target_V_X, Target_V_Y); // 车身速度 → 轮速分解

        if(angle_ring_mode == 0) lock_yaw_pid_update();     // 航向锁定
        else                     self_rotation_pid_update(Rotation_Angle); // 自旋控制

        // 🔴 路点状态机 (放在最后, 本周期控制已完成, 可检测 flag 并启动下一段)
        move_state_machine();
    }
}
