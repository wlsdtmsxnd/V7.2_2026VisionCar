#ifndef __CAR_CONTROL_H__
#define __CAR_CONTROL_H__

#include "zf_common_typedef.h"
#include "move_strategy.h"
#include "pid.h"

#define GRID_TOLERANCE         0.015f
#define GRID_TOLERANCE_RELAX   0.025f
#define ANGLE_TOLERANCE        1.5f
#define ROTATE_FINISH_ERR      1.5f
#define MAP_PERIOD_20MS        0.02f

#define VISION_ROT_X(px, py)  (px)
#define VISION_ROT_Y(px, py)  (py)

// 🔴🔴🔴 修改 2026-06-10 流程重构 🔴🔴🔴
// 改动说明: 新增 PREPARE_START/EXEC_START_MOVE (发车起步段, 编码器到点后请求地图)
//           新增 RETURN_HOME/EXEC_RETURN_HOME (无视障碍自由返航)
//           IDLE 不再直接请求地图, 改为先走起步段
// ============ 🔴🔴🔴 修改结束 🔴🔴🔴 ============
// 🔴🔴🔴 修改 2026-06-10 匈牙利快速通道 🔴🔴🔴
// 改动说明: 新增 PLAN_FAST_PUSH (UART4收到21号无图案→匈牙利最优指派)
//           新增 scout_no_pattern_mode (21号触发标志)
//           融合旧版无图案快速推箱逻辑, 与起步/返航流程兼容
// ============ 🔴🔴🔴 修改结束 🔴🔴🔴 ============

typedef enum {
    CAR_FLOW_IDLE              = 0,
    CAR_FLOW_PREPARE_START     = 1,  // 初始化位姿 + 规划起步段
    CAR_FLOW_EXEC_START_MOVE   = 2,  // 执行起步段 (不做视觉快照)
    CAR_FLOW_WAIT_MAP          = 3,  // 请求/等待地图帧
    // 🔴🔴🔴 两阶段推箱子流程: 侦察 → 配对 → 推送
    CAR_FLOW_PLAN_SCOUT        = 4,  // 规划侦察路径
    CAR_FLOW_EXEC_SCOUT        = 5,  // 执行侦察 (移动+旋转+UART4识别)
    CAR_FLOW_PLAN_PUSH         = 6,  // 根据侦察结果规划推箱子
    CAR_FLOW_EXEC_PUSH         = 7,  // 执行推箱子
    CAR_FLOW_RETURN_HOME       = 8,  // 规划返航路径 (无视障碍)
    CAR_FLOW_EXEC_RETURN_HOME  = 9,  // 执行返航 (含视觉快照)
    CAR_FLOW_FINISHED          = 10,
    CAR_FLOW_ERROR             = 11,
    CAR_FLOW_PLAN_FAST_PUSH    = 12,  // 🔴 无图案快速推箱子 (UART4收到21号触发→匈牙利指派)
    CAR_FLOW_GOTO_FINAL        = 13,  // 🔴 规划最终停车段 (返航快照后→0.5,1.3)
    CAR_FLOW_EXEC_GOTO_FINAL   = 14,  // 🔴 执行最终停车段
    CAR_FLOW_WAIT_NEXT_ROUND   = 15   // 🔴 等待按键开始下一轮 (KEY_4触发)
} CarFlowState_t;

typedef enum {
    CAR_ERROR_NONE          = 0,
    CAR_ERROR_MAP_TIMEOUT   = 1,
    CAR_ERROR_NO_START      = 2,
    CAR_ERROR_NO_TARGET     = 3,
    CAR_ERROR_PLAN_FAILED   = 4
} CarErrorCode_t;

// ---- 梯形轨迹规划器 (时间基前馈 + P追踪, 替代旧查表架构) ----
typedef struct {
    float start_pos;      // 起点坐标 (m)
    float target_pos;     // 终点坐标 (m)
    float total_dist;     // 总距离 (m, 绝对值)
    float sign;           // 运动方向 (1.0 或 -1.0)

    float v_max;          // 物理最大速度 (m/s)
    float a_max;          // 物理最大加速度 (m/s²)
    float d_max;          // 物理最大减速度 (m/s²)

    float t_accel;        // 加速段耗时 (s)
    float t_cruise;       // 匀速段耗时 (s)
    float t_decel;        // 减速段耗时 (s)
    float t_total;        // 总耗时 (s)
    float v_peak;         // 实际能达到的最高速度 (m/s, 短距离三角形曲线时 < v_max)

    float t_current;      // 当前运行时间 (s)
    float p_ref;          // 当前时刻的参考位置 (幽灵车位置, m)
    float v_ref;          // 当前时刻的参考速度 (幽灵车速度, m/s)

    float track_kp;       // 位置追踪比例增益
    uint8 is_finished;    // 规划结束标志
} Trapz_Profile_t;

extern Trapz_Profile_t Profile_X;
extern Trapz_Profile_t Profile_Y;

extern volatile uint16 Vision_Pos_X;
extern volatile uint16 Vision_Pos_Y;

extern float Car_Start_X;
extern float Car_Start_Y;
extern float Car_Start_Yaw;

extern float Active_Pos_X;
extern float Active_Pos_Y;
extern float Global_Vel_X;
extern float Global_Vel_Y;
extern float Target_Pos_X;
extern float Target_Pos_Y;
extern float Lock_Yaw_Angle;
extern PID_t Angle_Pid;              // 锁角度PID (仅供 lock_yaw_pid_update 使用)
extern float Target_V_X;
extern float Target_V_Y;
extern float Encoder_Pos_X;
extern float Encoder_Pos_Y;

extern uint8 move_finish_flag;
extern uint8 rotate_finish_flag;
extern uint8 position_ring_mode;
extern uint8 angle_ring_mode;

extern uint8 action_state;
extern uint8 Nav_Curr_Waypoint;

// 视觉快照融合
extern uint8 Vision_Trim_Enable;
extern uint8 vision_snapshot_cooldown;
extern uint8 vision_snapshot_count;

extern volatile uint8 car_flow_state;
extern volatile uint8 car_error_code;
extern uint8 car_loop_count;  // 🔴 循环轮次: 0=第一遍(快速推箱), 1=第二遍, 2=第三遍
extern volatile uint8 next_round_trigger;  // 🔴 KEY_4 触发下一轮

// ---- 侦察执行状态 (EXEC_SCOUT 阶段) ----
extern uint8  scout_active;            // 1=侦察阶段激活
extern uint8  scout_wait_scan;         // 1=等待 UART4 识别
extern uint8  scout_current_idx;       // 当前侦察点索引
extern uint8  scout_item_count;        // 侦察点总数
extern uint16 scout_scan_timeout;      // UART4 识别超时计数 (20ms 周期)
extern uint8  scout_uart4_voted_raw;   // UART4 投票结果 (0xFF=无结果)
extern uint8  scout_no_pattern_mode;   // 🔴 1=UART4收到21号, 跳过图案侦察→匈牙利快速推箱
extern ScoutItem_t scout_items[32];    // 侦察元数据 (含识别结果)
extern GridPos_t g_fast_push_player;   // 🔴 21触发时保存的车位 (grid坐标), fast_push_plan 起点

// ---- 旋转控制 ----
extern float Rotation_Angle;           // 目标旋转角度 (rotate_to_angle 设置)

void trapz_profile_init(Trapz_Profile_t *prof, float start, float target, float vmax, float amax, float dmax, float kp);
void trapz_profile_update(Trapz_Profile_t *prof, float dt);
void move_position_continuous(void);

void car_pose_init(float init_x_meter, float init_y_meter, float init_yaw_deg);
void move_to_position(float x, float y);
void rotate_to_angle(float angle);
void execute_global_path(void);
void car_control_main_task(void);
void waypoint_clear(void);
void waypoint_add(float x, float y, float yaw);
void move_state_machine(void);
void system_1ms_interrupt_scheduler(void);
void vision_state_reset(void);    // 🔴 每次发车时清除残留视觉融合状态

#endif
