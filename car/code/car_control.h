#ifndef __CAR_CONTROL_H__
#define __CAR_CONTROL_H__

#include "zf_common_typedef.h"
#include "move_strategy.h"

#define GRID_TOLERANCE         0.015f
#define GRID_TOLERANCE_RELAX   0.025f
#define ANGLE_TOLERANCE        1.5f
#define ROTATE_FINISH_ERR      1.5f
#define MAP_PERIOD_20MS        0.02f

#define VISION_ROT_X(px, py)  (px)
#define VISION_ROT_Y(px, py)  (py)

typedef enum {
    CAR_FLOW_IDLE        = 0,
    CAR_FLOW_WAIT_MAP    = 1,
    // 🔴🔴🔴 两阶段推箱子流程: 侦察 → 配对 → 推送
    CAR_FLOW_PLAN_SCOUT  = 2,  // 规划侦察路径
    CAR_FLOW_EXEC_SCOUT  = 3,  // 执行侦察 (移动+旋转+UART4识别)
    CAR_FLOW_PLAN_PUSH   = 4,  // 根据侦察结果规划推箱子
    CAR_FLOW_EXEC_PUSH   = 5,  // 执行推箱子
    CAR_FLOW_FINISHED    = 6,
    CAR_FLOW_ERROR       = 7
} CarFlowState_t;

typedef enum {
    CAR_ERROR_NONE          = 0,
    CAR_ERROR_MAP_TIMEOUT   = 1,
    CAR_ERROR_NO_START      = 2,
    CAR_ERROR_NO_TARGET     = 3,
    CAR_ERROR_PLAN_FAILED   = 4
} CarErrorCode_t;

extern float Max_Vel_X;
extern float Max_Acc_X;
extern float Max_Dec_X;
extern float Near_Kp_X;

extern float Max_Vel_Y;
extern float Max_Acc_Y;
extern float Max_Dec_Y;
extern float Near_Kp_Y;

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

// ---- 侦察执行状态 (EXEC_SCOUT 阶段) ----
extern uint8  scout_active;            // 1=侦察阶段激活
extern uint8  scout_wait_scan;         // 1=等待 UART4 识别
extern uint8  scout_current_idx;       // 当前侦察点索引
extern uint8  scout_item_count;        // 侦察点总数
extern uint16 scout_scan_timeout;      // UART4 识别超时计数 (20ms 周期)
extern uint8  scout_uart4_voted_raw;   // UART4 投票结果 (0xFF=无结果)
extern ScoutItem_t scout_items[32];    // 侦察元数据 (含识别结果)

// ---- 旋转控制 ----
extern float Rotation_Angle;           // 目标旋转角度 (rotate_to_angle 设置)

void car_pose_init(float init_x_meter, float init_y_meter, float init_yaw_deg);
void move_to_position(float x, float y);
void rotate_to_angle(float angle);
void execute_global_path(void);
void car_control_main_task(void);
void waypoint_clear(void);
void waypoint_add(float x, float y, float yaw);
void move_state_machine(void);
void system_1ms_interrupt_scheduler(void);

#endif
