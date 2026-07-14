#ifndef _MOVE_STRATEGY_H_
#define _MOVE_STRATEGY_H_

#include "zf_common_typedef.h"
#include "map_unify.h"

// ==========================================
// 路径规划常量定义
// ==========================================
#define TOTAL_MAP_NODES     (MAP_ROWS * MAP_COLS)  // 地图总节点数 = 12x16 = 192
#define MAX_WAYPOINTS       128                     // 最大路点数
#define OBSTACLE_TOLERANCE  0.99f                   // 障碍物检测容差 (网格单位)

// ==========================================
// A* 搜索代价定义
// ==========================================
#define COST_STEP           10      // 直行步代价
#define COST_TURN           2       // 转弯额外代价

// ==========================================
// 网格坐标结构体
// ==========================================
typedef struct {
    int8 row;   // 行 (0 ~ MAP_ROWS-1)
    int8 col;   // 列 (0 ~ MAP_COLS-1)
} GridPos_t;

// ==========================================
// 路点结构体 (米制坐标)
// ==========================================
typedef struct {
    float target_x;    // 目标 X 坐标 (米)
    float target_y;    // 目标 Y 坐标 (米)
    float target_yaw;  // 目标朝向角 (度, -1=不旋转)
} Waypoint_t;

// ==========================================
// 全局路径结构体
// ==========================================
typedef struct {
    Waypoint_t points[MAX_WAYPOINTS]; // 路点数组
    uint8 count;                      // 有效路点数量
} Waypoint_Path_t;

// ==========================================
// 导航规划模式枚举
// ==========================================
typedef enum {
    NAV_PLAN_FREE       = 0, // 自由路径 (允许对角线)
    NAV_PLAN_ORTHOGONAL = 1, // 正交路径 (只走上下左右)
    NAV_PLAN_SMART      = 2  // 智能模式 (对比两者取优)
} NavPlanMode_t;

// ==========================================
// 全局路径变量 (car_control 的唯一输入)
// ==========================================
extern Waypoint_Path_t Global_Nav_Path;

// ==========================================
// 路径规划 API 接口
// ==========================================

// 自由导航 (8方向 A* + 拉绳平滑)
uint8 plan_free_navigation(uint8 map[MAP_ROWS][MAP_COLS],
                           int8 start_row,
                           int8 start_col,
                           int8 end_row,
                           int8 end_col);

// 正交导航 (4方向 A* + 正交滤波)
uint8 plan_orthogonal_navigation(uint8 map[MAP_ROWS][MAP_COLS],
                                  int8 start_row,
                                  int8 start_col,
                                  int8 end_row,
                                  int8 end_col);

// 智能导航 (对比自由/正交两种方案，选耗时短的)
uint8 smart_plan_navigation(uint8 map[MAP_ROWS][MAP_COLS],
                            int8 start_row,
                            int8 start_col,
                            int8 end_row,
                            int8 end_col);

// 通用规划接口 (根据 mode 选择规划策略)
uint8 plan_navigation(uint8 map[MAP_ROWS][MAP_COLS],
                      int8 start_row,
                      int8 start_col,
                      int8 end_row,
                      int8 end_col,
                      NavPlanMode_t mode);

// 对全局地图进行路径规划 (car_control 调用的顶层入口)
uint8 plan_navigation_on_global_map(int8 start_row,
                                    int8 start_col,
                                    int8 end_row,
                                    int8 end_col,
                                    NavPlanMode_t mode);

// ==========================================
// push_box — 推箱子求解器 (融合自 Astar_test)
// ==========================================

#define BOMB_CHAR MAP_CELL_BOMB
#define MAX_PATTERN 10
#define MAX_DUP_PER_ID 8    // 🔴 同ID最多允许的箱子/目标重复数
#define DIR_UP    0
#define DIR_DOWN  1
#define DIR_LEFT  2
#define DIR_RIGHT 3
#define DIR_CNT   4

// ---- 配对结构体 ----
// 🔴 修改 2026-07-14: 新增 id 字段, 供 generate_sub_map_from_map
//    标记同ID存活目标为 ^ (泥潭), 防止推箱路径踩非当前配对目标导致误消除
typedef struct {
    GridPos_t box_pos;
    GridPos_t target_pos;
    uint8 id;  // 🔴 配对ID (0~9), 0xFF=无ID(fast_push模式)
} BoxTargetPair;

// ---- 侦察项 (实时识别用) ----
typedef struct {
    GridPos_t object_pos;   // 箱子/目标点所在格
    GridPos_t scan_pos;     // 停车侦察格 (相邻格)
    float scan_yaw;         // 侦察时的目标朝向 (车头正对物体)
    uint8 is_box;           // 1=箱子, 0=目标
    uint8 id;               // 识别出的配对编号 0~9 (0xFF=未识别)
    uint8 valid;            // 1=已识别
} ScoutItem_t;

// ---- 侦查结果 (内部使用) ----
// 🔴 改: 每个ID支持多个箱子/目标点 (自由配对)
//          boxes[id][k] / targets[id][k], box_count[id] / target_count[id]
//          未识别/无效ID进入 unknown_*，用于唯一剩余自动配对
typedef struct {
    GridPos_t boxes  [MAX_PATTERN + 1][MAX_DUP_PER_ID];
    GridPos_t targets[MAX_PATTERN + 1][MAX_DUP_PER_ID];
    uint8 box_count   [MAX_PATTERN + 1];
    uint8 target_count[MAX_PATTERN + 1];
    GridPos_t unknown_boxes[MAX_DUP_PER_ID];
    GridPos_t unknown_targets[MAX_DUP_PER_ID];
    uint8 unknown_box_count;
    uint8 unknown_target_count;
} ScannedResult;

// ---- 推箱子 A* 状态 ----
typedef struct {
    GridPos_t player;
    GridPos_t box;
    int8 dx;
    int8 dy;
    int   parent;
    uint16 g;
    uint16 f;
} PushAStarState;

// ---- 小车移动路径段 ----
// 🔴 修改 2026-07-12: 增加 is_push 标志, 用于混合滤波:
//    is_push=1 → 推箱子段(保持正交)  is_push=0 → 空载走路段(可拉绳平滑)
typedef struct {
    int8  dx;
    int8  dy;
    uint8 steps;
    uint8 is_push;   // 🔴 1=正在推箱子, 0=空载走路
} CarMoveSegment;

typedef struct {
    CarMoveSegment segments[128];
    uint8  seg_count;
    int16  total_dx;
    int16  total_dy;
} CarMoveResult;

// ---- 方向偏移表 ----
extern const GridPos_t dir_offset[DIR_CNT];

// ---- 地图扫描与子图生成 ----
uint8 scan_bombs(uint8 map[MAP_ROWS][MAP_COLS], GridPos_t *bombs, uint8 max_bombs);
void  generate_sub_map_from_map(uint8 sub_map[MAP_ROWS][MAP_COLS], uint8 src_map[MAP_ROWS][MAP_COLS],
                                BoxTargetPair *curr_pair, BoxTargetPair *all_pairs, uint8 pair_cnt, uint8 curr_idx);

// ---- A* 搜索 ----
uint8 move_astar(uint8 map[MAP_ROWS][MAP_COLS], GridPos_t start, GridPos_t end, CarMoveResult *move_result);
uint8 push_box_astar(uint8 sub_map[MAP_ROWS][MAP_COLS], GridPos_t player, GridPos_t box, GridPos_t target, CarMoveResult *push_result);
uint8 push_bomb_astar(uint8 map[MAP_ROWS][MAP_COLS], GridPos_t player, GridPos_t bomb, GridPos_t target_wall, CarMoveResult *result);

// ---- 炸弹策略 ----
uint8 find_best_bomb_target(uint8 sub_map[MAP_ROWS][MAP_COLS], uint8 working_map[MAP_ROWS][MAP_COLS],
                            GridPos_t player, GridPos_t box, GridPos_t target,
                            GridPos_t *bombs, uint8 bomb_cnt, uint8 *bomb_used,
                            uint8 *out_bomb_idx, GridPos_t *out_bomb_dest);

// ---- 地图操作 ----
uint8 is_outer_wall(uint8 row, uint8 col);
void  bomb_explode(uint8 map[MAP_ROWS][MAP_COLS], uint8 row, uint8 col);
void  map_sync_from_saved_working(void);  // 将内部 saved_working_map 同步到 grid_map (测试模式 IPS200 显示炸弹效果)

// ---- 侦察识别 ----
uint8 scout_accept_number(uint8 raw, uint8 is_box, uint8 *out_id);

// ---- 推箱子规划失败诊断 ----
extern uint8  push_plan_fail_reason;        // 0=无失败, 1~8 对应 push_box_plan_from_scout 中 return 0 位置
                                             //   8=剩余箱子/目标无法唯一自动配对
extern uint16 push_plan_box_mask;           // 有效箱子 ID 位掩码 (bit 0~9)
extern uint16 push_plan_target_mask;        // 有效目标 ID 位掩码 (bit 0~9)
extern uint8  push_plan_valid_box_count;    // VB: 有效箱子数量
extern uint8  push_plan_valid_target_count; // VT: 有效目标数量
extern uint8  push_plan_pair_count;         // PC: 可配对数量 (BM & TM 中相同 ID 数量)

// ---- 配对 ----
uint8 build_correct_pairs(ScannedResult *result, BoxTargetPair *pairs, uint8 max_pairs);

// ---- 推箱子主流程 ----
uint8 box_push_main_with_pairs(uint8 map[MAP_ROWS][MAP_COLS], uint8 working_map[MAP_ROWS][MAP_COLS],
                               CarMoveResult *final_result, BoxTargetPair *pairs, uint8 pair_cnt,
                               GridPos_t start_pos);

// ---- 🔴 两阶段推箱子 API (UART4 实时识别) ----

// 阶段1: 仅规划侦察路径 (走到每个 $ 和 . 的相邻格 + 旋转朝向)
// 输入: cam_map = 12×16 grid_map
// 输出: Global_Nav_Path (侦察路点, 终端路点带 target_yaw)
//       items[] 填充侦察元数据, item_cnt 返回侦察点数量
// 返回: 1=成功, 0=失败
uint8 plan_scout_path(uint8 cam_map[MAP_ROWS][MAP_COLS], ScoutItem_t *items, uint8 *item_cnt);

// 阶段2: 根据侦察识别结果规划推箱子路径
// 输入: cam_map = 12×16 grid_map (当前地图, 可能已被炸弹改变)
//       items[] = 侦察结果 (id/valid 已填充)
// 输出: Global_Nav_Path (推箱子路点序列)
// 返回: 1=成功, 0=失败
uint8 push_box_plan_from_scout(uint8 cam_map[MAP_ROWS][MAP_COLS], ScoutItem_t *items, uint8 item_cnt);

// 🔴 无图案快速推箱子: 贪心最近邻指派 + 最近邻排序 + 逐对推箱
// 前提: plan_scout_path 已执行 (saved_working_map / saved_origin_pos 已保存)
//       scout_items 中有所有箱子/目标点位置 (is_box/object_pos)
//       无需 valid/id (无图案无法识别)
// ⚠️ 无路径冲突检测, generate_sub_map_from_map 保留其他目标为平地,
//    上位机可能因箱子经过非配对目标而误匹配 —— 已知 bug
// player_pos: 21 触发时车实际所在的 grid 坐标 (替代 saved_working_map 中可能错位的 @)
// 返回: 1=成功, 0=失败 (push_plan_fail_reason 编码失败原因)
uint8 fast_push_plan(uint8 cam_map[MAP_ROWS][MAP_COLS], ScoutItem_t *items, uint8 item_cnt, GridPos_t player_pos);

// 🔴 侦察提前退出: 更新 saved_working_map 中玩家位置到当前坐标
void scout_update_player_pos(GridPos_t pos);

// 🔴 第一遍循环: 跳过侦察, 自行完成 map 初始化 + 扫描 + 贪心配对推箱
uint8 fast_push_plan_direct(uint8 cam_map[MAP_ROWS][MAP_COLS], ScoutItem_t *items, uint8 *item_cnt, GridPos_t player_pos);

// ---- 兼容旧接口: 对摄像头地图进行推箱子路径规划 (内部保留, 不推荐新代码使用) ----
// 输入: cam_map = 12×16 grid_map
// 输出: Global_Nav_Path (米制路点序列)
// 返回: 1=成功, 0=失败
uint8 push_box_plan(uint8 cam_map[MAP_ROWS][MAP_COLS]);

#endif
