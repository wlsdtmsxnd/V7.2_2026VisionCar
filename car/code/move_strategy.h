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

// 推箱子 A* 搜索 (用于特殊场景)
uint16 push_astar_search(uint8 map[MAP_ROWS][MAP_COLS],
                         int8 player_row,
                         int8 player_col,
                         int8 box_row,
                         int8 box_col,
                         int8 target_row,
                         int8 target_col,
                         GridPos_t *raw_path);

#endif
