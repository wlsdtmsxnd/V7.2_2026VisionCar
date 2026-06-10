#include "move_strategy.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

// ==========================================
// 路径规划模块
// 架构说明：
// - A* 搜索工作在网格空间 (row, col)
// - 滤波器将原始网格路径转为米制坐标路点
// - Global_Nav_Path 是 car_control 的唯一输出
// ==========================================

// ==========================================
// 全局路径变量 (car_control 的直接输入)
// ==========================================
Waypoint_Path_t Global_Nav_Path = {0};

// ==========================================
// A* 搜索节点结构体
// ==========================================
typedef struct {
    int8 row;           // 行坐标
    int8 col;           // 列坐标
    uint16 g_cost;      // 起点到当前节点的实际代价
    uint16 h_cost;      // 当前节点到终点的启发式估计
    uint16 f_cost;      // 总代价 = g_cost + h_cost
    int16 parent_idx;   // 父节点在节点池中的索引
    int8 dir_in;        // 进入方向 (0-7=8方向, -1=起点)
    uint8 state;        // 节点状态: 0=未探索 1=开放 2=关闭
} AStarNode_t;

// ==========================================
// 节点池 (每个格子 9 个方向状态)
// ==========================================
#define TOTAL_STATES (TOTAL_MAP_NODES * 9)
static AStarNode_t Node_Pool[TOTAL_STATES];

// ==========================================
// 8 方向偏移量: 上下左右 + 四个对角线
// ==========================================
static const struct { int8 delta_row; int8 delta_col; } dir_offsets[8] = {
    {-1,  0}, { 1,  0}, { 0, -1}, { 0,  1},     // 四正方向
    {-1, -1}, {-1,  1}, { 1, -1}, { 1,  1}      // 四对角线
};

// ==========================================
// 函数名称：get_state_idx
// 函数功能：将 (row, col, dir_in) 映射到节点池的线性索引
// ==========================================
static inline int16 get_state_idx(int8 row, int8 col, int8 dir_in) {
    int8 dir_idx = (dir_in == -1) ? 8 : dir_in; // -1 → 索引 8
    return (row * MAP_COLS + col) * 9 + dir_idx;
}

// ==========================================
// 函数名称：is_walkable
// 函数功能：判断地图上某格是否可通过
//           不可通过: # (墙壁)  $ (箱子)  * (炸弹)  越界
// ==========================================
static inline uint8 is_walkable(uint8 map[MAP_ROWS][MAP_COLS], int8 row, int8 col) {
    if (row < 0 || row >= MAP_ROWS || col < 0 || col >= MAP_COLS) return 0;
    if (map[row][col] == '#' || map[row][col] == '$' || map[row][col] == BOMB_CHAR) return 0;
    return 1;
}

// ==========================================
// 函数名称：calc_h_cost
// 函数功能：计算启发式代价 (曼哈顿 / 对角线距离)
//           8 方向：对角线距离 (Chebyshev + Octile)
//           4 方向：曼哈顿距离
// ==========================================
static inline uint16 calc_h_cost(int8 r1, int8 c1, int8 r2, int8 c2, uint8 is_8_way) {
    int8 delta_row = abs(r1 - r2);
    int8 delta_col = abs(c1 - c2);
    if (is_8_way) {
        int8 min_d = delta_row < delta_col ? delta_row : delta_col;
        int8 max_d = delta_row > delta_col ? delta_row : delta_col;
        return min_d * 14 + (max_d - min_d) * 10; // 对角线=14, 直行=10
    } else {
        return (delta_row + delta_col) * 10;       // 曼哈顿距离 x10
    }
}

// ==========================================
// A* 最小堆辅助 — 操作 astar_heap[], 按 Node_Pool[].f_cost 排序
// ==========================================
static void astar_heap_push(int16 *heap, uint16 *size, int16 node_idx) {
    if (*size >= TOTAL_STATES) return;  // 容量保护: 防御重复入堆溢出
    uint16 i = (*size)++;
    heap[i] = node_idx;
    while (i > 0) {
        uint16 p = (i - 1) / 2;
        if (Node_Pool[heap[p]].f_cost <= Node_Pool[heap[i]].f_cost) break;
        int16 tmp = heap[p]; heap[p] = heap[i]; heap[i] = tmp;
        i = p;
    }
}

static int16 astar_heap_pop(int16 *heap, uint16 *size) {
    int16 top = heap[0];
    heap[0] = heap[--(*size)];
    uint16 i = 0;
    while (1) {
        uint16 left  = 2 * i + 1;
        uint16 right = 2 * i + 2;
        uint16 smallest = i;
        if (left  < *size && Node_Pool[heap[left]].f_cost  < Node_Pool[heap[smallest]].f_cost) smallest = left;
        if (right < *size && Node_Pool[heap[right]].f_cost < Node_Pool[heap[smallest]].f_cost) smallest = right;
        if (smallest == i) break;
        int16 tmp = heap[i]; heap[i] = heap[smallest]; heap[smallest] = tmp;
        i = smallest;
    }
    return top;
}

// ==========================================
// 函数名称：astar_search
// 函数功能：A* 寻路算法 (支持 4/8 方向, min-heap 优先队列)
// 入口参数：map      - 地图数据
//           start    - 起点坐标
//           end      - 终点坐标
//           raw_path - 输出原始路径
//           is_8_way - 1=8方向  0=4方向
// 返回参数：路径长度 (0 表示找不到路径)
// ==========================================
uint16 astar_search(uint8 map[MAP_ROWS][MAP_COLS], GridPos_t start, GridPos_t end, GridPos_t *raw_path, uint8 is_8_way)
{
    memset(Node_Pool, 0, sizeof(Node_Pool));
    static int16 astar_heap[TOTAL_STATES]; // 最小堆 (存节点池索引)
    uint16 heap_size = 0;

    // 初始化起点节点
    int16 start_idx = get_state_idx(start.row, start.col, -1);
    Node_Pool[start_idx].row = start.row;
    Node_Pool[start_idx].col = start.col;
    Node_Pool[start_idx].h_cost = calc_h_cost(start.row, start.col, end.row, end.col, is_8_way);
    Node_Pool[start_idx].f_cost = Node_Pool[start_idx].h_cost;
    Node_Pool[start_idx].parent_idx = -1;
    Node_Pool[start_idx].dir_in = -1;
    Node_Pool[start_idx].state = 1; // 开放

    astar_heap_push(astar_heap, &heap_size, start_idx);
    uint8 dir_limit = is_8_way ? 8 : 4;
    int16 trace_idx = -1;

    // ---- A* 主循环 (min-heap, O(log n) pop) ----
    while (heap_size > 0) {
        int16 curr_idx = astar_heap_pop(astar_heap, &heap_size);
        AStarNode_t *curr_node = &Node_Pool[curr_idx];

        // 跳过已关闭的堆条目 (因 better-path 重插入产生的旧条目)
        if (curr_node->state == 2) continue;

        // 到达终点 → 停止搜索
        if (curr_node->row == end.row && curr_node->col == end.col) {
            trace_idx = curr_idx;
            break;
        }

        // 标记为关闭
        curr_node->state = 2;

        // 遍历邻居
        for (int8 d = 0; d < dir_limit; d++) {
            int8 next_row = curr_node->row + dir_offsets[d].delta_row;
            int8 next_col = curr_node->col + dir_offsets[d].delta_col;

            if (!is_walkable(map, next_row, next_col)) continue;

            // 对角线方向需额外检查：相邻两个正交格子必须可通过 (防止穿墙)
            if (d >= 4) {
                int8 ortho1_r = curr_node->row + dir_offsets[d].delta_row;
                int8 ortho1_c = curr_node->col;
                int8 ortho2_r = curr_node->row;
                int8 ortho2_c = curr_node->col + dir_offsets[d].delta_col;
                if (!is_walkable(map, ortho1_r, ortho1_c) || !is_walkable(map, ortho2_r, ortho2_c)) continue;
            }

            int16 n_idx = get_state_idx(next_row, next_col, d);
            AStarNode_t *n_node = &Node_Pool[n_idx];
            if (n_node->state == 2) continue; // 已关闭 → 跳过

            // 计算代价: 直行 10, 对角线 14, 转弯加 COST_TURN
            uint16 step_cost = (d >= 4) ? 14 : 10;
            uint16 turn_penalty = (curr_node->dir_in != -1 && curr_node->dir_in != d) ? COST_TURN : 0;
            uint16 new_g = curr_node->g_cost + step_cost + turn_penalty;

            if (n_node->state == 0 || new_g < n_node->g_cost) {
                n_node->row = next_row;
                n_node->col = next_col;
                n_node->g_cost = new_g;
                n_node->h_cost = calc_h_cost(next_row, next_col, end.row, end.col, is_8_way);
                n_node->f_cost = n_node->g_cost + n_node->h_cost;
                n_node->parent_idx = curr_idx;
                n_node->dir_in = d;

                if (n_node->state == 0) {
                    n_node->state = 1;                     // 标记为开放
                }
                // state==0 首次入堆; state==1 更优路径重入堆 (旧条目 pop 时被 state==2 过滤)
                astar_heap_push(astar_heap, &heap_size, n_idx);
            }
        }
    }

    if (trace_idx == -1) return 0; // 找不到路径

    // ---- 回溯构建路径 ----
    GridPos_t temp_path[TOTAL_MAP_NODES];
    uint16 path_length = 0;
    while (trace_idx != -1) {
        temp_path[path_length].row = Node_Pool[trace_idx].row;
        temp_path[path_length].col = Node_Pool[trace_idx].col;
        path_length++;
        trace_idx = Node_Pool[trace_idx].parent_idx;
    }

    // 反转 (从 start → end)
    for (uint16 i = 0; i < path_length; i++) {
        raw_path[i] = temp_path[path_length - 1 - i];
    }
    return path_length;
}

// ==========================================
// 路径后处理滤波器
// ==========================================

// ==========================================
// 函数名称：filter_orthogonal
// 函数功能：正交滤波器 — 合并同方向连续的网格点
//           只在方向变化处保留路点 (减少路点冗余)
// ==========================================
void filter_orthogonal(GridPos_t *raw_path, uint16 path_length) {
    Global_Nav_Path.count = 0;
    if (path_length == 0) return;

    // 起点必定保留
    float x, y;
    map_grid_to_meter(raw_path[0].row, raw_path[0].col, &x, &y);
    Global_Nav_Path.points[0].target_x = x;
    Global_Nav_Path.points[0].target_y = y;
    Global_Nav_Path.points[0].target_yaw = -1.0f;
    Global_Nav_Path.count++;

    if (path_length == 1) return;

    int8 last_d_r = raw_path[1].row - raw_path[0].row;
    int8 last_d_c = raw_path[1].col - raw_path[0].col;

    for (uint16 i = 1; i < path_length - 1; i++) {
        int8 curr_d_r = raw_path[i+1].row - raw_path[i].row;
        int8 curr_d_c = raw_path[i+1].col - raw_path[i].col;

        // 方向变化 → 保留当前点
        if (curr_d_r != last_d_r || curr_d_c != last_d_c) {
            map_grid_to_meter(raw_path[i].row, raw_path[i].col, &x, &y);
            Global_Nav_Path.points[Global_Nav_Path.count].target_x = x;
            Global_Nav_Path.points[Global_Nav_Path.count].target_y = y;
            Global_Nav_Path.points[Global_Nav_Path.count].target_yaw = -1.0f;
            Global_Nav_Path.count++;
            if (Global_Nav_Path.count >= MAX_WAYPOINTS) break;
            last_d_r = curr_d_r;
            last_d_c = curr_d_c;
        }
    }

    // 终点必定保留
    if (Global_Nav_Path.count < MAX_WAYPOINTS) {
        map_grid_to_meter(raw_path[path_length-1].row, raw_path[path_length-1].col, &x, &y);
        Global_Nav_Path.points[Global_Nav_Path.count].target_x = x;
        Global_Nav_Path.points[Global_Nav_Path.count].target_y = y;
        Global_Nav_Path.points[Global_Nav_Path.count].target_yaw = -1.0f;
        Global_Nav_Path.count++;
    }
}

// ==========================================
// 函数名称：check_line_of_sight
// 函数功能：检查两点之间是否有视线 (无障碍物)
//           用于拉绳平滑 — 如果可以直接走直线就跳过中间点
// ==========================================
static uint8 check_line_of_sight(uint8 map[MAP_ROWS][MAP_COLS], float r1, float c1, float r2, float c2) {
    float delta_r = r2 - r1;
    float delta_c = c2 - c1;
    float dist = sqrtf(delta_r * delta_r + delta_c * delta_c);
    if (dist < 0.001f) return 1;

    int steps = (int)(dist / 0.1f) + 1;      // 每 0.1 格步进检查
    float step_r = delta_r / (float)steps;
    float step_c = delta_c / (float)steps;
    float curr_r = r1;
    float curr_c = c1;

    for (int i = 0; i <= steps; i++) {
        // 检查当前点周围 3x3 区域
        int min_r = (int)curr_r - 1; if (min_r < 0) min_r = 0;
        int max_r = (int)curr_r + 1; if (max_r >= MAP_ROWS) max_r = MAP_ROWS - 1;
        int min_c = (int)curr_c - 1; if (min_c < 0) min_c = 0;
        int max_c = (int)curr_c + 1; if (max_c >= MAP_COLS) max_c = MAP_COLS - 1;

        for (int r = min_r; r <= max_r; r++) {
            for (int c = min_c; c <= max_c; c++) {
                if (map[r][c] == '#' || map[r][c] == '$') {
                    if (fabsf(curr_r - (float)r) < OBSTACLE_TOLERANCE && fabsf(curr_c - (float)c) < OBSTACLE_TOLERANCE) {
                        return 0; // 与障碍物碰撞
                    }
                }
            }
        }
        curr_r += step_r;
        curr_c += step_c;
    }
    return 1;
}

// ==========================================
// 函数名称：filter_string_pulling
// 函数功能：拉绳平滑滤波器
//           从起点开始贪心地找最远可见点作为下一个路点
//           效果：大幅减少路点数量，路径更直
// ==========================================
void filter_string_pulling(uint8 map[MAP_ROWS][MAP_COLS], GridPos_t *raw_path, uint16 path_length) {
    Global_Nav_Path.count = 0;
    if (path_length == 0) return;

    float x, y;
    map_grid_to_meter(raw_path[0].row, raw_path[0].col, &x, &y);
    Global_Nav_Path.points[0].target_x = x;
    Global_Nav_Path.points[0].target_y = y;
    Global_Nav_Path.points[0].target_yaw = -1.0f;
    Global_Nav_Path.count++;

    int curr_idx = 0;
    while (curr_idx < path_length - 1) {
        int look_ahead = path_length - 1;

        // 从最远点向前搜索，找第一个可见点
        while (look_ahead > curr_idx + 1) {
            if (check_line_of_sight(map,
                    (float)raw_path[curr_idx].row, (float)raw_path[curr_idx].col,
                    (float)raw_path[look_ahead].row, (float)raw_path[look_ahead].col)) {
                break; // 找到可见的最远点
            }
            look_ahead--;
        }

        if (Global_Nav_Path.count < MAX_WAYPOINTS) {
            map_grid_to_meter(raw_path[look_ahead].row, raw_path[look_ahead].col, &x, &y);
            Global_Nav_Path.points[Global_Nav_Path.count].target_x = x;
            Global_Nav_Path.points[Global_Nav_Path.count].target_y = y;
            Global_Nav_Path.points[Global_Nav_Path.count].target_yaw = -1.0f;
            Global_Nav_Path.count++;
        } else {
            break;
        }
        curr_idx = look_ahead; // 跳到最远可见点
    }
}

// ==========================================
// 智能导航模式：物理耗时评估
// ==========================================
#define TIME_COST_PER_METER   50.0f    // 每米耗时 (ms)
#define TIME_COST_PER_TURN    250.0f   // 每次转弯耗时 (ms)

// ==========================================
// 函数名称：evaluate_path_physical_time
// 函数功能：评估路径的预估物理行驶时间
//           考虑总距离 + 转弯次数
// 返回参数：预估耗时 (ms)
// ==========================================
static float evaluate_path_physical_time(Waypoint_Path_t *path) {
    if (path->count < 2) return 0.0f;

    // 计算总距离
    float total_dist = 0.0f;
    for (uint8 i = 0; i < path->count - 1; i++) {
        float dx = path->points[i+1].target_x - path->points[i].target_x;
        float dy = path->points[i+1].target_y - path->points[i].target_y;
        total_dist += sqrtf(dx * dx + dy * dy);
    }

    // 转弯次数 = 路点数 - 2
    int turns = path->count - 2;
    if (turns < 0) turns = 0;

    return (total_dist * TIME_COST_PER_METER) + (turns * TIME_COST_PER_TURN);
}

// ==========================================
// 函数名称：plan_free_navigation
// 函数功能：自由路径规划 (8方向 A* + 拉绳平滑)
// ==========================================
uint8 plan_free_navigation(uint8 map[MAP_ROWS][MAP_COLS], int8 start_row, int8 start_col, int8 end_row, int8 end_col) {
    static GridPos_t raw_path[TOTAL_MAP_NODES];
    GridPos_t start = {start_row, start_col};
    GridPos_t end = {end_row, end_col};
    uint16 path_len = astar_search(map, start, end, raw_path, 1); // 8方向
    if (path_len == 0) return 0;
    filter_string_pulling(map, raw_path, path_len); // 拉绳平滑
    return 1;
}

// ==========================================
// 函数名称：plan_orthogonal_navigation
// 函数功能：正交路径规划 (4方向 A* + 正交滤波)
// ==========================================
uint8 plan_orthogonal_navigation(uint8 map[MAP_ROWS][MAP_COLS], int8 start_row, int8 start_col, int8 end_row, int8 end_col) {
    static GridPos_t raw_path[TOTAL_MAP_NODES];
    GridPos_t start = {start_row, start_col};
    GridPos_t end = {end_row, end_col};
    uint16 path_len = astar_search(map, start, end, raw_path, 0); // 4方向
    if (path_len == 0) return 0;
    filter_orthogonal(raw_path, path_len); // 正交滤波
    return 1;
}

// ==========================================
// 函数名称：smart_plan_navigation
// 函数功能：智能路径规划
//           同时尝试自由路径和正交路径
//           基于预估物理耗时选择最优方案
// ==========================================
uint8 smart_plan_navigation(uint8 map[MAP_ROWS][MAP_COLS], int8 start_row, int8 start_col, int8 end_row, int8 end_col) {
    Waypoint_Path_t path_8way = {0};
    Waypoint_Path_t path_4way = {0};
    uint8 suc_8 = 0, suc_4 = 0;
    float time_8 = 999999.0f, time_4 = 999999.0f;

    // 尝试自由路径
    if (plan_free_navigation(map, start_row, start_col, end_row, end_col)) {
        suc_8 = 1;
        path_8way = Global_Nav_Path;
        time_8 = evaluate_path_physical_time(&path_8way);
    }

    // 尝试正交路径
    if (plan_orthogonal_navigation(map, start_row, start_col, end_row, end_col)) {
        suc_4 = 1;
        path_4way = Global_Nav_Path;
        time_4 = evaluate_path_physical_time(&path_4way);
    }

    if (!suc_8 && !suc_4) return 0; // 两条都失败

    // 选择耗时更短的
    if (suc_8 && suc_4) {
        Global_Nav_Path = (time_8 <= time_4) ? path_8way : path_4way;
    } else {
        Global_Nav_Path = suc_8 ? path_8way : path_4way;
    }
    return 1;
}

// ==========================================
// 函数名称：plan_navigation
// 函数功能：通用路径规划入口
//           根据 NavPlanMode_t 分发到对应策略
// ==========================================
uint8 plan_navigation(uint8 map[MAP_ROWS][MAP_COLS],
                      int8 start_row,
                      int8 start_col,
                      int8 end_row,
                      int8 end_col,
                      NavPlanMode_t mode)
{
    switch (mode)
    {
        case NAV_PLAN_FREE:
            return plan_free_navigation(map, start_row, start_col, end_row, end_col);

        case NAV_PLAN_ORTHOGONAL:
            return plan_orthogonal_navigation(map, start_row, start_col, end_row, end_col);

        case NAV_PLAN_SMART:
        default:
            return smart_plan_navigation(map, start_row, start_col, end_row, end_col);
    }
}

// ==========================================
// 函数名称：plan_navigation_on_global_map
// 函数功能：对全局地图 grid_map 进行路径规划
//           这是 car_control 调用的顶层入口
// ==========================================
uint8 plan_navigation_on_global_map(int8 start_row,
                                    int8 start_col,
                                    int8 end_row,
                                    int8 end_col,
                                    NavPlanMode_t mode)
{
    return plan_navigation(grid_map, start_row, start_col, end_row, end_col, mode);
}

// =======================================================================
// push_box — 推箱子求解器 (融合自 Astar_test)
// =======================================================================

// ---- 方向偏移表 (4方向: 上/下/左/右) ----
const GridPos_t dir_offset[DIR_CNT] = {
    {-1, 0},  /* 上 */
    {1, 0},   /* 下 */
    {0, -1},  /* 左 */
    {0, 1}    /* 右 */
};

// ---- 推箱子规划失败诊断 ----
uint8  push_plan_fail_reason       = 0;
uint16 push_plan_box_mask          = 0;
uint16 push_plan_target_mask       = 0;
uint8  push_plan_valid_box_count   = 0;  // VB: 有效箱子数量
uint8  push_plan_valid_target_count = 0; // VT: 有效目标数量
uint8  push_plan_pair_count        = 0;  // PC: 可配对数量

// ---- 内部地图副本 + 跨阶段共享状态 ----
static char map_data[MAP_ROWS][MAP_COLS];
static char saved_working_map[MAP_ROWS][MAP_COLS];  // 侦察后保留的地图 (含炸弹效果)
static GridPos_t saved_origin_pos;                   // 原始起点 (推箱子阶段返回用)

// ---- 推箱子 A* 共享内存 ----
#define MAX_SHARED_PUSH_STATES 8192
static PushAStarState shared_push_states[MAX_SHARED_PUSH_STATES];
static int shared_push_heap[MAX_SHARED_PUSH_STATES];
static uint16 shared_push_g_cost[MAP_ROWS][MAP_COLS][MAP_ROWS][MAP_COLS];

// ---- 路点记录 ----
#define PLAN_PATH_MAX  512
static GridPos_t plan_raw_path[PLAN_PATH_MAX];
static uint16 plan_raw_count;

// ==========================================
// 函数名称：is_pos_valid
// 函数功能：判断坐标是否在地图范围内
// ==========================================
static uint8 is_pos_valid(GridPos_t pos) {
    return (pos.row < MAP_ROWS) && (pos.col < MAP_COLS);
}

// ==========================================
// 函数名称：is_outer_wall
// 函数功能：判断是否为外圈墙壁（地图边界不可炸毁）
// ==========================================
uint8 is_outer_wall(uint8 row, uint8 col) {
    return (row == 0) || (row == MAP_ROWS - 1) || (col == 0) || (col == MAP_COLS - 1);
}

// ==========================================
// 函数名称：bomb_explode
// 函数功能：炸弹爆炸 — 3×3 范围内的墙壁变为空地
//           外圈墙壁受保护不炸毁
// ==========================================
void bomb_explode(char map[MAP_ROWS][MAP_COLS], uint8 row, uint8 col) {
    for (int8 dr = -1; dr <= 1; dr++) {
        for (int8 dc = -1; dc <= 1; dc++) {
            int8 nr = (int8)row + dr;
            int8 nc = (int8)col + dc;
            if (nr < 0 || nr >= MAP_ROWS || nc < 0 || nc >= MAP_COLS) continue;
            if (is_outer_wall((uint8)nr, (uint8)nc)) continue;
            if (map[nr][nc] == '#') {
                map[nr][nc] = '-';
            }
        }
    }
}

// ==========================================
// 函数名称：update_pos_by_move
// 函数功能：根据移动结果更新玩家和箱子的位置
// ==========================================
static void update_pos_by_move(GridPos_t *player, GridPos_t *box, CarMoveResult *move_result) {
    if (player == NULL || move_result == NULL) return;
    player->col += move_result->total_dx;
    player->row += move_result->total_dy;
    if (box != NULL) {
        box->col += move_result->total_dx;
        box->row += move_result->total_dy;
    }
}

// ==========================================
// 函数名称：merge_manhattan_path
// 函数功能：将单步移动合并到分段路径中
//           连续同方向合并 steps，方向变化则新起一段
// ==========================================
static void merge_manhattan_path(CarMoveResult *result, int8 dx, int8 dy) {
    if (result->seg_count == 0) {
        result->segments[0].dx = dx;
        result->segments[0].dy = dy;
        result->segments[0].steps = 1;
        result->seg_count = 1;
        result->total_dx = dx;
        result->total_dy = dy;
        return;
    }
    CarMoveSegment *last_seg = &result->segments[result->seg_count - 1];
    if (last_seg->dx == dx && last_seg->dy == dy) {
        last_seg->steps++;
        result->total_dx += dx;
        result->total_dy += dy;
    } else {
        if (result->seg_count < 128) {
            result->segments[result->seg_count].dx = dx;
            result->segments[result->seg_count].dy = dy;
            result->segments[result->seg_count].steps = 1;
            result->seg_count++;
            result->total_dx += dx;
            result->total_dy += dy;
        }
    }
}

// ==========================================
// 函数名称：backtrack_to_move_result
// 函数功能：从 PushAStarState 队列回溯路径 → CarMoveResult
// ==========================================
static void backtrack_to_move_result(PushAStarState *queue, int end_idx, CarMoveResult *result) {
    memset(result, 0, sizeof(CarMoveResult));
    int idx = end_idx;
    static int8 path_dx[512];
    static int8 path_dy[512];
    uint16 path_len = 0;

    while (idx != -1 && path_len < 512) {
        if (queue[idx].parent != -1) {
            path_dx[path_len] = queue[idx].dx;
            path_dy[path_len] = queue[idx].dy;
            path_len++;
        }
        idx = queue[idx].parent;
    }

    for (int i = (int)path_len - 1; i >= 0; i--) {
        merge_manhattan_path(result, path_dx[i], path_dy[i]);
    }
}

// ==========================================
// 函数名称：scan_bombs
// 函数功能：扫描地图中所有炸弹位置
// ==========================================
uint8 scan_bombs(char map[MAP_ROWS][MAP_COLS], GridPos_t *bombs, uint8 max_bombs) {
    uint8 bomb_cnt = 0;
    for (uint8 r = 0; r < MAP_ROWS; r++) {
        for (uint8 c = 0; c < MAP_COLS; c++) {
            if (map[r][c] == BOMB_CHAR && bomb_cnt < max_bombs) {
                bombs[bomb_cnt].row = r;
                bombs[bomb_cnt].col = c;
                bomb_cnt++;
            }
        }
    }
    return bomb_cnt;
}

// ==========================================
// 函数名称：generate_sub_map_from_map
// 函数功能：从源地图生成推箱子专用子地图
//           清除动态元素(@ $ . *) → '-'，保留墙壁 '#'
//           当前配对的目标点 → '.'，当前箱子 → '$'
//           未处理箱子 → '#'（视为墙壁）
// ==========================================
void generate_sub_map_from_map(char sub_map[MAP_ROWS][MAP_COLS], char src_map[MAP_ROWS][MAP_COLS],
                                BoxTargetPair *curr_pair, BoxTargetPair *all_pairs, uint8 pair_cnt, uint8 curr_idx) {
    for (uint8 r = 0; r < MAP_ROWS; r++) {
        for (uint8 c = 0; c < MAP_COLS; c++) {
            char ch = src_map[r][c];
            if (ch == '@' || ch == '$' || ch == '.' || ch == BOMB_CHAR) {
                sub_map[r][c] = '-';
            } else {
                sub_map[r][c] = ch;
            }
        }
    }
    GridPos_t t = curr_pair->target_pos;
    if (is_pos_valid(t)) {
        sub_map[t.row][t.col] = '.';
    }
    for (uint8 i = 0; i < pair_cnt; i++) {
        GridPos_t b = all_pairs[i].box_pos;
        if (!is_pos_valid(b)) continue;
        if (i == curr_idx) {
            sub_map[b.row][b.col] = '$';   /* 当前要推的箱子 */
        } else if (i > curr_idx) {
            sub_map[b.row][b.col] = '#';   /* 未处理的箱子视为墙壁 */
        }
    }
}

// ==========================================
// move_astar_from_mode — 公共适配器: astar_search → CarMoveResult
// 说明：is_8_way=0 为 4方向, =1 为 8方向
//       所有 move_astar* 系列函数共用此核心逻辑
// ==========================================
static uint8 move_astar_from_mode(char map[MAP_ROWS][MAP_COLS],
                                  GridPos_t start,
                                  GridPos_t end,
                                  uint8 is_8_way,
                                  CarMoveResult *move_result)
{
    static GridPos_t raw_path[TOTAL_MAP_NODES];
    memset(move_result, 0, sizeof(CarMoveResult));

    uint16 path_len = astar_search(map, start, end, raw_path, is_8_way);
    if (path_len == 0) return 0;

    for (uint16 i = 0; i < path_len - 1; i++) {
        int8 dy = raw_path[i + 1].row - raw_path[i].row;
        int8 dx = raw_path[i + 1].col - raw_path[i].col;
        merge_manhattan_path(move_result, dx, dy);
    }

    return 1;
}

// ==========================================
// move_astar — 4方向适配器 (推箱子/推炸弹体系专用)
// ==========================================
uint8 move_astar(char map[MAP_ROWS][MAP_COLS], GridPos_t start, GridPos_t end, CarMoveResult *move_result)
{
    return move_astar_from_mode(map, start, end, 0, move_result);
}

// ==========================================
// move_astar_free — 8方向适配器 (侦察阶段自由移动)
// ==========================================
static uint8 move_astar_free(char map[MAP_ROWS][MAP_COLS],
                             GridPos_t start,
                             GridPos_t end,
                             CarMoveResult *move_result)
{
    return move_astar_from_mode(map, start, end, 1, move_result);
}

// ==========================================
// estimate_move_time_cost — 估算路径时间代价
// 说明：综合考虑移动步数和转弯次数
//       move_steps 权重 10 (移动耗时), turn_count 权重 15 (方向切换/加减速代价)
// ==========================================
static uint16 estimate_move_time_cost(CarMoveResult *r)
{
    uint16 move_steps = 0;
    uint16 turn_count = 0;

    if (r == NULL || r->seg_count == 0) return 0xFFFF;

    for (uint8 i = 0; i < r->seg_count; i++) {
        move_steps += r->segments[i].steps;
    }

    if (r->seg_count > 0) {
        turn_count = r->seg_count - 1;
    }

    return move_steps * 10 + turn_count * 15;
}

// ==========================================
// move_astar_smart — 智能选优: 同时跑 8方向和4方向, 按时间代价选优
// 说明：车自身自由移动使用 (非推物体场景)
//       8方向路径短但转弯可能多, 4方向步数多但转弯少
//       按实际时间代价模型选最优, 避免"8方向一定更好"的误判
// ==========================================
static uint8 move_astar_smart(char map[MAP_ROWS][MAP_COLS],
                              GridPos_t start,
                              GridPos_t end,
                              CarMoveResult *move_result)
{
    CarMoveResult move_8;
    CarMoveResult move_4;
    uint8 ok8;
    uint8 ok4;

    ok8 = move_astar_from_mode(map, start, end, 1, &move_8);
    ok4 = move_astar_from_mode(map, start, end, 0, &move_4);

    if (!ok8 && !ok4) return 0;

    if (ok8 && !ok4) {
        *move_result = move_8;
        return 1;
    }

    if (!ok8 && ok4) {
        *move_result = move_4;
        return 1;
    }

    if (estimate_move_time_cost(&move_8) <= estimate_move_time_cost(&move_4)) {
        *move_result = move_8;
    } else {
        *move_result = move_4;
    }

    return 1;
}

// ==========================================
// 函数名称：push_box_astar
// 函数功能：推箱子 A* 搜索 (min-heap, 状态空间: player+box)
//           搜索车推箱子到目标点的最优路径
// ==========================================
uint8 push_box_astar(char sub_map[MAP_ROWS][MAP_COLS], GridPos_t player, GridPos_t box,
                      GridPos_t target, CarMoveResult *push_result) {
    memset(shared_push_g_cost, 0xFF, sizeof(shared_push_g_cost));
    int heap_size = 0;
    int state_cnt = 0;

    #define HEAP_SWAP_PUSH(i, j) { int t = shared_push_heap[i]; shared_push_heap[i] = shared_push_heap[j]; shared_push_heap[j] = t; }
    #define G_COST(pr, pc, br, bc) shared_push_g_cost[pr][pc][br][bc]

    PushAStarState init;
    init.player = player;
    init.box = box;
    init.g = 0;
    init.f = abs(box.row - target.row) + abs(box.col - target.col)
           + abs(player.row - box.row) + abs(player.col - box.col);
    init.dx = 0;
    init.dy = 0;
    init.parent = -1;
    shared_push_states[state_cnt] = init;
    G_COST(player.row, player.col, box.row, box.col) = 0;

    shared_push_heap[heap_size] = state_cnt++;
    {
        int i = heap_size++;
        while (i > 0) {
            int p = (i - 1) / 2;
            if (shared_push_states[shared_push_heap[p]].f <= shared_push_states[shared_push_heap[i]].f) break;
            HEAP_SWAP_PUSH(p, i);
            i = p;
        }
    }

    while (heap_size > 0) {
        int top_idx = shared_push_heap[0];
        PushAStarState curr = shared_push_states[top_idx];
        shared_push_heap[0] = shared_push_heap[--heap_size];
        {
            int i = 0;
            while (1) {
                int left = 2 * i + 1;
                int right = 2 * i + 2;
                int smallest = i;
                if (left < heap_size && shared_push_states[shared_push_heap[left]].f < shared_push_states[shared_push_heap[smallest]].f) smallest = left;
                if (right < heap_size && shared_push_states[shared_push_heap[right]].f < shared_push_states[shared_push_heap[smallest]].f) smallest = right;
                if (smallest == i) break;
                HEAP_SWAP_PUSH(i, smallest);
                i = smallest;
            }
        }

        if (curr.box.row == target.row && curr.box.col == target.col) {
            backtrack_to_move_result(shared_push_states, top_idx, push_result);
            return 1;
        }

        for (uint8 d = 0; d < DIR_CNT; d++) {
            GridPos_t next_p = {curr.player.row + dir_offset[d].row, curr.player.col + dir_offset[d].col};
            if (!is_pos_valid(next_p)) continue;
            /* 情况1：普通移动（不推箱子） */
            if (sub_map[next_p.row][next_p.col] != '#' && !(next_p.row == curr.box.row && next_p.col == curr.box.col)) {
                uint16 new_g = curr.g + 1;
                if (new_g < G_COST(next_p.row, next_p.col, curr.box.row, curr.box.col)) {
                    G_COST(next_p.row, next_p.col, curr.box.row, curr.box.col) = new_g;
                    if (state_cnt >= MAX_SHARED_PUSH_STATES) continue;
                    PushAStarState next_state;
                    next_state.player = next_p;
                    next_state.box = curr.box;
                    next_state.g = new_g;
                    next_state.f = new_g + abs(curr.box.row - target.row) + abs(curr.box.col - target.col)
                                 + abs(next_p.row - curr.box.row) + abs(next_p.col - curr.box.col);
                    next_state.dx = dir_offset[d].col;
                    next_state.dy = dir_offset[d].row;
                    next_state.parent = top_idx;
                    shared_push_states[state_cnt] = next_state;
                    shared_push_heap[heap_size] = state_cnt++;
                    int i = heap_size++;
                    while (i > 0) {
                        int p = (i - 1) / 2;
                        if (shared_push_states[shared_push_heap[p]].f <= shared_push_states[shared_push_heap[i]].f) break;
                        HEAP_SWAP_PUSH(p, i);
                        i = p;
                    }
                }
            }
           /* 情况2：推箱子 */
            else if (next_p.row == curr.box.row && next_p.col == curr.box.col) {
                GridPos_t next_box = {curr.box.row + dir_offset[d].row, curr.box.col + dir_offset[d].col};
                if (!is_pos_valid(next_box)) continue;
                if (sub_map[next_box.row][next_box.col] == '#' || sub_map[next_box.row][next_box.col] == '$') continue;
                uint16 new_g = curr.g + 1;
                if (new_g < G_COST(next_p.row, next_p.col, next_box.row, next_box.col)) {
                    G_COST(next_p.row, next_p.col, next_box.row, next_box.col) = new_g;
                    if (state_cnt >= MAX_SHARED_PUSH_STATES) continue;
                    PushAStarState next_state;
                    next_state.player = next_p;
                    next_state.box = next_box;
                    next_state.g = new_g;
                    next_state.f = new_g + abs(next_box.row - target.row) + abs(next_box.col - target.col)
                                 + abs(next_p.row - next_box.row) + abs(next_p.col - next_box.col);
                    next_state.dx = dir_offset[d].col;
                    next_state.dy = dir_offset[d].row;
                    next_state.parent = top_idx;
                    shared_push_states[state_cnt] = next_state;
                    shared_push_heap[heap_size] = state_cnt++;
                    int i = heap_size++;
                    while (i > 0) {
                        int p = (i - 1) / 2;
                        if (shared_push_states[shared_push_heap[p]].f <= shared_push_states[shared_push_heap[i]].f) break;
                        HEAP_SWAP_PUSH(p, i);
                        i = p;
                    }
                }
            }
        }
    }
    #undef HEAP_SWAP_PUSH
    #undef G_COST
    return 0;
}

// ==========================================
// 函数名称：push_bomb_astar
// 函数功能：炸弹 A* — 推送炸弹到指定墙壁位置
//           与 push_box_astar 结构相同，但目标为墙壁格
// ==========================================
uint8 push_bomb_astar(char map[MAP_ROWS][MAP_COLS], GridPos_t player, GridPos_t bomb,
                       GridPos_t target_wall, CarMoveResult *push_result) {
    memset(shared_push_g_cost, 0xFF, sizeof(shared_push_g_cost));
    int heap_size = 0;
    int state_cnt = 0;

    #define HEAP_SWAP(i, j) { int t = shared_push_heap[i]; shared_push_heap[i] = shared_push_heap[j]; shared_push_heap[j] = t; }
    #define G_COST(pr, pc, br, bc) shared_push_g_cost[pr][pc][br][bc]

    PushAStarState init;
    init.player = player;
    init.box = bomb;
    init.g = 0;
    init.f = abs(bomb.row - target_wall.row) + abs(bomb.col - target_wall.col)
           + abs(player.row - bomb.row) + abs(player.col - bomb.col);
    init.dx = 0;
    init.dy = 0;
    init.parent = -1;
    shared_push_states[state_cnt] = init;
    G_COST(player.row, player.col, bomb.row, bomb.col) = 0;

    shared_push_heap[heap_size] = state_cnt++;
    {
        int i = heap_size++;
        while (i > 0) {
            int p = (i - 1) / 2;
            if (shared_push_states[shared_push_heap[p]].f <= shared_push_states[shared_push_heap[i]].f) break;
            HEAP_SWAP(p, i);
            i = p;
        }
    }

    while (heap_size > 0) {
        int top_idx = shared_push_heap[0];
        PushAStarState curr = shared_push_states[top_idx];
        shared_push_heap[0] = shared_push_heap[--heap_size];
        {
            int i = 0;
            while (1) {
                int left = 2 * i + 1;
                int right = 2 * i + 2;
                int smallest = i;
                if (left < heap_size && shared_push_states[shared_push_heap[left]].f < shared_push_states[shared_push_heap[smallest]].f) smallest = left;
                if (right < heap_size && shared_push_states[shared_push_heap[right]].f < shared_push_states[shared_push_heap[smallest]].f) smallest = right;
                if (smallest == i) break;
                HEAP_SWAP(i, smallest);
                i = smallest;
            }
        }

        if (curr.box.row == target_wall.row && curr.box.col == target_wall.col) {
            backtrack_to_move_result(shared_push_states, top_idx, push_result);
            return 1;
        }

        for (uint8 d = 0; d < DIR_CNT; d++) {
            GridPos_t next_p = {curr.player.row + dir_offset[d].row, curr.player.col + dir_offset[d].col};
            if (!is_pos_valid(next_p)) continue;

            if (map[next_p.row][next_p.col] != '#' && map[next_p.row][next_p.col] != '$'
                && map[next_p.row][next_p.col] != BOMB_CHAR
                && !(next_p.row == curr.box.row && next_p.col == curr.box.col)) {
                uint16 new_g = curr.g + 1;
                if (new_g < G_COST(next_p.row, next_p.col, curr.box.row, curr.box.col)) {
                    G_COST(next_p.row, next_p.col, curr.box.row, curr.box.col) = new_g;
                    if (state_cnt >= MAX_SHARED_PUSH_STATES) continue;
                    PushAStarState next_state;
                    next_state.player = next_p;
                    next_state.box = curr.box;
                    next_state.g = new_g;
                    next_state.f = new_g + abs(curr.box.row - target_wall.row) + abs(curr.box.col - target_wall.col)
                                 + abs(next_p.row - curr.box.row) + abs(next_p.col - curr.box.col);
                    next_state.dx = dir_offset[d].col;
                    next_state.dy = dir_offset[d].row;
                    next_state.parent = top_idx;
                    shared_push_states[state_cnt] = next_state;
                    shared_push_heap[heap_size] = state_cnt++;
                    int i = heap_size++;
                    while (i > 0) {
                        int p = (i - 1) / 2;
                        if (shared_push_states[shared_push_heap[p]].f <= shared_push_states[shared_push_heap[i]].f) break;
                        HEAP_SWAP(p, i);
                        i = p;
                    }
                }
            }
            else if (next_p.row == curr.box.row && next_p.col == curr.box.col) {
                GridPos_t next_bomb = {curr.box.row + dir_offset[d].row, curr.box.col + dir_offset[d].col};
                if (!is_pos_valid(next_bomb)) continue;

                uint8 is_goal = (next_bomb.row == target_wall.row && next_bomb.col == target_wall.col);
                if (!is_goal) {
                    if (map[next_bomb.row][next_bomb.col] != '-') continue;
                }

                uint16 new_g = curr.g + 1;
                if (new_g < G_COST(next_p.row, next_p.col, next_bomb.row, next_bomb.col)) {
                    G_COST(next_p.row, next_p.col, next_bomb.row, next_bomb.col) = new_g;
                    if (state_cnt >= MAX_SHARED_PUSH_STATES) continue;
                    PushAStarState next_state;
                    next_state.player = next_p;
                    next_state.box = next_bomb;
                    next_state.g = new_g;
                    next_state.f = new_g + abs(next_bomb.row - target_wall.row) + abs(next_bomb.col - target_wall.col)
                                 + abs(next_p.row - next_bomb.row) + abs(next_p.col - next_bomb.col);
                    next_state.dx = dir_offset[d].col;
                    next_state.dy = dir_offset[d].row;
                    next_state.parent = top_idx;
                    shared_push_states[state_cnt] = next_state;
                    shared_push_heap[heap_size] = state_cnt++;
                    int i = heap_size++;
                    while (i > 0) {
                        int p = (i - 1) / 2;
                        if (shared_push_states[shared_push_heap[p]].f <= shared_push_states[shared_push_heap[i]].f) break;
                        HEAP_SWAP(p, i);
                        i = p;
                    }
                }
            }
        }
    }
    #undef HEAP_SWAP
    #undef G_COST
    return 0;
}

// ==========================================
// 函数名称：find_best_bomb_target
// 函数功能：寻找最佳炸弹目标落点
//           遍历所有未用炸弹 × 所有墙壁格组合
//           优先选炸后能推箱成功的，否则选距离代价最小的
// ==========================================
uint8 find_best_bomb_target(char sub_map[MAP_ROWS][MAP_COLS], char working_map[MAP_ROWS][MAP_COLS],
                            GridPos_t player, GridPos_t box, GridPos_t target,
                            GridPos_t *bombs, uint8 bomb_cnt, uint8 *bomb_used,
                            uint8 *out_bomb_idx, GridPos_t *out_bomb_dest) {
    uint16 best_success_cost = 0xFFFF;
    uint16 best_fallback_cost = 0xFFFF;
    uint8  has_success  = 0;
    uint8  has_fallback = 0;
    uint8  fb_bomb_idx;
    GridPos_t fb_dest;
    char bomb_test_map[MAP_ROWS][MAP_COLS];
    char explode_test_map[MAP_ROWS][MAP_COLS];

    for (uint8 b = 0; b < bomb_cnt; b++) {
        if (bomb_used[b]) continue;
        GridPos_t bomb_pos = bombs[b];

        for (uint8 r = 1; r < MAP_ROWS - 1; r++) {
            for (uint8 c = 1; c < MAP_COLS - 1; c++) {
                if (working_map[r][c] != '#') continue;

                memcpy(bomb_test_map, sub_map, sizeof(bomb_test_map));
                bomb_test_map[box.row][box.col] = '#';
                bomb_test_map[target.row][target.col] = '-';
                bomb_test_map[bomb_pos.row][bomb_pos.col] = '-';
                bomb_test_map[r][c] = '#';

                CarMoveResult bomb_result;
                memset(&bomb_result, 0, sizeof(CarMoveResult));
                GridPos_t wall_target = {r, c};

                if (!push_bomb_astar(bomb_test_map, player, bomb_pos, wall_target, &bomb_result))
                    continue;

                GridPos_t player_after_bomb = player;
                player_after_bomb.col += bomb_result.total_dx;
                player_after_bomb.row += bomb_result.total_dy;

                memcpy(explode_test_map, sub_map, sizeof(explode_test_map));
                explode_test_map[bomb_pos.row][bomb_pos.col] = '-';
                for (int8 dr = -1; dr <= 1; dr++) {
                    for (int8 dc = -1; dc <= 1; dc++) {
                        int8 nr = (int8)r + dr;
                        int8 nc = (int8)c + dc;
                        if (nr < 0 || nr >= MAP_ROWS || nc < 0 || nc >= MAP_COLS) continue;
                        if (is_outer_wall((uint8)nr, (uint8)nc)) continue;
                        if (working_map[(uint8)nr][(uint8)nc] == '#') {
                            explode_test_map[(uint8)nr][(uint8)nc] = '-';
                        }
                    }
                }

                uint16 bomb_steps = 0;
                for (uint8 s = 0; s < bomb_result.seg_count; s++) {
                    bomb_steps += bomb_result.segments[s].steps;
                }

                CarMoveResult box_result;
                memset(&box_result, 0, sizeof(CarMoveResult));
                if (push_box_astar(explode_test_map, player_after_bomb, box, target, &box_result)) {
                    uint16 box_steps = 0;
                    for (uint8 s = 0; s < box_result.seg_count; s++) {
                        box_steps += box_result.segments[s].steps;
                    }
                    uint16 cost = bomb_steps + box_steps;
                    if (cost < best_success_cost) {
                        best_success_cost = cost;
                        *out_bomb_idx = b;
                        out_bomb_dest->row = r;
                        out_bomb_dest->col = c;
                        has_success = 1;
                    }
                } else {
                    uint16 d_box   = (uint16)(abs((int)r - (int)box.row) + abs((int)c - (int)box.col));
                    uint16 d_target = (uint16)(abs((int)r - (int)target.row) + abs((int)c - (int)target.col));
                    uint16 cost = bomb_steps + d_box + d_target;
                    if (cost < best_fallback_cost) {
                        best_fallback_cost = cost;
                        fb_bomb_idx = b;
                        fb_dest.row = r;
                        fb_dest.col = c;
                        has_fallback = 1;
                    }
                }
            }
        }
    }

    if (has_success) return 1;
    if (has_fallback) {
        *out_bomb_idx = fb_bomb_idx;
        *out_bomb_dest = fb_dest;
        return 1;
    }
    return 0;
}

// ==========================================
// 函数名称：scout_find_bomb_for_pos
// 函数功能：侦查阶段 — 寻找炸弹炸墙以到达目标位置
// ==========================================
static uint8 scout_find_bomb_for_pos(char working_map[MAP_ROWS][MAP_COLS], GridPos_t player, GridPos_t target_pos,
                                      GridPos_t *bombs, uint8 bomb_cnt, uint8 *bomb_used,
                                      uint8 *out_bomb_idx, GridPos_t *out_bomb_dest) {
    uint16 best_cost = 0xFFFF;
    uint8  found = 0;
    char bomb_test_map[MAP_ROWS][MAP_COLS];
    char explode_test_map[MAP_ROWS][MAP_COLS];

    for (uint8 b = 0; b < bomb_cnt; b++) {
        if (bomb_used[b]) continue;
        GridPos_t bomb_pos = bombs[b];

        for (uint8 r = 1; r < MAP_ROWS - 1; r++) {
            for (uint8 c = 1; c < MAP_COLS - 1; c++) {
                if (working_map[r][c] != '#') continue;

                memcpy(bomb_test_map, working_map, sizeof(bomb_test_map));
                for (uint8 rr = 0; rr < MAP_ROWS; rr++)
                    for (uint8 cc = 0; cc < MAP_COLS; cc++)
                        if (bomb_test_map[rr][cc] == '@' || bomb_test_map[rr][cc] == '.' || bomb_test_map[rr][cc] == BOMB_CHAR)
                            bomb_test_map[rr][cc] = '-';
                bomb_test_map[bomb_pos.row][bomb_pos.col] = '-';
                bomb_test_map[r][c] = '#';

                CarMoveResult bomb_result;
                memset(&bomb_result, 0, sizeof(CarMoveResult));
                if (!push_bomb_astar(bomb_test_map, player, bomb_pos, (GridPos_t){r, c}, &bomb_result))
                    continue;

                memcpy(explode_test_map, working_map, sizeof(explode_test_map));
                explode_test_map[bomb_pos.row][bomb_pos.col] = '-';
                for (int8 dr = -1; dr <= 1; dr++) {
                    for (int8 dc = -1; dc <= 1; dc++) {
                        int8 nr = (int8)r + dr, nc = (int8)c + dc;
                        if (nr < 0 || nr >= MAP_ROWS || nc < 0 || nc >= MAP_COLS) continue;
                        if (is_outer_wall((uint8)nr, (uint8)nc)) continue;
                        if (working_map[(uint8)nr][(uint8)nc] == '#')
                            explode_test_map[(uint8)nr][(uint8)nc] = '-';
                    }
                }

                CarMoveResult mv;
                GridPos_t player_after = player;
                player_after.col += bomb_result.total_dx;
                player_after.row += bomb_result.total_dy;
                if (move_astar_smart(explode_test_map, player_after, target_pos, &mv)) {
                    uint16 bomb_steps = 0;
                    for (uint8 s = 0; s < bomb_result.seg_count; s++)
                        bomb_steps += bomb_result.segments[s].steps;
                    if (bomb_steps < best_cost) {
                        best_cost = bomb_steps;
                        *out_bomb_idx = b;
                        *out_bomb_dest = (GridPos_t){r, c};
                        found = 1;
                    }
                }
            }
        }
    }
    return found;
}

// ==========================================
// 函数名称：collect_scout_positions
// 函数功能：收集所有需要侦察的位置 ($ 和 .)
//           🔴 不再依赖预设配对表，收集地图上所有箱子和目标点
//           🔴 UART4 摄像头将在侦察时实时识别数字图案
// ==========================================
static uint8 collect_scout_positions(char map[MAP_ROWS][MAP_COLS], GridPos_t *positions, uint8 *is_box_flags, uint8 max_cnt) {
    uint8 cnt = 0;
    // 先收集箱子 $
    for (uint8 r = 0; r < MAP_ROWS; r++) {
        for (uint8 c = 0; c < MAP_COLS; c++) {
            if (map[r][c] == '$' && cnt < max_cnt) {
                positions[cnt] = (GridPos_t){r, c};
                is_box_flags[cnt] = 1;
                cnt++;
            }
        }
    }
    // 再收集目标点 .
    for (uint8 r = 0; r < MAP_ROWS; r++) {
        for (uint8 c = 0; c < MAP_COLS; c++) {
            if (map[r][c] == '.' && cnt < max_cnt) {
                positions[cnt] = (GridPos_t){r, c};
                is_box_flags[cnt] = 0;
                cnt++;
            }
        }
    }
    return cnt;
}

// ==========================================
// 函数名称：mdist (曼哈顿距离) — 保留作为兜底
// ==========================================
static int mdist(GridPos_t a, GridPos_t b) {
    return abs((int)a.row - (int)b.row) + abs((int)a.col - (int)b.col);
}

// ==========================================
// 函数名称：move_astar_dist
// 函数功能：用真实 A* 步数计算两点距离（替代曼哈顿估计）
//           墙、箱子、炸弹造成的绕路会被真实计入
//           目标格若有障碍物（$ * @），临时视为空地
// 返回参数：A* 步数 (0xFFFF = 不可达)
// ==========================================
static uint16 move_astar_dist(char map[MAP_ROWS][MAP_COLS], GridPos_t a, GridPos_t b) {
    static CarMoveResult dummy;
    memset(&dummy, 0, sizeof(dummy));

    char orig = map[b.row][b.col];
    if (orig == '$' || orig == BOMB_CHAR || orig == '@') {
        map[b.row][b.col] = '-';
    }

    uint8 ok = move_astar_smart(map, a, b, &dummy);

    map[b.row][b.col] = orig;

    if (!ok) return 0xFFFF;

    return estimate_move_time_cost(&dummy);
}

// ==========================================
// 函数名称：plan_scout_order
// 函数功能：侦查顺序规划 — A*距离矩阵 + 最近邻 + 2-opt 局部优化
//           🔴 使用真实 A* 步数替代曼哈顿距离，墙/箱/炸弹绕路真实计入
//           新增 map 参数：传入 working_map 用于 A* 距离计算
// ==========================================
static void plan_scout_order(GridPos_t *positions, uint8 *is_box,
                             uint8 cnt, GridPos_t start,
                             char map[MAP_ROWS][MAP_COLS]) {
    if (cnt == 0) return;

    // 预计算距离矩阵 (static 避免 MCU 栈溢出)
    static uint16 dist[33][32];
    static GridPos_t sorted_pos[32];
    static uint8 sorted_box[32];
    static uint8 sorted_orig[32];  // sorted_pos[i] 对应原始 positions 中的索引
    uint8 visited[32] = {0};

    #define GET_DIST(from_orig, to_idx) \
        ((from_orig) == cnt ? dist[cnt][to_idx] : dist[from_orig][to_idx])

    // ---- 预计算: start → 每个位置 ----
    for (uint8 j = 0; j < cnt; j++) {
        dist[cnt][j] = move_astar_dist(map, start, positions[j]);
    }

    // ---- 预计算: 每个位置 → 每个位置 ----
    for (uint8 i = 0; i < cnt; i++) {
        for (uint8 j = 0; j < cnt; j++) {
            if (i == j) {
                dist[i][j] = 0;
            } else {
                dist[i][j] = move_astar_dist(map, positions[i], positions[j]);
            }
        }
    }

    // ---- 贪心最近邻 (基于 A* 距离矩阵) ----
    uint8 prev_orig = cnt;  // 从 start 开始
    for (uint8 i = 0; i < cnt; i++) {
        uint16 best_dist = 0xFFFF;
        uint8  best_idx = 0;
        uint8  found_reachable = 0;
        for (uint8 j = 0; j < cnt; j++) {
            if (visited[j]) continue;
            uint16 d = GET_DIST(prev_orig, j);
            if (d < best_dist) { best_dist = d; best_idx = j; }
            if (d < 0xFFF0) found_reachable = 1;
        }
        // 全部不可达 → 曼哈顿距离兜底
        if (!found_reachable) {
            best_dist = 0xFFFF;
            for (uint8 j = 0; j < cnt; j++) {
                if (visited[j]) continue;
                uint16 d = (uint16)(mdist((prev_orig == cnt) ? start : positions[prev_orig], positions[j]));
                if (d < best_dist) { best_dist = d; best_idx = j; }
            }
        }
        sorted_pos[i]  = positions[best_idx];
        sorted_box[i]  = is_box[best_idx];
        sorted_orig[i] = best_idx;
        prev_orig = best_idx;
        visited[best_idx] = 1;
    }

    // ---- 2-opt 局部优化 (基于 A* 距离矩阵) ----
    {
        uint8 improved = 1;
        while (improved) {
            improved = 0;
            for (int i = -1; i < (int)cnt - 1; i++) {
                uint8 i_node  = (i == -1) ? cnt : sorted_orig[i];
                uint8 i_next_orig = sorted_orig[i + 1];

                for (int j = i + 1; j < (int)cnt - 1; j++) {
                    uint8 j_node       = sorted_orig[j];
                    uint8 j_next_orig  = sorted_orig[j + 1];

                    // 跳过不可达边，避免 uint16 溢出
                    uint16 d1 = GET_DIST(i_node, i_next_orig);
                    uint16 d2 = GET_DIST(j_node, j_next_orig);
                    uint16 d3 = GET_DIST(i_node, j_node);
                    uint16 d4 = GET_DIST(i_next_orig, j_next_orig);
                    if (d1 >= 0xFFF0 || d2 >= 0xFFF0 || d3 >= 0xFFF0 || d4 >= 0xFFF0) continue;

                    // 2-opt 边交换: 移除 (i→i+1) + (j→j+1), 新增 (i→j) + (i+1→j+1)
                    uint32 cur = (uint32)d1 + (uint32)d2;
                    uint32 nxt = (uint32)d3 + (uint32)d4;

                    if (nxt < cur) {
                        int L = i + 1, R = j;
                        while (L < R) {
                            GridPos_t tp = sorted_pos[L]; sorted_pos[L] = sorted_pos[R]; sorted_pos[R] = tp;
                            uint8 tb = sorted_box[L]; sorted_box[L] = sorted_box[R]; sorted_box[R] = tb;
                            uint8 to = sorted_orig[L]; sorted_orig[L] = sorted_orig[R]; sorted_orig[R] = to;
                            L++; R--;
                        }
                        improved = 1;
                    }
                }
            }
        }
    }

    #undef GET_DIST

    memcpy(positions, sorted_pos,  cnt * sizeof(GridPos_t));
    memcpy(is_box,    sorted_box,  cnt * sizeof(uint8));
}

// ==========================================
// 函数名称：face_yaw_to_target
// 函数功能：计算车在 from 格、面朝 target 格所需的偏航角
//           🔴 车头 (车体 Y+) 正对目标格
//           全局坐标系: col+ (右)=全局+X=yaw270, row+ (下)=全局+Y=yaw180
// ==========================================
static float face_yaw_to_target(GridPos_t from, GridPos_t target) {
    int8 dr = target.row - from.row;
    int8 dc = target.col - from.col;

    if (dc ==  1) return 270.0f; // 目标在右 → 车头向右
    if (dc == -1) return 90.0f;  // 目标在左 → 车头向左
    if (dr ==  1) return 180.0f; // 目标在下 → 车头向下
    if (dr == -1) return 0.0f;   // 目标在上 → 车头向上

    return -1.0f; // 无效方向
}

// ==========================================
// 函数名称：scout_accept_number
// 函数功能：验证 UART4 识别到的数字是否合法
//           箱子: 10~19 → id = raw - 10
//           目标: 0~9   → id = raw
// ==========================================
uint8 scout_accept_number(uint8 raw, uint8 is_box, uint8 *out_id) {
    if (is_box) {
        if (raw >= 10 && raw <= 19) {
            *out_id = raw - 10;
            return 1;
        }
    } else {
        if (raw <= 9) {
            *out_id = raw;
            return 1;
        }
    }
    return 0;
}

// ==========================================
// 内部辅助: 将 CarMoveResult 追加为 Global_Nav_Path 米制路点
// row/col 是当前网格坐标 (会被更新), 所有路点 target_yaw = -1
// ==========================================
static void add_move_segments_to_nav_path(CarMoveResult *move, int8 *row, int8 *col) {
    for (uint8 si = 0; si < move->seg_count; si++) {
        int8 dy = move->segments[si].dy;
        int8 dx = move->segments[si].dx;
        uint8 steps = move->segments[si].steps;

        for (uint8 st = 0; st < steps; st++) {
            *row += dy;
            *col += dx;
        }

        if (Global_Nav_Path.count < MAX_WAYPOINTS) {
            float wx, wy;
            map_grid_to_meter(*row, *col, &wx, &wy);
            Global_Nav_Path.points[Global_Nav_Path.count].target_x = wx;
            Global_Nav_Path.points[Global_Nav_Path.count].target_y = wy;
            Global_Nav_Path.points[Global_Nav_Path.count].target_yaw = -1.0f;
            Global_Nav_Path.count++;
        }
    }
}

// ==========================================
// 函数名称：build_correct_pairs
// 函数功能：按识别号码配对箱子和目标
//           🔴 箱子编号 10~19 → id 0~9, 目标编号 0~9 → id 0~9
//           同 id 的配成一对
// ==========================================
uint8 build_correct_pairs(ScannedResult *result, BoxTargetPair *pairs) {
    uint8 pair_cnt = 0;
    // 🔴 从 0 开始 (配对 id 为 0~9)
    for (uint8 id = 0; id <= 9; id++) {
        if (result->box_found[id] && result->target_found[id]) {
            pairs[pair_cnt].box_pos    = result->boxes[id];
            pairs[pair_cnt].target_pos = result->targets[id];
            pair_cnt++;
        }
    }
    return pair_cnt;
}

// ==========================================
// 函数名称：box_push_main_with_pairs
// 函数功能：箱子推送主函数（使用预配对列表）
//           逐对推箱子，必要时用炸弹破墙
// ==========================================
uint8 box_push_main_with_pairs(char map[MAP_ROWS][MAP_COLS], char working_map[MAP_ROWS][MAP_COLS],
                                CarMoveResult *final_result, BoxTargetPair *pairs, uint8 pair_cnt,
                                GridPos_t start_pos) {
    GridPos_t player;
    GridPos_t bombs[8] = {{0}};
    uint8 bomb_used[8] = {0};
    char sub_map[MAP_ROWS][MAP_COLS] = {{0}};
    char bomb_sub_map[MAP_ROWS][MAP_COLS] = {{0}};
    char return_map[MAP_ROWS][MAP_COLS] = {{0}};
    CarMoveResult tmp_result;
    CarMoveResult bomb_result;
    CarMoveResult return_result;

    memset(final_result, 0, sizeof(CarMoveResult));

    player = (GridPos_t){0, 0};
    for (uint8 r = 0; r < MAP_ROWS; r++)
        for (uint8 c = 0; c < MAP_COLS; c++)
            if (working_map[r][c] == '@') { player.row = r; player.col = c; break; }

    uint8 bomb_cnt = scan_bombs(working_map, bombs, 8);

    for (uint8 i = 0; i < pair_cnt; i++) {
        memset(&tmp_result, 0, sizeof(CarMoveResult));
        generate_sub_map_from_map(sub_map, working_map, &pairs[i], pairs, pair_cnt, i);

        for (uint8 b = 0; b < bomb_cnt; b++) {
            if (!bomb_used[b] && is_pos_valid(bombs[b])) {
                if (sub_map[bombs[b].row][bombs[b].col] == '-') {
                    sub_map[bombs[b].row][bombs[b].col] = '#';
                }
            }
        }

        while (1) {
            memset(&tmp_result, 0, sizeof(CarMoveResult));
            if (push_box_astar(sub_map, player, pairs[i].box_pos, pairs[i].target_pos, &tmp_result)) {
                for (uint8 s = 0; s < tmp_result.seg_count; s++) {
                    if (final_result->seg_count >= 128) break;
                    final_result->segments[final_result->seg_count] = tmp_result.segments[s];
                    final_result->seg_count++;
                    final_result->total_dx += tmp_result.segments[s].dx * tmp_result.segments[s].steps;
                    final_result->total_dy += tmp_result.segments[s].dy * tmp_result.segments[s].steps;
                }
                update_pos_by_move(&player, &pairs[i].box_pos, &tmp_result);
                break;
            }

            if (bomb_cnt == 0) return 0;

            GridPos_t best_wall;
            uint8 selected_bomb = 0xFF;
            memset(&best_wall, 0, sizeof(GridPos_t));
            if (!find_best_bomb_target(sub_map, working_map, player,
                                        pairs[i].box_pos, pairs[i].target_pos,
                                        bombs, bomb_cnt, bomb_used,
                                        &selected_bomb, &best_wall))
                return 0;
            GridPos_t bomb = bombs[selected_bomb];

            memcpy(bomb_sub_map, sub_map, sizeof(bomb_sub_map));
            bomb_sub_map[pairs[i].box_pos.row][pairs[i].box_pos.col] = '#';
            bomb_sub_map[pairs[i].target_pos.row][pairs[i].target_pos.col] = '-';
            bomb_sub_map[bomb.row][bomb.col] = '-';
            bomb_sub_map[best_wall.row][best_wall.col] = '#';

            memset(&bomb_result, 0, sizeof(CarMoveResult));
            if (!push_bomb_astar(bomb_sub_map, player, bomb, best_wall, &bomb_result))
                return 0;

            for (uint8 s = 0; s < bomb_result.seg_count; s++) {
                if (final_result->seg_count >= 128) break;
                final_result->segments[final_result->seg_count] = bomb_result.segments[s];
                final_result->seg_count++;
                final_result->total_dx += bomb_result.segments[s].dx * bomb_result.segments[s].steps;
                final_result->total_dy += bomb_result.segments[s].dy * bomb_result.segments[s].steps;
            }

            update_pos_by_move(&player, &bomb, &bomb_result);
            bomb_explode(working_map, best_wall.row, best_wall.col);
            bomb_used[selected_bomb] = 1;

            for (uint8 b = 0; b < bomb_cnt; b++) {
                if (bomb_used[b] && is_pos_valid(bombs[b])) {
                    if (working_map[bombs[b].row][bombs[b].col] == BOMB_CHAR)
                        working_map[bombs[b].row][bombs[b].col] = '-';
                }
            }

            generate_sub_map_from_map(sub_map, working_map, &pairs[i], pairs, pair_cnt, i);
            for (uint8 b = 0; b < bomb_cnt; b++) {
                if (!bomb_used[b] && is_pos_valid(bombs[b])) {
                    if (sub_map[bombs[b].row][bombs[b].col] == '-')
                        sub_map[bombs[b].row][bombs[b].col] = '#';
                }
            }
        }
    }

    /* 最终返回路径：回到原始发车位置 */
    for (uint8 r = 0; r < MAP_ROWS; r++) {
        for (uint8 c = 0; c < MAP_COLS; c++) {
            return_map[r][c] = (working_map[r][c] == '#') ? '#' : '-';
        }
    }
    memset(&return_result, 0, sizeof(CarMoveResult));
    if (move_astar_smart(return_map, player, start_pos, &return_result)) {
        for (uint8 s = 0; s < return_result.seg_count; s++) {
            if (final_result->seg_count >= 128) break;
            final_result->segments[final_result->seg_count] = return_result.segments[s];
            final_result->seg_count++;
            final_result->total_dx += return_result.segments[s].dx * return_result.segments[s].steps;
            final_result->total_dy += return_result.segments[s].dy * return_result.segments[s].steps;
        }
    }
    return 1;
}

// =======================================================================
// push_box_plan 内部路点记录
// =======================================================================

// 记录一个网格位置（去重连续重复）
static void plan_record_pos(int8 row, int8 col) {
    if (plan_raw_count > 0) {
        GridPos_t *last = &plan_raw_path[plan_raw_count - 1];
        if (last->row == row && last->col == col) return;
    }
    if (plan_raw_count < PLAN_PATH_MAX) {
        plan_raw_path[plan_raw_count].row = row;
        plan_raw_path[plan_raw_count].col = col;
        plan_raw_count++;
    }
}

// 从 CarMoveResult 追加每一步到 raw 数组
static void plan_record_segments(CarMoveResult *r, int8 *row, int8 *col) {
    for (uint8 si = 0; si < r->seg_count; si++) {
        for (uint8 st = 0; st < r->segments[si].steps; st++) {
            *row += r->segments[si].dy;
            *col += r->segments[si].dx;
            plan_record_pos(*row, *col);
        }
    }
}

// 从 player 直接寻路到 target，路径追加到 plan_raw_path
// 相比 move_astar→CarMoveResult→plan_record_segments 迂回路线，直达 plan_raw_path
// 返回: 1=成功 (player 已更新为 target), 0=无路径
static uint8 move_and_record_path(char map[MAP_ROWS][MAP_COLS], GridPos_t *player, GridPos_t target) {
    static GridPos_t mr_raw_path[TOTAL_MAP_NODES];
    uint16 path_len = astar_search(map, *player, target, mr_raw_path, 0); // 4方向
    if (path_len == 0) return 0;

    // 跳过起点 [0]，从 [1] 开始记录
    for (uint16 i = 1; i < path_len; i++) {
        plan_record_pos(mr_raw_path[i].row, mr_raw_path[i].col);
    }
    *player = target;
    return 1;
}

// 最终输出：grid path → Global_Nav_Path
// 直接复用 filter_orthogonal（统一路径合并+米制转换逻辑）
static void plan_flush_to_nav_path(void) {
    filter_orthogonal(plan_raw_path, plan_raw_count);
}

// =======================================================================
// 🔴🔴🔴 plan_scout_path — 阶段1: 仅规划侦察路径 🔴🔴🔴
// 流程: 复制地图 → 收集所有 $ 和 . → 规划侦察顺序 → 输出路点 (带 target_yaw)
// 输出: Global_Nav_Path (侦察路点, 每个侦察终端路点带 target_yaw 用于旋转面向物体)
//       items[] 填充侦察元数据, item_cnt 返回侦察点数量
//       saved_working_map / saved_origin_pos 保存供阶段2使用
// 返回: 1=成功, 0=失败
// =======================================================================
uint8 plan_scout_path(uint8 cam_map[MAP_ROWS][MAP_COLS], ScoutItem_t *items, uint8 *item_cnt) {
    // ==== 1. 复制摄像头地图到内部 map_data ====
    for (uint8 r = 0; r < MAP_ROWS; r++) {
        for (uint8 c = 0; c < MAP_COLS; c++) {
            map_data[r][c] = (char)cam_map[r][c];
        }
    }

    // ==== 2. 清空输出 ====
    Global_Nav_Path.count = 0;
    *item_cnt = 0;

    // ==== 3. 找玩家位置 ====
    GridPos_t player = {0, 0};
    {
        uint8 found = 0;
        for (uint8 r = 0; r < MAP_ROWS && !found; r++) {
            for (uint8 c = 0; c < MAP_COLS && !found; c++) {
                if (map_data[r][c] == '@') {
                    player.row = r;
                    player.col = c;
                    found = 1;
                }
            }
        }
        if (!found) return 0;
    }

    // 保存原始起点 (推箱子阶段返回用)
    saved_origin_pos = player;

    // ==== 4. 添加起点路点 ====
    {
        float sx, sy;
        map_grid_to_meter(player.row, player.col, &sx, &sy);
        Global_Nav_Path.points[0].target_x = sx;
        Global_Nav_Path.points[0].target_y = sy;
        Global_Nav_Path.points[0].target_yaw = -1.0f;
        Global_Nav_Path.count = 1;
    }

    // ==== 5. 构建 working_map ====
    char working_map[MAP_ROWS][MAP_COLS];
    memcpy(working_map, map_data, sizeof(working_map));

    // ==== 6. 收集侦察目标 (所有 $ 和 .) ====
    GridPos_t positions[32];
    uint8 is_box_flags[32];
    uint8 cnt = collect_scout_positions(map_data, positions, is_box_flags, 32);

    if (cnt == 0) {
        // 无侦察目标 → 保存空地图, 直接返回成功
        memcpy(saved_working_map, working_map, sizeof(saved_working_map));
        return (Global_Nav_Path.count > 0) ? 1 : 0;
    }

    // ==== 7. 侦查顺序规划 (A* 距离矩阵 + 最近邻 + 2-opt) ====
    plan_scout_order(positions, is_box_flags, cnt, player, working_map);

    // ==== 8. 扫描炸弹 ====
    GridPos_t bombs[8];
    uint8 bomb_used[8] = {0};
    uint8 bomb_cnt = scan_bombs(working_map, bombs, 8);

    // ==== 9. 依次为每个侦察目标规划路径 + 输出路点 ====
    for (uint8 idx = 0; idx < cnt; idx++) {
        GridPos_t target_pos = positions[idx];
        uint8 has_adj = 0;
        uint8 reachable = 0;
        GridPos_t chosen_adj = {0, 0};

        // 反复尝试，必要时用炸弹破墙
        while (1) {
            has_adj = 0;
            reachable = 0;
            uint16 best_steps = 0xFFFF;
            CarMoveResult best_move;
            memset(&best_move, 0, sizeof(best_move));

            // 🔴 遍历四个邻格，全试 A*，选真实步数最短
            for (uint8 d = 0; d < DIR_CNT; d++) {
                GridPos_t adj = {target_pos.row + dir_offset[d].row, target_pos.col + dir_offset[d].col};
                if (!is_pos_valid(adj)) continue;
                if (is_outer_wall(adj.row, adj.col)) continue;

                char cell = working_map[adj.row][adj.col];

                if (cell == '-' || cell == '.') {
                    if (!has_adj) {
                        chosen_adj = adj;
                        has_adj = 1;
                    }

                    CarMoveResult test_move;
                    memset(&test_move, 0, sizeof(test_move));

                    if (move_astar_smart(working_map, player, adj, &test_move)) {
                        uint16 steps = 0;
                        for (uint8 s = 0; s < test_move.seg_count; s++) {
                            steps += test_move.segments[s].steps;
                        }

                        if (steps < best_steps) {
                            best_steps = steps;
                            best_move = test_move;
                            reachable = 1;
                            chosen_adj = adj;
                        }
                    }
                } else if (cell == '#' && !has_adj) {
                    chosen_adj = adj;
                    has_adj = 1;
                }
            }

            if (reachable) {
                // 🔴 记录移动路径到 Global_Nav_Path
                if (best_move.seg_count == 0) {
                    // 零步移动: 已在扫描格 — 显式追加一个路点承载 target_yaw
                    if (Global_Nav_Path.count > 0 && Global_Nav_Path.count < MAX_WAYPOINTS) {
                        float wx, wy;
                        map_grid_to_meter(player.row, player.col, &wx, &wy);
                        Global_Nav_Path.points[Global_Nav_Path.count].target_x = wx;
                        Global_Nav_Path.points[Global_Nav_Path.count].target_y = wy;
                        Global_Nav_Path.points[Global_Nav_Path.count].target_yaw = -1.0f;
                        Global_Nav_Path.count++;
                    }
                } else {
                    add_move_segments_to_nav_path(&best_move, &player.row, &player.col);
                }

                // 🔴 最后一个路点设置 target_yaw (旋转面向目标物体)
                if (Global_Nav_Path.count > 0) {
                    float syaw = face_yaw_to_target(chosen_adj, target_pos);
                    Global_Nav_Path.points[Global_Nav_Path.count - 1].target_yaw = syaw;
                }
                break;
            }
            if (!has_adj) break;

            // 所有邻格都不可达 → 需要炸弹破墙
            if (bomb_cnt == 0) return 0;

            uint8 sel_bomb;
            GridPos_t wall;
            if (!scout_find_bomb_for_pos(working_map, player, chosen_adj,
                                          bombs, bomb_cnt, bomb_used,
                                          &sel_bomb, &wall))
                return 0;

            // 构建炸弹推送测试地图
            char bomb_map[MAP_ROWS][MAP_COLS];
            memcpy(bomb_map, working_map, sizeof(bomb_map));
            bomb_map[bombs[sel_bomb].row][bombs[sel_bomb].col] = '-';
            bomb_map[wall.row][wall.col] = '#';
            for (uint8 rr = 0; rr < MAP_ROWS; rr++)
                for (uint8 cc = 0; cc < MAP_COLS; cc++)
                    if (bomb_map[rr][cc] == '@' || bomb_map[rr][cc] == '.' || bomb_map[rr][cc] == BOMB_CHAR)
                        bomb_map[rr][cc] = '-';

            CarMoveResult bomb_move;
            memset(&bomb_move, 0, sizeof(CarMoveResult));
            if (!push_bomb_astar(bomb_map, player, bombs[sel_bomb], wall, &bomb_move))
                return 0;

            // 记录炸弹推送路径
            add_move_segments_to_nav_path(&bomb_move, &player.row, &player.col);

            // 爆炸 + 更新 working_map
            bomb_explode(working_map, wall.row, wall.col);
            bomb_used[sel_bomb] = 1;
            for (uint8 bb = 0; bb < bomb_cnt; bb++)
                if (bomb_used[bb] && working_map[bombs[bb].row][bombs[bb].col] == BOMB_CHAR)
                    working_map[bombs[bb].row][bombs[bb].col] = '-';
        }

        if (!reachable && !has_adj) continue;

        // 🔴 记录侦察元数据 (号码由 UART4 实时识别, 此处仅占位)
        items[*item_cnt].object_pos = target_pos;
        items[*item_cnt].scan_pos   = chosen_adj;
        items[*item_cnt].scan_yaw   = face_yaw_to_target(chosen_adj, target_pos);
        items[*item_cnt].is_box     = is_box_flags[idx];
        items[*item_cnt].id         = 0xFF;  // 未识别
        items[*item_cnt].valid      = 0;
        (*item_cnt)++;
    }

    // ==== 10. 保存 working_map 状态 (供阶段2使用) ====
    // 更新玩家位置
    for (uint8 r = 0; r < MAP_ROWS; r++)
        for (uint8 c = 0; c < MAP_COLS; c++)
            if (working_map[r][c] == '@') working_map[r][c] = '-';
    working_map[player.row][player.col] = '@';
    memcpy(saved_working_map, working_map, sizeof(saved_working_map));

    return (Global_Nav_Path.count > 0) ? 1 : 0;
}

// =======================================================================
// 🔴🔴🔴 push_box_plan_from_scout — 阶段2: 根据侦察结果规划推箱子路径 🔴🔴🔴
// 前提: plan_scout_path 已执行且 saved_working_map 已保存
//       items[] 中 id/valid 已由 UART4 实时识别填充
// 流程: 从 ScoutItem_t 构建配对 → 逐对推箱子 → 输出路点
// 输出: Global_Nav_Path (推箱子路点序列)
// 返回: 1=成功, 0=失败
// =======================================================================
uint8 push_box_plan_from_scout(uint8 cam_map[MAP_ROWS][MAP_COLS], ScoutItem_t *items, uint8 item_cnt) {
    Global_Nav_Path.count = 0;
    push_plan_fail_reason       = 0;
    push_plan_box_mask          = 0;
    push_plan_target_mask       = 0;
    push_plan_valid_box_count   = 0;
    push_plan_valid_target_count = 0;
    push_plan_pair_count        = 0;

    // 🔴 预计算识别掩码 + 计数 (在配对逻辑之前, 失败时也能通过 Page2 诊断)
    for (uint8 i = 0; i < item_cnt; i++) {
        if (!items[i].valid) continue;
        uint8 id = items[i].id;
        if (id > 9) continue;
        if (items[i].is_box) {
            push_plan_box_mask |= (1u << id);
            push_plan_valid_box_count++;
        } else {
            push_plan_target_mask |= (1u << id);
            push_plan_valid_target_count++;
        }
    }

    if (item_cnt == 0) { push_plan_fail_reason = 1; return 0; }

    // ==== 1. 从 ScoutItem_t 构建 ScannedResult → 配对 ====
    ScannedResult scanned;
    memset(&scanned, 0, sizeof(scanned));

    for (uint8 i = 0; i < item_cnt; i++) {
        if (!items[i].valid) continue;  // 跳过未识别的
        uint8 id = items[i].id;
        if (id > 9) continue;           // 无效 id
        if (items[i].is_box) {
            if (scanned.box_found[id]) {
                push_plan_fail_reason = 2;  // 🔴 重复箱子 ID
                return 0;
            }
            scanned.boxes[id] = items[i].object_pos;
            scanned.box_found[id] = 1;
        } else {
            if (scanned.target_found[id]) {
                push_plan_fail_reason = 3;  // 🔴 重复目标 ID
                return 0;
            }
            scanned.targets[id] = items[i].object_pos;
            scanned.target_found[id] = 1;
        }
    }

    BoxTargetPair pairs[16];
    uint8 pair_cnt = build_correct_pairs(&scanned, pairs);
    push_plan_pair_count = pair_cnt;
    if (pair_cnt == 0) { push_plan_fail_reason = 4; return 0; }

    // ==== 2. 从 saved_working_map 找当前玩家位置 ====
    GridPos_t player = {0, 0};
    {
        uint8 found = 0;
        for (uint8 r = 0; r < MAP_ROWS && !found; r++) {
            for (uint8 c = 0; c < MAP_COLS && !found; c++) {
                if (saved_working_map[r][c] == '@') {
                    player.row = r;
                    player.col = c;
                    found = 1;
                }
            }
        }
        if (!found) { push_plan_fail_reason = 5; return 0; }
    }

    // ==== 3. 使用 plan_raw_path 记录推箱子路径 ====
    plan_raw_count = 0;
    memset(plan_raw_path, 0, sizeof(plan_raw_path));

    // 记录起点
    plan_record_pos(player.row, player.col);

    // ==== 4. 执行推箱子 (使用保存的地图) ====
    {
        CarMoveResult final_result;
        memset(&final_result, 0, sizeof(CarMoveResult));

        if (!box_push_main_with_pairs(saved_working_map, saved_working_map,
                                       &final_result, pairs, pair_cnt,
                                       saved_origin_pos)) {
            push_plan_fail_reason = 6;  // 🔴 推箱子求解失败
            return 0;
        }

        plan_record_segments(&final_result, &player.row, &player.col);
    }

    // ==== 5. 输出 → Global_Nav_Path ====
    plan_flush_to_nav_path();

    if (Global_Nav_Path.count == 0) { push_plan_fail_reason = 7; return 0; }
    return 1;
}

// =======================================================================
// push_box_plan — 兼容旧接口 (内部调用 plan_scout_path)
// ⚠️ 新代码不推荐使用, 请使用两阶段 API:
//    plan_scout_path() → 执行侦察 → push_box_plan_from_scout()
// =======================================================================
uint8 push_box_plan(uint8 cam_map[MAP_ROWS][MAP_COLS]) {
    // 使用临时 ScoutItem_t 数组 (兼容模式, 无 UART4 识别)
    static ScoutItem_t compat_items[32];
    uint8 item_cnt = 0;

    // 阶段1: 规划侦察路径
    if (!plan_scout_path(cam_map, compat_items, &item_cnt)) {
        return 0;
    }

    // 🔴 兼容模式: 无 UART4 实时识别, 直接返回侦察路径
    // (如果后续有伪识别逻辑可在此注入)
    return (Global_Nav_Path.count > 0) ? 1 : 0;
}
