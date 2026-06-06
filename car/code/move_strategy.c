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
//           不可通过: # (墙壁)  $ (箱子)  越界
// ==========================================
static inline uint8 is_walkable(uint8 map[MAP_ROWS][MAP_COLS], int8 row, int8 col) {
    if (row < 0 || row >= MAP_ROWS || col < 0 || col >= MAP_COLS) return 0;
    if (map[row][col] == '#' || map[row][col] == '$') return 0;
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
// 函数名称：astar_search
// 函数功能：A* 寻路算法 (支持 4/8 方向)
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
    static int16 open_list[TOTAL_STATES]; // 开放列表 (最小堆待优化)
    uint16 open_count = 0;

    // 初始化起点节点
    int16 start_idx = get_state_idx(start.row, start.col, -1);
    Node_Pool[start_idx].row = start.row;
    Node_Pool[start_idx].col = start.col;
    Node_Pool[start_idx].h_cost = calc_h_cost(start.row, start.col, end.row, end.col, is_8_way);
    Node_Pool[start_idx].f_cost = Node_Pool[start_idx].h_cost;
    Node_Pool[start_idx].parent_idx = -1;
    Node_Pool[start_idx].dir_in = -1;
    Node_Pool[start_idx].state = 1; // 开放

    open_list[open_count++] = start_idx;
    uint8 dir_limit = is_8_way ? 8 : 4;
    int16 trace_idx = -1;

    // ---- A* 主循环 ----
    while (open_count > 0) {
        // 从开放列表中找最小 f_cost 节点
        uint16 min_f = 0xFFFF;
        uint16 curr_open_idx = 0;
        int16 curr_idx = -1;
        for (uint16 i = 0; i < open_count; i++) {
            if (Node_Pool[open_list[i]].f_cost < min_f) {
                min_f = Node_Pool[open_list[i]].f_cost;
                curr_idx = open_list[i];
                curr_open_idx = i;
            }
        }

        AStarNode_t *curr_node = &Node_Pool[curr_idx];

        // 到达终点 → 停止搜索
        if (curr_node->row == end.row && curr_node->col == end.col) {
            trace_idx = curr_idx;
            break;
        }

        // 从开放列表移除，标记为关闭
        open_count--;
        open_list[curr_open_idx] = open_list[open_count];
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
                    n_node->state = 1;                         // 标记为开放
                    open_list[open_count++] = n_idx;           // 加入开放列表
                }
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
// 推箱子 A* 搜索 (备用，用于复杂阻挡场景)
// ==========================================
#define MAX_PUSH_STATES 16384
typedef struct {
    int8 player_row, player_col;  // 玩家 (车) 位置
    int8 box_row, box_col;        // 箱子位置
    uint16 g_cost;
    uint16 f_cost;
    int16 parent_idx;
} PushNode_t;

static PushNode_t Push_Pool[MAX_PUSH_STATES];
static uint8 Push_Visited[6144]; // 位图记录已访问状态

// ==========================================
// 函数名称：set_push_visited / get_push_visited
// 函数功能：推箱子状态的位图访问标记
// ==========================================
static inline void set_push_visited(int8 pr, int8 pc, int8 br, int8 bc) {
    uint32 idx = (pr * 16 + pc) * 192 + (br * 12 + bc);
    Push_Visited[idx >> 3] |= (1 << (idx & 7));
}
static inline uint8 get_push_visited(int8 pr, int8 pc, int8 br, int8 bc) {
    uint32 idx = (pr * 16 + pc) * 192 + (br * 12 + bc);
    return Push_Visited[idx >> 3] & (1 << (idx & 7));
}

// ==========================================
// 函数名称：is_walkable_for_push
// 函数功能：推箱子场景的可通过判定
//           箱子只能在当前位置被占据 (其他 $ 视为障碍)
// ==========================================
static inline uint8 is_walkable_for_push(uint8 map[MAP_ROWS][MAP_COLS], int8 row, int8 col, int8 curr_br, int8 curr_bc) {
    if (row < 0 || row >= MAP_ROWS || col < 0 || col >= MAP_COLS) return 0;
    if (map[row][col] == '#') return 0;
    if (map[row][col] == '$' && !(row == curr_br && col == curr_bc)) return 0;
    return 1;
}

// ==========================================
// 函数名称：push_astar_search
// 函数功能：推箱子 A* 搜索 (车推箱子到目标点)
//           搜索空间中包含玩家+箱子的组合状态
// ==========================================
uint16 push_astar_search(uint8 map[MAP_ROWS][MAP_COLS], int8 p_r, int8 p_c, int8 b_r, int8 b_c, int8 t_r, int8 t_c, GridPos_t *raw_path) {
    memset(Push_Visited, 0, sizeof(Push_Visited));
    static int16 open_list[MAX_PUSH_STATES];
    uint16 open_count = 0;
    uint16 pool_count = 0;
    int16 goal_idx = -1;

    // 收集所有目标点 .
    GridPos_t targets[16];
    uint8 target_cnt = 0;
    for (int r = 0; r < MAP_ROWS; r++) {
        for (int c = 0; c < MAP_COLS; c++) {
            if (map[r][c] == '.' && target_cnt < 16) {
                targets[target_cnt++] = (GridPos_t){r, c};
            }
        }
    }

    // 初始化起点状态
    Push_Pool[pool_count].player_row = p_r; Push_Pool[pool_count].player_col = p_c;
    Push_Pool[pool_count].box_row = b_r;    Push_Pool[pool_count].box_col = b_c;
    Push_Pool[pool_count].g_cost = 0;       Push_Pool[pool_count].f_cost = 0;
    Push_Pool[pool_count].parent_idx = -1;
    set_push_visited(p_r, p_c, b_r, b_c);
    open_list[open_count++] = pool_count++;

    while(open_count > 0) {
        if (pool_count >= MAX_PUSH_STATES) break;

        // 取最小 f_cost 节点
        uint16 min_f = 0xFFFF;
        uint16 curr_open_idx = 0;
        int16 curr_idx = -1;
        for (uint16 i = 0; i < open_count; i++) {
            if (Push_Pool[open_list[i]].f_cost < min_f) {
                min_f = Push_Pool[open_list[i]].f_cost;
                curr_idx = open_list[i];
                curr_open_idx = i;
            }
        }

        PushNode_t *curr = &Push_Pool[curr_idx];

        // 箱子到达目标
        if (map[curr->box_row][curr->box_col] == '.') {
            goal_idx = curr_idx;
            break;
        }

        open_count--;
        open_list[curr_open_idx] = open_list[open_count];

        // 遍历 4 个方向
        for (int d = 0; d < 4; d++) {
            int8 next_p_r = curr->player_row + dir_offsets[d].delta_row;
            int8 next_p_c = curr->player_col + dir_offsets[d].delta_col;

            if (!is_walkable_for_push(map, next_p_r, next_p_c, curr->box_row, curr->box_col)) continue;

            int8 next_b_r = curr->box_row;
            int8 next_b_c = curr->box_col;
            uint16 action_cost = 10; // 纯移动代价

            // 推箱子：玩家移动方向 == 箱子所在方向
            if (next_p_r == curr->box_row && next_p_c == curr->box_col) {
                next_b_r = curr->box_row + dir_offsets[d].delta_row;
                next_b_c = curr->box_col + dir_offsets[d].delta_col;
                if (!is_walkable_for_push(map, next_b_r, next_b_c, curr->box_row, curr->box_col)) continue;
                action_cost = 50; // 推箱子代价更高
            }

            if (!get_push_visited(next_p_r, next_p_c, next_b_r, next_b_c)) {
                set_push_visited(next_p_r, next_p_c, next_b_r, next_b_c);
                if (pool_count < MAX_PUSH_STATES) {
                    int16 new_idx = pool_count++;
                    Push_Pool[new_idx].player_row = next_p_r;
                    Push_Pool[new_idx].player_col = next_p_c;
                    Push_Pool[new_idx].box_row = next_b_r;
                    Push_Pool[new_idx].box_col = next_b_c;
                    Push_Pool[new_idx].g_cost = curr->g_cost + action_cost;

                    // 启发式：到最近目标点的曼哈顿距离
                    uint16 min_h = 0xFFFF;
                    for(int t = 0; t < target_cnt; t++) {
                        uint16 h = (abs(next_b_r - targets[t].row) + abs(next_b_c - targets[t].col)) * 10;
                        if(h < min_h) min_h = h;
                    }
                    Push_Pool[new_idx].f_cost = Push_Pool[new_idx].g_cost + min_h;
                    Push_Pool[new_idx].parent_idx = curr_idx;
                    open_list[open_count++] = new_idx;
                }
            }
        }
    }

    if (goal_idx == -1) return 0;

    // 回溯构建路径
    GridPos_t temp_path[1024];
    uint16 path_length = 0;
    int16 trace = goal_idx;
    while(trace != -1) {
        temp_path[path_length].row = Push_Pool[trace].player_row;
        temp_path[path_length].col = Push_Pool[trace].player_col;
        path_length++;
        trace = Push_Pool[trace].parent_idx;
        if (path_length >= 1024) break;
    }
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
