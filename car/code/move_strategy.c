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
// 🔴 修复 2026-07-12: 堆容量扩大为 TOTAL_STATES*2，防止 better-path 重入堆溢出
//    同一节点可因更优 g_cost 被多次 push，极端迷宫下 push 总数 > TOTAL_STATES
#define ASTAR_HEAP_CAPACITY (TOTAL_STATES * 2)
static void astar_heap_push(int16 *heap, uint16 *size, int16 node_idx) {
    if (*size >= ASTAR_HEAP_CAPACITY) return;  // 容量保护: 防御重复入堆溢出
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
    static int16 astar_heap[ASTAR_HEAP_CAPACITY]; // 🔴 修复: 扩容为 TOTAL_STATES*2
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
        int best = curr_idx + 1; // 兜底: 至少前进一格

        // 从最远点向前搜索，找第一个可见且无对角穿墙的最优拉绳点
        for (int la = path_length - 1; la > curr_idx + 1; la--) {
            // 1. 视线检测
            if (!check_line_of_sight(map,
                    (float)raw_path[curr_idx].row, (float)raw_path[curr_idx].col,
                    (float)raw_path[la].row, (float)raw_path[la].col)) {
                continue;
            }

            // 2. 🔴 直接检查拉绳跳跃本身:
            //       用 DDA 栅格遍历从 curr 到 la 直线穿过的每个格子
            //       短对角线(1格)额外检查两个正交角格
            //       (与 A* 8方向对角防护逻辑等价)
            {
                int r0 = raw_path[curr_idx].row;
                int c0 = raw_path[curr_idx].col;
                int r1 = raw_path[la].row;
                int c1 = raw_path[la].col;
                int dr = r1 - r0;
                int dc = c1 - c0;
                uint8 safe = 1;

                // 短对角线: 额外检查两个正交角格 (DDA 步数=1 时不会采样到它们)
                if ((dr == 1 || dr == -1) && (dc == 1 || dc == -1)) {
                    if (!is_walkable(map, r0 + dr, c0))      safe = 0;  // (r+dr, c)
                    if (!is_walkable(map, r0,      c0 + dc)) safe = 0;  // (r, c+dc)
                }

                // 通用 DDA 栅格遍历: 对较长跳跃检查直线穿过的每个中间格子
                if (safe && (abs(dr) > 1 || abs(dc) > 1)) {
                    int steps = (abs(dr) > abs(dc)) ? abs(dr) : abs(dc);
                    for (int s = 1; s < steps && safe; s++) {
                        int gr = r0 + (int)((float)dr * (float)s / (float)steps + 0.5f);
                        int gc = c0 + (int)((float)dc * (float)s / (float)steps + 0.5f);
                        if (gr < 0 || gr >= MAP_ROWS || gc < 0 || gc >= MAP_COLS) { safe = 0; break; }
                        if (map[gr][gc] == '#' || map[gr][gc] == '$') { safe = 0; break; }
                    }
                }
                if (!safe) continue; // 穿障碍物 → 放弃这个 la
            }

            // 通过双重检查 → 记录为最佳拉绳点
            best = la;
            break;
        }

        look_ahead = best;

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
    filter_orthogonal(raw_path, path_len); // 正交滤波 (保留8方向A*的对角线防护)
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
static uint8 map_data[MAP_ROWS][MAP_COLS];
static uint8 saved_working_map[MAP_ROWS][MAP_COLS];  // 侦察后保留的地图 (含炸弹效果)
static GridPos_t saved_origin_pos;                   // 原始起点 (推箱子阶段返回用)

// ---- 推箱子 A* 共享内存 ----
#define MAX_SHARED_PUSH_STATES 8192
static PushAStarState shared_push_states[MAX_SHARED_PUSH_STATES];
static int shared_push_heap[MAX_SHARED_PUSH_STATES];
static uint16 shared_push_g_cost[MAP_ROWS][MAP_COLS][MAP_ROWS][MAP_COLS];

// 3 个箱子以内直接枚举全部推送顺序, 用真实推箱求解结果选最短时间
#define PUSH_ORDER_EXHAUSTIVE_MAX 3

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
void bomb_explode(uint8 map[MAP_ROWS][MAP_COLS], uint8 row, uint8 col) {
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
// 函数名称：map_sync_from_saved_working
// 函数功能：将内部 saved_working_map 同步到 grid_map
//           用于测试模式: IPS200 显示炸弹爆炸后地图变化
// ==========================================
void map_sync_from_saved_working(void) {
    memcpy(grid_map, saved_working_map, sizeof(grid_map));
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
//           连续同方向 + 同 is_push 合并 steps
//           🔴 修改 2026-07-12: 新增 is_push 参数, 推/走不合并到同一段
// ==========================================
static void merge_manhattan_path(CarMoveResult *result, int8 dx, int8 dy, uint8 is_push) {
    if (result->seg_count == 0) {
        result->segments[0].dx = dx;
        result->segments[0].dy = dy;
        result->segments[0].steps = 1;
        result->segments[0].is_push = is_push;
        result->seg_count = 1;
        result->total_dx = dx;
        result->total_dy = dy;
        return;
    }
    CarMoveSegment *last_seg = &result->segments[result->seg_count - 1];
    // 🔴 方向相同 AND is_push 相同才合并, 推/走边界强制新起一段
    if (last_seg->dx == dx && last_seg->dy == dy && last_seg->is_push == is_push) {
        last_seg->steps++;
        result->total_dx += dx;
        result->total_dy += dy;
    } else {
        if (result->seg_count < 128) {
            result->segments[result->seg_count].dx = dx;
            result->segments[result->seg_count].dy = dy;
            result->segments[result->seg_count].steps = 1;
            result->segments[result->seg_count].is_push = is_push;
            result->seg_count++;
            result->total_dx += dx;
            result->total_dy += dy;
        }
    }
}

// ==========================================
// 函数名称：backtrack_to_move_result
// 函数功能：从 PushAStarState 队列回溯路径 → CarMoveResult
//           🔴 修改 2026-07-12: 比较父子状态箱子坐标, 标记 is_push
//              推箱步: 箱子坐标变化 (车推着箱子一起移动)
//              走路步: 箱子坐标不变 (车空载绕行)
// ==========================================
static void backtrack_to_move_result(PushAStarState *queue, int end_idx, CarMoveResult *result) {
    memset(result, 0, sizeof(CarMoveResult));
    int idx = end_idx;
    static int8 path_dx[512];
    static int8 path_dy[512];
    static uint8 path_is_push[512];  // 🔴 新增: 记录每步是否推箱子
    uint16 path_len = 0;

    while (idx != -1 && path_len < 512) {
        if (queue[idx].parent != -1) {
            int parent_idx = queue[idx].parent;
            path_dx[path_len] = queue[idx].dx;
            path_dy[path_len] = queue[idx].dy;
            // 🔴 箱子坐标变化 = 推箱子步
            path_is_push[path_len] = (queue[idx].box.row != queue[parent_idx].box.row ||
                                       queue[idx].box.col != queue[parent_idx].box.col);
            path_len++;
        }
        idx = queue[idx].parent;
    }

    for (int i = (int)path_len - 1; i >= 0; i--) {
        merge_manhattan_path(result, path_dx[i], path_dy[i], path_is_push[i]);
    }
}

// ==========================================
// 函数名称：scan_bombs
// 函数功能：扫描地图中所有炸弹位置
// ==========================================
uint8 scan_bombs(uint8 map[MAP_ROWS][MAP_COLS], GridPos_t *bombs, uint8 max_bombs) {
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
//           清除动态元素(@ $ . *) → '-'（空地，可通过）
//           当前配对的目标点 → '.'，当前箱子 → '$'
//           未处理箱子 → '#'（视为墙壁）
//           ⚠️ 其他配对的目标点保留为 '-'（空地）
//              推箱 A* 可穿过，上位机可能因此误匹配 —— 已知 bug
// ==========================================
void generate_sub_map_from_map(uint8 sub_map[MAP_ROWS][MAP_COLS], uint8 src_map[MAP_ROWS][MAP_COLS],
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

    // 🔴🔴🔴 新增 2026-07-14: 标记同ID存活目标为 ^ (泥潭) 🔴🔴🔴
    // 改动说明: 遍历所有配对, 找出"与当前对不同, 但ID相同, 且目标点仍存活(.在src_map中)"
    //           的目标格, 标记为 '^'。推箱子A*踩到^时惩罚+1000,
    //           引导A*绕开同ID其他目标, 防止箱子经过导致摄像头误消除。
    //           已消除的目标(不再是'.')不会被标记, 可安心通行。
    for (uint8 k = 0; k < pair_cnt; k++) {
        if (k == curr_idx) continue;                        // 跳过当前自己
        if (all_pairs[k].id != curr_pair->id) continue;     // 只关心同ID
        if (all_pairs[k].id == 0xFF) continue;              // 未知ID不标记(无图案模式)
        GridPos_t t = all_pairs[k].target_pos;
        if (!is_pos_valid(t)) continue;
        if (src_map[t.row][t.col] != '.') continue;         // 已被消除 → 安全通行
        sub_map[t.row][t.col] = '^';                        // 存活同ID目标 → 泥潭!
    }
}

// ==========================================
// move_astar_from_mode — 公共适配器: astar_search → CarMoveResult
// 说明：is_8_way=0 为 4方向, =1 为 8方向
//       所有 move_astar* 系列函数共用此核心逻辑
// ==========================================
static uint8 move_astar_from_mode(uint8 map[MAP_ROWS][MAP_COLS],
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
        merge_manhattan_path(move_result, dx, dy, 0);  // 🔴 纯空载走路, is_push=0
    }

    return 1;
}

// ==========================================
// move_astar — 4方向适配器 (推箱子/推炸弹体系专用)
// ==========================================
uint8 move_astar(uint8 map[MAP_ROWS][MAP_COLS], GridPos_t start, GridPos_t end, CarMoveResult *move_result)
{
    return move_astar_from_mode(map, start, end, 0, move_result);
}

// ==========================================
// move_astar_free — 8方向适配器 (侦察阶段自由移动)
// ==========================================
static uint8 move_astar_free(uint8 map[MAP_ROWS][MAP_COLS],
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

    return move_steps * 10 + turn_count * 30;
}

// ==========================================
// move_astar_smart — 智能选优: 同时跑 8方向和4方向, 按时间代价选优
// 说明：车自身自由移动使用 (非推物体场景)
//       8方向路径短但转弯可能多, 4方向步数多但转弯少
//       按实际时间代价模型选最优, 避免"8方向一定更好"的误判
// ==========================================
static uint8 move_astar_smart(uint8 map[MAP_ROWS][MAP_COLS],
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
uint8 push_box_astar(uint8 sub_map[MAP_ROWS][MAP_COLS], GridPos_t player, GridPos_t box,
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
                // 🔴 泥潭惩罚: 箱子踩到同ID存活目标(^) → g代价+1000
                //    A* 会主动绕开, 避免推箱经过非当前配对目标导致摄像头误消除
                uint16 step_cost = (sub_map[next_box.row][next_box.col] == '^') ? 1000 : 1;
                uint16 new_g = curr.g + step_cost;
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
uint8 push_bomb_astar(uint8 map[MAP_ROWS][MAP_COLS], GridPos_t player, GridPos_t bomb,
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
uint8 find_best_bomb_target(uint8 sub_map[MAP_ROWS][MAP_COLS], uint8 working_map[MAP_ROWS][MAP_COLS],
                            GridPos_t player, GridPos_t box, GridPos_t target,
                            GridPos_t *bombs, uint8 bomb_cnt, uint8 *bomb_used,
                            uint8 *out_bomb_idx, GridPos_t *out_bomb_dest) {
    uint16 best_success_cost = 0xFFFF;
    uint16 best_fallback_cost = 0xFFFF;
    uint8  has_success  = 0;
    uint8  has_fallback = 0;
    uint8  fb_bomb_idx;
    GridPos_t fb_dest;
    uint8 bomb_test_map[MAP_ROWS][MAP_COLS];
    uint8 explode_test_map[MAP_ROWS][MAP_COLS];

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
static uint8 scout_find_bomb_for_pos(uint8 working_map[MAP_ROWS][MAP_COLS], GridPos_t player, GridPos_t target_pos,
                                      GridPos_t *bombs, uint8 bomb_cnt, uint8 *bomb_used,
                                      uint8 *out_bomb_idx, GridPos_t *out_bomb_dest) {
    uint16 best_cost = 0xFFFF;
    uint8  found = 0;
    uint8 bomb_test_map[MAP_ROWS][MAP_COLS];
    uint8 explode_test_map[MAP_ROWS][MAP_COLS];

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
static uint8 collect_scout_positions(uint8 map[MAP_ROWS][MAP_COLS], GridPos_t *positions, uint8 *is_box_flags, uint8 max_cnt) {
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
static uint16 move_astar_dist(uint8 map[MAP_ROWS][MAP_COLS], GridPos_t a, GridPos_t b) {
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
                             uint8 map[MAP_ROWS][MAP_COLS]) {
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

// 🔴 hungarian_assign 前向声明 (定义在 build_correct_pairs 之后)
static void hungarian_assign(const uint16 *cost, uint8 n_rows, uint8 n_cols, uint8 *assign);

// 🔴 next_permutation: 字典序下一个排列 (用于同ID内目标排列枚举)
// 返回 1=成功生成下一排列, 0=已回到升序 (所有排列穷尽一轮)
static uint8 next_permutation(uint8 *arr, uint8 n) {
    if (n <= 1) return 0;
    int8 i = (int8)n - 2;
    while (i >= 0 && arr[i] >= arr[i + 1]) i--;
    if (i < 0) {
        uint8 L = 0;
        uint8 R = n - 1;
        while (L < R) { uint8 t = arr[L]; arr[L] = arr[R]; arr[R] = t; L++; R--; }
        return 0;
    }
    int8 j = (int8)n - 1;
    while (arr[i] >= arr[j]) j--;
    { uint8 t = arr[i]; arr[i] = arr[j]; arr[j] = t; }
    { uint8 L = (uint8)(i + 1), R = n - 1;
      while (L < R) { uint8 t = arr[L]; arr[L] = arr[R]; arr[R] = t; L++; R--; } }
    return 1;
}

// ==========================================
// 函数名称：build_correct_pairs
// 函数功能：按识别号码配对箱子和目标
//           箱子编号 10~19 → id 0~9, 目标编号 0~9 → id 0~9
//           同 id 内多个箱子/目标自由配对 (匈牙利算法最优指派)
//           同 id 数量不等/未识别项进入剩余池; 若最终仅剩 1 箱 + 1 目标则自动配对
//           剩余项数量不匹配时不再阻塞 — 已配对项直接使用, 未匹配项不推送
//           max_pairs 防止越界
// ==========================================
uint8 build_correct_pairs(ScannedResult *result, BoxTargetPair *pairs, uint8 max_pairs) {
    uint8 pair_cnt = 0;
    GridPos_t rem_boxes[16];
    GridPos_t rem_targets[16];
    uint8 rem_box_count = 0;
    uint8 rem_target_count = 0;

    for (uint8 i = 0; i < result->unknown_box_count && rem_box_count < 16; i++) {
        rem_boxes[rem_box_count++] = result->unknown_boxes[i];
    }
    for (uint8 i = 0; i < result->unknown_target_count && rem_target_count < 16; i++) {
        rem_targets[rem_target_count++] = result->unknown_targets[i];
    }

    for (uint8 id = 0; id <= 9; id++) {
        uint8 nb = result->box_count[id];
        uint8 nt = result->target_count[id];
        if (nb == 0 && nt == 0) continue;

        if (nb == 0) {
            for (uint8 ti = 0; ti < nt && rem_target_count < 16; ti++) {
                rem_targets[rem_target_count++] = result->targets[id][ti];
            }
            continue;
        }
        if (nt == 0) {
            for (uint8 bi = 0; bi < nb && rem_box_count < 16; bi++) {
                rem_boxes[rem_box_count++] = result->boxes[id][bi];
            }
            continue;
        }

        uint8 assign[MAX_DUP_PER_ID];
        uint8 target_used[MAX_DUP_PER_ID] = {0};
        for (uint8 bi = 0; bi < MAX_DUP_PER_ID; bi++) {
            assign[bi] = 0xFF;
        }

        if (nb == 1 && nt == 1) {
            assign[0] = 0;
        } else {
            uint16 cost[MAX_DUP_PER_ID * MAX_DUP_PER_ID];
            for (uint8 bi = 0; bi < nb; bi++) {
                for (uint8 ti = 0; ti < nt; ti++) {
                    cost[bi * nt + ti] = (uint16)(
                        abs((int)result->boxes[id][bi].row - (int)result->targets[id][ti].row)
                      + abs((int)result->boxes[id][bi].col - (int)result->targets[id][ti].col));
                }
            }
            hungarian_assign(cost, nb, nt, assign);
        }

        for (uint8 bi = 0; bi < nb; bi++) {
            if (assign[bi] != 0xFF && assign[bi] < nt) {
                if (pair_cnt >= max_pairs) return pair_cnt;
                pairs[pair_cnt].box_pos    = result->boxes[id][bi];
                pairs[pair_cnt].target_pos = result->targets[id][assign[bi]];
                pairs[pair_cnt].id         = id;  // 🔴 记录配对ID
                target_used[assign[bi]] = 1;
                pair_cnt++;
            } else if (rem_box_count < 16) {
                rem_boxes[rem_box_count++] = result->boxes[id][bi];
            }
        }

        for (uint8 ti = 0; ti < nt; ti++) {
            if (!target_used[ti] && rem_target_count < 16) {
                rem_targets[rem_target_count++] = result->targets[id][ti];
            }
        }
    }

    // 剩余项处理: 贪心最近邻配对 (按曼哈顿距离)
    // 每次取最近的箱-目标对, 配完一个就移除, 直到某一边耗尽
    while (rem_box_count > 0 && rem_target_count > 0) {
        if (pair_cnt >= max_pairs) break;

        uint16 best_dist = 0xFFFF;
        uint8  best_bi = 0, best_ti = 0;
        for (uint8 bi = 0; bi < rem_box_count; bi++) {
            for (uint8 ti = 0; ti < rem_target_count; ti++) {
                uint16 d = (uint16)(abs((int)rem_boxes[bi].row - (int)rem_targets[ti].row)
                                  + abs((int)rem_boxes[bi].col - (int)rem_targets[ti].col));
                if (d < best_dist) {
                    best_dist = d;
                    best_bi = bi;
                    best_ti = ti;
                }
            }
        }

        pairs[pair_cnt].box_pos    = rem_boxes[best_bi];
        pairs[pair_cnt].target_pos = rem_targets[best_ti];
        pairs[pair_cnt].id         = 0xFF;  // 🔴 剩余项无ID, 标记为未知
        pair_cnt++;

        // 移除已配对项 (swap+pop)
        rem_boxes[best_bi]   = rem_boxes[rem_box_count - 1];
        rem_targets[best_ti] = rem_targets[rem_target_count - 1];
        rem_box_count--;
        rem_target_count--;
    }
    // 剩余项数量不等 (如3箱2目标) → 不阻塞流程, 已配对项直接使用

    return pair_cnt;
}

// ==========================================
// 函数名称：box_push_main_with_pairs
// 函数功能：箱子推送主函数（使用预配对列表）
//           逐对推箱子，必要时用炸弹破墙
//           不追加返航路径；返航由 car_control 的 RETURN_HOME 阶段统一处理
// ==========================================
uint8 box_push_main_with_pairs(uint8 map[MAP_ROWS][MAP_COLS], uint8 working_map[MAP_ROWS][MAP_COLS],
                                CarMoveResult *final_result, BoxTargetPair *pairs, uint8 pair_cnt,
                                GridPos_t start_pos) {
    GridPos_t player;
    GridPos_t bombs[8] = {{0}};
    uint8 bomb_used[8] = {0};
    uint8 sub_map[MAP_ROWS][MAP_COLS] = {{0}};
    uint8 bomb_sub_map[MAP_ROWS][MAP_COLS] = {{0}};
    CarMoveResult tmp_result;
    CarMoveResult bomb_result;

    memset(final_result, 0, sizeof(CarMoveResult));
    (void)map;
    (void)start_pos;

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
            // 🔴 记录原始箱子位置, push_box_astar 成功后同步到 working_map
            GridPos_t orig_box_pos = pairs[i].box_pos;
            if (push_box_astar(sub_map, player, pairs[i].box_pos, pairs[i].target_pos, &tmp_result)) {
                for (uint8 s = 0; s < tmp_result.seg_count; s++) {
                    if (final_result->seg_count >= 128) break;
                    final_result->segments[final_result->seg_count] = tmp_result.segments[s];
                    final_result->seg_count++;
                    final_result->total_dx += tmp_result.segments[s].dx * tmp_result.segments[s].steps;
                    final_result->total_dy += tmp_result.segments[s].dy * tmp_result.segments[s].steps;
                }
                update_pos_by_move(&player, &pairs[i].box_pos, &tmp_result);
                // 🔴 修改 2026-07-14: 箱子推到目标后消除
                //    旧箱位 → 空地, 目标位 → 空地 (箱子已被消耗, 不再写$)
                //    后续 generate_sub_map_from_map 检查 src_map 时目标不再是 '.',
                //    不会被标记为 ^, 同ID其他箱子可以安全经过.
                working_map[orig_box_pos.row][orig_box_pos.col] = '-';
                working_map[pairs[i].box_pos.row][pairs[i].box_pos.col] = '-';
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

    return 1;
}

static uint32 calc_push_time_cost(const CarMoveResult *result)
{
    uint32 move_steps = 0;
    uint32 turn_count = 0;

    if (result == NULL || result->seg_count == 0) return 0xFFFFFFFFu;

    for (uint8 i = 0; i < result->seg_count; i++) {
        move_steps += result->segments[i].steps;
    }
    if (result->seg_count > 0) {
        turn_count = result->seg_count - 1;
    }

    return move_steps * 10u + turn_count * 30u;
}

static uint8 evaluate_pair_order(uint8 base_map[MAP_ROWS][MAP_COLS],
                                 BoxTargetPair *pairs,
                                 uint8 pair_cnt,
                                 uint8 *order,
                                 GridPos_t start_pos,
                                 CarMoveResult *best_result,
                                 uint8 best_map[MAP_ROWS][MAP_COLS],
                                 uint32 *best_cost)
{
    uint8 try_map[MAP_ROWS][MAP_COLS];
    BoxTargetPair try_pairs[16];
    CarMoveResult try_result;

    memcpy(try_map, base_map, sizeof(try_map));
    for (uint8 i = 0; i < pair_cnt; i++) {
        try_pairs[i] = pairs[order[i]];
    }
    memset(&try_result, 0, sizeof(try_result));

    if (!box_push_main_with_pairs(try_map, try_map, &try_result, try_pairs, pair_cnt, start_pos)) {
        return 0;
    }

    uint32 cost = calc_push_time_cost(&try_result);
    if (cost < *best_cost) {
        *best_cost = cost;
        *best_result = try_result;
        memcpy(best_map, try_map, sizeof(try_map));
    }
    return 1;
}

static uint8 select_shortest_pair_order(uint8 base_map[MAP_ROWS][MAP_COLS],
                                        BoxTargetPair *pairs,
                                        uint8 pair_cnt,
                                        GridPos_t start_pos,
                                        CarMoveResult *best_result,
                                        uint8 best_map[MAP_ROWS][MAP_COLS],
                                        uint32 *best_cost)
{
    uint8 order[16];
    uint8 found = 0;

    if (pair_cnt == 0 || pair_cnt > PUSH_ORDER_EXHAUSTIVE_MAX) return 0;

    for (uint8 i = 0; i < pair_cnt; i++) {
        order[i] = i;
    }

    do {
        if (evaluate_pair_order(base_map, pairs, pair_cnt, order, start_pos,
                                best_result, best_map, best_cost)) {
            found = 1;
        }
    } while (next_permutation(order, pair_cnt));

    return found;
}

// =======================================================================
// push_box_plan 内部路点记录
// =======================================================================

// =======================================================================
// 🔴🔴🔴 plan_flush_segments_hybrid — 统一正交滤波 🔴🔴🔴
// 改动说明 2026-07-14: 废除空载段 8方向 A* 重搜索。
//           push_box_astar 在 sub_map 上产出的 group_path 已经是正确路径,
//           8方向重搜索换用 runtime_map 会引入地图时序不一致:
//           - runtime_map 来自 saved_working_map (侦察阶段快照)
//           - 已推箱子/已炸墙壁在 runtime_map 中未同步
//           → 空载段时而当成障碍绕路, 时而兜底回退直穿 (薛定谔的障碍)
//           现在统一使用 filter_orthogonal 处理所有路径段:
//           只做方向合并压缩, 不重新搜索, 彻底消除地图分裂问题。
//           代价: 开阔地带没有对角线捷径 — 推箱场景通道窄, 收益可忽略。
// =======================================================================
static void plan_flush_segments_hybrid(CarMoveResult *result, int8 start_row, int8 start_col,
                                        uint8 map[MAP_ROWS][MAP_COLS]) {
    (void)map;  // 不再需要重寻路, 消除未使用警告
    if (result->seg_count == 0) return;

    int8 row = start_row;
    int8 col = start_col;

    uint8 si = 0;
    while (si < result->seg_count) {
        uint8 is_push = result->segments[si].is_push;

        // ---- 收集同 is_push 状态的连续 GridPos_t 数组 ----
        static GridPos_t group_path[TOTAL_MAP_NODES + 512];
        uint16 group_len = 0;
        group_path[group_len].row = row;
        group_path[group_len].col = col;
        group_len++;

        while (si < result->seg_count && result->segments[si].is_push == is_push) {
            for (uint8 st = 0; st < result->segments[si].steps; st++) {
                row += result->segments[si].dy;
                col += result->segments[si].dx;
                if (group_len < TOTAL_MAP_NODES + 512) {
                    group_path[group_len].row = row;
                    group_path[group_len].col = col;
                    group_len++;
                }
            }
            si++;
        }

        if (group_len <= 1) continue;

        // ---- 统一使用正交滤波: 方向合并压缩, 不重新搜索 ----
        // filter_orthogonal 会重置 Global_Nav_Path, 先保存后追加
        Waypoint_Path_t saved = Global_Nav_Path;
        filter_orthogonal(group_path, group_len);
        // filter_orthogonal 第 0 个路点是 group 起点, 与 saved 终点重复 → 跳过
        if (Global_Nav_Path.count > 1) {
            for (uint8 k = 1; k < Global_Nav_Path.count && saved.count < MAX_WAYPOINTS; k++) {
                saved.points[saved.count] = Global_Nav_Path.points[k];
                saved.count++;
            }
        }
        Global_Nav_Path = saved;
    }
}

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
static uint8 move_and_record_path(uint8 map[MAP_ROWS][MAP_COLS], GridPos_t *player, GridPos_t target) {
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
    uint8 working_map[MAP_ROWS][MAP_COLS];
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
            uint8 bomb_map[MAP_ROWS][MAP_COLS];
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
        if (!items[i].valid || items[i].id > 9) {
            if (items[i].is_box) {
                if (scanned.unknown_box_count >= MAX_DUP_PER_ID) {
                    push_plan_fail_reason = 2;
                    return 0;
                }
                scanned.unknown_boxes[scanned.unknown_box_count++] = items[i].object_pos;
            } else {
                if (scanned.unknown_target_count >= MAX_DUP_PER_ID) {
                    push_plan_fail_reason = 3;
                    return 0;
                }
                scanned.unknown_targets[scanned.unknown_target_count++] = items[i].object_pos;
            }
            continue;
        }
        uint8 id = items[i].id;
        if (items[i].is_box) {
            if (scanned.box_count[id] >= MAX_DUP_PER_ID) {
                push_plan_fail_reason = 2;  // 🔴 同ID箱子数量超出上限
                return 0;
            }
            scanned.boxes[id][scanned.box_count[id]++] = items[i].object_pos;
        } else {
            if (scanned.target_count[id] >= MAX_DUP_PER_ID) {
                push_plan_fail_reason = 3;  // 🔴 同ID目标数量超出上限
                return 0;
            }
            scanned.targets[id][scanned.target_count[id]++] = items[i].object_pos;
        }
    }

    BoxTargetPair pairs[16];
    uint8 pair_cnt = build_correct_pairs(&scanned, pairs, 16);
    push_plan_pair_count = pair_cnt;
    if (pair_cnt == 0) {
        if (push_plan_fail_reason == 0) push_plan_fail_reason = 4;  // 仅当 build_correct_pairs 未设置原因时
        return 0;
    }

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

    // ==== 3.5. 构建多ID配对跟踪 (用于重试时排列枚举) ====
    // 记录每个有多对的 ID 在 pairs[] 中的区间范围 + 匈牙利指派结果
    uint8 multi_id_list[10];          // 哪些 ID 有 nb==nt>=2
    uint8 multi_id_start[10];         // 该 ID 在 pairs[] 中的起始索引
    uint8 multi_id_count[10];         // 该 ID 的配对数
    uint8 multi_id_cur[10][MAX_DUP_PER_ID]; // cur[bi] = 当前分配的目标索引
    uint8 multi_cnt = 0;
    {
        uint8 pi = 0;
        for (uint8 id = 0; id <= 9; id++) {
            uint8 nb = scanned.box_count[id];
            uint8 nt = scanned.target_count[id];
            uint8 n  = (nb < nt) ? nb : nt;
            if (n == 0) continue;
            if (n >= 2) {
                multi_id_list[multi_cnt]  = id;
                multi_id_start[multi_cnt] = pi;
                multi_id_count[multi_cnt] = n;

                if (pair_cnt <= PUSH_ORDER_EXHAUSTIVE_MAX) {
                    // 3 箱以内从完整目标排列开始枚举, 不只从 Hungarian 结果后半段尝试
                    for (uint8 bi = 0; bi < n; bi++) {
                        multi_id_cur[multi_cnt][bi] = bi;
                        pairs[pi + bi].target_pos = scanned.targets[id][bi];
                    }
                } else {
                    // 大数量时保留旧策略: 从 Hungarian 结果开始做有限重试
                    for (uint8 bi = 0; bi < n; bi++) {
                        GridPos_t t = pairs[pi + bi].target_pos;
                        for (uint8 ti = 0; ti < n; ti++) {
                            if (t.row == scanned.targets[id][ti].row &&
                                t.col == scanned.targets[id][ti].col) {
                                multi_id_cur[multi_cnt][bi] = ti;
                                break;
                            }
                        }
                    }
                }
                multi_cnt++;
            }
            pi += n;
        }
    }

    // ==== 4. 执行推箱子: 3 箱以内枚举顺序, 选择能全部推完且时间代价最短的方案 ====
    // 🔴 若全量配对失败 → 降级回退到仅ID匹配的配对 (跳过自动配对的未知项)
    CarMoveResult best_result;
    uint8  best_map[MAP_ROWS][MAP_COLS];
    {
        uint32 best_cost = 0xFFFFFFFFu;
        uint8 found_best = 0;
        uint8 attempt = 0;
        uint8 retry_with_id_only = 0;
        uint8 orig_pair_cnt = pair_cnt;
        #define MAX_RETRY_ATTEMPTS 128

    push_retry:
        memset(&best_result, 0, sizeof(best_result));
        memset(best_map, 0, sizeof(best_map));
        best_cost = 0xFFFFFFFFu;
        found_best = 0;
        attempt = 0;

        while (attempt < MAX_RETRY_ATTEMPTS) {
            uint8 ok = 0;
            CarMoveResult candidate_result;
            uint8 candidate_map[MAP_ROWS][MAP_COLS];
            uint32 candidate_cost = 0xFFFFFFFFu;

            memset(&candidate_result, 0, sizeof(candidate_result));
            memset(candidate_map, 0, sizeof(candidate_map));

            if (pair_cnt <= PUSH_ORDER_EXHAUSTIVE_MAX) {
                ok = select_shortest_pair_order(saved_working_map, pairs, pair_cnt,
                                                saved_origin_pos,
                                                &candidate_result, candidate_map,
                                                &candidate_cost);
            } else {
                uint8 try_map[MAP_ROWS][MAP_COLS];
                BoxTargetPair try_pairs[16];

                memcpy(try_map, saved_working_map, sizeof(try_map));
                memcpy(try_pairs, pairs, pair_cnt * sizeof(BoxTargetPair));

                ok = box_push_main_with_pairs(try_map, try_map,
                                              &candidate_result, try_pairs, pair_cnt,
                                              saved_origin_pos);
                if (ok) {
                    candidate_cost = calc_push_time_cost(&candidate_result);
                    memcpy(candidate_map, try_map, sizeof(candidate_map));
                }
            }

            if (ok && candidate_cost < best_cost) {
                best_cost = candidate_cost;
                best_result = candidate_result;
                memcpy(best_map, candidate_map, sizeof(best_map));
                found_best = 1;
            }

            // 🔴 无多配对ID → 不需要重试
            if (multi_cnt == 0) break;

            // 🔴 生成下一组排列: 从最后一个 multi-ID 开始进位
            {
                uint8 advanced = 0;
                for (int8 m = (int8)multi_cnt - 1; m >= 0; m--) {
                    if (next_permutation(multi_id_cur[m], multi_id_count[m])) {
                        uint8 id    = multi_id_list[m];
                        uint8 start = multi_id_start[m];
                        for (uint8 bi = 0; bi < multi_id_count[m]; bi++) {
                            pairs[start + bi].target_pos =
                                scanned.targets[id][multi_id_cur[m][bi]];
                        }
                        advanced = 1;
                        break;
                    } else {
                        uint8 id    = multi_id_list[m];
                        uint8 start = multi_id_start[m];
                        for (uint8 bi = 0; bi < multi_id_count[m]; bi++) {
                            pairs[start + bi].target_pos =
                                scanned.targets[id][multi_id_cur[m][bi]];
                        }
                    }
                }
                if (!advanced) break;  // 所有排列穷尽
            }
            attempt++;
        }

        // 🔴 降级回退: 全量配对失败时, 仅用ID匹配的配对再试一次
        if (!found_best && !retry_with_id_only) {
            uint8 id_pair_count = 0;
            for (uint8 id = 0; id <= 9; id++) {
                uint8 nb = scanned.box_count[id];
                uint8 nt = scanned.target_count[id];
                id_pair_count += (nb < nt) ? nb : nt;
            }
            if (id_pair_count > 0 && id_pair_count < orig_pair_cnt) {
                // 重建配对 (仅保留ID匹配项)
                BoxTargetPair fresh_pairs[16];
                uint8 fresh_cnt = build_correct_pairs(&scanned, fresh_pairs, 16);
                if (fresh_cnt > id_pair_count) fresh_cnt = id_pair_count;
                if (fresh_cnt > 0) {
                    memcpy(pairs, fresh_pairs, fresh_cnt * sizeof(BoxTargetPair));
                    pair_cnt = fresh_cnt;
                    push_plan_pair_count = fresh_cnt;
                    retry_with_id_only = 1;
                    goto push_retry;
                }
            }
        }
        #undef MAX_RETRY_ATTEMPTS

        if (!found_best) {
            push_plan_fail_reason = 6;  // 🔴 推箱子求解失败 (所有排列均失败)
            return 0;
        }

        // 🔴 best_map 是 select_shortest_pair_order 内部多次模拟(含炸弹炸墙)后的临时快照，
        //    不能覆盖 saved_working_map(代表真实环境)。saved_working_map 保持 plan_scout_path 写入的状态。
    }

    // ==== 5. 输出 → Global_Nav_Path (混合滤波: 空载拉绳+推载正交) ====
    // 🔴 修改 2026-07-12: 用混合滤波替代 filter_orthogonal
    //    空载段 (is_push=0) → 拉绳平滑 → 可走对角线
    //    推载段 (is_push=1) → 正交滤波 → 保持网格轴线对齐
    {
        float sx, sy;
        map_grid_to_meter(player.row, player.col, &sx, &sy);
        Global_Nav_Path.points[0].target_x = sx;
        Global_Nav_Path.points[0].target_y = sy;
        Global_Nav_Path.points[0].target_yaw = -1.0f;
        Global_Nav_Path.count = 1;
    }
    plan_flush_segments_hybrid(&best_result, player.row, player.col, saved_working_map);

    if (Global_Nav_Path.count == 0) { push_plan_fail_reason = 7; return 0; }
    return 1;
}

// =======================================================================
// 🔴🔴🔴 hungarian_assign — 匈牙利算法求最优指派 (Kuhn-Munkres) 🔴🔴🔴
// 输入: cost[n_rows][n_cols] 代价矩阵 (行优先存储, 一维数组)
//       n_rows = 箱子数, n_cols = 目标点数
// 输出: assign[n_rows] = 每个箱子分配的目标点索引 (0xFF=未分配)
// 复杂度: O(N³), N = max(n_rows, n_cols), N ≤ 16
// 参考: Kuhn-Munkres 标准实现 (1-based 索引, int32 电位)
// ⚠️ 当前未被调用 — fast_push_plan 使用贪心而非匈牙利
// =======================================================================
static void hungarian_assign(const uint16 *cost, uint8 n_rows, uint8 n_cols, uint8 *assign) {
    uint8 N = (n_rows > n_cols) ? n_rows : n_cols;
    if (N > 16) N = 16;
    if (N == 0) return;

    // ---- 1. 构建方阵 a[N][N] (int32, 不足部分填 0) ----
    int32_t a[16][16];
    for (uint8 i = 0; i < N; i++) {
        for (uint8 j = 0; j < N; j++) {
            if (i < n_rows && j < n_cols) {
                a[i][j] = (int32_t)cost[i * n_cols + j];
            } else {
                a[i][j] = 0;
            }
        }
    }

    // ---- 2. 匈牙利算法 (1-based 索引, 0 号位用于增广) ----
    int32_t u[17] = {0};   // u[1..N] 行电位
    int32_t v[17] = {0};   // v[1..N] 列电位
    int32_t p[17] = {0};   // p[j] = 列 j 匹配的行索引 (1-based)
    int32_t way[17] = {0}; // way[j] = 增广路径上前驱列
    int32_t minv[17];
    uint8   used[17];

    for (int32_t i = 1; i <= (int32_t)N; i++) {
        p[0] = i;
        int32_t j0 = 0;
        for (int32_t j = 0; j <= N; j++) {
            minv[j] = 0x7FFFFFFF;
            used[j] = 0;
        }

        int32_t i0, j1, delta;
        do {
            used[j0] = 1;
            i0 = p[j0];
            delta = 0x7FFFFFFF;
            j1 = 0;

            for (int32_t j = 1; j <= (int32_t)N; j++) {
                if (!used[j]) {
                    int32_t cur = a[i0 - 1][j - 1] - u[i0] - v[j];
                    if (cur < minv[j]) {
                        minv[j] = cur;
                        way[j] = j0;
                    }
                    if (minv[j] < delta) {
                        delta = minv[j];
                        j1 = j;
                    }
                }
            }

            for (int32_t j = 0; j <= (int32_t)N; j++) {
                if (used[j]) {
                    u[p[j]] += delta;
                    v[j] -= delta;
                } else {
                    minv[j] -= delta;
                }
            }
            j0 = j1;
        } while (p[j0] != 0);

        // 增广路径回溯
        do {
            j1 = way[j0];
            p[j0] = p[j1];
            j0 = j1;
        } while (j0 != 0);
    }

    // ---- 3. 提取结果: p[j]=i → assign[i-1]=j-1 ----
    for (uint8 r = 0; r < n_rows; r++) {
        assign[r] = 0xFF;
    }
    for (int32_t j = 1; j <= (int32_t)N; j++) {
        int32_t ri = p[j];  // 1-based 行号
        if (ri >= 1 && (uint8)(ri - 1) < n_rows && (uint8)(j - 1) < n_cols) {
            assign[ri - 1] = (uint8)(j - 1);
        }
    }
}

// =======================================================================
// 🔴🔴🔴 fast_push_plan — 无图案模式: 贪心最近邻指派 (2026-06-10) 🔴🔴🔴
// 前提: plan_scout_path 已执行 (saved_working_map / saved_origin_pos 已保存)
//       scout_items 中 is_box+object_pos 有效 (plan_scout_path 填充)
//       无需 valid/id (无图案无法识别)
// player_pos: 21 触发时车实际所在的 grid 坐标 (替代 saved_working_map 中错位的 @)
// 策略:
//   1. 提取所有箱子/目标点位置
//   2. 🔴 修复 saved_working_map 中 @ 到 player_pos (消除位置不一致)
//   3. 🔴 贪心配对: 每个箱子绑定曼哈顿距离最近的未使用目标
//       (注意: 无路径冲突检测, 推箱路径可能穿过其他目标点,
//        上位机看到箱子经过非配对目标时会误匹配消除, 是已知 bug)
//   4. 🔴 曼哈顿贪心排序 pairs (每次选离当前位置最近的箱子先推)
//   5. 调用 box_push_main_with_pairs 逐对推 (复用现有逻辑)
// 输出: Global_Nav_Path (推箱子路点序列)
// 返回: 1=成功, 0=失败 (push_plan_fail_reason 编码失败原因)
// =======================================================================
uint8 fast_push_plan(uint8 cam_map[MAP_ROWS][MAP_COLS], ScoutItem_t *items, uint8 item_cnt, GridPos_t player_pos) {
    Global_Nav_Path.count = 0;
    push_plan_fail_reason        = 0;
    push_plan_box_mask           = 0;
    push_plan_target_mask        = 0;
    push_plan_valid_box_count    = 0;  // 无图案模式=0 (无ID统计)
    push_plan_valid_target_count = 0;
    push_plan_pair_count         = 0;

    if (item_cnt == 0) { push_plan_fail_reason = 1; return 0; }

    // ==== 1. 从 items 提取箱子/目标点位置 ====
    GridPos_t boxes[16], targets[16];
    uint8 box_cnt = 0, target_cnt = 0;

    for (uint8 i = 0; i < item_cnt; i++) {
        if (items[i].is_box && box_cnt < 16) {
            boxes[box_cnt++] = items[i].object_pos;
        } else if (!items[i].is_box && target_cnt < 16) {
            targets[target_cnt++] = items[i].object_pos;
        }
    }

    if (box_cnt == 0 || target_cnt == 0) { push_plan_fail_reason = 4; return 0; }

    // ==== 2. 🔴 修复 saved_working_map 中 @ → player_pos (消除问题一的位置不一致) ====
    // plan_scout_path 把 @ 写在了最后一个侦察点, 但车实际停在 player_pos
    // (21 在第一个侦察点就被识别了)
    for (uint8 r = 0; r < MAP_ROWS; r++) {
        for (uint8 c = 0; c < MAP_COLS; c++) {
            if (saved_working_map[r][c] == '@') {
                saved_working_map[r][c] = '-';
            }
        }
    }
    saved_working_map[player_pos.row][player_pos.col] = '@';

    // ==== 3. 贪心配对: 每个箱子 → 曼哈顿距离最近的未使用目标 ====
    //     匈牙利只优化总代价, 同等代价下可能让路径几何交叉;
    //     贪心配对保证每个箱子去最近的目标, 路径天然不交叉
    //     🔴 先按行优先排序 boxes[] — 保证配对结果稳定, 箱+目标混排顺序不可依赖
    BoxTargetPair pairs[16];
    uint8 pair_cnt = 0;
    {
        // 行优先排序 boxes (冒泡, N≤16)
        for (uint8 a = 0; a < box_cnt; a++) {
            for (uint8 b = a + 1; b < box_cnt; b++) {
                if (boxes[b].row < boxes[a].row
                    || (boxes[b].row == boxes[a].row && boxes[b].col < boxes[a].col)) {
                    GridPos_t tmp = boxes[a]; boxes[a] = boxes[b]; boxes[b] = tmp;
                }
            }
        }
        uint8 target_used[16] = {0};
        for (uint8 i = 0; i < box_cnt; i++) {
            uint8 best_j = 0xFF;
            uint16 best_d = 0xFFFF;
            for (uint8 j = 0; j < target_cnt; j++) {
                if (target_used[j]) continue;
                uint16 d = (uint16)(abs((int)boxes[i].row - (int)targets[j].row)
                                  + abs((int)boxes[i].col - (int)targets[j].col));
                if (d < best_d) { best_d = d; best_j = j; }
            }
            if (best_j == 0xFF) break;
            target_used[best_j] = 1;
            pairs[pair_cnt].box_pos    = boxes[i];
            pairs[pair_cnt].target_pos = targets[best_j];
            pairs[pair_cnt].id         = 0xFF;  // 🔴 无图案, 统一定为未知ID
            pair_cnt++;
        }
    }

    if (pair_cnt == 0) { push_plan_fail_reason = 4; return 0; }

    // player 直接使用传入的正确位置 (已修复 saved_working_map 中的 @)
    GridPos_t player = player_pos;

    // ==== 4. 曼哈顿贪心排序 pairs (scout_items 中箱子和目标是混排的) ====
    //     plan_scout_order 优化的 TSP 顺序是箱+目标混排, 箱子间的相对顺序不一定最优
    //     用曼哈顿距离贪心排序: 每次选离当前位置最近的箱子先推
    {
        uint8 visited[16] = {0};
        BoxTargetPair sorted_pairs[16];
        uint8 sorted_cnt = 0;
        GridPos_t cur = player;

        for (uint8 round = 0; round < pair_cnt; round++) {
            uint8 best_i = 0xFF;
            uint16 best_d = 0xFFFF;
            for (uint8 i = 0; i < pair_cnt; i++) {
                if (visited[i]) continue;
                uint16 d = (uint16)(abs((int)cur.row - (int)pairs[i].box_pos.row)
                                  + abs((int)cur.col - (int)pairs[i].box_pos.col));
                if (d < best_d) { best_d = d; best_i = i; }
            }
            if (best_i == 0xFF) break;
            visited[best_i] = 1;
            sorted_pairs[sorted_cnt++] = pairs[best_i];
            // 预估推完后车停在目标点附近
            cur = pairs[best_i].target_pos;
        }
        memcpy(pairs, sorted_pairs, pair_cnt * sizeof(BoxTargetPair));
    }

    // ==== 5. 执行推箱子 (≤3对穷举排列, >3对单次求解) ====
    {
        CarMoveResult final_result;
        memset(&final_result, 0, sizeof(CarMoveResult));
        uint8 best_map[MAP_ROWS][MAP_COLS];
        uint32 best_cost = 0xFFFFFFFFu;
        uint8 found = 0;

        if (pair_cnt <= PUSH_ORDER_EXHAUSTIVE_MAX) {
            // 🔴 穷举全部排列, 选最短时间方案 (与 push_box_plan_from_scout 一致)
            uint8 base_map[MAP_ROWS][MAP_COLS];
            memcpy(base_map, saved_working_map, sizeof(base_map));
            found = select_shortest_pair_order(base_map, pairs, pair_cnt,
                                               saved_origin_pos,
                                               &final_result, best_map, &best_cost);
        } else {
            uint8 sim_map[MAP_ROWS][MAP_COLS];
            memcpy(sim_map, saved_working_map, sizeof(sim_map));
            if (box_push_main_with_pairs(sim_map, sim_map,
                                         &final_result, pairs, pair_cnt,
                                         saved_origin_pos)) {
                found = 1;
            }
        }

        if (!found) {
            push_plan_fail_reason = 6;
            return 0;
        }

        // 混合滤波输出
        {
            float sx, sy;
            map_grid_to_meter(player.row, player.col, &sx, &sy);
            Global_Nav_Path.points[0].target_x = sx;
            Global_Nav_Path.points[0].target_y = sy;
            Global_Nav_Path.points[0].target_yaw = -1.0f;
            Global_Nav_Path.count = 1;
        }
        plan_flush_segments_hybrid(&final_result, player.row, player.col, saved_working_map);
    }

    // ==== 6. 输出 → Global_Nav_Path ====
    if (Global_Nav_Path.count == 0) { push_plan_fail_reason = 7; return 0; }
    return 1;
}

// =======================================================================
// scout_update_player_pos — 修正 saved_working_map 中玩家位置
// =======================================================================
void scout_update_player_pos(GridPos_t pos) {
    for (uint8 r = 0; r < MAP_ROWS; r++)
        for (uint8 c = 0; c < MAP_COLS; c++)
            if (saved_working_map[r][c] == '@')
                saved_working_map[r][c] = '-';
    saved_working_map[pos.row][pos.col] = '@';
    saved_origin_pos = pos;
}

// =======================================================================
// fast_push_plan_direct — 第一遍循环: 跳过侦察, 自行初始化 + 扫描 + 推箱
// =======================================================================
uint8 fast_push_plan_direct(uint8 cam_map[MAP_ROWS][MAP_COLS], ScoutItem_t *items, uint8 *item_cnt, GridPos_t player_pos) {
    // 1. 复制摄像头地图到内部 map_data
    for (uint8 r = 0; r < MAP_ROWS; r++)
        for (uint8 c = 0; c < MAP_COLS; c++)
            map_data[r][c] = (char)cam_map[r][c];

    // 2. 构建 working_map
    uint8 working_map[MAP_ROWS][MAP_COLS];
    memcpy(working_map, map_data, sizeof(working_map));
    for (uint8 r = 0; r < MAP_ROWS; r++)
        for (uint8 c = 0; c < MAP_COLS; c++)
            if (working_map[r][c] == '@') working_map[r][c] = '-';
    working_map[player_pos.row][player_pos.col] = '@';

    // 3. 保存起点和地图状态
    saved_origin_pos = player_pos;
    memcpy(saved_working_map, working_map, sizeof(saved_working_map));

    // 4. 收集箱子/目标点位置 → items[]
    *item_cnt = 0;
    for (uint8 r = 0; r < MAP_ROWS; r++)
        for (uint8 c = 0; c < MAP_COLS; c++)
            if (map_data[r][c] == '$' && *item_cnt < 32) {
                items[*item_cnt].object_pos = (GridPos_t){(int8)r, (int8)c};
                items[*item_cnt].is_box     = 1;
                items[*item_cnt].id         = 0xFF;
                items[*item_cnt].valid      = 0;
                (*item_cnt)++;
            }
    for (uint8 r = 0; r < MAP_ROWS; r++)
        for (uint8 c = 0; c < MAP_COLS; c++)
            if (map_data[r][c] == '.' && *item_cnt < 32) {
                items[*item_cnt].object_pos = (GridPos_t){(int8)r, (int8)c};
                items[*item_cnt].is_box     = 0;
                items[*item_cnt].id         = 0xFF;
                items[*item_cnt].valid      = 0;
                (*item_cnt)++;
            }

    // 5. 无目标 → 空路径
    if (*item_cnt == 0) { Global_Nav_Path.count = 0; return 1; }

    // 6. 委托 fast_push_plan
    return fast_push_plan(cam_map, items, *item_cnt, player_pos);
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
