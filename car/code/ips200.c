#include "zf_common_headfile.h"
#include "ips200.h"
#include "map_unify.h"
#include "move_strategy.h"
#include "car_control.h"
#include "art_uart.h"
#include "imu.h"

// ==========================================
// IPS200 屏幕显示参数
// ==========================================
#define DISPLAY_PAGE_MAP           2u    // 地图显示页号
#define MAP_VIEW_X                 8u    // 地图绘制区域 X 起始
#define MAP_VIEW_Y                 32u   // 地图绘制区域 Y 起始
#define MAP_CELL_SIZE              14u   // 每格像素大小
#define MAP_CELL_INNER             (MAP_CELL_SIZE - 1u) // 格内填充大小 (留1px边框)
#define MAP_REFRESH_PERIOD_MS      100u  // 地图刷新周期 (ms)
#define IPS200_SCREEN_W            240u  // 屏幕宽度
#define IPS200_SCREEN_H            320u  // 屏幕高度

// ==========================================
// 地图配色定义
// ==========================================
#define MAP_COLOR_EMPTY            ((uint16)0x18E3)   // 空地颜色
#define MAP_COLOR_UNRECEIVED       RGB565_GRAY        // 未接收区域
#define MAP_COLOR_UNKNOWN          RGB565_PURPLE      // 未知区域 '?'
#define MAP_COLOR_PATH             RGB565_CYAN        // 路径连线
#define MAP_COLOR_PATH_POINT       RGB565_YELLOW      // 路径点
#define MAP_COLOR_CAR              RGB565_RED         // 车体位置
#define MAP_COLOR_WAYPOINT         RGB565_GREEN       // 当前目标路点
#define MAP_COLOR_VISION           RGB565_BLUE        // 视觉目标标记
#define MAP_COLOR_OVERLAP          ((uint16)0xF81F)   // 重合标记 (品红/紫)

// ---- 外部变量声明 ----
extern uint8 Run;
extern uint8 Page;
extern volatile uint32 System_Run_Ms;

// ---- 地图缓存 (用于增量刷新) ----
static uint8 prev_map_data[MAP_ROWS][MAP_COLS]; // 上一帧地图数据
static uint8 map_cache_valid = 0;               // 缓存有效标志

// ---- 显示状态缓存 (避免重复绘制) ----
static uint8 last_page = 0;                     // 上次显示页号
static uint8 last_path_count = 0xFF;            // 上次路径点数
static uint8 last_nav_waypoint = 0xFF;          // 上次路点索引
static uint8 last_car_row = 0xFF;               // 上次车体行坐标
static uint8 last_car_col = 0xFF;               // 上次车体列坐标
static uint32 last_map_refresh_ms = 0;          // 上次地图刷新时间

// ==========================================
// 函数名称：my_ips200_init
// 函数功能：初始化 IPS200 屏幕
//           竖屏模式、8x16 字体、SPI 通信
// ==========================================
void my_ips200_init(void)
{
    ips200_set_dir(IPS200_PORTAIT);                     // 竖屏模式
    ips200_set_font(IPS200_8X16_FONT);                  // 8x16 等宽字体
    ips200_set_color(RGB565_WHITE, RGB565_BLACK);       // 白字黑底
    ips200_init(IPS200_TYPE_SPI);                       // SPI 通信初始化
}

// ==========================================
// 函数名称：ips200_map_invalidate
// 函数功能：强制无效化地图显示缓存
//           下次刷新时将全量重绘
// ==========================================
void ips200_map_invalidate(void)
{
    memset(prev_map_data, 0xFF, sizeof(prev_map_data)); // 全部标记为 "脏"
    map_cache_valid = 0;
}

// ==========================================
// 函数名称：fill_rect
// 函数功能：填充矩形区域 (带边界裁剪)
// ==========================================
static void fill_rect(uint16 x, uint16 y, uint16 w, uint16 h, uint16 color)
{
    uint16 x_end;
    uint16 y_end;
    uint16 i;
    uint16 j;

    // 边界检查
    if (x >= IPS200_SCREEN_W || y >= IPS200_SCREEN_H)
    {
        return;
    }

    x_end = x + w;
    y_end = y + h;

    if (x_end > IPS200_SCREEN_W)  { x_end = IPS200_SCREEN_W; }
    if (y_end > IPS200_SCREEN_H)  { y_end = IPS200_SCREEN_H; }

    // 逐点填充
    for (i = x; i < x_end; i++)
    {
        for (j = y; j < y_end; j++)
        {
            ips200_draw_point(i, j, color);
        }
    }
}

// ==========================================
// 函数名称：map_cell_color
// 函数功能：根据地图字符返回对应颜色
//           '-' → 空地  '#' → 墙壁  '@' → 起点
//           '.' → 终点  '$' → 箱子  '?' → 未知
// ==========================================
static uint16 map_cell_color(uint8 ch)
{
    switch (ch)
    {
        case '-':  return MAP_COLOR_EMPTY;      // 空地
        case 0:    return MAP_COLOR_UNRECEIVED;  // 未接收
        case '#':  return RGB565_WHITE;          // 墙壁
        case '$':  return RGB565_YELLOW;         // 箱子
        case '@':  return RGB565_GREEN;          // 起点
        case '.':  return RGB565_BLUE;           // 终点
        case '?':            return MAP_COLOR_UNKNOWN;     // 未知
        case MAP_CELL_BOMB:  return RGB565_RED;            // 炸弹
        default:             return RGB565_BLACK;          // 其他
    }
}

// ==========================================
// 函数名称：draw_cell
// 函数功能：绘制单个地图格子
//           黑色填底 + 内缩 1px 填色 = 带网格线效果
// ==========================================
static void draw_cell(uint8 row, uint8 col, uint8 ch)
{
    uint16 x = MAP_VIEW_X + (uint16)col * MAP_CELL_SIZE;
    uint16 y = MAP_VIEW_Y + (uint16)row * MAP_CELL_SIZE;

    fill_rect(x, y, MAP_CELL_SIZE, MAP_CELL_SIZE, RGB565_BLACK);             // 黑底
    fill_rect(x + 1u, y + 1u, MAP_CELL_INNER, MAP_CELL_INNER, map_cell_color(ch)); // 填色
}

// ==========================================
// 函数名称：display_map_cells
// 函数功能：增量刷新地图格点 (只绘制变化的格子)
// 返回参数：1=有变化  0=无变化
// ==========================================
static uint8 display_map_cells(void)
{
    uint8 row;
    uint8 col;
    uint8 changed = 0;

    // 缓存无效 → 全量重绘
    if (!map_cache_valid)
    {
        memset(prev_map_data, 0xFF, sizeof(prev_map_data));
        map_cache_valid = 1;
        changed = 1;
    }

    for (row = 0; row < MAP_ROWS; row++)
    {
        for (col = 0; col < MAP_COLS; col++)
        {
            uint8 current_val = map_get_grid(row, col);

            if (current_val != prev_map_data[row][col]) // 仅绘制变化的格子
            {
                draw_cell(row, col, current_val);
                prev_map_data[row][col] = current_val;
                changed = 1;
            }
        }
    }

    return changed;
}

// ==========================================
// 函数名称：display_map
// 函数功能：公开接口：刷新地图格点
// ==========================================
void display_map(void)
{
    (void)display_map_cells();
}

// ==========================================
// 函数名称：meter_to_valid_cell
// 函数功能：米制坐标 → 网格坐标 (带有效性检查)
// 返回参数：1=有效  0=无效
// ==========================================
static uint8 meter_to_valid_cell(float x, float y, uint8 *row, uint8 *col)
{
    map_meter_to_grid(x, y, row, col);
    return map_is_valid(*row, *col);
}

// ==========================================
// 函数名称：should_draw_path
// 函数功能：判断是否应该绘制路径
//           条件：有路径点且不在空闲/等地图/错误态
// ==========================================
static uint8 should_draw_path(void)
{
    return (Global_Nav_Path.count > 0);
}

// ==========================================
// 函数名称：draw_marker
// 函数功能：绘制方形标记点 (用于路径点、车体等)
// ==========================================
static void draw_marker(uint8 row, uint8 col, uint16 color, uint8 size)
{
    uint16 center_x;
    uint16 center_y;
    uint16 half;

    if (!map_is_valid(row, col))
    {
        return;
    }

    center_x = MAP_VIEW_X + (uint16)col * MAP_CELL_SIZE + MAP_CELL_SIZE / 2u;
    center_y = MAP_VIEW_Y + (uint16)row * MAP_CELL_SIZE + MAP_CELL_SIZE / 2u;
    half = size / 2u;

    fill_rect(center_x - half, center_y - half, size, size, color);
}

// ==========================================
// 函数名称：draw_waypoint_path
// 函数功能：绘制全局路径 (连线 + 路点)
//           line_color: 路径线颜色
//           point_color: 路点标记颜色
// ==========================================
void draw_waypoint_path(uint16 line_color, uint16 point_color)
{
    uint8 i;

    if (!should_draw_path())
    {
        return;
    }

    // 遍历所有路点
    for (i = 0; i < Global_Nav_Path.count; i++)
    {
        uint8 row;
        uint8 col;

        if (!meter_to_valid_cell(Global_Nav_Path.points[i].target_x,
                                 Global_Nav_Path.points[i].target_y,
                                 &row,
                                 &col))
        {
            continue;
        }

        // 绘制路点标记
        draw_marker(row, col, point_color, 5u);

        // 绘制到下一个路点的连线
        if (i + 1u < Global_Nav_Path.count)
        {
            uint8 next_row;
            uint8 next_col;

            if (meter_to_valid_cell(Global_Nav_Path.points[i + 1u].target_x,
                                    Global_Nav_Path.points[i + 1u].target_y,
                                    &next_row,
                                    &next_col))
            {
                uint16 x1 = MAP_VIEW_X + (uint16)col * MAP_CELL_SIZE + MAP_CELL_SIZE / 2u;
                uint16 y1 = MAP_VIEW_Y + (uint16)row * MAP_CELL_SIZE + MAP_CELL_SIZE / 2u;
                uint16 x2 = MAP_VIEW_X + (uint16)next_col * MAP_CELL_SIZE + MAP_CELL_SIZE / 2u;
                uint16 y2 = MAP_VIEW_Y + (uint16)next_row * MAP_CELL_SIZE + MAP_CELL_SIZE / 2u;

                ips200_draw_line(x1, y1, x2, y2, line_color);
            }
        }
    }

    // 高亮当前目标路点
    if (Nav_Curr_Waypoint < Global_Nav_Path.count)
    {
        uint8 wp_row;
        uint8 wp_col;

        if (meter_to_valid_cell(Global_Nav_Path.points[Nav_Curr_Waypoint].target_x,
                                Global_Nav_Path.points[Nav_Curr_Waypoint].target_y,
                                &wp_row,
                                &wp_col))
        {
            draw_marker(wp_row, wp_col, MAP_COLOR_WAYPOINT, 7u); // 更大标记
        }
    }
}

// ==========================================
// 函数名称：get_car_cell
// 函数功能：获取车体当前所在的网格坐标
//           仅在非空闲/等地图/错误态时有效
// ==========================================
static uint8 get_car_cell(uint8 *row, uint8 *col)
{
    return meter_to_valid_cell(Active_Pos_X, Active_Pos_Y, row, col);
}

// ==========================================
// 函数名称：show_id_or_dash
// 函数功能：显示识别 ID 或 "--" (0xFF=未识别)
// ==========================================
static void show_id_or_dash(uint16 x, uint16 y, uint8 id)
{
    if (id == 0xFF) {
        ips200_show_string(x, y, "--");
    } else {
        ips200_show_int(x, y, id, 2);
    }
}

// ==========================================
// 函数名称：get_scout_ids
// 函数功能：从 scout_items[] 中提取前 3 个箱子/目标点的识别 ID
//           ID 不足时填 0xFF
// ==========================================
static void get_scout_ids(uint8 out_box_ids[3], uint8 out_target_ids[3],
                          uint8 *out_box_count, uint8 *out_target_count)
{
    uint8 i;
    uint8 bc = 0, tc = 0;

    for (i = 0; i < 3; i++) {
        out_box_ids[i]    = 0xFF;
        out_target_ids[i] = 0xFF;
    }

    for (i = 0; i < scout_item_count && (bc < 3 || tc < 3); i++) {
        if (!scout_items[i].valid) continue;

        if (scout_items[i].is_box && bc < 3) {
            out_box_ids[bc++] = scout_items[i].id;
        } else if (!scout_items[i].is_box && tc < 3) {
            out_target_ids[tc++] = scout_items[i].id;
        }
    }

    *out_box_count    = bc;
    *out_target_count = tc;
}

// ==========================================
// 函数名称：draw_map_info
// 函数功能：绘制地图页的信息面板 (侦察卡点诊断)
//           Y=0:    状态概览
//           Y=32~200: 地图本体
//           Y=208~304: 7行侦察卡点诊断
// ==========================================
static void draw_map_info(void)
{
    ips200_set_font(IPS200_8X16_FONT);
    ips200_set_color(RGB565_WHITE, RGB565_BLACK);

    // ---- 第一行 Y=0: 状态概览 ----
    ips200_show_string(0, 0, "MAP P2");
    ips200_show_string(64, 0, "run:");
    ips200_show_int(96, 0, Run, 1);
    ips200_show_string(112, 0, "F:");
    ips200_show_int(128, 0, car_flow_state, 1);
    ips200_show_string(144, 0, "a:");
    ips200_show_int(160, 0, action_state, 1);

    // ---- 安全取值 (防越界) ----
    float  wp_yaw = (Global_Nav_Path.count > 0 && Nav_Curr_Waypoint < Global_Nav_Path.count)
                    ? Global_Nav_Path.points[Nav_Curr_Waypoint].target_yaw : -1.0f;

    // ---- 侦察ID收集 (箱子/目标点) ----
    uint8 scout_box_ids[3], scout_target_ids[3];
    uint8 scout_box_cnt, scout_target_cnt;
    get_scout_ids(scout_box_ids, scout_target_ids, &scout_box_cnt, &scout_target_cnt);

    // ---- 行1 Y=208: F/E/A/SW ----
    ips200_show_string(0, 208, "F:");
    ips200_show_int(16, 208, car_flow_state, 1);
    ips200_show_string(40, 208, "E:");
    ips200_show_int(56, 208, car_error_code, 1);
    ips200_show_string(80, 208, "A:");
    ips200_show_int(96, 208, action_state, 1);
    ips200_show_string(120, 208, "SW:");
    ips200_show_int(144, 208, scout_wait_scan, 1);

    // ---- 行2 Y=224: SI/BM/TM ----
    ips200_show_string(0, 224, "SI:");
    ips200_show_int(24, 224, scout_current_idx, 2);
    ips200_show_string(48, 224, "/");
    ips200_show_int(56, 224, scout_item_count, 2);
    ips200_show_string(80, 224, "BM:");
    ips200_show_int(104, 224, push_plan_box_mask, 4);
    ips200_show_string(152, 224, "TM:");
    ips200_show_int(176, 224, push_plan_target_mask, 4);

    // ---- 行3 Y=240: WP/TY ----
    ips200_show_string(0, 240, "WP:");
    ips200_show_int(24, 240, Nav_Curr_Waypoint, 3);
    ips200_show_string(56, 240, "/");
    ips200_show_int(64, 240, Global_Nav_Path.count, 3);
    ips200_show_string(104, 240, "TY:");
    ips200_show_float(128, 240, wp_yaw, 4, 1);

    // ---- 行4 Y=256: MF/RF/TO/PF ----
    ips200_show_string(0, 256, "MF:");
    ips200_show_int(24, 256, move_finish_flag, 1);
    ips200_show_string(48, 256, "RF:");
    ips200_show_int(72, 256, rotate_finish_flag, 1);
    ips200_show_string(96, 256, "TO:");
    ips200_show_int(128, 256, scout_scan_timeout, 3);
    ips200_show_string(168, 256, "PF:");
    ips200_show_int(192, 256, push_plan_fail_reason, 1);

    // ---- 行5 Y=272: 箱子识别ID (B0~B2) ----
    {
        uint8 j;
        ips200_show_string(0, 272, "BOX:");
        for (j = 0; j < 3; j++) {
            show_id_or_dash(40 + j * 40, 272, scout_box_ids[j]);
        }
    }

    // ---- 行6 Y=288: 目标识别ID (T0~T2) ----
    {
        uint8 j;
        ips200_show_string(0, 288, "TGT:");
        for (j = 0; j < 3; j++) {
            show_id_or_dash(40 + j * 40, 288, scout_target_ids[j]);
        }
    }

    // ---- 行7 Y=304: VB/VT/PC/U4 ----
    ips200_show_string(0, 304, "VB:");
    ips200_show_int(24, 304, push_plan_valid_box_count, 2);
    ips200_show_string(56, 304, "VT:");
    ips200_show_int(80, 304, push_plan_valid_target_count, 2);
    ips200_show_string(112, 304, "PC:");
    ips200_show_int(136, 304, push_plan_pair_count, 2);
    ips200_show_string(168, 304, "U4:");
    ips200_show_int(192, 304, uart4_received_number, 3);
}

// ==========================================
// 函数名称：ips200_show_map
// 函数功能：地图页主刷新函数 (放在主循环中调用)
//           仅在地图页激活时刷新
//           增量更新：只绘制变化的格子和路径
// ==========================================
void ips200_show_map(void)
{
    uint8 force_redraw = 0;
    uint8 map_changed;
    uint8 visible_path_count;
    uint8 path_changed;
    uint8 car_row = 0xFF;
    uint8 car_col = 0xFF;
    uint8 car_valid;
    uint8 car_changed;

    // 不在地图页 → 不刷新
    if (Page != DISPLAY_PAGE_MAP)
    {
        last_page = Page;
        return;
    }

    // 切回地图页 → 强制全量重绘
    if (last_page != Page)
    {
        force_redraw = 1;
        last_map_refresh_ms = 0;
        last_path_count = 0xFF;
        last_nav_waypoint = 0xFF;
        last_car_row = 0xFF;
        last_car_col = 0xFF;
        ips200_map_invalidate();
    }
    last_page = Page;

    // 刷新周期限流 (默认 100ms)
    if (!force_redraw && (System_Run_Ms - last_map_refresh_ms) < MAP_REFRESH_PERIOD_MS)
    {
        return;
    }
    last_map_refresh_ms = System_Run_Ms;

    // 1. 绘制信息面板
    draw_map_info();

    // 2. 检测路径变化
    visible_path_count = should_draw_path() ? Global_Nav_Path.count : 0;
    path_changed = (visible_path_count != last_path_count ||
                    Nav_Curr_Waypoint != last_nav_waypoint);

    if (force_redraw || path_changed)
    {
        ips200_map_invalidate();
    }

    // 3. 刷新地图格点
    map_changed = display_map_cells();

    // 4. 擦除旧车体位
    car_valid = get_car_cell(&car_row, &car_col);
    car_changed = (car_valid && (car_row != last_car_row || car_col != last_car_col));

    if (car_changed && !force_redraw && !path_changed &&
        map_is_valid(last_car_row, last_car_col))
    {
        // 用地图原色覆盖旧车体位
        draw_cell(last_car_row, last_car_col, map_get_grid(last_car_row, last_car_col));
        map_changed = 1;
    }

    // 5. 绘制路径
    if (force_redraw || path_changed || map_changed)
    {
        draw_waypoint_path(MAP_COLOR_PATH, MAP_COLOR_PATH_POINT);
    }

    // 6. 绘制新车体位
    if (car_valid)
    {
        draw_marker(car_row, car_col, MAP_COLOR_CAR, 7u);
        last_car_row = car_row;
        last_car_col = car_col;
    }
    else
    {
        last_car_row = 0xFF;
        last_car_col = 0xFF;
    }

    // 7. 更新缓存
    last_path_count = visible_path_count;
    last_nav_waypoint = Nav_Curr_Waypoint;
}

