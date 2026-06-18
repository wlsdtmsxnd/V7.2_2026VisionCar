#include "map_unify.h"
#include "string.h"

// ==========================================
// 统一地图模块
// grid_map 是整个系统唯一的地图数据源
// 所有模块 (视觉、规划、控制) 都通过此模块读写地图
// 转换函数桥接了：视觉像素 ↔ 网格坐标 ↔ 底盘米制坐标
// ==========================================

// 全局地图数据 (MAP_ROWS x MAP_COLS)
uint8 grid_map[MAP_ROWS][MAP_COLS] = {0};

// ==========================================
// 函数名称：map_init
// 函数功能：清空全局地图 (全部格子置 0)
// ==========================================
void map_init(void)
{
    memset(grid_map, 0, sizeof(grid_map));
}

// ==========================================
// 函数名称：map_get_grid
// 函数功能：安全读取指定格子的值
//           越界返回 '#' (视为障碍物，保证安全)
// ==========================================
uint8 map_get_grid(uint8 row, uint8 col)
{
    if (map_is_valid(row, col))
        return grid_map[row][col];
    return '#';
}

// ==========================================
// 函数名称：map_set_grid
// 函数功能：安全写入指定格子的值
//           越界忽略 (静默丢弃)
// ==========================================
void map_set_grid(uint8 row, uint8 col, uint8 value)
{
    if (map_is_valid(row, col))
        grid_map[row][col] = value;
}

// ==========================================
// 函数名称：map_is_valid
// 函数功能：检查坐标是否在地图范围内
// ==========================================
uint8 map_is_valid(uint8 row, uint8 col)
{
    return (row < MAP_ROWS && col < MAP_COLS);
}

// ==========================================
// 函数名称：map_is_block
// 函数功能：检查格子是否为障碍物
//           障碍物判定：# = 墙壁  $ = 箱子  ? = 未知
// ==========================================
uint8 map_is_block(uint8 row, uint8 col)
{
    uint8 value;

    if (!map_is_valid(row, col))
    {
        return 1; // 越界视为障碍
    }

    value = grid_map[row][col];
    return (value == '#' || value == '$' || value == '?' || value == MAP_CELL_BOMB);
}

// ==========================================
// 函数名称：map_find_symbol
// 函数功能：遍历地图查找指定字符符号
//           典型用法：查找 '@' 获得起点，查找 '.' 获得终点
// 返回参数：1=找到  0=未找到
// ==========================================
uint8 map_find_symbol(uint8 symbol, uint8 *out_row, uint8 *out_col)
{
    for (uint8 row = 0; row < MAP_ROWS; row++)
    {
        for (uint8 col = 0; col < MAP_COLS; col++)
        {
            if (grid_map[row][col] == symbol)
            {
                if (out_row != 0) *out_row = row;
                if (out_col != 0) *out_col = col;
                return 1;
            }
        }
    }
    return 0;
}

// ==========================================
// 函数名称：map_count_symbol
// 函数功能：统计地图中指定符号的数量
// ==========================================
uint16 map_count_symbol(uint8 symbol)
{
    uint16 count = 0;

    for (uint8 row = 0; row < MAP_ROWS; row++)
    {
        for (uint8 col = 0; col < MAP_COLS; col++)
        {
            if (grid_map[row][col] == symbol)
            {
                count++;
            }
        }
    }
    return count;
}

// ==========================================
// 函数名称：map_px_to_grid
// 函数功能：像素坐标 → 网格坐标
//           每格 PX_STEP=15 像素
// ==========================================
void map_px_to_grid(uint16_t px_x, uint16_t px_y, uint8 *out_row, uint8 *out_col)
{
    *out_col = (uint8)(px_x / PX_STEP);
    *out_row = (uint8)(px_y / PX_STEP);
}

// ==========================================
// 函数名称：map_grid_to_px
// 函数功能：网格坐标 → 像素坐标 (返回格子中心点像素)
// ==========================================
void map_grid_to_px(uint8 row, uint8 col, uint16_t *out_px_x, uint16_t *out_px_y)
{
    *out_px_x = col * PX_STEP + PX_STEP / 2;
    *out_px_y = row * PX_STEP + PX_STEP / 2;
}

// ==========================================
// 函数名称：map_grid_to_meter
// 函数功能：网格坐标 → 米制坐标 (返回格子中心点)
//           每格 GRID_SIZE=0.2 米
// ==========================================
void map_grid_to_meter(uint8 row, uint8 col, float *out_x, float *out_y)
{
    *out_x = (float)col * GRID_SIZE + GRID_SIZE / 2.0f;
    *out_y = (float)row * GRID_SIZE + GRID_SIZE / 2.0f;
}

// ==========================================
// 函数名称：map_meter_to_grid
// 函数功能：米制坐标 → 网格坐标
// ==========================================
void map_meter_to_grid(float meter_x, float meter_y, uint8 *out_row, uint8 *out_col)
{
    *out_col = (uint8)(meter_x / GRID_SIZE);
    *out_row = (uint8)(meter_y / GRID_SIZE);
}

// ==========================================
// 函数名称：map_px_to_meter
// 函数功能：像素坐标 → 米制坐标 (直接换算)
//           缩放因子 = GRID_SIZE / PX_STEP = 0.2/15 ≈ 0.01333 m/px
// ==========================================
void map_px_to_meter(uint16_t px_x, uint16_t px_y, float *out_x, float *out_y)
{
    *out_x = px_x * (GRID_SIZE / PX_STEP);
    *out_y = px_y * (GRID_SIZE / PX_STEP);
}
