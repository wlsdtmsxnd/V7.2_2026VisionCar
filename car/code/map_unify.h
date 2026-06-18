#ifndef __MAP_UNIFY_H__
#define __MAP_UNIFY_H__

#include "stdint.h"
#include "zf_common_typedef.h"

// ==========================================
// 地图尺寸定义
// ==========================================
#define MAP_ROWS            12      // 地图行数
#define MAP_COLS            16      // 地图列数

// ==========================================
// 视觉-地图转换参数
// ==========================================
#define PX_STEP             15      // 每格像素步长 (15px/格)
#define PX_ROI_W            (PX_STEP * MAP_COLS) // ROI 宽度 = 240px
#define PX_ROI_H            (PX_STEP * MAP_ROWS) // ROI 高度 = 180px

// ==========================================
// 网格物理尺寸
// ==========================================
#define GRID_SIZE           0.2f    // 每格物理尺寸 (米)

// ==========================================
// 地图符号定义 (统一字符常量)
// ==========================================
#define MAP_CELL_BOMB       '*'     // 炸弹

// ==========================================
// 全局地图变量 (唯一共享地图)
// ==========================================
extern uint8 grid_map[MAP_ROWS][MAP_COLS];

// ==========================================
// 地图 API 接口
// ==========================================

// 清空地图 (全部置 0)
void map_init(void);

// 读取指定格子值 (越界返回 '#')
uint8 map_get_grid(uint8 row, uint8 col);

// 写入指定格子值 (越界忽略)
void map_set_grid(uint8 row, uint8 col, uint8 value);

// 检查坐标是否有效
uint8 map_is_valid(uint8 row, uint8 col);

// 检查格子是否为障碍物 (#, $, ?)
uint8 map_is_block(uint8 row, uint8 col);

// 在地图中查找指定符号 (如 '@' 起点, '.' 终点)
// 返回 1=找到, 0=未找到
uint8 map_find_symbol(uint8 symbol, uint8 *out_row, uint8 *out_col);

// 统计地图中指定符号的数量
uint16 map_count_symbol(uint8 symbol);

// ==========================================
// 坐标系转换接口
// ==========================================

// 像素 → 网格
void map_px_to_grid(uint16_t px_x, uint16_t px_y, uint8 *out_row, uint8 *out_col);

// 网格 → 像素
void map_grid_to_px(uint8 row, uint8 col, uint16_t *out_px_x, uint16_t *out_px_y);

// 网格 → 米制 (返回格子中心坐标)
void map_grid_to_meter(uint8 row, uint8 col, float *out_x, float *out_y);

// 米制 → 网格
void map_meter_to_grid(float meter_x, float meter_y, uint8 *out_row, uint8 *out_col);

// 像素 → 米制 (直接转换，无需经过网格)
void map_px_to_meter(uint16_t px_x, uint16_t px_y, float *out_x, float *out_y);

#endif
