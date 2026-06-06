#ifndef __IPS200_H__
#define __IPS200_H__

#include "zf_common_typedef.h"

// ==========================================
// IPS200 显示屏 API 接口
// ==========================================

// 初始化 IPS200 屏幕 (SPI 模式)
void my_ips200_init(void);

// 强制无效化地图缓存 (切页或重绘时调用)
void ips200_map_invalidate(void);

// 仅刷新地图格点 (增量更新)
void display_map(void);

// 绘制路径连线与路点标记
void draw_waypoint_path(uint16 line_color, uint16 point_color);

// 主显示函数：地图页完整刷新 (放在主循环中调用)
void ips200_show_map(void);

#endif
