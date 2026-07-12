# -*- coding: utf-8 -*-
import sensor, image, time, math
from machine import UART


# ========================= 地图与图像参数 =========================
ROWS = 12
COLS = 16

GRID_START_X = 37
GRID_START_Y = 50
GRID_STEP_X = 15
GRID_STEP_Y = 15
DEBUG_CHAR_W = 8
DEBUG_CHAR_H = 10

ROI_X = GRID_START_X
ROI_Y = GRID_START_Y
ROI_W = GRID_STEP_X * COLS
ROI_H = GRID_STEP_Y * ROWS
MAZE_ROI = (ROI_X, ROI_Y, ROI_W, ROI_H)


# ========================= ART1 与主板 UART1 协议 =========================
# 主板 art_uart.c 协议：
# 1. 主板发送 '%' 请求地图，摄像头回复 M + 12*16 个地图字符 + N。
# 2. 主板地图通过后发送 '&' 进入坐标模式。
# 3. 摄像头回复 P + x高8位 + x低8位 + y高8位 + y低8位 + Q。
uart = UART(12, baudrate=115200, parity=None, stop=1)

CMD_REQUEST_MAP = ord('%')
CMD_ENABLE_POS = ord('&')

MAP_HEAD = ord('M')
MAP_TAIL = ord('N')
POS_HEAD = ord('P')
POS_TAIL = ord('Q')

VALID_MAP_CHARS = "#@$.-?*"
UNKNOWN_MAP_CELL = "?"
POS_SEND_INTERVAL_MS = 0
POS_SMALL_DEADBAND_PX = -1

# 坐标模式直接影响闭环定位，默认关闭 OpenMV 端绘制和打印以提高帧率。
# 需要调阈值时临时打开 DEBUG_DRAW_IN_POS 或 DEBUG_PRINT_IN_POS。
DEBUG_DRAW_ENABLE = True
DEBUG_DRAW_IN_POS = True
DEBUG_PRINT_ENABLE = True
DEBUG_PRINT_IN_POS = True


# ========================= LAB 颜色阈值 =========================
# 地图字符需要与主板 uart1_is_map_cell() 保持一致：# @ $ . - ? *
# ============ 🔴🔴🔴 修改 2026-07-12 修复(3,3)目标点丢失 🔴🔴🔴 ============
# 改动说明: 将 target/box/bomb 移到 empty 前面检查。
#           empty 的 A 通道全开(-128~127) + B 通道与 target 在[-75,-68]重叠，
#           导致 target 像素在某些光照下被 empty 优先匹配返回 '-'。
#           高优先级特征(# $ . *)先匹配 → 剩余才是 empty，杜绝误判。
# 主板适配: 无需联动，协议不变。
# ============ 🔴🔴🔴 修改结束 🔴🔴🔴 ============
ELEMENTS = {
    "wall":   {"thresh": [(5, 98, -14, 42, -66, 0)], "char": "#"},
    "target": {"thresh": [(29, 100, 64, 125, -75, 2)], "char": "."},
    "box":    {"thresh": [(56, 100, -58, 83, 35, 120)], "char": "$"},
    "bomb":   {"thresh": [(18, 68, 16, 127, -30, 82)], "char": "*"},
    "empty":  {"thresh": [(15, 100, -128, 127, -128, -68)], "char": "-"},
}

# 车体由蓝色块和绿色块组合识别。
THRESH_CAR_BLUE = [(20, 98, -88, -10, -128, -11)]
THRESH_CAR_GREEN = [(0, 99, -128, -43, 9, 127)]

CAR_BLOB_MIN_PIXELS = 50
CAR_BLOB_MAX_PIXELS = 250
CAR_PAIR_MAX_DISTANCE = 20.0


# ============ 🔴🔴🔴 修改 2026-06-10 恢复三状态 🔴🔴🔴 ============
# 改动说明: 恢复 IDLE 状态, 初始 = IDLE (上电静默)
#           IDLE: 不发送任何帧, 只做 sensor.snapshot()
#           '%' → SEND_MAP, '&' → SEND_POS, 无命令则保持当前状态
#           主板 KEY4 → '&' 后才进入 SEND_POS, 避免上电无意义坐标流
# 主板适配: art_uart.c uart1_mode=SUSPEND, car_control.c KEY4→PREPARE_START
# ============ 🔴🔴🔴 修改结束 🔴🔴🔴 ============

# ========================= 摄像头状态 =========================
class CamState:
    IDLE = 0
    SEND_MAP = 1
    SEND_POS = 2


# ========================= 地图识别与绘制 =========================
def classify_color(l_value, a_value, b_value):
    for cfg in ELEMENTS.values():
        for thresh in cfg["thresh"]:
            l_min, l_max, a_min, a_max, b_min, b_max = thresh
            if (l_min <= l_value <= l_max and
                    a_min <= a_value <= a_max and
                    b_min <= b_value <= b_max):
                return cfg["char"]
    return UNKNOWN_MAP_CELL


# ============ 🔴🔴🔴 修改 2026-07-12 扩大采样ROI 🔴🔴🔴 ============
# 改动说明: 原 4×4 ROI 仅占格子 7%, 目标点若偏边缘则均值被相邻空地污染。
#           扩大为 8×8 (占28%), 同时向内缩进 margin=3 避免拍到格子边界。
# 主板适配: 无需联动。
# ============ 🔴🔴🔴 修改结束 🔴🔴🔴 ============
def get_grid_element_fast(img, row, col):
    x = GRID_START_X + col * GRID_STEP_X
    y = GRID_START_Y + row * GRID_STEP_Y
    margin = 3
    roi_w = GRID_STEP_X - margin * 2
    roi_h = GRID_STEP_Y - margin * 2
    center_roi = (x + margin, y + margin, roi_w, roi_h)

    if (center_roi[0] >= 0 and center_roi[1] >= 0 and
            center_roi[0] + center_roi[2] <= img.width() and
            center_roi[1] + center_roi[3] <= img.height()):
        stats = img.get_statistics(roi=center_roi)
        return classify_color(stats.l_mean(), stats.a_mean(), stats.b_mean())

    return UNKNOWN_MAP_CELL


def draw_characters(img, grid_map):
    for row in range(ROWS):
        for col in range(COLS):
            cell_x = GRID_START_X + col * GRID_STEP_X
            cell_y = GRID_START_Y + row * GRID_STEP_Y
            x = cell_x + (GRID_STEP_X - DEBUG_CHAR_W) // 2
            y = cell_y + (GRID_STEP_Y - DEBUG_CHAR_H) // 2
            img.draw_string(x, y, grid_map[row][col], color=(255, 255, 255), scale=1)


def draw_maze_grid(img):
    white = (255, 255, 255)
    end_x = GRID_START_X + COLS * GRID_STEP_X
    end_y = GRID_START_Y + ROWS * GRID_STEP_Y

    for col in range(COLS + 1):
        x = GRID_START_X + col * GRID_STEP_X
        img.draw_line(x, GRID_START_Y, x, end_y, color=white, thickness=1)

    for row in range(ROWS + 1):
        y = GRID_START_Y + row * GRID_STEP_Y
        img.draw_line(GRID_START_X, y, end_x, y, color=white, thickness=1)


# ========================= UART 帧封装 =========================
def clamp_u16(value):
    return int(max(0, min(65535, value)))


def normalize_map_cell(cell):
    if cell in VALID_MAP_CHARS:
        return cell
    return UNKNOWN_MAP_CELL


def send_map_frame(grid_map):
    frame = bytearray(ROWS * COLS + 2)
    index = 0

    frame[index] = MAP_HEAD
    index += 1

    for row in range(ROWS):
        for col in range(COLS):
            frame[index] = ord(normalize_map_cell(grid_map[row][col]))
            index += 1

    frame[index] = MAP_TAIL
    uart.write(frame)


def send_position_frame(px, py):
    px = clamp_u16(px)
    py = clamp_u16(py)

    frame = bytearray(6)
    frame[0] = POS_HEAD
    frame[1] = (px >> 8) & 0xFF
    frame[2] = px & 0xFF
    frame[3] = (py >> 8) & 0xFF
    frame[4] = py & 0xFF
    frame[5] = POS_TAIL
    uart.write(frame)


def position_delta_max(pos_a, pos_b):
    return max(abs(pos_a[0] - pos_b[0]), abs(pos_a[1] - pos_b[1]))


def should_send_position(current_pos, last_sent_pos):
    if last_sent_pos is None:
        return True

    delta = position_delta_max(current_pos, last_sent_pos)
    return delta > POS_SMALL_DEADBAND_PX


def read_uart_commands():
    data = uart.read() if uart.any() else None
    map_cmd_count = 0
    pos_cmd_count = 0

    if data:
        for value in data:
            if value == CMD_REQUEST_MAP:
                map_cmd_count += 1
            elif value == CMD_ENABLE_POS:
                pos_cmd_count += 1

    return map_cmd_count, pos_cmd_count


# ========================= 车体识别 =========================
def find_car_pose(img):
    blobs_blue = img.find_blobs(
        THRESH_CAR_BLUE,
        roi=MAZE_ROI,
        pixels_threshold=CAR_BLOB_MIN_PIXELS,
        area_threshold=CAR_BLOB_MIN_PIXELS,
        merge=True,
    )
    blobs_green = img.find_blobs(
        THRESH_CAR_GREEN,
        roi=MAZE_ROI,
        pixels_threshold=CAR_BLOB_MIN_PIXELS,
        area_threshold=CAR_BLOB_MIN_PIXELS,
        merge=True,
    )

    valid_blues = [blob for blob in blobs_blue if blob.pixels() < CAR_BLOB_MAX_PIXELS]
    valid_greens = [blob for blob in blobs_green if blob.pixels() < CAR_BLOB_MAX_PIXELS]

    best_distance = 9999.0
    best_result = None

    for blue in valid_blues:
        for green in valid_greens:
            dx = blue.cx() - green.cx()
            dy = blue.cy() - green.cy()
            distance = math.sqrt(dx * dx + dy * dy)

            if distance < CAR_PAIR_MAX_DISTANCE and distance < best_distance:
                center_x = int((blue.cx() + green.cx()) / 2)
                center_y = int((blue.cy() + green.cy()) / 2)

                map_pixel_x = max(0, min(ROI_W - 1, center_x - ROI_X))
                map_pixel_y = max(0, min(ROI_H - 1, center_y - ROI_Y))

                grid_col = int((center_x - GRID_START_X) / GRID_STEP_X)
                grid_row = int((center_y - GRID_START_Y) / GRID_STEP_Y)

                grid_row = max(0, min(ROWS - 1, grid_row))
                grid_col = max(0, min(COLS - 1, grid_col))

                best_distance = distance
                best_result = {
                    "center_x": center_x,
                    "center_y": center_y,
                    "map_pixel_x": map_pixel_x,
                    "map_pixel_y": map_pixel_y,
                    "grid_row": grid_row,
                    "grid_col": grid_col,
                    "blue_rect": blue.rect(),
                    "green_rect": green.rect(),
                }

    return best_result


def build_grid_map(img, car_pose):
    grid_map = [[UNKNOWN_MAP_CELL for _ in range(COLS)] for _ in range(ROWS)]

    for row in range(ROWS):
        for col in range(COLS):
            if car_pose and row == car_pose["grid_row"] and col == car_pose["grid_col"]:
                grid_map[row][col] = "@"
            else:
                grid_map[row][col] = get_grid_element_fast(img, row, col)

    return grid_map


def draw_car_debug(img, car_pose):
    if not car_pose:
        return

    img.draw_rectangle(car_pose["blue_rect"], color=(255, 0, 0), thickness=1)
    img.draw_rectangle(car_pose["green_rect"], color=(255, 0, 0), thickness=1)
    img.draw_cross(car_pose["center_x"], car_pose["center_y"], color=(255, 0, 0), size=5)


def draw_debug_overlay(img, grid_map, car_pose):
    # 调试绘制必须放在所有识别和串口发送之后，避免污染本帧识别结果。
    draw_maze_grid(img)

    if grid_map:
        draw_characters(img, grid_map)

    draw_car_debug(img, car_pose)


def print_grid_map(grid_map):
    if not grid_map:
        return

    for row in range(ROWS):
        print("".join(grid_map[row]))


def count_grid_symbol(grid_map, symbol):
    if not grid_map:
        return 0

    count = 0
    for row in range(ROWS):
        for col in range(COLS):
            if grid_map[row][col] == symbol:
                count += 1
    return count


def print_debug_info(grid_map, car_pose, map_cmd_total, pos_cmd_total):
    unknown_count = count_grid_symbol(grid_map, UNKNOWN_MAP_CELL)

    at_px_x = -1
    at_px_y = -1

    if car_pose:
        grid_col = car_pose["grid_col"]
        grid_row = car_pose["grid_row"]
        at_px_x = car_pose["map_pixel_x"]
        at_px_y = car_pose["map_pixel_y"]

        # ==== X 轴分段偏移 ====
        if grid_col < 4:
            at_px_x += 1
        elif grid_col < 8:
            at_px_x += 0
        elif grid_col < 12:
            at_px_x -= 0
        else:
            at_px_x -= 1

        # ==== Y 轴分段偏移 ====
        if grid_row < 2:        # 从上往下前4格 (行 0,1,2,3)
            pass                # 不做更改
        elif grid_row < 6:      # 往下4格 (行 4,5,6,7)
            at_px_y += 1
        elif grid_row < 9:      # 往下4格 (行 4,5,6,7)
            at_px_y += 2
        else:                   # 再往下4格 (行 8,9,10,11)
            at_px_y += 3

    print_grid_map(grid_map)
    print("%%:%d &:%d ?:%d @px:%d,%d" %
          (map_cmd_total, pos_cmd_total, unknown_count, at_px_x, at_px_y))


# ========================= 主循环 =========================
def main():
    sensor.reset()
    sensor.set_pixformat(sensor.RGB565)
    sensor.set_framesize(sensor.QVGA)
    sensor.skip_frames(time=2000)
    sensor.set_auto_gain(False)
    sensor.set_auto_whitebal(False)

    # 🔴 上电静默 — KEY4 后主板发送 '&' 才进入 SEND_POS
    current_state = CamState.IDLE
    last_pos_send_ms = 0
    last_sent_pos = None
    print_divider = 0
    map_cmd_total = 0
    pos_cmd_total = 0

    while True:
        map_cmd_count, pos_cmd_count = read_uart_commands()
        map_cmd_total += map_cmd_count
        pos_cmd_total += pos_cmd_count

        want_map = map_cmd_count > 0
        want_pos = pos_cmd_count > 0

        # 🔴 '%' 和 '&' 同级 — 哪个先到就切哪个模式
        if want_map:
            current_state = CamState.SEND_MAP
        elif want_pos:
            current_state = CamState.SEND_POS

        img = sensor.snapshot()
        frame_state = current_state
        car_pose = None
        grid_map = None

        if frame_state == CamState.SEND_MAP:
            car_pose = find_car_pose(img)
            grid_map = build_grid_map(img, car_pose)

            # 收到 '%' 后持续发送当前识别矩阵。
            # 未识别出的格子保留为 '?'，由主板从第三帧开始判断是否确认。
            send_map_frame(grid_map)

        elif frame_state == CamState.SEND_POS:
            car_pose = find_car_pose(img)
            now_ms = time.ticks_ms()
            if car_pose:
                if time.ticks_diff(now_ms, last_pos_send_ms) >= POS_SEND_INTERVAL_MS:

                    # ==== X/Y 轴坐标分段偏移逻辑 ====
                    grid_col = car_pose["grid_col"]
                    grid_row = car_pose["grid_row"]

                    adjusted_x = car_pose["map_pixel_x"]
                    adjusted_y = car_pose["map_pixel_y"]

                    # X 轴偏移
                    if grid_col < 4:
                        adjusted_x += 1
                    elif grid_col < 8:
                        adjusted_x += 0
                    elif grid_col < 12:
                        adjusted_x -= 0
                    else:
                        adjusted_x -= 1

                    # Y 轴偏移
                    if grid_row < 2:        # 从上往下前4格 (行 0,1,2,3)
                        pass                # 不做更改
                    elif grid_row < 6:      # 往下4格 (行 4,5,6,7)
                        adjusted_y += 1
                    elif grid_row < 9:      # 往下4格 (行 4,5,6,7)
                        adjusted_y += 2
                    else:                   # 再往下4格 (行 8,9,10,11)
                        adjusted_y += 3

                    current_pos = (adjusted_x, adjusted_y)
                    # ====================================

                    if should_send_position(current_pos, last_sent_pos):
                        send_position_frame(current_pos[0], current_pos[1])
                        last_sent_pos = current_pos
                        last_pos_send_ms = now_ms
        else:
            # IDLE — 上电静默, sensor.snapshot() 保持管线运行, 不做识别/不发帧/不打印
            pass

        # debug — IDLE 下全部跳过
        if DEBUG_DRAW_ENABLE and frame_state != CamState.IDLE \
                and (frame_state != CamState.SEND_POS or DEBUG_DRAW_IN_POS):
            draw_debug_overlay(img, grid_map, car_pose)

        if DEBUG_PRINT_ENABLE and frame_state != CamState.IDLE \
                and (frame_state != CamState.SEND_POS or DEBUG_PRINT_IN_POS):
            print_divider += 1
            if print_divider >= 10:
                print_divider = 0
                print_debug_info(grid_map, car_pose, map_cmd_total, pos_cmd_total)


if __name__ == "__main__":
    main()
