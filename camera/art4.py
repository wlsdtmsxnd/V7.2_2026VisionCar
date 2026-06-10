import sensor, image, time, tf
from machine import UART
from pyb import LED

# ==========================================
# 1. 初始化摄像头 (保持你的原有配置)
# ==========================================
sensor.reset()
sensor.set_pixformat(sensor.RGB565)
sensor.set_framesize(sensor.QVGA)
#sensor.skip_frames(time=2000)
sensor.set_auto_gain(False)
sensor.set_brightness(1000)
#sensor.set_auto_whitebal(True)
#sensor.set_auto_exposure(False, exposure_us=500)


# ==========================================
# 2. 加载 第一级模型 (识别人物/数字)
# ==========================================
model_1_path = "first_identify.tflite" # 【请替换为你的第一个模型路径】
try:
    net_1 = tf.load(model_1_path, load_to_fb=True)
except Exception as e:
    print("模型1加载错误:", e)

label_1_path = "/sd/first_label.txt"                # 【请替换为你的第一个标签路径】
try:
    with open(label_1_path) as f:
        labels_1 = [line.rstrip() for line in f]
except Exception as e:
    print("标签1读取错误:", e)
    labels_1 = []


# ==========================================
# 3. 加载 第二级模型 (数字具体分类)
# ==========================================
model_2_path = "2026.6.2_5.tflite" # 【请替换为你的第二个模型路径】
try:
    net_2 = tf.load(model_2_path, load_to_fb=True)
except Exception as e:
    print("模型2加载错误:", e)

label_2_path = "/sd/2026.5.30_4.txt"                 # 【请替换为你的第二个标签路径】
try:
    with open(label_2_path) as f:
        labels_2 = [line.rstrip() for line in f]
except Exception as e:
    print("标签2读取错误:", e)
    labels_2 = []


# 定义置信度阈值
CONFIDENCE_THRESHOLD_1 = 0.80  # 模型1的阈值
CONFIDENCE_THRESHOLD_2 = 0.80  # 模型2的阈值

uart = UART(12, baudrate=115200, parity=None, stop=1)

# 定义你标签文件中代表“数字”的字符串名称
# （必须和 labels_1.txt 里的文本一模一样）
TARGET_LABEL_NUMBER = "20"

# 🔴🔴🔴 发送函数: 只发 $数字! 格式 (0~19) 🔴🔴🔴
def uart4_send_number(label):
    try:
        num = int(label)
    except:
        return

    if 0 <= num <= 19:
        uart.write("${}!".format(num))

clock = time.clock()

# ==========================================
# 4. 主循环
# ==========================================
while True:
    clock.tick()
    img = sensor.snapshot()

    # 运行第一级模型识别
    # 使用滑动窗口搜索图像
    for obj in tf.classify(net_1, img, min_scale=1.0, scale_mul=0.9, x_overlap=0.2, y_overlap=0.2):

        # 对模型1的输出结果按置信度排序
        sorted_list_1 = sorted(zip(labels_1, obj.output()), key=lambda x: x[1], reverse=True)
        first_label_1 = sorted_list_1[0][0]
        first_confidence_1 = sorted_list_1[0][1]

        # 如果模型1的置信度达标
        if first_confidence_1 > CONFIDENCE_THRESHOLD_1:
            if first_label_1 != TARGET_LABEL_NUMBER:
                print("发现目标: {}, 置信度: {:.2f}%".format(first_label_1, first_confidence_1 * 100))
                # 🔴 一级模型非数字标签 → 不发送串口 (仅调试打印)
            else:

                # 运行第二级模型识别
                for obj_2 in tf.classify(net_2, img):

                    # 对模型2的输出结果排序
                    sorted_list_2 = sorted(zip(labels_2, obj_2.output()), key=lambda x: x[1], reverse=True)
                    first_label_2 = sorted_list_2[0][0]
                    first_confidence_2 = sorted_list_2[0][1]

                    if first_confidence_2 > CONFIDENCE_THRESHOLD_2:
                        print("数字: {}, 置信度: {:.2f}%".format(first_label_2, first_confidence_2 * 100))

                        # 🔴 仅发送最终数字分类结果 (0~19)
                        uart4_send_number(first_label_2)

    # print("FPS: ", clock.fps()) # 调试时可以取消注释查看帧率
