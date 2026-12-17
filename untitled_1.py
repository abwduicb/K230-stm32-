import time, os, sys
from machine import UART, FPIOA
from media.sensor import *
from media.display import *
from media.media import *

# ================= UART1 初始化 =================
fpioa = FPIOA()
fpioa.set_function(40, FPIOA.UART1_TXD)
fpioa.set_function(41, FPIOA.UART1_RXD)

uart1 = UART(
    UART.UART1,
    baudrate=115200,
    bits=UART.EIGHTBITS,
    parity=UART.PARITY_NONE,
    stop=UART.STOPBITS_ONE
)

# ================= 红色 LAB 阈值 =================
red_threshold = (0, 100, -83, 35, -28, 98)

try:
    # ================= 摄像头 =================
    sensor = Sensor(width=1280, height=960)
    sensor.reset()
    sensor.set_framesize(Sensor.QVGA)     # 320x240（识别更快）
    sensor.set_pixformat(Sensor.RGB565)

    # ================= 显示 =================
    Display.init(Display.ST7701, width=640, height=480, fps=60, to_ide=True)
    MediaManager.init()
    sensor.run()

    while True:
        os.exitpoint()

        img = sensor.snapshot()
        box_size = 50 # 方框大小
        start_x = (sensor.width() - box_size) // 2
        start_y = (sensor.height() - box_size) // 2

        # 在图像中心画一个绿色方框
        img.draw_rectangle(start_x, start_y, box_size, box_size, color=(0, 255, 0), thickness=2)


        # ===== 找红色区域 =====
        blobs = img.find_blobs([red_threshold], pixels_threshold=200, area_threshold=200, merge=True)

        for blob in blobs:
            roi = blob.rect()  # 获取色块的ROI

            # 在该ROI内检测圆形
            circles = img.find_circles(
                roi=roi,
                threshold=1800,
                x_margin=5,
                y_margin=5,
                r_margin=5,
                r_min=8,
                r_max=80,
                r_step=2
            )

            for c in circles:
                # 取圆心
                x = c.x()
                y = c.y()

                # ===== 画圆 =====
                img.draw_circle(x, y, c.r(), color=(255, 0, 0), thickness=2)
                img.draw_cross(x, y, color=(0, 255, 0), size=10)

                # ===== 坐标格式化（XXXYYY）=====
                x_str = "{:03d}".format(x)
                y_str = "{:03d}".format(y)
                send_str = x_str + y_str + "\r\n"

                # ===== UART1 发送 =====
                uart1.write(send_str)

                print(send_str)

        Display.show_image(
            img,
            x=(640 - sensor.width()) // 2,
            y=(480 - sensor.height()) // 2
        )

except KeyboardInterrupt as e:
    print("User stop:", e)

except BaseException as e:
    print("Exception:", e)

finally:
    if isinstance(sensor, Sensor):
        sensor.stop()
    Display.deinit()
    os.exitpoint(os.EXITPOINT_ENABLE_SLEEP)
    time.sleep_ms(100)
    MediaManager.deinit()
