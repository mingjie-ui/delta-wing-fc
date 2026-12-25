"""电脑端油门测试：串口发送油门值 -100~100 并打印 STM32 回显
用法示例: python tools/throttle.py --hold 2 -100 0 20 -100
"""
import argparse
import time
import serial

ap = argparse.ArgumentParser()
ap.add_argument("values", nargs="+", type=int, help="油门值 -100~100")
ap.add_argument("--port", default="COM6")
ap.add_argument("--hold", type=float, default=1.0, help="每个值保持秒数")
a = ap.parse_args()

with serial.Serial(a.port, 115200, timeout=2) as s:
    for v in a.values:
        s.write(f"{v}\n".encode())
        print("发送:", v, "回显:", s.readline().decode().strip())
        time.sleep(a.hold)
