"""监听 STM32 经 PA9 打印的脉宽数据（COM6 115200）：0=无信号，其余=高电平宽度 us
用法: python tools/monitor.py
"""
import time
import serial

s = serial.Serial("COM6", 115200, timeout=1)
t0 = time.time()
while True:
    line = s.readline().strip()
    if line:
        print(f"{time.time() - t0:6.2f}s  {line.decode(errors='replace')}", flush=True)
