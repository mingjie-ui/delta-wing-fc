# firmware

STM32F103C8T6 裸机固件源码。

- `main.c`：时钟、TIM3 PWM 输出、USART1 iBUS 解码油门、软件 I2C 读 MPU6050、PA9 调试打印
- `startup.c`：中断向量表与复位入口
- `f103.ld`：链接脚本（64K Flash / 20K RAM）
- `build.sh`：编译脚本，产物在 `build/`（烧录后删除）
