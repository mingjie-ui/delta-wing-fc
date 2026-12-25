# 飞控项目

基于 STM32F103C8T6 的飞控。已完成模块：遥控油门驱动、MPU6050 姿态解算、左右舵机混控、姿态闭环控制（三角翼）。
每完成一个模块更新一次接线记录，最终用于画 PCB。

## 接线记录

### 模块 1：遥控油门驱动（已验证，2026-12-25）

| 模块引脚 | STM32 引脚 | 说明 |
|---|---|---|
| FS-IA6B iBUS 引脚（串 1kΩ 电阻） | PA10 | USART1_RX，115200 iBUS，32 字节帧 |
| ESC 信号线 | PB8 | TIM4_CH3，50Hz PWM，1000~2000us（与舵机不同定时器、板子另一侧排针） |
| BOOT0 跳线 | 3.3V 烧录 / GND 运行 | 切 3.3V 后按复位进 ISP |
| 接收机 VCC/GND | 5V / GND（UBEC 供电） | 接收机供电 |

### 模块 2：MPU6050 (GY-521)（已验证，2026-12-25）

| MPU6050 | STM32 | 说明 |
|---|---|---|
| VCC | 3.3V | GY-521 自带 I2C 上拉 |
| GND | GND | |
| SCL | PB6 | 软件 I2C SCL |
| SDA | PB7 | 软件 I2C SDA |
| AD0 | 不接 | 内部下拉，地址 0x68 |
| INT | 不接 | |
| XDA/XCL | 不接 | |

### 模块 3：左右舵机（三角翼，已验证，2026-12-25）

| 舵机 | STM32 引脚 | 说明 |
|---|---|---|
| 左舵机信号线 | PA6 | TIM3_CH1，50Hz PWM |
| 右舵机信号线 | PA7 | TIM3_CH2，50Hz PWM |
| 舵机 VCC/GND | UBEC 5V / GND | 共地 |

### 模块 4：姿态闭环控制（已验证，2026-12-25）

无新增引脚（使用模块 1/2/3）：遥控 CH1/CH2 设目标姿态角（满偏 ±60°），MPU6050 提供实时姿态，PD 控制 + 副翼混控输出到左右舵机。地面测试：摇杆中立倾斜模块舵机反向补偿正常，推杆目标角响应正常。

## 遥控通道定义（FS-i6 / FS-IA6B iBUS）

| 通道 | 功能 | 方向约定 |
|---|---|---|
| CH1 | 左右侧翻 | 左侧翻滚 -100（最小），右侧翻滚 +100（最大） |
| CH2 | 俯仰 | 抬头 -100（最小），低头 +100（最大） |
| CH3 | 油门 | 空油 -100（最小），满油 +100（最大） |

## 逻辑

USART1 接收中断逐字节解 iBUS 帧（帧头 0x20 0x40，校验和 0xFFFF-前30字节和），取 CH1/CH2/CH3（接收机输出 1000~2000）存 `rc_ch1/rc_ch2/rc_th`，并计帧数 `rc_cnt`。
主循环由 SysTick 固定 100Hz（10ms）节拍驱动：
- 通道换算：`rc_roll=(CH1-1500)/5`、`rc_pitch=(CH2-1500)/5`，范围 -100~100（CH1 左负右正，CH2 抬头负低头正）
- 油门：50ms 没有新帧判丢信号输出 1000us；低于 1030 钳到 1000（空油死区）；写 PB8 的 TIM4_CH3 输出 50Hz PWM
- 目标姿态：`tgt_roll = rc_roll × 0.6`、`tgt_pitch = rc_pitch × 0.6`，摇杆满偏对应 ±60°（下拉到底 CH2=-100 → 抬头 -60°）
- 姿态：每 10ms 读 MPU6050 六轴；加速度算 `roll=atan2(ay,az)`、`pitch=atan2(-ax,√(ay²+az²))`，与陀螺仪积分（±2000dps，16.4 LSB/°/s）做互补滤波（α=0.98，dt=0.01s）
- 姿态控制（PD）：`roll_cmd = KP×(tgt_roll - att_roll) - KD×gx`、`pitch_cmd = KP×(tgt_pitch - att_pitch) - KD×gy`，KP=2.0，KD=0.1（常量在 main.c 顶部）
- 舵机混控：`左 = clamp(pitch_cmd + roll_cmd)`、`右 = clamp(pitch_cmd - roll_cmd)`；PA6 左舵机取反输出 `1500 - 左×5`，PA7 右舵机 `1500 + 右×5`（TIM3_CH1/CH2，50Hz）；丢信号时油门 1000us、目标角 0°（自稳回平）
- 打印：10Hz 通过 PA9 输出 `attRoll,attPitch,tgtRoll,tgtPitch,左混控,右混控,th`
- 遥控器实际表现：右摇杆是 CH1+CH2（侧翻+俯仰），另一根摇杆是 CH3 油门
- 已知问题：空油时转摇杆电机会轻微跟转（把电调从 PB0 挪到 PA0、再挪到 PB8 独立定时器，以及冻结舵机输出验证后仍存在，暂未解决，转速不快先接受）

## 使用步骤

1. 编译：`sh firmware/build.sh`（生成 `firmware/build/fw.bin`）
2. 烧录：USB-TTL TX→PA10、RX→PA9、GND；BOOT0 接 3.3V 按复位；
   `python -m stm32loader -p COM6 -b 115200 -e -w -v firmware/build/fw.bin`
3. 烧录后 BOOT0 接回 GND、拔掉 USB-TTL 的 TX 线、按复位（先拆螺旋桨）
4. 遥控器开机测试；监听调试打印：`python tools/monitor.py`
5. 删掉 `firmware/build/`

## 函数说明

| 函数 | 文件 | 用途 | 引用链 |
|---|---|---|---|
| Reset_Handler | firmware/startup.c | 复位入口，初始化内存后进 main | 硬件复位 → Reset_Handler → main |
| Default_Handler | firmware/startup.c | 未用中断的兜底死循环 | 中断向量表 → Default_Handler |
| clock_init | firmware/main.c | 系统时钟 64MHz（HSI→PLL） | Reset_Handler → main → clock_init |
| pwm_init | firmware/main.c | PB8(TIM4_CH3) 电调 PWM，PA6/PA7(TIM3_CH1/CH2) 舵机 PWM，均 50Hz | Reset_Handler → main → pwm_init |
| uart_init | firmware/main.c | USART1 115200，PA9 复用推挽，RX 中断+NVIC | Reset_Handler → main → uart_init |
| USART1_IRQHandler | firmware/main.c | 串口接收中断，逐字节解 iBUS 帧更新 rc_ch1/rc_ch2/rc_th/rc_cnt | 硬件 USART1 中断 → USART1_IRQHandler |
| dbg_putc | firmware/main.c | 调试串口发一个字符 | dbg_uint/dbg_f1 → dbg_putc |
| dbg_uint | firmware/main.c | 调试串口打印无符号整数 | dbg_int/dbg_f1 → dbg_uint → dbg_putc |
| dbg_int | firmware/main.c | 调试串口打印有符号整数 | main → dbg_int → dbg_putc |
| dbg_f1 | firmware/main.c | 调试串口打印一位小数 | main → dbg_f1 → dbg_uint/dbg_putc |
| clamp | firmware/main.c | 混控结果限幅到 -100~100 | main → clamp |
| __errno | firmware/main.c | newlib 数学库 errno 占位 | sqrtf/atan2f → __errno |
| dly | firmware/main.c | 软件 I2C 短延时 | i2c_* → dly |
| i2c_init | firmware/main.c | PB6/PB7 开漏输出初始化 | Reset_Handler → main → i2c_init |
| i2c_start | firmware/main.c | I2C 起始信号 | mpu_write/mpu_read → i2c_start |
| i2c_stop | firmware/main.c | I2C 停止信号 | mpu_write/mpu_read → i2c_stop |
| i2c_write | firmware/main.c | I2C 写一个字节 | mpu_write/mpu_read → i2c_write |
| i2c_read | firmware/main.c | I2C 读一个字节 | mpu_read → i2c_read |
| mpu_write | firmware/main.c | 写 MPU6050 寄存器 | mpu_init → mpu_write |
| mpu_read | firmware/main.c | 连续读 MPU6050 寄存器 | mpu_init/main → mpu_read |
| mpu_init | firmware/main.c | MPU6050 唤醒、DLPF 44Hz、±2000dps、±2g | Reset_Handler → main → mpu_init |
| tick_init | firmware/main.c | SysTick 10ms 节拍初始化 | Reset_Handler → main → tick_init |
| tick_wait | firmware/main.c | 等待下一个 10ms 节拍 | main → tick_wait |
| main | firmware/main.c | 100Hz 主循环：油门+舵机混控 + 姿态互补滤波 + 10Hz 打印 | Reset_Handler → main |
