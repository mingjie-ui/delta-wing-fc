# AI 说明文档（仅 AI 使用，人看 README.md 和各文件夹 README.md）

## 工作规矩（用户 2026-12-25 定）
1. 最短代码、最简单逻辑。
2. 没用户明确指示，不写防御性代码。
3. 不随意新建文件。
4. 编译产物用完就删，工作区保持干净。
5. 每次创建函数：README 标注用途和引用链；代码定义处注释中文用途名。
6. 每个文件夹一个 README.md 说明内容，每次写完更新。
7. 给人看的是 README.md / 文件夹 README.md；本文件是全工作区唯一给 AI 看的文档，需含对话上下文。

## 对话上下文
- 2026-12-25：用户定下上述规矩。
- 2026-12-25：用户要求给 STM32 写串口油门驱动并烧录测试。硬件：A2212 电机、ESC、UBEC、FS-IA6B 接收机+遥控（暂未用）；USB-TTL(CH340, COM6) TX→PA10, RX→PA9，共地；PB0→ESC 信号；油门 -100 空油 ~ 100 满油。
- 用户确认：芯片 STM32F103C8T6；烧录方式串口 ISP（BOOT0 拉高+复位）。
- 环境：arm-none-eabi-gcc 14.2；无 ST-Link；Python 3.12 已装 pyserial、stm32loader（pip 安装）；工作区原为空。
- 已实现：firmware/{main.c,startup.c,f103.ld,build.sh}、tools/throttle.py、各 README.md。固件 64MHz HSI→PLL，TIM3_CH3 50Hz PWM（PSC=63, ARR=19999），USART1 115200，协议 ASCII 油门行 + 回显。
- 踩坑：STM32F1 串口 TX(PA9) 必须配置成复用推挽输出（uart_init 中打开 GPIOA 时钟并设 GPIOA_CRH 的 PA9 为 0xB），否则只收不发。
- 烧录命令：`python -m stm32loader -p COM6 -b 115200 -e -w -v firmware/build/fw.bin`（需 BOOT0→3.3V 并复位）。
- 已烧录修复后的固件（500 字节），验证 -100 与 10 油门回显正确；firmware/build/ 已删除。
- 测试结果：用户确认发 10 时电机转动，-100 停止，驱动工作正常。
- 后续：用户把 FS-IA6B 信号线串 1kΩ 接到 PA10。先按舵机 PWM 用 TIM1_CH3 输入捕获测，测到边沿间隔是 8.68us 整数倍，判断是 115200 串口数据（iBUS），不是舵机 PWM。已重写 main.c 为 iBUS 版：USART1 RX 115200 解 32 字节帧（头 0x20 0x40、校验 0xFFFF-前30字节、CH3=b[6]|b[7]<<8），映射到 TIM3_CH3；PA9 调试打印油门值；tools/monitor.py 监听。
- 实测：无信号 0；遥控开机空油 1016；推杆 1068/1174/1219 跟随。空油 1016 时电机缓转不稳（ESC 最低点 1000），加死区 <1030 → 1000 后用户确认油门正常。
- 当前固件 = 油门正常版（带 PA9 调试打印）；firmware/build/ 已删；README 已记录接线。
- 新接线（待写驱动）：MPU6050 GY-521：VCC→3.3V、GND→GND、SCL→PB6、SDA→PB7、AD0 不接（地址 0x68）、INT/XDA/XCL 不接。
- 用户要求：每完成一个模块更新一次 README 接线记录，最终要画 PCB；USB-TTL 接线不写进 README 接线记录（仅开发调试用）。
- 2026-12-25 螺仪：main.c 增加软件 I2C（PB6=SCL/PB7=SDA 开漏，dly≈1~2us）+ mpu_init/mpu_write/mpu_read（0x68，唤醒 0x6B=0，DLPF 0x1A=0x03，陀螺 ±2000dps 0x1B=0x18，加计 ±2g 0x1C=0）。主循环：ibus_read → 死区 → TIM3_CCR3 → mpu_read(0x3B,14) → PA9 打印 ax,ay,az,gx,gy,gz（跳过 temp）；上电打印一次 ID(WHO_AM_I 0x75)。
- 实测：数据正常，az≈16500~16900(≈1g)，转动模块六轴明显变化；遥控不开时 ibus_read 超时使循环约 12Hz（正常开遥控应更快）。MPU6050 读取验证通过；未看到 ID 打印行（监听接上太晚）。
- 2026-12-25 姿态+节拍：startup.c 向量表改为含 [53]=USART1_IRQHandler；main.c：USART1 RXNE 中断逐字节解 iBUS（rc_th/rc_cnt），SysTick 10ms 轮询固定 100Hz 主循环，50ms 无新帧回 1000us，空油死区 <1030→1000；MPU 互补滤波 α=0.98、dt=0.01、陀螺 /16.4、atan2f/sqrtf（libm + __errno 占位，build.sh 加 -lm），10Hz 打印 roll,pitch（一位小数）。固件 4816 字节，已烧录；平放实测 roll≈3.0°, pitch≈0~3°，数值稳定、正常。
- 实测倾斜模块：pitch 0→45°→-23°→20°、roll ±10° 跟随变化，姿态解算验证通过。用户说明模块尚未装机，前后左右/上下轴未定，安装后再确定轴向映射与符号。
- 2026-12-25 新接线（用户告知）：左右舵机（三角翼）：左舵机信号→PA6(TIM3_CH1)，右舵机信号→PA7(TIM3_CH2)，UBEC 5V 供电共地。遥控通道：CH1 左右侧翻（左-100，右+100）；CH2 俯仰（抬头-100，低头+100）；CH3 油门（-100~+100）。iBUS 中 CH1=b[2..3]、CH2=b[4..5]、CH3=b[6..7]，原始 1000~2000us，换算 -100~100 即 (raw-1500)/5。
- 注意：TIM3 四通道都在同一 50Hz(ARR=19999,PSC=63)，可用 CH1/CH2(PA6/PA7) 输出舵机、CH3(PB0) 输出电调。舵机混控公式待定（左右 = 俯仰 ± 侧翻），需实测舵机安装方向定符号。
- 2026-12-25 舵机混控：pwm_init 加 PA6/PA7(TIM3_CH1/CH2)，ISR 存 rc_ch1/rc_ch2/rc_th；左=clamp(pitch+roll)、右=clamp(pitch-roll)，左舵机取反 `1500-l*5`（用户反馈左舵机方向反），右 `1500+r*5`；丢信号舵机回中；打印改为 attRoll,attPitch,rcRoll,rcPitch,l,r,th。
- 现象排查：空油转右摇杆电机转。实测打印 转杆时 th=1000 不变、CH1/CH2 大幅变化（右摇杆=CH1+CH2），用户认为任何通道高频变化都会驱动电机。已按用户要求按软件问题处理：把电调 PWM 从 PB0(TIM3_CH3) 挪到 PA0(TIM2_CH1) 独立定时器，PA6/PA7 改 2MHz 输出，删除 PB0 输出。需用户把电调信号线改接到 PA0 后验证。用户说接线绝对没错。
- 2026-12-25 后续：诊断固件（舵机固定1500、油门固定1000）下用户转摇杆电机仍抖 → 用户拒绝再查线，要求按软件处理。发现真 bug：挪 PA0 时 pwm_init 去掉了 GPIOB 时钟使能，导致 PB6/PB7 I2C 失效、姿态读数为 0.0（已修，改回 pwm_init 打开 GPIOA+GPIOB 时钟）。又因 PA0 与 PA6/PA7 在同一侧排针相邻，电调改到 PB8(TIM4_CH3 独立定时器、另一侧排针)，恢复舵机混控；舵机引脚 PA6/PA7 为 2MHz 输出。已烧录 PB8 版（5092 字节），build/ 已删。
- 用户最终决定：空油转摇杆电机轻微跟转的问题不再追查（转速不快），接受现状并记录接线。当前有效固件 = PB8(TIM4_CH3) 电调 + PA6/PA7(TIM3_CH1/CH2) 舵机混控 + PA10 iBUS + PB6/PB7 MPU6050 + PA9 调试。README 已记录模块1/2/3 接线与已知问题。
- 2026-12-25 正式飞控程序（姿态角控制）：主循环先读 MPU 更新互补滤波姿态，再从 CH1/CH2 取目标角（满偏 100→±60°，宏 TGT_MAX），PD 控制 `cmd=KP*(tgt-att)-KD*gyro_rate`（KP=2.0，KD=0.1，宏在 main.c 顶部），滚转+俯仰混控到左右舵机（左取反），油门仍 CH3→TIM4_CCR3；丢信号油门 1000、目标角 0（自稳）。打印改为 attRoll,attPitch,tgtRoll,tgtPitch,l,r,th。固件 5204 字节已烧录；用户地面测试通过（倾模块舵机补偿方向正确、推杆目标角响应正常），build/ 已删，README 已记录模块 4 验证通过。下一步待定（装机调参/试飞等）。
- 烧录提醒：每次烧录需 USB-TTL TX→PA10、RX→PA9、GND，BOOT0→3.3V 按复位；烧完 BOOT0→GND、拔 USB-TTL TX、复位运行。
