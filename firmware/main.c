/* STM32F103C8T6 遥控油门 + 舵机混控 + MPU6050 姿态解算
 * PA10(USART1_RX) 中断收 FS-IA6B iBUS 取 CH1/CH2/CH3
 * PB8(TIM4_CH3) 输出电调 50Hz PWM，PA6/PA7(TIM3_CH1/CH2) 输出左右舵机 50Hz PWM
 * PB6/PB7 软件 I2C 读 MPU6050(0x68)，固定 100Hz 互补滤波算 roll/pitch，PA9 调试打印
 */
#include <stdint.h>
#include <math.h>

#define REG(a) (*(volatile uint32_t *)(a))
#define RCC_CR      REG(0x40021000)
#define RCC_CFGR    REG(0x40021004)
#define RCC_APB2ENR REG(0x40021018)
#define RCC_APB1ENR REG(0x4002101C)
#define FLASH_ACR   REG(0x40022000)
#define GPIOA_CRL   REG(0x40010800)
#define GPIOA_CRH   REG(0x40010804)
#define GPIOB_CRL   REG(0x40010C00)
#define GPIOB_CRH   REG(0x40010C04)
#define GPIOB_IDR   REG(0x40010C08)
#define GPIOB_ODR   REG(0x40010C0C)
#define TIM3_CR1    REG(0x40000400)
#define TIM3_EGR    REG(0x40000414)
#define TIM3_CCMR1  REG(0x40000418)
#define TIM3_CCER   REG(0x40000420)
#define TIM3_PSC    REG(0x40000428)
#define TIM3_ARR    REG(0x4000042C)
#define TIM3_CCR1   REG(0x40000434)
#define TIM3_CCR2   REG(0x40000438)
#define TIM4_CR1    REG(0x40000800)
#define TIM4_EGR    REG(0x40000814)
#define TIM4_CCMR2  REG(0x4000081C)
#define TIM4_CCER   REG(0x40000820)
#define TIM4_PSC    REG(0x40000828)
#define TIM4_ARR    REG(0x4000082C)
#define TIM4_CCR3   REG(0x4000083C)
#define USART1_SR   REG(0x40013800)
#define USART1_DR   REG(0x40013804)
#define USART1_BRR  REG(0x40013808)
#define USART1_CR1  REG(0x4001380C)
#define NVIC_ISER1  REG(0xE000E104)
#define SYST_CSR    REG(0xE000E010)
#define SYST_LOAD   REG(0xE000E014)
#define SYST_VAL    REG(0xE000E018)

volatile uint32_t rc_th;                               /* 中断里更新的 CH3 油门值 */
volatile uint32_t rc_ch1, rc_ch2;                      /* CH1 侧翻、CH2 俯仰原始值 */
volatile uint32_t rc_cnt;                              /* 收到有效 iBUS 帧计数 */

#define TGT_MAX 60.0f                                  /* 摇杆满偏对应的目标姿态角(度) */
#define KP 2.0f                                        /* 角度误差 P 增益 */
#define KD 0.1f                                        /* 角速度 D 增益 */

/* newlib 数学库需要的 errno 占位 */
int *__errno(void) { static int e; return &e; }

/* 系统时钟初始化：HSI 8MHz → PLL x16 = 64MHz，APB1 2 分频，定时器时钟 64MHz */
static void clock_init(void)
{
    FLASH_ACR = 0x12;                                  /* 预取使能 + 等待周期 2 */
    RCC_CFGR = (14 << 18) | (4 << 8);                  /* PLLMUL=x16(HSI/2)，APB1=HCLK/2 */
    RCC_CR |= 1 << 24;                                 /* 打开 PLL */
    while (!(RCC_CR & (1 << 25)));
    RCC_CFGR |= 2;                                     /* 系统时钟切到 PLL */
    while ((RCC_CFGR & 0xC) != 0x8);
}

/* PWM 输出初始化：PB8(TIM4_CH3) 电调 50Hz 初始 1000us；PA6/PA7(TIM3_CH1/CH2) 舵机 50Hz 初始 1500us */
static void pwm_init(void)
{
    RCC_APB2ENR |= (1 << 2) | (1 << 3);                /* 打开 GPIOA、GPIOB 时钟（GPIOB 也给 I2C 用） */
    RCC_APB1ENR |= (1 << 2) | (1 << 1);                /* 打开 TIM4、TIM3 时钟 */
    GPIOA_CRL = (GPIOA_CRL & ~0xFF000000) | 0xAA000000;/* PA6/PA7：复用推挽 2MHz（减小干扰） */
    GPIOB_CRH = (GPIOB_CRH & ~0xF) | 0xB;              /* PB8：复用推挽 50MHz */
    TIM4_PSC = 63;                                     /* 64MHz/64 = 1MHz，1us 分辨率 */
    TIM4_ARR = 19999;                                  /* 1MHz/20000 = 50Hz */
    TIM4_EGR = 1;                                      /* 产生更新事件，装载 ARR */
    TIM4_CCMR2 = (6 << 4) | (1 << 3);                  /* CH3 PWM 模式1 + 预装载 */
    TIM4_CCER = 1 << 8;                                /* 使能 CH3 输出 */
    TIM4_CCR3 = 1000;                                  /* 最小油门 1000us */
    TIM4_CR1 = 1;                                      /* 启动 TIM4 */
    TIM3_PSC = 63;                                     /* 64MHz/64 = 1MHz */
    TIM3_ARR = 19999;                                  /* 1MHz/20000 = 50Hz */
    TIM3_EGR = 1;                                      /* 产生更新事件，装载 ARR */
    TIM3_CCMR1 = (6 << 12) | (1 << 11) | (6 << 4) | (1 << 3); /* CH1/CH2 PWM 模式1 + 预装载 */
    TIM3_CCER = (1 << 4) | 1;                          /* 使能 CH1/CH2 输出 */
    TIM3_CCR1 = 1500;                                  /* 左舵机中位 */
    TIM3_CCR2 = 1500;                                  /* 右舵机中位 */
    TIM3_CR1 = 1;                                      /* 启动 TIM3 */
}

/* 串口初始化：PA9 调试 TX 复用推挽，USART1 115200，RX 中断使能 */
static void uart_init(void)
{
    RCC_APB2ENR |= (1 << 2) | (1 << 14);               /* GPIOA、USART1 时钟 */
    GPIOA_CRH = (GPIOA_CRH & ~(0xF << 4)) | (0xB << 4);/* PA9：复用推挽 50MHz */
    USART1_BRR = 0x22C;                                /* 64MHz/(16*115200) */
    USART1_CR1 = (1 << 13) | (1 << 5) | (1 << 3) | (1 << 2); /* UE | RXNEIE | TE | RE */
    NVIC_ISER1 = 1 << 5;                               /* 使能 IRQ37 USART1 */
}

/* 调试打印一个字符 */
static void dbg_putc(char c)
{
    while (!(USART1_SR & (1 << 7)));
    USART1_DR = c;
}

/* 调试打印一个无符号整数 */
static void dbg_uint(uint32_t v)
{
    char b[10];
    int i = 0;
    do { b[i++] = '0' + v % 10; v /= 10; } while (v);
    while (i--) dbg_putc(b[i]);
}

/* 调试打印一个有符号整数 */
static void dbg_int(int v)
{
    if (v < 0) { dbg_putc('-'); v = -v; }
    dbg_uint(v);
}

/* 调试打印一个带一位小数的数 */
static void dbg_f1(float f)
{
    int v = (int)(f * 10);
    if (v < 0) { dbg_putc('-'); v = -v; }
    dbg_uint(v / 10); dbg_putc('.'); dbg_uint(v % 10);
}

/* 限幅到 -100~100 */
static int clamp(int v)
{
    if (v < -100) return -100;
    if (v > 100) return 100;
    return v;
}

/* USART1 接收中断：逐字节解 iBUS 帧，取 CH3 油门存到 rc_th */
void USART1_IRQHandler(void)
{
    static uint8_t b[32];
    static int n = -1;
    uint32_t sr = USART1_SR;                           /* 先读 SR 再读 DR，清 RXNE/ORE */
    uint8_t c = USART1_DR;
    (void)sr;
    if (n < 0) {
        if (c == 0x20) { b[0] = c; n = 1; }
    } else if (n == 1) {
        if (c == 0x40) { b[1] = c; n = 2; }
        else if (c != 0x20) n = -1;
    } else {
        b[n++] = c;
        if (n == 32) {
            uint16_t sum = 0xFFFF;
            for (int i = 0; i < 30; i++) sum -= b[i];
            if (sum == (uint16_t)(b[30] | (b[31] << 8))) {
                rc_ch1 = b[2] | (b[3] << 8);
                rc_ch2 = b[4] | (b[5] << 8);
                rc_th = b[6] | (b[7] << 8);
                rc_cnt++;
            }
            n = -1;
        }
    }
}

/* 软件 I2C 延时（约 1~2us，SCL 约 200~300kHz） */
static void dly(void)
{
    for (volatile int i = 0; i < 20; i++);
}

/* 软件 I2C 初始化：PB6=SCL、PB7=SDA 开漏输出，总线释放为高 */
static void i2c_init(void)
{
    GPIOB_CRL = (GPIOB_CRL & ~0xFF000000) | 0x77000000;/* PB6/PB7：开漏输出 50MHz */
    GPIOB_ODR |= (1 << 6) | (1 << 7);
}

/* 软件 I2C 起始信号 */
static void i2c_start(void)
{
    GPIOB_ODR |= 1 << 7; dly();
    GPIOB_ODR |= 1 << 6; dly();
    GPIOB_ODR &= ~(1 << 7); dly();
    GPIOB_ODR &= ~(1 << 6); dly();
}

/* 软件 I2C 停止信号 */
static void i2c_stop(void)
{
    GPIOB_ODR &= ~(1 << 7); dly();
    GPIOB_ODR |= 1 << 6; dly();
    GPIOB_ODR |= 1 << 7; dly();
}

/* 软件 I2C 写一个字节（不检查 ACK） */
static void i2c_write(uint8_t v)
{
    for (int i = 7; i >= 0; i--) {
        if (v & (1 << i)) GPIOB_ODR |= 1 << 7; else GPIOB_ODR &= ~(1 << 7);
        dly();
        GPIOB_ODR |= 1 << 6; dly();
        GPIOB_ODR &= ~(1 << 6); dly();
    }
    GPIOB_ODR |= 1 << 7; dly();                        /* 释放 SDA 让从机回 ACK */
    GPIOB_ODR |= 1 << 6; dly();
    GPIOB_ODR &= ~(1 << 6); dly();
}

/* 软件 I2C 读一个字节，ack=1 回 ACK，ack=0 回 NACK */
static uint8_t i2c_read(int ack)
{
    uint8_t v = 0;
    GPIOB_ODR |= 1 << 7;                               /* 释放 SDA */
    for (int i = 0; i < 8; i++) {
        dly();
        GPIOB_ODR |= 1 << 6; dly();
        v = (v << 1) | ((GPIOB_IDR >> 7) & 1);
        GPIOB_ODR &= ~(1 << 6); dly();
    }
    if (ack) GPIOB_ODR &= ~(1 << 7); else GPIOB_ODR |= 1 << 7;
    dly();
    GPIOB_ODR |= 1 << 6; dly();
    GPIOB_ODR &= ~(1 << 6); dly();
    GPIOB_ODR |= 1 << 7;
    return v;
}

/* 写 MPU6050 一个寄存器 */
static void mpu_write(uint8_t reg, uint8_t val)
{
    i2c_start();
    i2c_write(0x68 << 1);
    i2c_write(reg);
    i2c_write(val);
    i2c_stop();
}

/* 从 MPU6050 连续读 n 个寄存器 */
static void mpu_read(uint8_t reg, uint8_t *buf, int n)
{
    i2c_start();
    i2c_write(0x68 << 1);
    i2c_write(reg);
    i2c_start();                                       /* 重复起始 */
    i2c_write((0x68 << 1) | 1);
    for (int i = 0; i < n; i++) buf[i] = i2c_read(i < n - 1);
    i2c_stop();
}

/* MPU6050 初始化：唤醒、DLPF 44Hz、陀螺仪 ±2000dps、加速度 ±2g */
static void mpu_init(void)
{
    mpu_write(0x6B, 0x00);
    mpu_write(0x1A, 0x03);
    mpu_write(0x1B, 0x18);
    mpu_write(0x1C, 0x00);
}

/* 系统节拍初始化：SysTick 10ms 轮询（64MHz*10ms=640000） */
static void tick_init(void)
{
    SYST_LOAD = 640000 - 1;
    SYST_VAL = 0;
    SYST_CSR = 5;                                      /* 使能 + HCLK */
}

/* 等待下一个 10ms 节拍 */
static void tick_wait(void)
{
    while (!(SYST_CSR & (1 << 16)));                   /* COUNTFLAG */
}

/* 主函数：100Hz 节拍：姿态角控制（目标角来自 CH1/CH2，PD 输出到副翼混控）+ 油门 */
int main(void)
{
    clock_init();
    pwm_init();
    uart_init();
    i2c_init();
    mpu_init();
    tick_init();

    float att_roll = 0, att_pitch = 0;
    uint32_t cnt_prev = 0, miss = 0, n = 0;
    for (;;) {
        tick_wait();

        uint8_t m[14];                                 /* 读六轴 */
        mpu_read(0x3B, m, 14);
        int16_t ax = m[0] << 8 | m[1];
        int16_t ay = m[2] << 8 | m[3];
        int16_t az = m[4] << 8 | m[5];
        int16_t gx = m[8] << 8 | m[9];
        int16_t gy = m[10] << 8 | m[11];

        float ra = atan2f(ay, az) * 57.2958f;          /* 加速度算角度 */
        float pa = atan2f(-ax, sqrtf((float)ay * ay + (float)az * az)) * 57.2958f;
        att_roll  = 0.98f * (att_roll  + gx / 16.4f * 0.01f) + 0.02f * ra; /* 互补滤波，dt=10ms */
        att_pitch = 0.98f * (att_pitch + gy / 16.4f * 0.01f) + 0.02f * pa;

        uint32_t th = rc_th;                           /* 油门 */
        int rc_roll = ((int)rc_ch1 - 1500) / 5;        /* CH1 侧翻 -100~100（左负右正） */
        int rc_pitch = ((int)rc_ch2 - 1500) / 5;       /* CH2 俯仰 -100~100（抬头负低头正） */
        if (rc_cnt != cnt_prev) { cnt_prev = rc_cnt; miss = 0; }
        else if (++miss >= 5) { th = 0; rc_roll = 0; rc_pitch = 0; } /* 50ms 无新帧丢信号 */
        if (th < 1030) th = 1000;                      /* 空油死区 */
        TIM4_CCR3 = th;                                /* PB8 电调油门 */

        float tgt_roll  = rc_roll  * (TGT_MAX / 100.0f);  /* 目标姿态角（摇杆满偏 ±60°） */
        float tgt_pitch = rc_pitch * (TGT_MAX / 100.0f);
        float roll_cmd  = KP * (tgt_roll  - att_roll)  - KD * (gx / 16.4f); /* PD 控制 */
        float pitch_cmd = KP * (tgt_pitch - att_pitch) - KD * (gy / 16.4f);
        int l = clamp((int)(pitch_cmd + roll_cmd));    /* 左 = 俯仰 + 侧翻 */
        int r = clamp((int)(pitch_cmd - roll_cmd));    /* 右 = 俯仰 - 侧翻 */
        TIM3_CCR1 = 1500 - l * 5;                      /* PA6 左舵机（反向安装，取反） */
        TIM3_CCR2 = 1500 + r * 5;                      /* PA7 右舵机 */

        if (++n >= 10) {                               /* 10Hz 打印 */
            n = 0;
            dbg_f1(att_roll); dbg_putc(','); dbg_f1(att_pitch); dbg_putc(',');
            dbg_f1(tgt_roll); dbg_putc(','); dbg_f1(tgt_pitch); dbg_putc(',');
            dbg_int(l); dbg_putc(','); dbg_int(r); dbg_putc(',');
            dbg_uint(th); dbg_putc('\n');
        }
    }
}
