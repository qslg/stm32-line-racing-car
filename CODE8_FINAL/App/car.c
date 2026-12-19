/* ============================================================
   寻迹小车 CODE5_STOP —— 底层驱动
   支持：YB-MVX05 八路数字循迹 + MPU6050 抗干扰软件 I2C + HC-05 非阻塞串口
         + L298N 主动电子刹车（IN1=1, IN2=1 短接制动）
   ============================================================ */
#include "car.h"
#include "sensor_math.h"

#define PWM_PSC        19u          /* 72MHz / (19+1) = 3.6MHz */
#define PWM_ARR        3599u        /* 3.6MHz / (3599+1) = 1kHz */
#define PWM_LIM_CNT    ((uint32_t)DUTY_LIMIT * PWM_ARR / 1000u)

static volatile uint32_t g_ms = 0;

/* 电机最近一次命令记录（供蓝牙遥测读取，-999 表示主动刹车） */
static int16_t g_last_left  = 0;
static int16_t g_last_right = 0;

static sensor_math_t g_sensor;

/* MPU6050 状态变量 */
static uint8_t g_mpu_ok       = 0;
static uint8_t g_mpu_err_cnt  = 0;  /* 连续 I2C 错误计数，容忍偶发电机干扰 */
static uint8_t g_i2c_swapped  = 0;  /* 0: SCL=PB12,SDA=PB5; 1: 自动识别反接 */
static int16_t g_gz_last_raw  = 0;  /* 最近一次 Z 轴原始值 */
static int32_t g_gz_offset    = 0;  /* 静止零漂（放大 16 倍保存） */
static int16_t g_gz_dps10     = 0;  /* 当前角速度，单位 0.1 °/s */
static int32_t g_yaw_deg1000  = 0;  /* 累计航向角，单位 0.001 ° */

/* ---------------- 内部小工具 ---------------- */

static void pin_cfg(GPIO_TypeDef *port, uint8_t pin, uint8_t cfg)
{
    volatile uint32_t *reg;
    uint32_t shift;

    reg   = (pin < 8u) ? &port->CRL : &port->CRH;
    shift = (uint32_t)(pin & 7u) * 4u;
    *reg  = (*reg & ~(0xFu << shift)) | ((uint32_t)cfg << shift);
}

static volatile uint16_t *ccr_addr(uint8_t ch)
{
    switch (ch) {
    case 0:  return &TIM1->CCR1;    /* PA8  ENA(左板) */
    case 1:  return &TIM3->CCR3;    /* PB0  ENB(左板) */
    case 2:  return &TIM4->CCR1;    /* PB6  ENA(右板) */
    default: return &TIM4->CCR2;    /* PB7  ENB(右板) */
    }
}

static void set2(GPIO_TypeDef *port, uint8_t a, uint8_t b, uint8_t va, uint8_t vb)
{
    uint32_t set = 0, rst = 0;

    if (va) { set |= (1u << a); } else { rst |= (1u << a); }
    if (vb) { set |= (1u << b); } else { rst |= (1u << b); }
    port->BSRR = set | (rst << 16);
}

static void motor_dir(uint8_t ch, uint8_t fwd)
{
    switch (ch) {
    case 0:  set2(GPIOA, 9,  10, fwd, (uint8_t)!fwd); break;
    case 1:  set2(GPIOB, 1,  13, fwd, (uint8_t)!fwd); break;
    case 2:  set2(GPIOB, 8,  9,  fwd, (uint8_t)!fwd); break;
    default: set2(GPIOB, 14, 15, fwd, (uint8_t)!fwd); break;
    }
}

static void motor_coast(uint8_t ch)
{
    switch (ch) {
    case 0:  set2(GPIOA, 9,  10, 0, 0); break;
    case 1:  set2(GPIOB, 1,  13, 0, 0); break;
    case 2:  set2(GPIOB, 8,  9,  0, 0); break;
    default: set2(GPIOB, 14, 15, 0, 0); break;
    }
}

/* L298N 主动短接电子刹车：IN1=1 且 IN2=1，同时 ENA 拉满 */
static void motor_brake_ch(uint8_t ch)
{
    *ccr_addr(ch) = PWM_ARR;
    switch (ch) {
    case 0:  set2(GPIOA, 9,  10, 1, 1); break;
    case 1:  set2(GPIOB, 1,  13, 1, 1); break;
    case 2:  set2(GPIOB, 8,  9,  1, 1); break;
    default: set2(GPIOB, 14, 15, 1, 1); break;
    }
}

/* ---------------- 蓝牙串口 USART3 (PB10=TX, PB11=RX) ---------------- */

static void usart3_init(uint32_t baud)
{
    RCC->APB1ENR |= RCC_APB1ENR_USART3EN;

    pin_cfg(GPIOB, 10, 0xB);
    pin_cfg(GPIOB, 11, 0x8);
    GPIOB->ODR |= (1u << 11);

    USART3->BRR = (36000000UL + (baud / 2u)) / baud;
    USART3->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE | USART_CR1_RXNEIE;
    NVIC_EnableIRQ(USART3_IRQn);
}

#define BT_TXBUF_SIZE  512u
static volatile uint8_t  g_tx_buf[BT_TXBUF_SIZE];
static volatile uint16_t g_tx_head = 0;
static volatile uint16_t g_tx_tail = 0;
#define BT_RXBUF_SIZE 64u
static volatile uint8_t g_rx_buf[BT_RXBUF_SIZE];
static volatile uint16_t g_rx_head, g_rx_tail;
static volatile uint32_t g_bt_dropped;

static void bt_putc(char c)
{
    uint16_t next = (uint16_t)((g_tx_head + 1u) % BT_TXBUF_SIZE);
    if (next == g_tx_tail) {
        ++g_bt_dropped;
        return;
    }
    g_tx_buf[g_tx_head] = (uint8_t)c;
    g_tx_head = next;
    USART3->CR1 |= USART_CR1_TXEIE;
}

void USART3_IRQHandler(void)
{
    uint32_t sr = USART3->SR;
    if (sr & (USART_SR_RXNE | USART_SR_ORE)) {
        uint8_t d = (uint8_t)USART3->DR;
        uint16_t next = (uint16_t)((g_rx_head + 1u) % BT_RXBUF_SIZE);
        if (sr & USART_SR_ORE) ++g_bt_dropped;
        if (sr & USART_SR_RXNE) {
            if (next != g_rx_tail) { g_rx_buf[g_rx_head] = d; g_rx_head = next; }
            else ++g_bt_dropped;
        }
    }
    if ((USART3->CR1 & USART_CR1_TXEIE) && (USART3->SR & USART_SR_TXE)) {
        if (g_tx_tail != g_tx_head) {
            USART3->DR = g_tx_buf[g_tx_tail];
            g_tx_tail = (uint16_t)((g_tx_tail + 1u) % BT_TXBUF_SIZE);
        } else {
            USART3->CR1 &= ~USART_CR1_TXEIE;
        }
    }
}

uint8_t bt_getc(char *c)
{
    if (g_rx_tail == g_rx_head) return 0;
    *c = (char)g_rx_buf[g_rx_tail];
    g_rx_tail = (uint16_t)((g_rx_tail + 1u) % BT_RXBUF_SIZE);
    return 1;
}

uint32_t bt_get_dropped(void) { return g_bt_dropped; }

uint8_t bt_tx_idle(void)
{
    return (uint8_t)(g_tx_head == g_tx_tail);
}

void bt_send_str(const char *s)
{
    while (*s) {
        bt_putc(*s++);
    }
}

static void bt_send_int(int32_t val)
{
    char buf[12];
    uint8_t i = 0;
    uint32_t u;

    if (val < 0) {
        bt_putc('-');
        u = (uint32_t)(-val);
    } else {
        u = (uint32_t)val;
    }
    if (u == 0u) {
        bt_putc('0');
        return;
    }
    while (u > 0u) {
        buf[i++] = (char)('0' + (u % 10u));
        u /= 10u;
    }
    while (i > 0u) {
        bt_putc(buf[--i]);
    }
}

void bt_send_num(int32_t v) { bt_send_int(v); }
void bt_send_char(char c) { bt_putc(c); }

void bt_send_mask(uint8_t mask)
{
    int8_t b;
    for (b = 7; b >= 0; b--) {
        bt_putc((mask & (1u << b)) ? '1' : '0');
    }
}

/* ---------------- 软件 I2C 与 MPU6050 ---------------- */

static uint8_t g_mpu_addr = 0x68u;

static void scl_h(void) { GPIOB->BSRR = g_i2c_swapped ? (1u << 5)  : (1u << 12); }
static void scl_l(void) { GPIOB->BRR  = g_i2c_swapped ? (1u << 5)  : (1u << 12); }
static void sda_h(void) { GPIOB->BSRR = g_i2c_swapped ? (1u << 12) : (1u << 5);  }
static void sda_l(void) { GPIOB->BRR  = g_i2c_swapped ? (1u << 12) : (1u << 5);  }
static uint8_t sda_read(void)
{
    return (GPIOB->IDR & (g_i2c_swapped ? (1u << 12) : (1u << 5))) != 0u;
}

static void i2c_delay(void)
{
    volatile uint8_t n = 30u;
    while (n--) {}
}

static void i2c_start(void)
{
    sda_h(); scl_h(); i2c_delay();
    sda_l(); i2c_delay();
    scl_l(); i2c_delay();
}

static void i2c_stop(void)
{
    scl_l(); sda_l(); i2c_delay();
    scl_h(); i2c_delay();
    sda_h(); i2c_delay();
}

static uint8_t i2c_write_byte(uint8_t data)
{
    uint8_t i, ack;
    for (i = 0; i < 8u; i++) {
        if (data & 0x80u) { sda_h(); } else { sda_l(); }
        i2c_delay();
        scl_h(); i2c_delay();
        scl_l(); i2c_delay();
        data <<= 1;
    }
    sda_h(); i2c_delay();
    scl_h(); i2c_delay();
    ack = !sda_read();
    scl_l(); i2c_delay();
    return ack;
}

static uint8_t i2c_read_byte(uint8_t ack)
{
    uint8_t i, data = 0;
    sda_h();
    for (i = 0; i < 8u; i++) {
        data <<= 1;
        scl_h(); i2c_delay();
        if (sda_read()) { data |= 1u; }
        scl_l(); i2c_delay();
    }
    if (ack) { sda_l(); } else { sda_h(); }
    i2c_delay();
    scl_h(); i2c_delay();
    scl_l(); i2c_delay();
    sda_h();
    return data;
}

static uint8_t mpu_write_reg(uint8_t reg, uint8_t val)
{
    i2c_start();
    if (!i2c_write_byte((uint8_t)(g_mpu_addr << 1))) { i2c_stop(); return 0; }
    if (!i2c_write_byte(reg))                        { i2c_stop(); return 0; }
    if (!i2c_write_byte(val))                        { i2c_stop(); return 0; }
    i2c_stop();
    return 1;
}

static uint8_t mpu_read_regs(uint8_t reg, uint8_t *buf, uint8_t len)
{
    uint8_t i;
    i2c_start();
    if (!i2c_write_byte((uint8_t)(g_mpu_addr << 1))) { i2c_stop(); return 0; }
    if (!i2c_write_byte(reg))                        { i2c_stop(); return 0; }
    i2c_start();
    if (!i2c_write_byte((uint8_t)((g_mpu_addr << 1) | 1u))) { i2c_stop(); return 0; }
    for (i = 0; i < len; i++) {
        buf[i] = i2c_read_byte((uint8_t)(i + 1u < len));
    }
    i2c_stop();
    return 1;
}

/* 带重试与连续错帧容忍的 Z 轴角速度读取，防止电机换向干扰一击毙命 */
static uint8_t mpu_read_gz_raw(int16_t *out)
{
    uint8_t buf[2] = {0, 0};
    if (mpu_read_regs(0x47u, buf, 2u) || mpu_read_regs(0x47u, buf, 2u)) {
        g_mpu_err_cnt = 0;
        *out = (int16_t)((uint16_t)((uint16_t)buf[0] << 8) | buf[1]);
        return 1;
    }
    if (++g_mpu_err_cnt >= 5u) {
        g_mpu_ok = 0;
    }
    return 0;
}

static void mpu_init(void)
{
    uint8_t who = 0;
    uint8_t swap_try, addr_try;

    pin_cfg(GPIOB, 12, 0x6);
    pin_cfg(GPIOB, 5,  0x6);

    for (swap_try = 0; swap_try < 2u; swap_try++) {
        g_i2c_swapped = swap_try;
        scl_h(); sda_h(); i2c_delay();
        for (addr_try = 0x68u; addr_try <= 0x69u; addr_try++) {
            g_mpu_addr = addr_try;
            if (mpu_read_regs(0x75u, &who, 1u) && (who & 0x7Eu) == 0x68u &&
                mpu_write_reg(0x6Bu, 0x01u) && mpu_write_reg(0x1Au, 0x03u) &&
                mpu_write_reg(0x1Bu, 0x08u)) {
                g_mpu_ok = 1;
                g_mpu_err_cnt = 0;
                return;
            }
        }
    }
    g_mpu_ok = 0;
}

uint8_t mpu_is_ok(void) { return g_mpu_ok; }

void mpu_calibrate(void)
{
    uint8_t i, ok = 0;
    int32_t sum = 0;
    int16_t raw = 0;
    if (!g_mpu_ok) return;
    for (i = 0; i < 64u; i++) {
        if (mpu_read_gz_raw(&raw)) {
            sum += raw;
            ++ok;
        }
        delay_ms(5);
    }
    if (ok >= 32u) {
        g_gz_offset = (sum * 16) / (int32_t)ok;
        g_yaw_deg1000 = 0;
        g_gz_dps10 = 0;
    }
}

void mpu_update_10ms(void)
{
    static uint32_t previous;
    uint32_t now = millis(), dt = now - previous;
    int32_t raw16, diff16, dps10;
    int16_t raw = 0;
    previous = now;
    if (!g_mpu_ok) return;
    if (!mpu_read_gz_raw(&raw)) return;
    g_gz_last_raw = raw;
    raw16 = (int32_t)raw * 16;
    diff16 = raw16 - g_gz_offset;
    dps10 = (diff16 * 10) / 1048; /* FS_SEL=1, 65.5 LSB/(deg/s) */
    if (dps10 > -5 && dps10 < 5) dps10 = 0;
#if GYRO_Z_INVERT
    dps10 = -dps10;
#endif
    g_gz_dps10 = (int16_t)dps10;
    if (dt <= CONTROL_MAX_DT_MS) g_yaw_deg1000 += dps10 * (int32_t)dt / 10;
}

/* 静止防呆自动零点校准：在 WAIT/STOP 停稳 0.5 秒后若读数稳定则自动消除开机手抖造成的巨额零漂 */
void mpu_auto_zero_idle(void)
{
    static uint8_t cnt = 0;
    static int16_t min_raw = 0, max_raw = 0;
    static int32_t sum_raw = 0;
    int16_t r;

    if (!g_mpu_ok) { cnt = 0; return; }
    r = g_gz_last_raw;
    if (cnt == 0u) {
        min_raw = max_raw = r;
        sum_raw = r;
        cnt = 1u;
        return;
    }
    if (r < min_raw) min_raw = r;
    if (r > max_raw) max_raw = r;
    if ((int32_t)max_raw - (int32_t)min_raw > 60) {
        /* 车身正在被手移动或晃动，重新计时 */
        min_raw = max_raw = r;
        sum_raw = r;
        cnt = 1u;
        return;
    }
    sum_raw += r;
    if (++cnt >= 40u) {
        /* 连续 400ms 读数纹丝不动：锁定为真实静止零点，且把无意义的漂移角清零 */
        g_gz_offset = (sum_raw * 16) / 40;
        g_gz_dps10 = 0;
        g_yaw_deg1000 = 0;
        cnt = 0u;
    }
}

int16_t mpu_get_gz_dps10(void) { return g_gz_dps10; }
int32_t mpu_get_yaw_deg10(void) { return g_yaw_deg1000 / 100; }
void mpu_reset_yaw(void) { g_yaw_deg1000 = 0; }

/* ---------------- YB-MVX05 八路选通数字传感器 ---------------- */

static void sensor_gpio_init(void)
{
    GPIOA->BRR = 0x07u;
    pin_cfg(GPIOA, 0, 0x2);
    pin_cfg(GPIOA, 1, 0x2);
    pin_cfg(GPIOA, 2, 0x2);
    pin_cfg(GPIOA, 3, 0x4);
}

static void sensor_wait_settle(void)
{
    const uint32_t counts = (SystemCoreClock / 1000000u) * SENSOR_SETTLE_US;
    const uint32_t period = SysTick->LOAD + 1u;
    const uint32_t start = SysTick->VAL;
    uint32_t now, elapsed;
    do {
        now = SysTick->VAL;
        elapsed = start >= now ? start - now : start + period - now;
    } while (elapsed < counts);
}

/* ---------------- PWM 与板级初始化 ---------------- */

static void pwm_init(void)
{
    TIM1->PSC   = PWM_PSC;
    TIM1->ARR   = PWM_ARR;
    TIM1->CCMR1 = 0x0068;
    TIM1->CCER  = 0x0001;
    TIM1->BDTR  = 0x8000;
    TIM1->CR1   = 0x0081;
    TIM1->EGR   = 0x0001;

    TIM3->PSC   = PWM_PSC;
    TIM3->ARR   = PWM_ARR;
    TIM3->CCMR2 = 0x0068;
    TIM3->CCER  = 0x0100;
    TIM3->CR1   = 0x0081;
    TIM3->EGR   = 0x0001;

    TIM4->PSC   = PWM_PSC;
    TIM4->ARR   = PWM_ARR;
    TIM4->CCMR1 = 0x6868;
    TIM4->CCER  = 0x0011;
    TIM4->CR1   = 0x0081;
    TIM4->EGR   = 0x0001;
}

void board_init(uint8_t bluetooth_enabled)
{
    uint8_t i;

    RCC->APB2ENR |= RCC_APB2ENR_IOPAEN | RCC_APB2ENR_IOPBEN | RCC_APB2ENR_IOPCEN
                  | RCC_APB2ENR_AFIOEN | RCC_APB2ENR_TIM1EN;
    RCC->APB1ENR |= RCC_APB1ENR_TIM3EN | RCC_APB1ENR_TIM4EN;

    sensor_gpio_init();

    /* 编码器引脚初始化：左轮 PA4(A)/PA5(B)，右轮 PA6(A)/PA7(B)，上拉输入 + 双边沿外部中断 */
    pin_cfg(GPIOA, 4, 0x8);
    pin_cfg(GPIOA, 5, 0x8);
    pin_cfg(GPIOA, 6, 0x8);
    pin_cfg(GPIOA, 7, 0x8);
    GPIOA->BSRR = (1u << 4) | (1u << 5) | (1u << 6) | (1u << 7);

    AFIO->EXTICR[1] &= ~0xFFFFu; /* EXTI4..7 全部映射到 GPIOA */
    EXTI->RTSR |= (1u << 4) | (1u << 6);
    EXTI->FTSR |= (1u << 4) | (1u << 6);
    EXTI->PR    = (1u << 4) | (1u << 6);
    EXTI->IMR  |= (1u << 4) | (1u << 6);
    NVIC_SetPriority(EXTI4_IRQn, 1);
    NVIC_EnableIRQ(EXTI4_IRQn);
    NVIC_SetPriority(EXTI9_5_IRQn, 1);
    NVIC_EnableIRQ(EXTI9_5_IRQn);

    pin_cfg(GPIOA, 8, 0xB);
    pin_cfg(GPIOB, 0, 0xB);
    pin_cfg(GPIOB, 6, 0xB);
    pin_cfg(GPIOB, 7, 0xB);

    pin_cfg(GPIOA, 9,  0x2);
    pin_cfg(GPIOA, 10, 0x2);
    pin_cfg(GPIOB, 1,  0x2);
    pin_cfg(GPIOB, 13, 0x2);
    pin_cfg(GPIOB, 8,  0x2);
    pin_cfg(GPIOB, 9,  0x2);
    pin_cfg(GPIOB, 14, 0x2);
    pin_cfg(GPIOB, 15, 0x2);

    pin_cfg(GPIOC, 13, 0x2);
    led_off();

    pwm_init();

    for (i = 0; i < 4u; i++) {
        motor_coast(i);
    }

    SystemCoreClockUpdate();
    SysTick_Config(SystemCoreClock / 1000u);

    if (bluetooth_enabled) usart3_init(BT_BAUD);
    delay_ms(60);
    mpu_init();
}

/* ---------------- 电机驱动 ---------------- */

void motor_set(uint8_t ch, int16_t speed)
{
    uint32_t duty;
    uint8_t  fwd, hw_ch;

    if (ch > 3u) return;
#if MOTOR_SWAP_LR
    hw_ch = (uint8_t)(ch ^ 2u);
#else
    hw_ch = ch;
#endif

    if (speed == MOTOR_BRAKE_PWM) {
        if (ch == 0u || ch == 1u) g_last_left = -999;
        else g_last_right = -999;
        motor_brake_ch(hw_ch);
        return;
    }

    if (speed > 1000)  speed = 1000;
    if (speed < -1000) speed = -1000;
    if (speed > DUTY_LIMIT) speed = DUTY_LIMIT;
    if (speed < -DUTY_LIMIT) speed = -DUTY_LIMIT;

    if (ch == 0u || ch == 1u) {
        g_last_left = speed;
    } else {
        g_last_right = speed;
    }

    if (speed == 0) {
        *ccr_addr(hw_ch) = 0;
        motor_coast(hw_ch);
        return;
    }

    fwd = (uint8_t)(speed > 0);
#if MOTOR_INVERT
    if (MOTOR_INVERT & (1u << hw_ch)) {
        fwd = (uint8_t)!fwd;
    }
#endif

    duty = (uint32_t)((speed > 0) ? speed : -speed) * PWM_ARR / 1000u;
    if (duty > PWM_LIM_CNT) {
        duty = PWM_LIM_CNT;
    }

    *ccr_addr(hw_ch) = (uint16_t)duty;
    motor_dir(hw_ch, fwd);
}

void motor_brake_all(void)
{
    uint8_t i;
    for (i = 0; i < 4u; i++) {
        motor_set(i, MOTOR_BRAKE_PWM);
    }
}

void motor_stop_all(void)
{
    uint8_t i;
    for (i = 0; i < 4u; i++) {
        motor_set(i, 0);
    }
}

int16_t motor_get_left(void) { return g_last_left; }
int16_t motor_get_right(void) { return g_last_right; }

uint8_t sensor_read(void)
{
    uint8_t channel, raw = 0;
    for (channel = 0; channel < 8u; ++channel) {
        GPIOA->BSRR = (uint32_t)channel | ((uint32_t)(channel ^ 0x07u) << 16);
        sensor_wait_settle();
        if (GPIOA->IDR & (1u << 3)) raw |= (uint8_t)(1u << channel);
    }
    return sensor_math_update(&g_sensor, raw);
}

uint8_t sensor_mask(void) { return sensor_math_mask(&g_sensor); }
uint8_t sensor_raw(void) { return g_sensor.raw; }
uint8_t sensor_blue(void) { return g_sensor.blue; }

void sensor_restore_calibration(uint8_t blue, uint8_t right_channel)
{
    sensor_math_reset(&g_sensor);
    g_sensor.blue = blue;
    g_sensor.raw = blue;
    g_sensor.stable = blue;
    g_sensor.verified = 0xFFu;
    g_sensor.right_channel = right_channel;
    g_sensor.stage = SENSOR_READY;
}

void sensor_start_calibration(void) { sensor_math_reset(&g_sensor); }
uint8_t sensor_learned_count(void) { return sensor_math_count(g_sensor.verified); }
uint8_t sensor_right_channel(void) { return g_sensor.right_channel; }
uint8_t sensor_align_right(void) { return sensor_math_align_right(&g_sensor); }

void bt_send_sensor_bits(uint8_t raw)
{
    uint8_t i;
    for (i = 0; i < 8u; ++i) bt_putc((raw & (1u << i)) ? '1' : '0');
}

void bt_send_sensor_detail(void)
{
    static const char *const stages[] = {"IDLE", "HOLD_BLUE", "SWEEP_WHITE", "READY"};

    bt_send_str("X1..X8 RAW:"); bt_send_sensor_bits(g_sensor.raw);
    bt_send_str(" BLUE:");
    if (g_sensor.stage >= SENSOR_SWEEP_WHITE) bt_send_sensor_bits(g_sensor.blue);
    else bt_send_str("--------");
    bt_send_str(" OK:"); bt_send_sensor_bits(g_sensor.verified);
    bt_send_str(" C:"); bt_send_num(sensor_learned_count()); bt_send_str("/8");
    bt_send_str(" CAL:"); bt_send_str(stages[g_sensor.stage]);
    bt_send_str(" RIGHT:");
    if (g_sensor.right_channel) { bt_putc('X'); bt_send_num(g_sensor.right_channel); }
    else bt_putc('?');
    bt_send_str("\r\n");
}

void led_on(void)    { GPIOC->BRR  = (1u << 13); }
void led_off(void)   { GPIOC->BSRR = (1u << 13); }
void led_toggle(void){ GPIOC->ODR ^= (1u << 13); }

void SysTick_Handler(void) { g_ms++; }
uint32_t millis(void) { return g_ms; }

/* ---------------- 编码器正交解码 (左 PA4/PA5, 右 PA6/PA7) ---------------- */

static volatile int32_t g_enc_left = 0;
static volatile int32_t g_enc_right = 0;

void EXTI4_IRQHandler(void)
{
    if (EXTI->PR & (1u << 4)) {
        uint32_t idr = GPIOA->IDR;
        uint8_t a = (uint8_t)((idr >> 4) & 1u);
        uint8_t b = (uint8_t)((idr >> 5) & 1u);
        int32_t step = (a == b) ? 1 : -1;
        EXTI->PR = (1u << 4);
#if ENC_LEFT_INVERT
        step = -step;
#endif
        g_enc_left += step;
    }
}

void EXTI9_5_IRQHandler(void)
{
    if (EXTI->PR & (1u << 6)) {
        uint32_t idr = GPIOA->IDR;
        uint8_t a = (uint8_t)((idr >> 6) & 1u);
        uint8_t b = (uint8_t)((idr >> 7) & 1u);
        int32_t step = (a == b) ? 1 : -1;
        EXTI->PR = (1u << 6);
#if ENC_RIGHT_INVERT
        step = -step;
#endif
        g_enc_right += step;
    }
}

#if MOTOR_SWAP_LR
int32_t enc_get_left(void)  { return g_enc_right; }
int32_t enc_get_right(void) { return g_enc_left; }
#else
int32_t enc_get_left(void)  { return g_enc_left; }
int32_t enc_get_right(void) { return g_enc_right; }
#endif
void enc_reset(void)
{
    __disable_irq();
    g_enc_left = 0;
    g_enc_right = 0;
    __enable_irq();
}

void delay_ms(uint32_t ms)
{
    uint32_t start = g_ms;
    while ((g_ms - start) < ms) {}
}
