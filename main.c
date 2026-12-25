/********************************** (C) COPYRIGHT *******************************
* File Name          : main.c
* Description        : CH32V307 实验1：GPIO + TIM6 + UART1 综合实验
*
* 硬件连接（按实验指导书）：
*   LED0~LED5 : PA0~PA5，推挽输出，高电平点亮
*               （LED 正极接 GPIO，负极经 220Ω 限流电阻接 GND）
*   UART1     : PA9(TX) 接 USB 转串口模块 RXD
*               PA10(RX) 接 USB 转串口模块 TXD，GND 与开发板共地
*   按键(可选) : PA6 接按键一端，按键另一端接 GND（内部上拉，按下为低）
*
* 功能：
*   1. GPIO 控制 PA0~PA5 共 6 个 LED 实现流水灯
*   2. TIM6 定时中断控制流水灯切换速度，默认 500 ms 切换一次
*   3. UART1（115200，8 位数据，1 位停止，无校验）接收 PC 指令：
*        - 动态调整流水灯速度（修改 TIM6 预分频值 PSC）
*        - 切换多种流水灯模式（单向、往复、双向汇聚、奇偶交替、闪烁、填充）
*        - 暂停 / 恢复流水灯
*   4. 可选按键（PA6）：暂停 / 恢复流水灯
*
* 串口指令（发送时需带换行，大小写均可）：
*   HELP / ?              显示帮助
*   STATUS                查询当前模式、速度、定时器参数
*   S<ms> / SPEED <ms>    设置切换间隔，20~5000 ms（自动取整到 5 ms 的倍数）
*   + / -                 按预设档位加速 / 减速
*   M<n> / MODE <n>       切换模式 0~5
*   PAUSE / P             暂停
*   RUN / R               恢复运行
*******************************************************************************/
#include "debug.h"
#include <string.h>
#include <ctype.h>

/* ============================ 用户配置 ============================ */
#define LED_ACTIVE_HIGH         1U          /* 1: 高电平点亮；0: 低电平点亮 */
#define LED_PORT                GPIOA
#define LED_CLOCK               RCC_APB2Periph_GPIOA
#define LED_COUNT               6U
#define LED_PIN_MASK_ALL        0x3FU       /* PA0~PA5 */

#define KEY_ENABLE              1U          /* 1: 启用 PA6 按键；0: 禁用 */
#define KEY_PORT                GPIOA
#define KEY_CLOCK               RCC_APB2Periph_GPIOA
#define KEY_PIN                 GPIO_Pin_6

#define LED_MIN_INTERVAL_MS     20U
#define LED_MAX_INTERVAL_MS     5000U
#define LED_DEFAULT_INTERVAL_MS 500U

/* TIM6 计数时钟 = 96 MHz（SYSCLK=96MHz，APB1=48MHz，定时器时钟 ×2）
 * 定时周期 = (PSC+1) × (ARR+1) / 96MHz
 * 固定 ARR = 9999，则 (PSC+1) = 9.6 × 间隔(ms)，改速度即改 PSC
 * 例：500ms -> PSC+1=4800 -> PSC=4799
 *     200ms -> PSC+1=1920 -> PSC=1919
 *      20ms -> PSC+1=192  -> PSC=191          */
#define TIM6_ARR_VALUE          9999U

/* 串口接收环形缓冲区与命令行缓冲区大小 */
#define RX_RING_SIZE            64U
#define CMD_LINE_SIZE           48U

/* ============================ 模式定义 ============================ */
typedef enum
{
    MODE_SINGLE = 0,    /* 单向流水：LED0->LED1->...->LED5->LED0 */
    MODE_BOUNCE,        /* 双向往复：LED0->...->LED5->...->LED0 */
    MODE_CONVERGE,      /* 双向汇聚：(LED0,LED5)->(LED1,LED4)->(LED2,LED3)->反向 */
    MODE_ALTERNATE,     /* 奇偶交替：LED0/2/4 <-> LED1/3/5 */
    MODE_FLASH,         /* 全亮 / 全灭闪烁 */
    MODE_FILL,          /* 累积填充：逐个点亮到全亮，再逐个熄灭 */
    MODE_COUNT
} LedMode_t;

/* ============================ 全局变量 ============================ */
static volatile uint8_t  g_mode = MODE_SINGLE;             /* 当前模式 */
static volatile uint16_t g_step = 0;                       /* 当前花样步数 */
static volatile uint8_t  g_paused = 0;                     /* 1: 暂停 */
static volatile uint16_t g_interval_ms = LED_DEFAULT_INTERVAL_MS; /* 当前间隔(ms) */
static volatile uint16_t g_psc = 0;                        /* 当前 TIM6 预分频值 */
static volatile uint8_t  g_led_mask = 0;                   /* 当前点亮的 LED 位图，bit0=LED0 */

/* 串口接收环形缓冲区（中断写入，主循环读出） */
static volatile uint8_t g_rx_ring[RX_RING_SIZE];
static volatile uint8_t g_rx_head = 0;
static volatile uint8_t g_rx_tail = 0;

/* 命令行拼接缓冲区 */
static char g_cmd_line[CMD_LINE_SIZE];
static uint8_t g_cmd_len = 0;

/* 预设速度档位（ms），用于 + / - 指令 */
static const uint16_t g_speed_levels[] = {20, 50, 100, 200, 300, 500, 800, 1000, 1500, 2000, 3000, 5000};
#define SPEED_LEVEL_COUNT   (sizeof(g_speed_levels) / sizeof(g_speed_levels[0]))

/* ============================ 函数声明 ============================ */
static uint8_t LED_ComputeMask(uint8_t mode, uint16_t step);
static void LED_WriteMask(uint8_t mask);
static void LED_GPIO_Init(void);
#if KEY_ENABLE
static void Key_GPIO_Init(void);
static void Key_Poll(void);
#endif
static void TIM6_Init(void);
static void TIM6_SetIntervalMs(uint32_t ms);
static void UART1_Init(uint32_t baudrate);
static void UART_Poll(void);
static const char *ModeName(uint8_t mode);
static void PrintHelp(void);
static void PrintStatus(void);
static void SetMode(uint8_t mode);
static void SetSpeed(uint32_t ms);
static void SetPaused(uint8_t paused);
static void SpeedStep(int8_t dir);
static void ProcessCommand(char *cmd);
static char *TrimSpace(char *s);
static uint8_t ParseNumber(const char *s, uint32_t *value);

/*********************************************************************
 * @fn      LED_ComputeMask
 *
 * @brief   根据模式与步数计算 6 个 LED 的亮灭位图（bit0 对应 PA0/LED0）
 */
static uint8_t LED_ComputeMask(uint8_t mode, uint16_t step)
{
    uint8_t mask = 0;
    uint16_t pos;

    switch(mode)
    {
    case MODE_SINGLE:
        /* 0,1,2,3,4,5,0,1,... 只有一个灯亮 */
        mask = (uint8_t)(1U << (step % LED_COUNT));
        break;

    case MODE_BOUNCE:
        /* 位置 0,1,2,3,4,5,4,3,2,1 往复 */
        pos = (uint16_t)(step % (2U * LED_COUNT - 2U));
        if(pos >= LED_COUNT)
        {
            pos = (uint16_t)(2U * LED_COUNT - 2U - pos);
        }
        mask = (uint8_t)(1U << pos);
        break;

    case MODE_CONVERGE:
        /* 对称两灯：(0,5)->(1,4)->(2,3)->(1,4)->(0,5)... */
        pos = (uint16_t)(step % 4U);            /* 0,1,2,3 */
        if(pos >= 3U)
        {
            pos = (uint16_t)(4U - pos);         /* 0,1,2,1 */
        }
        mask = (uint8_t)((1U << pos) | (1U << (LED_COUNT - 1U - pos)));
        break;

    case MODE_ALTERNATE:
        /* 奇数位与偶数位交替点亮 */
        mask = (step & 1U) ? 0x2AU : 0x15U;     /* 101010 / 010101 */
        break;

    case MODE_FLASH:
        /* 全亮、全灭交替 */
        mask = (step & 1U) ? 0x00U : LED_PIN_MASK_ALL;
        break;

    case MODE_FILL:
        /* 12 步一循环：先逐个点亮(6 步)，再逐个熄灭(6 步) */
        pos = (uint16_t)(step % (2U * LED_COUNT));
        if(pos < LED_COUNT)
        {
            mask = (uint8_t)((1U << (pos + 1U)) - 1U);                          /* 0x01..0x3F */
        }
        else
        {
            mask = (uint8_t)((LED_PIN_MASK_ALL << (pos - LED_COUNT + 1U)) & LED_PIN_MASK_ALL);
        }
        break;

    default:
        mask = 0;
        break;
    }

    return mask;
}

/*********************************************************************
 * @fn      LED_WriteMask
 *
 * @brief   把 LED 位图写到 PA0~PA5（一次写 BSHR/BCR，只影响 PA0~PA5）
 */
static void LED_WriteMask(uint8_t mask)
{
    uint32_t on_bits = 0;
    uint32_t off_bits = 0;
    uint32_t i;

    for(i = 0; i < LED_COUNT; i++)
    {
        if(mask & (1U << i))
        {
            on_bits |= (1U << i);
        }
        else
        {
            off_bits |= (1U << i);
        }
    }

#if LED_ACTIVE_HIGH
    LED_PORT->BSHR = on_bits;       /* 输出高电平点亮 */
    LED_PORT->BCR  = off_bits;
#else
    LED_PORT->BSHR = off_bits;      /* 低电平点亮时取反 */
    LED_PORT->BCR  = on_bits;
#endif
}

/*********************************************************************
 * @fn      LED_GPIO_Init
 *
 * @brief   初始化 PA0~PA5 为推挽输出（50MHz）
 */
static void LED_GPIO_Init(void)
{
    GPIO_InitTypeDef gpio = {0};

    RCC_APB2PeriphClockCmd(LED_CLOCK, ENABLE);

    gpio.GPIO_Pin = GPIO_Pin_0 | GPIO_Pin_1 | GPIO_Pin_2 |
                    GPIO_Pin_3 | GPIO_Pin_4 | GPIO_Pin_5;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    gpio.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_Init(LED_PORT, &gpio);

    LED_WriteMask(0);               /* 上电先全部熄灭 */
}

#if KEY_ENABLE
/*********************************************************************
 * @fn      Key_GPIO_Init
 *
 * @brief   初始化 PA6 为上拉输入（按键另一端接 GND）
 */
static void Key_GPIO_Init(void)
{
    GPIO_InitTypeDef gpio = {0};

    RCC_APB2PeriphClockCmd(KEY_CLOCK, ENABLE);

    gpio.GPIO_Pin = KEY_PIN;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    gpio.GPIO_Mode = GPIO_Mode_IPU;
    GPIO_Init(KEY_PORT, &gpio);
}

/*********************************************************************
 * @fn      Key_Poll
 *
 * @brief   按键扫描：20ms 消抖，每按下一次翻转暂停/恢复状态
 */
static void Key_Poll(void)
{
    static uint8_t key_released = 1;

    if(GPIO_ReadInputDataBit(KEY_PORT, KEY_PIN) == Bit_RESET)
    {
        if(key_released)
        {
            Delay_Ms(20);               /* 消抖 */
            if(GPIO_ReadInputDataBit(KEY_PORT, KEY_PIN) == Bit_RESET)
            {
                key_released = 0;
                g_paused = (g_paused != 0) ? 0 : 1;
                printf("[KEY] %s\r\n", g_paused ? "PAUSED (LED frozen)" : "RUNNING");
            }
        }
    }
    else
    {
        key_released = 1;
    }
}
#endif

/*********************************************************************
 * @fn      TIM6_Init
 *
 * @brief   初始化 TIM6：定时中断方式，默认 500ms 更新一次
 */
static void TIM6_Init(void)
{
    TIM_TimeBaseInitTypeDef tb = {0};
    NVIC_InitTypeDef nvic = {0};

    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM6, ENABLE);

    nvic.NVIC_IRQChannel = TIM6_IRQn;
    nvic.NVIC_IRQChannelPreemptionPriority = 0;
    nvic.NVIC_IRQChannelSubPriority = 1;
    nvic.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&nvic);

    /* 默认 500ms：PSC+1 = 48*500/5 = 4800 -> PSC = 4799 */
    g_interval_ms = LED_DEFAULT_INTERVAL_MS;
    g_psc = (uint16_t)((48U * (uint32_t)g_interval_ms + 2U) / 5U - 1U);

    tb.TIM_Prescaler = g_psc;
    tb.TIM_CounterMode = TIM_CounterMode_Up;
    tb.TIM_Period = TIM6_ARR_VALUE;
    tb.TIM_ClockDivision = TIM_CKD_DIV1;
    tb.TIM_RepetitionCounter = 0;
    TIM_TimeBaseInit(TIM6, &tb);                /* 会产生一次更新事件用于装载 PSC */

    TIM_ClearITPendingBit(TIM6, TIM_IT_Update);
    TIM_ITConfig(TIM6, TIM_IT_Update, ENABLE);
    TIM_Cmd(TIM6, ENABLE);
}

/*********************************************************************
 * @fn      TIM6_SetIntervalMs
 *
 * @brief   动态修改流水灯切换间隔：固定 ARR=9999，只改预分频值 PSC
 *
 * @param   ms - 目标间隔(ms)，超出 20~5000 时自动限幅，自动取整到 5ms 的倍数
 */
static void TIM6_SetIntervalMs(uint32_t ms)
{
    TIM_TimeBaseInitTypeDef tb = {0};
    uint32_t psc_plus_1;

    if(ms < LED_MIN_INTERVAL_MS)
    {
        ms = LED_MIN_INTERVAL_MS;
    }
    if(ms > LED_MAX_INTERVAL_MS)
    {
        ms = LED_MAX_INTERVAL_MS;
    }

    /* PSC+1 = 9.6*ms，把 ms 四舍五入到 5ms 的整数倍可保证 PSC 为整数 */
    ms = ((ms + 2U) / 5U) * 5U;
    if(ms < LED_MIN_INTERVAL_MS)
    {
        ms = LED_MIN_INTERVAL_MS;
    }
    if(ms > LED_MAX_INTERVAL_MS)
    {
        ms = LED_MAX_INTERVAL_MS;
    }

    psc_plus_1 = (48U * ms + 2U) / 5U;          /* = 9.6 * ms */
    if(psc_plus_1 > 65536U)
    {
        psc_plus_1 = 65536U;
    }

    g_psc = (uint16_t)(psc_plus_1 - 1U);
    g_interval_ms = (uint16_t)ms;

    NVIC_DisableIRQ(TIM6_IRQn);
    TIM_Cmd(TIM6, DISABLE);

    tb.TIM_Prescaler = g_psc;
    tb.TIM_CounterMode = TIM_CounterMode_Up;
    tb.TIM_Period = TIM6_ARR_VALUE;
    tb.TIM_ClockDivision = TIM_CKD_DIV1;
    tb.TIM_RepetitionCounter = 0;
    TIM_TimeBaseInit(TIM6, &tb);                /* 软件更新事件：立即装载新 PSC 并清零计数 */

    TIM_ClearITPendingBit(TIM6, TIM_IT_Update);
    NVIC_ClearPendingIRQ(TIM6_IRQn);
    TIM_Cmd(TIM6, ENABLE);
    NVIC_EnableIRQ(TIM6_IRQn);
}

/*********************************************************************
 * @fn      TIM6_IRQHandler
 *
 * @brief   TIM6 更新中断：每隔一个设定周期推进一步流水灯
 */
void TIM6_IRQHandler(void) __attribute__((interrupt("WCH-Interrupt-fast")));
void TIM6_IRQHandler(void)
{
    if(TIM_GetITStatus(TIM6, TIM_IT_Update) != RESET)
    {
        TIM_ClearITPendingBit(TIM6, TIM_IT_Update);

        if(g_paused == 0)
        {
            g_step++;
            g_led_mask = LED_ComputeMask(g_mode, g_step);
            LED_WriteMask(g_led_mask);
        }
    }
}

/*********************************************************************
 * @fn      UART1_Init
 *
 * @brief   UART1 初始化：PA9(TX) 复用推挽，PA10(RX) 上拉输入，
 *          8 位数据、1 位停止、无校验，使能接收中断
 */
static void UART1_Init(uint32_t baudrate)
{
    GPIO_InitTypeDef gpio = {0};
    USART_InitTypeDef usart = {0};
    NVIC_InitTypeDef nvic = {0};

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART1 | RCC_APB2Periph_GPIOA, ENABLE);

    gpio.GPIO_Pin = GPIO_Pin_9;                 /* TX */
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    gpio.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_Init(GPIOA, &gpio);

    gpio.GPIO_Pin = GPIO_Pin_10;                /* RX */
    gpio.GPIO_Mode = GPIO_Mode_IPU;
    GPIO_Init(GPIOA, &gpio);

    usart.USART_BaudRate = baudrate;
    usart.USART_WordLength = USART_WordLength_8b;
    usart.USART_StopBits = USART_StopBits_1;
    usart.USART_Parity = USART_Parity_No;
    usart.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    usart.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(USART1, &usart);

    USART_ITConfig(USART1, USART_IT_RXNE, ENABLE);

    nvic.NVIC_IRQChannel = USART1_IRQn;
    nvic.NVIC_IRQChannelPreemptionPriority = 1;
    nvic.NVIC_IRQChannelSubPriority = 1;
    nvic.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&nvic);

    USART_Cmd(USART1, ENABLE);
}

/*********************************************************************
 * @fn      USART1_IRQHandler
 *
 * @brief   串口接收中断：把收到的字节放入环形缓冲区（主循环负责解析）
 */
void USART1_IRQHandler(void) __attribute__((interrupt("WCH-Interrupt-fast")));
void USART1_IRQHandler(void)
{
    uint8_t ch;
    uint8_t next;

    if(USART_GetITStatus(USART1, USART_IT_RXNE) != RESET)
    {
        ch = (uint8_t)USART_ReceiveData(USART1);    /* 读 DATAR 同时清 RXNE */
        next = (uint8_t)((g_rx_head + 1U) % RX_RING_SIZE);
        if(next != g_rx_tail)                       /* 缓冲区满则丢弃新字节 */
        {
            g_rx_ring[g_rx_head] = ch;
            g_rx_head = next;
        }
    }

    /* 溢出错误：读 STATR 后再读 DATAR 清除 ORE */
    if(USART_GetFlagStatus(USART1, USART_FLAG_ORE) != RESET)
    {
        (void)USART_ReceiveData(USART1);
    }
}

/* ============================ 指令处理 ============================ */
static const char *ModeName(uint8_t mode)
{
    switch(mode)
    {
    case MODE_SINGLE:    return "SINGLE";
    case MODE_BOUNCE:    return "BOUNCE";
    case MODE_CONVERGE:  return "CONVERGE";
    case MODE_ALTERNATE: return "ALTERNATE";
    case MODE_FLASH:     return "FLASH";
    case MODE_FILL:      return "FILL";
    default:             return "UNKNOWN";
    }
}

static void PrintHelp(void)
{
    printf("\r\n---------------- COMMANDS ----------------\r\n");
    printf(" HELP / ?           : show this help\r\n");
    printf(" STATUS             : show current settings\r\n");
    printf(" S<ms> / SPEED <ms> : set interval 20~5000 ms (e.g. S200)\r\n");
    printf(" + / -              : faster / slower (preset levels)\r\n");
    printf(" M<n> / MODE <n>    : select LED mode 0~%u\r\n", (unsigned)(MODE_COUNT - 1));
    printf("   0 SINGLE    : LED0 -> LED5 one by one\r\n");
    printf("   1 BOUNCE    : LED0 -> LED5 -> LED0\r\n");
    printf("   2 CONVERGE  : both ends -> center -> both ends\r\n");
    printf("   3 ALTERNATE : odd LEDs <-> even LEDs\r\n");
    printf("   4 FLASH     : all on / all off\r\n");
    printf("   5 FILL      : fill up then drain\r\n");
    printf(" PAUSE / P          : pause  (PA6 key toggles too)\r\n");
    printf(" RUN / R            : resume\r\n");
    printf("------------------------------------------\r\n");
}

static void PrintStatus(void)
{
    printf("[STATUS] MODE=%u(%s) SPEED=%ums PSC=%u ARR=%u STATE=%s LED=0x%02X\r\n",
           (unsigned)g_mode, ModeName(g_mode),
           (unsigned)g_interval_ms,
           (unsigned)g_psc, (unsigned)TIM6_ARR_VALUE,
           g_paused ? "PAUSED" : "RUNNING",
           (unsigned)g_led_mask);
}

static void SetMode(uint8_t mode)
{
    if(mode >= MODE_COUNT)
    {
        printf("[ERR] Invalid mode %u (valid: 0~%u)\r\n", (unsigned)mode, (unsigned)(MODE_COUNT - 1));
        return;
    }

    NVIC_DisableIRQ(TIM6_IRQn);
    g_mode = mode;
    g_step = 0;
    g_led_mask = LED_ComputeMask(g_mode, g_step);
    LED_WriteMask(g_led_mask);
    NVIC_EnableIRQ(TIM6_IRQn);

    printf("[OK] MODE=%u (%s)  SPEED=%ums  STATE=%s\r\n",
           (unsigned)g_mode, ModeName(g_mode), (unsigned)g_interval_ms,
           g_paused ? "PAUSED" : "RUNNING");
}

static void SetSpeed(uint32_t ms)
{
    if(ms < LED_MIN_INTERVAL_MS || ms > LED_MAX_INTERVAL_MS)
    {
        printf("[WARN] %lu ms out of range, clamped to %u~%u ms\r\n",
               (unsigned long)ms, (unsigned)LED_MIN_INTERVAL_MS, (unsigned)LED_MAX_INTERVAL_MS);
    }

    TIM6_SetIntervalMs(ms);

    printf("[OK] SPEED=%ums  PSC=%u ARR=%u\r\n",
           (unsigned)g_interval_ms, (unsigned)g_psc, (unsigned)TIM6_ARR_VALUE);
}

static void SetPaused(uint8_t paused)
{
    g_paused = paused ? 1U : 0U;
    printf("[OK] %s\r\n", g_paused ? "PAUSED (LED frozen)" : "RUNNING");
}

static void SpeedStep(int8_t dir)
{
    uint16_t cur = g_interval_ms;
    uint16_t target = cur;
    uint32_t i;

    if(dir < 0)
    {
        /* 加速：找比当前小的最大档位 */
        for(i = 0; i < SPEED_LEVEL_COUNT; i++)
        {
            if(g_speed_levels[i] < cur)
            {
                target = g_speed_levels[i];
            }
        }
    }
    else
    {
        /* 减速：找比当前大的最小档位 */
        for(i = 0; i < SPEED_LEVEL_COUNT; i++)
        {
            if(g_speed_levels[i] > cur)
            {
                target = g_speed_levels[i];
                break;
            }
        }
    }

    if(target == cur)
    {
        printf("[INFO] Already at %s speed (%ums)\r\n",
               (dir < 0) ? "fastest" : "slowest", (unsigned)cur);
        return;
    }

    TIM6_SetIntervalMs(target);
    printf("[OK] SPEED=%ums  PSC=%u ARR=%u\r\n",
           (unsigned)g_interval_ms, (unsigned)g_psc, (unsigned)TIM6_ARR_VALUE);
}

/* 去掉字符串首尾空格/制表符，返回新的起始地址 */
static char *TrimSpace(char *s)
{
    char *end;

    while(*s == ' ' || *s == '\t')
    {
        s++;
    }

    end = s + strlen(s);
    while(end > s && (end[-1] == ' ' || end[-1] == '\t'))
    {
        end--;
    }
    *end = '\0';

    return s;
}

/* 解析纯十进制非负整数，成功返回 1，失败返回 0 */
static uint8_t ParseNumber(const char *s, uint32_t *value)
{
    uint32_t v = 0;
    uint8_t digits = 0;

    while(*s == ' ' || *s == '\t')
    {
        s++;
    }

    while(*s >= '0' && *s <= '9')
    {
        v = v * 10U + (uint32_t)(*s - '0');
        if(v > 100000U)
        {
            return 0;
        }
        s++;
        digits++;
    }

    while(*s == ' ' || *s == '\t')
    {
        s++;
    }

    if(digits == 0 || *s != '\0')
    {
        return 0;
    }

    *value = v;
    return 1;
}

static void ProcessCommand(char *cmd)
{
    char *s = TrimSpace(cmd);
    uint32_t num;
    uint8_t i;

    if(*s == '\0')
    {
        return;
    }

    for(i = 0; s[i] != '\0'; i++)
    {
        s[i] = (char)toupper((unsigned char)s[i]);
    }

    if(strcmp(s, "HELP") == 0 || strcmp(s, "?") == 0)
    {
        PrintHelp();
    }
    else if(strcmp(s, "STATUS") == 0)
    {
        PrintStatus();
    }
    else if(strcmp(s, "PAUSE") == 0 || strcmp(s, "P") == 0)
    {
        SetPaused(1);
    }
    else if(strcmp(s, "RUN") == 0 || strcmp(s, "R") == 0)
    {
        SetPaused(0);
    }
    else if(strcmp(s, "+") == 0)
    {
        SpeedStep(-1);
    }
    else if(strcmp(s, "-") == 0)
    {
        SpeedStep(1);
    }
    else if(strncmp(s, "MODE", 4) == 0)
    {
        if(ParseNumber(s + 4, &num) && num < MODE_COUNT)
        {
            SetMode((uint8_t)num);
        }
        else
        {
            printf("[ERR] Usage: MODE <0~%u>  (e.g. M2 or MODE 2)\r\n", (unsigned)(MODE_COUNT - 1));
        }
    }
    else if(s[0] == 'M')
    {
        if(ParseNumber(s + 1, &num) && num < MODE_COUNT)
        {
            SetMode((uint8_t)num);
        }
        else
        {
            printf("[ERR] Usage: M<0~%u>  (e.g. M2)\r\n", (unsigned)(MODE_COUNT - 1));
        }
    }
    else if(strncmp(s, "SPEED", 5) == 0)
    {
        if(ParseNumber(s + 5, &num))
        {
            SetSpeed(num);
        }
        else
        {
            printf("[ERR] Usage: SPEED <20~5000>  (e.g. SPEED 200)\r\n");
        }
    }
    else if(s[0] == 'S')
    {
        if(ParseNumber(s + 1, &num))
        {
            SetSpeed(num);
        }
        else
        {
            printf("[ERR] Usage: S<20~5000>  (e.g. S200)\r\n");
        }
    }
    else
    {
        printf("[ERR] Unknown command: \"%s\". Type HELP.\r\n", s);
    }
}

/*********************************************************************
 * @fn      UART_Poll
 *
 * @brief   主循环读取环形缓冲区，按行（\r 或 \n 结尾）拼命令并解析
 */
static void UART_Poll(void)
{
    char ch;

    while(g_rx_tail != g_rx_head)
    {
        ch = (char)g_rx_ring[g_rx_tail];
        g_rx_tail = (uint8_t)((g_rx_tail + 1U) % RX_RING_SIZE);

        if(ch == '\r' || ch == '\n')
        {
            if(g_cmd_len > 0)
            {
                g_cmd_line[g_cmd_len] = '\0';
                ProcessCommand(g_cmd_line);
                g_cmd_len = 0;
            }
        }
        else if(ch == '\b' || ch == 0x7F)
        {
            if(g_cmd_len > 0)
            {
                g_cmd_len--;
            }
        }
        else if(g_cmd_len < (CMD_LINE_SIZE - 1U))
        {
            if((uint8_t)ch >= 0x20U)                /* 只接受可见 ASCII 字符 */
            {
                g_cmd_line[g_cmd_len++] = ch;
            }
        }
        else
        {
            g_cmd_len = 0;
            printf("[ERR] Command too long, cleared\r\n");
        }
    }
}

/*********************************************************************
 * @fn      main
 *
 * @brief   主程序
 */
int main(void)
{
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
    SystemCoreClockUpdate();
    Delay_Init();

    LED_GPIO_Init();
#if KEY_ENABLE
    Key_GPIO_Init();
#endif
    UART1_Init(115200);
    TIM6_Init();

    /* 初始状态：模式 0 第 0 步（点亮 LED0） */
    g_mode = MODE_SINGLE;
    g_step = 0;
    g_paused = 0;
    g_led_mask = LED_ComputeMask(g_mode, g_step);
    LED_WriteMask(g_led_mask);

    printf("\r\n==============================================\r\n");
    printf(" CH32V307 Exp1 : GPIO + TIM6 + UART1\r\n");
    printf(" SYSCLK=%u Hz, LED=PA0~PA5 (active %s)\r\n",
           (unsigned)SystemCoreClock, LED_ACTIVE_HIGH ? "HIGH" : "LOW");
    printf(" Default: MODE=0 (SINGLE), SPEED=500ms\r\n");
    printf(" UART1: 115200-8-N-1, type HELP for commands\r\n");
    printf("==============================================\r\n");

    while(1)
    {
        UART_Poll();
#if KEY_ENABLE
        Key_Poll();
#endif
    }
}