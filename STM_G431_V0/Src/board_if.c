#include "board_if.h"

#include <stdint.h>
#include <stdio.h>
#include <string.h>

typedef struct
{
    volatile uint32_t CR;
    volatile uint32_t ICSCR;
    volatile uint32_t CFGR;
    volatile uint32_t PLLCFGR;
    volatile uint32_t RESERVED0;
    volatile uint32_t CIER;
    volatile uint32_t CIFR;
    volatile uint32_t CICR;
    volatile uint32_t RESERVED1;
    volatile uint32_t AHB1RSTR;
    volatile uint32_t AHB2RSTR;
    volatile uint32_t AHB3RSTR;
    volatile uint32_t RESERVED2;
    volatile uint32_t APB1RSTR1;
    volatile uint32_t APB1RSTR2;
    volatile uint32_t APB2RSTR;
    volatile uint32_t RESERVED3;
    volatile uint32_t AHB1ENR;
    volatile uint32_t AHB2ENR;
    volatile uint32_t AHB3ENR;
    volatile uint32_t RESERVED4;
    volatile uint32_t APB1ENR1;
    volatile uint32_t APB1ENR2;
    volatile uint32_t APB2ENR;
} rcc_regs_t;

typedef struct
{
    volatile uint32_t MODER;
    volatile uint32_t OTYPER;
    volatile uint32_t OSPEEDR;
    volatile uint32_t PUPDR;
    volatile uint32_t IDR;
    volatile uint32_t ODR;
    volatile uint32_t BSRR;
    volatile uint32_t LCKR;
    volatile uint32_t AFR[2];
    volatile uint32_t BRR;
} gpio_regs_t;

typedef struct
{
    volatile uint32_t CR1;
    volatile uint32_t CR2;
    volatile uint32_t CR3;
    volatile uint32_t BRR;
    volatile uint32_t GTPR;
    volatile uint32_t RTOR;
    volatile uint32_t RQR;
    volatile uint32_t ISR;
    volatile uint32_t ICR;
    volatile uint32_t RDR;
    volatile uint32_t TDR;
} usart_regs_t;

#define RCC_BASE_ADDR 0x40021000UL
#define GPIOA_BASE_ADDR 0x48000000UL
#define USART2_BASE_ADDR 0x40004400UL

#define RCC ((rcc_regs_t*)RCC_BASE_ADDR)
#define GPIOA ((gpio_regs_t*)GPIOA_BASE_ADDR)
#define USART2 ((usart_regs_t*)USART2_BASE_ADDR)

#define RCC_AHB2ENR_GPIOAEN (1UL << 0)
#define RCC_APB1ENR1_USART2EN (1UL << 17)

#define USART_CR1_UE (1UL << 0)
#define USART_CR1_RE (1UL << 2)
#define USART_CR1_TE (1UL << 3)

#define USART_ISR_RXNE_RXFNE (1UL << 5)
#define USART_ISR_TXE_TXFNF (1UL << 7)
#define USART_ISR_TC (1UL << 6)

static measurement_t g_meas;
static pwm_command_t g_last_pwm;
static float g_dt = 0.0001f;
static int g_enabled = 0;

static char g_rx_line[128];
static volatile unsigned int g_rx_line_length = 0;
static volatile int g_rx_line_ready = 0;

static void board_usart2_init(void)
{
    RCC->AHB2ENR |= RCC_AHB2ENR_GPIOAEN;
    RCC->APB1ENR1 |= RCC_APB1ENR1_USART2EN;

    GPIOA->MODER &= ~((3UL << (2UL * 2UL)) | (3UL << (3UL * 2UL)));
    GPIOA->MODER |= ((2UL << (2UL * 2UL)) | (2UL << (3UL * 2UL)));

    GPIOA->AFR[0] &= ~((0xFUL << (2UL * 4UL)) | (0xFUL << (3UL * 4UL)));
    GPIOA->AFR[0] |= ((7UL << (2UL * 4UL)) | (7UL << (3UL * 4UL)));

    USART2->CR1 = 0UL;
    USART2->CR2 = 0UL;
    USART2->CR3 = 0UL;

    USART2->BRR = 139UL;

    USART2->CR1 = USART_CR1_RE | USART_CR1_TE;
    USART2->CR1 |= USART_CR1_UE;
}

static float wrap_pi(float x)
{
    while (x > 3.14159265359f)
    {
        x -= 6.28318530718f;
    }
    while (x < -3.14159265359f)
    {
        x += 6.28318530718f;
    }
    return x;
}

static float fast_sinf(float x)
{
    x = wrap_pi(x);
    const float x2 = x * x;
    return x * (1.0f - x2 * (1.0f / 6.0f) + x2 * x2 * (1.0f / 120.0f));
}

void board_init(void)
{
    g_meas.ia = 0.0f;
    g_meas.ib = 0.0f;
    g_meas.ic = 0.0f;
    g_meas.vbus = 24.0f;
    g_meas.position_mech = 0.0f;
    g_meas.speed_mech = 0.0f;

    g_last_pwm.duty_a = 0.5f;
    g_last_pwm.duty_b = 0.5f;
    g_last_pwm.duty_c = 0.5f;

    g_rx_line_length = 0U;
    g_rx_line_ready = 0;

    board_usart2_init();
}

void board_step_timebase(void)
{
    float torque_like = (g_last_pwm.duty_a - 0.5f) - (g_last_pwm.duty_c - 0.5f);

    if (!g_enabled)
    {
        torque_like = 0.0f;
    }

    g_meas.speed_mech += (10.0f * torque_like - 0.5f * g_meas.speed_mech) * g_dt;
    g_meas.position_mech += g_meas.speed_mech * g_dt;

    const float angle = g_meas.position_mech;
    const float current_mag = 4.0f * torque_like;

    g_meas.ia = current_mag * fast_sinf(angle);
    g_meas.ib = current_mag * fast_sinf(angle - 2.09439510239f);
    g_meas.ic = -(g_meas.ia + g_meas.ib);

    g_meas.vbus = 24.0f;
}

float board_get_dt(void)
{
    return g_dt;
}

measurement_t board_get_measurement(void)
{
    return g_meas;
}

void board_apply_pwm(const pwm_command_t* pwm)
{
    if (pwm == 0)
    {
        return;
    }

    g_last_pwm = *pwm;
}

int board_uart_read_line(char* out, size_t out_len)
{
    if (out == 0 || out_len == 0U)
    {
        return 0;
    }

    while ((USART2->ISR & USART_ISR_RXNE_RXFNE) != 0UL)
    {
        const char ch = (char)(USART2->RDR & 0xFFUL);

        if (ch == '\r' || ch == '\n')
        {
            if (g_rx_line_length > 0U)
            {
                g_rx_line[g_rx_line_length] = '\0';
                g_rx_line_ready = 1;
                break;
            }
        }
        else if (g_rx_line_length < (sizeof(g_rx_line) - 1U))
        {
            g_rx_line[g_rx_line_length++] = ch;
        }
        else
        {
            g_rx_line_length = 0U;
        }
    }

    if (g_rx_line_ready == 0)
    {
        return 0;
    }

    const size_t max_copy = out_len - 1U;
    size_t copy_len = (size_t)g_rx_line_length;
    if (copy_len > max_copy)
    {
        copy_len = max_copy;
    }

    memcpy(out, g_rx_line, copy_len);
    out[copy_len] = '\0';

    g_rx_line_length = 0U;
    g_rx_line_ready = 0;
    return 1;
}

void board_uart_write(const char* text)
{
    if (text == 0)
    {
        return;
    }

    for (size_t i = 0U; text[i] != '\0'; ++i)
    {
        while ((USART2->ISR & USART_ISR_TXE_TXFNF) == 0UL)
        {
        }
        USART2->TDR = (uint8_t)text[i];
    }

    while ((USART2->ISR & USART_ISR_TC) == 0UL)
    {
    }
}

void board_set_enabled(int enabled)
{
    g_enabled = enabled;
}
