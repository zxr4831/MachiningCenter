/**
 * @file         : bsp_io.c
 * @author       : zxr
 * @brief        : 板级安全输入采样实现：引脚表、初始化、1ms 消抖
 */
#include "bsp_io.h"
#include "bsp_board_pins.h"

#include <stddef.h>

typedef struct
{
    GPIO_TypeDef *port;  /* 0 表示占位未接线 */
    uint16_t pin;
    uint8_t activeLevel; /* 1=高电平触发，0=低电平触发 */
    uint32_t pull;       /* GPIO_NOPULL / GPIO_PULLUP / GPIO_PULLDOWN */
} BSP_INPUT_PIN;

typedef struct
{
    bool stable;    /* 消抖后的有效状态 */
    bool candidate; /* 正在计数的候选状态 */
    uint16_t count; /* 候选状态连续成立的采样次数（1ms/次） */
} BSP_INPUT_STATE;

/* zxr: 全板安全输入表，唯一来源是 bsp_board_pins.h；占位项端口或引脚为 0。 */
static const BSP_INPUT_PIN s_sInputPins[BSP_IN_COUNT] = {
    {BSP_ESTOP_PORT, BSP_ESTOP_PIN, BSP_ESTOP_ACTIVE_LEVEL, BSP_ESTOP_PULL},
    {BSP_LIMIT_X_POS_PORT, BSP_LIMIT_X_POS_PIN, BSP_LIMIT_X_POS_ACTIVE_LEVEL, BSP_LIMIT_X_POS_PULL},
    {BSP_LIMIT_X_NEG_PORT, BSP_LIMIT_X_NEG_PIN, BSP_LIMIT_X_NEG_ACTIVE_LEVEL, BSP_LIMIT_X_NEG_PULL},
    {BSP_LIMIT_Y_POS_PORT, BSP_LIMIT_Y_POS_PIN, BSP_LIMIT_Y_POS_ACTIVE_LEVEL, BSP_LIMIT_Y_POS_PULL},
    {BSP_LIMIT_Y_NEG_PORT, BSP_LIMIT_Y_NEG_PIN, BSP_LIMIT_Y_NEG_ACTIVE_LEVEL, BSP_LIMIT_Y_NEG_PULL},
    {BSP_LIMIT_Z_POS_PORT, BSP_LIMIT_Z_POS_PIN, BSP_LIMIT_Z_POS_ACTIVE_LEVEL, BSP_LIMIT_Z_POS_PULL},
    {BSP_LIMIT_Z_NEG_PORT, BSP_LIMIT_Z_NEG_PIN, BSP_LIMIT_Z_NEG_ACTIVE_LEVEL, BSP_LIMIT_Z_NEG_PULL},
    {BSP_HOME_X_PORT, BSP_HOME_X_PIN, BSP_HOME_X_ACTIVE_LEVEL, BSP_HOME_X_PULL},
    {BSP_HOME_Y_PORT, BSP_HOME_Y_PIN, BSP_HOME_Y_ACTIVE_LEVEL, BSP_HOME_Y_PULL},
    {BSP_HOME_Z_PORT, BSP_HOME_Z_PIN, BSP_HOME_Z_ACTIVE_LEVEL, BSP_HOME_Z_PULL},
    {BSP_SERVO_ALARM_PORT, BSP_SERVO_ALARM_PIN, BSP_SERVO_ALARM_ACTIVE_LEVEL, BSP_SERVO_ALARM_PULL},
};

/* zxr: 采样在 TIM3 中断写、主循环读，全部按 volatile 访问。 */
static volatile BSP_INPUT_STATE s_sInputStates[BSP_IN_COUNT];

static bool bspIsConfigured(const BSP_INPUT_PIN *pSPin) { return pSPin->port != NULL && pSPin->pin != 0U; }

/* zxr: HAL_GPIO_Init 要求端口时钟已开；板级 GPIO 初始化不一定覆盖这些引脚，这里按端口补开。 */
static void bspEnablePortClock(GPIO_TypeDef *port)
{
    if (port == GPIOA)
        __HAL_RCC_GPIOA_CLK_ENABLE();
    else if (port == GPIOB)
        __HAL_RCC_GPIOB_CLK_ENABLE();
    else if (port == GPIOC)
        __HAL_RCC_GPIOC_CLK_ENABLE();
    else if (port == GPIOD)
        __HAL_RCC_GPIOD_CLK_ENABLE();
    else if (port == GPIOE)
        __HAL_RCC_GPIOE_CLK_ENABLE();
    else if (port == GPIOF)
        __HAL_RCC_GPIOF_CLK_ENABLE();
    else if (port == GPIOG)
        __HAL_RCC_GPIOG_CLK_ENABLE();
    else if (port == GPIOH)
        __HAL_RCC_GPIOH_CLK_ENABLE();
    else if (port == GPIOI)
        __HAL_RCC_GPIOI_CLK_ENABLE();
    else if (port == GPIOJ)
        __HAL_RCC_GPIOJ_CLK_ENABLE();
    else if (port == GPIOK)
        __HAL_RCC_GPIOK_CLK_ENABLE();
}

void bsp_io_init(void)
{
    GPIO_InitTypeDef sInit = {0};
    uint8_t i;

    for (i = 0U; i < (uint8_t)BSP_IN_COUNT; i++)
    {
        const BSP_INPUT_PIN *pSPin = &s_sInputPins[i];

        s_sInputStates[i].stable = false;
        s_sInputStates[i].candidate = false;
        s_sInputStates[i].count = 0U;

        if (!bspIsConfigured(pSPin))
        {
            continue;
        }

        bspEnablePortClock(pSPin->port);

        /* zxr: 未接线占位项不会走到这里；上下拉由 bsp_board_pins.h 显式指定，兼容常闭（NC）急停断线保护。 */
        sInit.Pin = pSPin->pin;
        sInit.Mode = GPIO_MODE_INPUT;
        sInit.Pull = pSPin->pull;
        sInit.Speed = GPIO_SPEED_FREQ_LOW;
        HAL_GPIO_Init(pSPin->port, &sInit);
    }
}

void bsp_io_sample(void)
{
    uint8_t i;

    for (i = 0U; i < (uint8_t)BSP_IN_COUNT; i++)
    {
        const BSP_INPUT_PIN *pSPin = &s_sInputPins[i];
        volatile BSP_INPUT_STATE *pSState = &s_sInputStates[i];
        bool bRaw = false;

        if (bspIsConfigured(pSPin))
        {
            GPIO_PinState eLevel = HAL_GPIO_ReadPin(pSPin->port, pSPin->pin);
            bRaw = (eLevel == ((pSPin->activeLevel != 0U) ? GPIO_PIN_SET : GPIO_PIN_RESET));
        }

        if (bRaw == pSState->stable)
        {
            pSState->count = 0U;
        }
        else if (bRaw == pSState->candidate)
        {
            if (++pSState->count >= BSP_IO_DEBOUNCE_MS)
            {
                pSState->stable = bRaw;
                pSState->count = 0U;
            }
        }
        else
        {
            pSState->candidate = bRaw;
            pSState->count = 1U;
        }
    }
}

bool bsp_io_isActive(BSP_INPUT_ID eInput)
{
    if ((uint8_t)eInput >= (uint8_t)BSP_IN_COUNT)
    {
        return false;
    }
    return s_sInputStates[eInput].stable;
}

uint16_t bsp_io_getActiveMask(void)
{
    uint16_t usMask = 0U;
    uint8_t i;

    for (i = 0U; i < (uint8_t)BSP_IN_COUNT; i++)
    {
        if (s_sInputStates[i].stable)
        {
            usMask |= (uint16_t)(1U << i);
        }
    }
    return usMask;
}

uint16_t bsp_io_getConfiguredMask(void)
{
    uint16_t usMask = 0U;
    uint8_t i;

    for (i = 0U; i < (uint8_t)BSP_IN_COUNT; i++)
    {
        if (bspIsConfigured(&s_sInputPins[i]))
        {
            usMask |= (uint16_t)(1U << i);
        }
    }
    return usMask;
}
