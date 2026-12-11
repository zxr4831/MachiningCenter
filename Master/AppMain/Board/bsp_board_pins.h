/**
 * @file         : bsp_board_pins.h
 * @author       : zxr
 * @brief        : 板级安全输入引脚映射表（全板唯一的引脚/极性定义）
 * @note         : 依据阿波罗V2 STM32H743 IO 资源表与底板原理图，选用 P3 排针上
 *                 完全独立（不接外设、无上下拉）的引脚。这些引脚同时接到 LCD 相关
 *                 接口，使用本模块时不得插 RGBLCD/触摸/摄像头模块。
 *                 端口写 0 表示该信号尚未接线；采样恒为无效。
 */
#ifndef BSP_BOARD_PINS_H
#define BSP_BOARD_PINS_H

#include "stm32h7xx_hal.h"

/* 有效电平：1=高电平触发，0=低电平触发；PULL 为 GPIO_NOPULL/GPIO_PULLUP/GPIO_PULLDOWN。
 * 台架短接测试：开关或跳线接 GND 时选低有效 + 上拉。 */

/* ==================== 急停（P3-18，PH6） ==================== */
#define BSP_ESTOP_PORT GPIOH
#define BSP_ESTOP_PIN GPIO_PIN_6
#define BSP_ESTOP_ACTIVE_LEVEL 0U
#define BSP_ESTOP_PULL GPIO_PULLUP /* 常闭 NC 急停接法时可改为高有效 + GPIO_PULLUP，断线自动触发 */

/* ==================== X 轴硬限位（P3-14 / P3-19） ==================== */
#define BSP_LIMIT_X_POS_PORT GPIOH
#define BSP_LIMIT_X_POS_PIN GPIO_PIN_7
#define BSP_LIMIT_X_POS_ACTIVE_LEVEL 0U
#define BSP_LIMIT_X_POS_PULL GPIO_PULLUP

#define BSP_LIMIT_X_NEG_PORT GPIOH
#define BSP_LIMIT_X_NEG_PIN GPIO_PIN_9
#define BSP_LIMIT_X_NEG_ACTIVE_LEVEL 0U
#define BSP_LIMIT_X_NEG_PULL GPIO_PULLUP

/* ==================== Y 轴硬限位（P3-15 / P3-20） ==================== */
#define BSP_LIMIT_Y_POS_PORT GPIOH
#define BSP_LIMIT_Y_POS_PIN GPIO_PIN_10
#define BSP_LIMIT_Y_POS_ACTIVE_LEVEL 0U
#define BSP_LIMIT_Y_POS_PULL GPIO_PULLUP

#define BSP_LIMIT_Y_NEG_PORT GPIOH
#define BSP_LIMIT_Y_NEG_PIN GPIO_PIN_11
#define BSP_LIMIT_Y_NEG_ACTIVE_LEVEL 0U
#define BSP_LIMIT_Y_NEG_PULL GPIO_PULLUP

/* ==================== Z 轴硬限位（P3-37 / P3-36） ==================== */
#define BSP_LIMIT_Z_POS_PORT GPIOH
#define BSP_LIMIT_Z_POS_PIN GPIO_PIN_13
#define BSP_LIMIT_Z_POS_ACTIVE_LEVEL 0U
#define BSP_LIMIT_Z_POS_PULL GPIO_PULLUP

#define BSP_LIMIT_Z_NEG_PORT GPIOH
#define BSP_LIMIT_Z_NEG_PIN GPIO_PIN_14
#define BSP_LIMIT_Z_NEG_ACTIVE_LEVEL 0U
#define BSP_LIMIT_Z_NEG_PULL GPIO_PULLUP

/* ==================== 回零原点开关（P3-35 / P3-32 / P3-33） ==================== */
#define BSP_HOME_X_PORT GPIOH
#define BSP_HOME_X_PIN GPIO_PIN_15
#define BSP_HOME_X_ACTIVE_LEVEL 0U
#define BSP_HOME_X_PULL GPIO_PULLUP

#define BSP_HOME_Y_PORT GPIOI
#define BSP_HOME_Y_PIN GPIO_PIN_0
#define BSP_HOME_Y_ACTIVE_LEVEL 0U
#define BSP_HOME_Y_PULL GPIO_PULLUP

#define BSP_HOME_Z_PORT GPIOI
#define BSP_HOME_Z_PIN GPIO_PIN_1
#define BSP_HOME_Z_ACTIVE_LEVEL 0U
#define BSP_HOME_Z_PULL GPIO_PULLUP

/* ==================== 伺服/变频器外部报警（P3-34，PI2） ==================== */
#define BSP_SERVO_ALARM_PORT GPIOI
#define BSP_SERVO_ALARM_PIN GPIO_PIN_2
#define BSP_SERVO_ALARM_ACTIVE_LEVEL 0U
#define BSP_SERVO_ALARM_PULL GPIO_PULLUP

#endif /* BSP_BOARD_PINS_H */
