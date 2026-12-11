/**
 * @file         : bsp_board_pins.h
 * @author       : zxr
 * @brief        : 板级安全输入引脚映射表（全板唯一的引脚/极性定义）
 * @note         : 当前为占位配置：端口写 0 表示该信号尚未接线，采样恒为无效。
 *                 现场接线后只改本文件，bsp_io.c 的采样与消抖逻辑不变。
 */
#ifndef BSP_BOARD_PINS_H
#define BSP_BOARD_PINS_H

#include "stm32h7xx_hal.h"

/* ==================== 急停 ==================== */
#define BSP_ESTOP_PORT 0
#define BSP_ESTOP_PIN 0U
#define BSP_ESTOP_ACTIVE_LEVEL 0U /* 1=高电平有效，0=低电平有效 */
#define BSP_ESTOP_PULL GPIO_PULLUP /* 上下拉独立配置（常闭 NC 接地急停可配高有效 + GPIO_PULLUP，断线自动触发） */

/* ==================== X 轴硬限位 ==================== */
#define BSP_LIMIT_X_POS_PORT 0
#define BSP_LIMIT_X_POS_PIN 0U
#define BSP_LIMIT_X_POS_ACTIVE_LEVEL 0U
#define BSP_LIMIT_X_POS_PULL GPIO_PULLUP

#define BSP_LIMIT_X_NEG_PORT 0
#define BSP_LIMIT_X_NEG_PIN 0U
#define BSP_LIMIT_X_NEG_ACTIVE_LEVEL 0U
#define BSP_LIMIT_X_NEG_PULL GPIO_PULLUP

/* ==================== Y 轴硬限位 ==================== */
#define BSP_LIMIT_Y_POS_PORT 0
#define BSP_LIMIT_Y_POS_PIN 0U
#define BSP_LIMIT_Y_POS_ACTIVE_LEVEL 0U
#define BSP_LIMIT_Y_POS_PULL GPIO_PULLUP

#define BSP_LIMIT_Y_NEG_PORT 0
#define BSP_LIMIT_Y_NEG_PIN 0U
#define BSP_LIMIT_Y_NEG_ACTIVE_LEVEL 0U
#define BSP_LIMIT_Y_NEG_PULL GPIO_PULLUP

/* ==================== Z 轴硬限位 ==================== */
#define BSP_LIMIT_Z_POS_PORT 0
#define BSP_LIMIT_Z_POS_PIN 0U
#define BSP_LIMIT_Z_POS_ACTIVE_LEVEL 0U
#define BSP_LIMIT_Z_POS_PULL GPIO_PULLUP

#define BSP_LIMIT_Z_NEG_PORT 0
#define BSP_LIMIT_Z_NEG_PIN 0U
#define BSP_LIMIT_Z_NEG_ACTIVE_LEVEL 0U
#define BSP_LIMIT_Z_NEG_PULL GPIO_PULLUP

/* ==================== 回零原点开关 ==================== */
#define BSP_HOME_X_PORT 0
#define BSP_HOME_X_PIN 0U
#define BSP_HOME_X_ACTIVE_LEVEL 0U
#define BSP_HOME_X_PULL GPIO_PULLUP

#define BSP_HOME_Y_PORT 0
#define BSP_HOME_Y_PIN 0U
#define BSP_HOME_Y_ACTIVE_LEVEL 0U
#define BSP_HOME_Y_PULL GPIO_PULLUP

#define BSP_HOME_Z_PORT 0
#define BSP_HOME_Z_PIN 0U
#define BSP_HOME_Z_ACTIVE_LEVEL 0U
#define BSP_HOME_Z_PULL GPIO_PULLUP

/* ==================== 伺服/变频器外部报警 ==================== */
#define BSP_SERVO_ALARM_PORT 0
#define BSP_SERVO_ALARM_PIN 0U
#define BSP_SERVO_ALARM_ACTIVE_LEVEL 0U
#define BSP_SERVO_ALARM_PULL GPIO_PULLUP

#endif /* BSP_BOARD_PINS_H */
