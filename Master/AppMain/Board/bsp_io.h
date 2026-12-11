/**
 * @file         : bsp_io.h
 * @author       : zxr
 * @brief        : 板级安全输入采样（急停、硬限位、原点、外部报警）与 1ms 消抖
 * @note         : 当前阶段只做采样与状态发布，不做联锁停机；联锁在下一阶段接入。
 */
#ifndef BSP_IO_H
#define BSP_IO_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C"
{
#endif

/* zxr: 输入信号编号，顺序与 nc 层报警/停机判断的轴序一致（X=0，Y=1，Z=2）。 */
typedef enum
{
    BSP_IN_ESTOP = 0,
    BSP_IN_LIMIT_X_POS,
    BSP_IN_LIMIT_X_NEG,
    BSP_IN_LIMIT_Y_POS,
    BSP_IN_LIMIT_Y_NEG,
    BSP_IN_LIMIT_Z_POS,
    BSP_IN_LIMIT_Z_NEG,
    BSP_IN_HOME_X,
    BSP_IN_HOME_Y,
    BSP_IN_HOME_Z,
    BSP_IN_SERVO_ALARM,
    BSP_IN_COUNT
} BSP_INPUT_ID;

/* zxr: 消抖时间（ms）。采样在 1ms 周期执行，计数满此值才认可电平变化。 */
#define BSP_IO_DEBOUNCE_MS 5U

    /* 上电初始化：按 bsp_board_pins.h 配置已接线输入的时钟、模式和上下拉。未接线项跳过。 */
    void bsp_io_init(void);

    /* 1ms 周期采样与消抖，挂载于 TIM3 回调入口，仅更新状态。 */
    void bsp_io_sample(void);

    /* 读取消抖后的有效状态（true=已触发）。 */
    bool bsp_io_isActive(BSP_INPUT_ID eInput);

    /* 已触发信号位图，位号与 BSP_INPUT_ID 一致，供状态快照打印。 */
    uint16_t bsp_io_getActiveMask(void);

    /* 已接线信号位图，位号与 BSP_INPUT_ID 一致；占位项为 0，便于识别未配置信号。 */
    uint16_t bsp_io_getConfiguredMask(void);

#ifdef __cplusplus
}
#endif

#endif /* BSP_IO_H */
