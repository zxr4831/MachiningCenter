# 加工中心 H743 主站

SOEM 主站模块同步自独立台架仓库 `stm32-soem-cubeide` 的 `eb1a00334e4a70e99b01a0ee7182d8746f1209d3`。
整机由 `Core/Src/main.c` 初始化数控与轴保护参数，`Core/Src/tim.c` 在 1 ms 周期调用主站与插补。

## 板内测试程序

台架无外部程序下发时，`g_nc_start_cmd` 写 `1` 运行 `0001`（XY 方框），写 `2` 运行 `0002`（先单轴 Z 下行／回退，再走两段 XYZ 联动，末段回起点），均为 F60 低速，供逐台核对转向、转数并覆盖三台电机。`0002` 与桌面 `resource/O0002.txt` 无关，Z 只走 2 mm 且未建立参考点，装刀后不可直接使用。

## 轴层只读监视

TX PDO 由 7 字节扩为 13 字节，末尾读入 `0x603F` 报警码与 `0x60FD` 数字输入，供调试观察及后续回零、报警映射使用。`axis_getErrorCode()` / `axis_getDigitalInputs()` 为读取接口；数字输入位：Bit0 = 负限位（NOT），Bit1 = 正限位（POT），Bit2 = 原点（HM_REF），未接开关时读数恒为 0。

## 源码注释约定

- 变量用途标签：
  - `[调试写入]`：CubeIDE 调试窗口手动改值触发动作（消费后清零）
  - `[调试观测]`：纯统计或监控量，不参与停机控制
  - `[运行/观测]`：参与业务保护或状态机，同时方便调试观察
  - `[运行]`：纯内部状态机或保护逻辑使用
- 周期耗时分层：
  - `[层1]`：`axis_interface.c` 内轴层单拍耗时（DWT）与相邻两拍入口间隔（TIM2）
  - `[层2]`：`machine_control.c` 内 `mc_runCycle()` 整组耗时（含层 1 与整组联锁，TIM2）
  - `[层3]`：`tim.c` 内 `TIM3` 回调总控制耗时（含层 2 与数控插补，TIM2）
- 两块轴数据区：`app_soem.c` 的 `s_cIoMap` 是 SOEM 收发 EtherCAT 帧的原始 PDO 映射区；`axis_interface.c` 的 `s_SAxisDrivers[]` 是轴层本地状态与目标缓存，每拍在 `axis_runSyncCycle()` 中通过 `pucPdoIn`/`pucPdoOut` 与 `s_cIoMap` 双向同步。
