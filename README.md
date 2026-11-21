# 电控组第一次培训作业

STM32F103C8T6 + STM32CubeMX + Keil MDK。五个任务分别用独立工程实现。

## 任务与工程对应

| 任务 | 工程文件夹 | 实现方式 |
|---|---|---|
| 1 | `Task1` | `HAL_Delay` 延时，LED 500ms 周期闪烁（250ms 亮 / 250ms 灭） |
| 2 | `Task2` | TIM2 定时器中断延时，主循环只 `__WFI()`，全程不阻塞 |
| 3 | `Task3` | 按键 EXTI 中断翻转 LED，20ms 时间戳软件消抖 |
| 5（进阶） | `Task5` | 短按（<1s）切常亮/常灭；长按（≥1s）松开进 5Hz 快闪，再长按退出 |
| 6（进阶） | `Task6` | 双击（间隔<500ms）翻转 LED，单击不动作 |

每个工程的作业代码都在 `Core/Src/main.c`。

## 接线

- LED：`PA5` → 1kΩ 电阻 → LED 长脚，LED 短脚 → GND
- 按键：`PA0` → 按键一端，按键另一端 → GND（芯片内部上拉）

## CubeMX 配置（五个工程相同）

- SYS → Debug = Serial Wire
- RCC → HSE = Crystal/Ceramic Resonator，时钟树 8MHz → PLL×9 → 72MHz
- PA5 → GPIO_Output（推挽、低速、初始低电平）
- PA0 → GPIO_EXTI0（双边沿、Pull-up），NVIC 勾选 EXTI line0 interrupt
- 任务 2 的 TIM2 在代码里初始化，CubeMX 无需额外配置

## 编译与下载

Keil 打开 `TaskN/MDK-ARM/TaskN.uvprojx` → `F7` 编译 → `F8` 用 ST-Link 下载。
