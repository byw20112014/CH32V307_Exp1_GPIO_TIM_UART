# CH32V307 实验 1：GPIO、TIM6、UART1 综合实验

本项目使用 CH32V307VCT6（MounRiver Studio 3 / NoneOS 模板）实现 6 路 LED 流水灯、TIM6 周期定时、UART1 串口指令调速以及多种流水灯模式。

## 功能概览

- PA0~PA5 驱动 6 路 LED，高电平点亮，默认 500 ms 单向流水。
- TIM6 产生 500 ms 更新中断，通过修改预分频值 PSC 在 20~5000 ms 范围调整切换周期。
- UART1（PA9/PA10，115200-8-N-1）接收命令行指令，支持调速、切换模式、暂停/恢复、状态查询。
- 6 种流水灯模式：单向流水、双向往复、双向汇聚、奇偶交替、全亮全灭、累积填充。
- PA6 可选按键：按下切换暂停/恢复（内部上拉，20 ms 软件消抖）。

## 硬件接线

| 功能 | 引脚 | 接法 |
| --- | --- | --- |
| LED0~LED5 | PA0~PA5 | 推挽输出，高电平点亮；LED 正极接 PAx，负极经 220 Ω 电阻接 GND |
| UART1 TX | PA9 | 接 USB 转串口模块 RXD |
| UART1 RX | PA10 | 接 USB 转串口模块 TXD，上拉输入 |
| 共地 | GND | 与 USB 转串口模块 GND 相连 |
| 按键（可选） | PA6 | 按键一端接 PA6，另一端接 GND |

> 若实验板为低电平点亮，将 `main.c` 中的 `LED_ACTIVE_HIGH` 改为 `0`。

## 定时参数

- SYSCLK = HCLK = 96 MHz，PCLK1 = 48 MHz，TIM6 计数时钟为 96 MHz。
- 定时周期：`T = (PSC + 1) × (ARR + 1) / 96 MHz`。
- 固定 `ARR = 9999`，则 `PSC + 1 = 9.6 × T(ms)`；设定值四舍五入到 5 ms 的整数倍。
- 默认 500 ms 对应 `PSC = 4799`，`ARR = 9999`。

## 串口指令

串口设置为 115200、8 位数据、1 位停止、无校验，发送时需带换行符（`\r` 或 `\n`）。

| 指令 | 作用 |
| --- | --- |
| `HELP` / `?` | 查看指令列表 |
| `STATUS` | 查询当前模式、速度、PSC/ARR、状态与 LED 位图 |
| `S<ms>` / `SPEED <ms>` | 设置切换间隔（20~5000 ms，自动取整并限幅） |
| `+` / `-` | 加速 / 减速到相邻预设档位 |
| `M<n>` / `MODE <n>` | 切换模式 0~5 |
| `PAUSE` / `P` | 暂停流水灯 |
| `RUN` / `R` | 恢复运行 |

预设速度：20、50、100、200、300、500、800、1000、1500、2000、3000、5000 ms。

流水灯模式位图（bit0 = LED0 = PA0，1 表示点亮）：

| 模式 | 名称 | 位图序列（循环） |
| --- | --- | --- |
| 0 | SINGLE 单向流水 | 01, 02, 04, 08, 10, 20 |
| 1 | BOUNCE 双向往复 | 01, 02, 04, 08, 10, 20, 10, 08, 04, 02 |
| 2 | CONVERGE 双向汇聚 | 21, 12, 0C, 12 |
| 3 | ALTERNATE 奇偶交替 | 15, 2A |
| 4 | FLASH 全亮全灭 | 3F, 00 |
| 5 | FILL 累积填充 | 01, 03, 07, 0F, 1F, 3F, 3E, 3C, 38, 30, 20, 00 |

## 编译与下载

1. 解压 `CH32V307_Exp1_MounRiver_Project.zip`，使用 MounRiver Studio 3 打开其中的工程（工程文件为 `.project` / `.cproject`）。
2. 选择芯片 CH32V307VCT6，编译生成 `obj/CH32V307_Exp1.hex`。
3. 使用 WCH-Link 连接开发板并下载；USB 转串口接 PA9/PA10 与 GND。
4. 打开串口助手，选择对应 COM 口，115200-8-N-1，按复位键后即可观察运行并使用指令控制。

核心实验源码位于 [`main.c`](main.c)，本次编译固件位于 [`CH32V307_Exp1.hex`](CH32V307_Exp1.hex)。

## 实测结果

- 编译：0 error / 0 warning，text 12772 B，data 520 B，bss 2192 B。
- 周期实测（连续读取 `STATUS` 的 LED 位图翻转时间）：500 ms 档平均 500.4 ms，200 ms 档平均 199.9 ms，100 ms 档平均 99.9 ms。
- 6 种模式位图序列、`+`/`-` 档位、超范围限幅、非法指令提示、`PAUSE`/`RUN` 暂停恢复均通过串口验证。
- PA6 按键消抖逻辑已实现，本次测试主要使用串口 `PAUSE`/`RUN` 验证暂停恢复。

## 仓库文件

```
.
├── README.md                               项目说明与实验记录
├── main.c                                  实验核心程序（825 行）
├── CH32V307_Exp1.hex                       编译生成的固件（37,426 B）
├── CH32V307_Exp1_MounRiver_Project.zip     完整 MounRiver Studio 工程
├── fig1_system.png                         硬件连接框图
└── fig2_flow.png                           程序总体流程图
```

`CH32V307_Exp1_MounRiver_Project.zip` 解压后包含完整工程目录：`Core/` 内核驱动、`Debug/` 调试串口与延时、`Ld/` 链接脚本、`Peripheral/` CH32V30x 外设库、`Startup/` 启动文件、`User/` 用户程序，以及 `.cproject` / `.project` 工程文件。