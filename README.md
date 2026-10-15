# TC264D 四轴飞控 · Flight Controller v2.0

> 基于英飞凌 AURIX **TC264D** 的四轴飞行器飞控软件。
> 光流 + ToF 组合定位定高，Mahony 四元数姿态解算，四层串级 PID（含积分分离），
> 全部控制在 **2 ms 定时中断** 内调度。
> 用于「飞跃雷区」赛题的飞行平台，整机完成校赛赛程（约 70 s，十盏灯）。

开发环境：AURIX Development Studio v1.8.0 / v1.10.2 · TASKING TriCore 编译器
开发周期：2026.01.05 – 2026.05.21（开发日志见 `code/日志.txt`）

本仓库已**恢复交付快照中被注释的飞行初始化链**（IMU / 遥控 / 系统 tick / 状态音 / 上电状态），
共 40 行改动，逐条说明见 **第六节**。

---

## 一、硬件平台

| 类别 | 型号 / 接口 | 说明 |
| :--- | :--- | :--- |
| 主控 | Infineon **TC264D**（AURIX，双 TriCore TC1.6，200 MHz） | 逐飞 TC264D 核心板 |
| 姿态传感器 | **IMU660RA**（硬件 SPI1） | 三轴陀螺 + 三轴加速度 |
| 高度传感器 | **DL1B** ToF（逐飞库驱动） | 定高环反馈 |
| 备用测距 | **TF-Luna** 激光雷达（UART3，115200） | 交付快照中未启用 |
| 光流 | **LC307** 光流模块（UART3，19200） | 水平位置/速度反馈 |
| 遥控 | **NRF24L01**（硬件 SPI1 + 外部中断） | 半双工，6 通道手柄 |
| 调试链路 | **CH9141** 蓝牙转串口（无线转串口模块，UART2） | 参数在线调参、状态打印 |
| 动力 | 4 × 电调 + 4 × 无刷电机（PWM 50 Hz，1–2 ms 脉宽） | 四轴 X 构型 |
| 人机交互 | 4 × 按键 + 有源蜂鸣器 | 解锁/上锁/一键降落；蜂鸣器按飞行状态给出不同提示音 |

PWM 通道分配（`code/hal_init.h`）：
`PWMA = ATOM1_CH3_P15_0` · `PWMB = ATOM1_CH1_P21_3` · `PWMC = ATOM3_CH0_P00_9` · `PWMD = ATOM1_CH6_P02_6`

---

## 二、软件架构

```
Flight Controller_v2.0/
├── code/                    ← 自研应用代码（约 150 KB）
│   ├── app_config.h             版本与编译开关
│   ├── app_system.c/.h          系统初始化 + 状态机（INIT/READY/FLYING/LANDING/ERROR/DEBUG）
│   ├── hal_init.c/.h            外设初始化：UART / SPI / CAN / PWM / GPIO
│   ├── hal_interrupt.c/.h       ★ 2 ms PIT 中断回调，全部控制律在此调度
│   ├── hal_motor.c/.h           电机 PWM 输出
│   ├── hal_buzzer.c/.h          蜂鸣器状态提示
│   ├── hal_nrf24l01.c/.h        NRF24L01 硬件层
│   ├── hal_can.c/.h             CAN 框架（未实现）
│   ├── mw_attitude.c/.h         姿态解算（四元数 / 互补滤波 / 快速数学近似）
│   ├── mw_control.c/.h          PID 控制器、四层串级控制、四轴混控
│   ├── mw_filter.c/.h           卡尔曼滤波、静态零偏估计
│   ├── mw_LC307.c/.h            光流模块协议解析
│   ├── mw_tof.c/.h              DL1B ToF 数据封装
│   ├── mw_TFLuna.c/.h           TF-Luna 激光雷达驱动
│   ├── mw_nrf24l01.c/.h         NRF24L01 遥控协议（打包/解包）
│   ├── mw_uart.c/.h             串口工具
│   └── 日志.txt / 各模块使用说明.txt / 推荐IO分配.txt    开发日志与硬件笔记
├── user/
│   ├── cpu0_main.c              core0 入口
│   ├── cpu1_main.c              core1 入口（预留未使用）
│   ├── isr.c                    中断向量与回调分发
│   └── isr_config.h             中断优先级配置
├── libraries/                   逐飞 TC264 开源库 + 英飞凌 iLLD（第三方，约 17 MB）
├── .cproject / .project         ADS 工程定义
└── Lcf_Tasking_Tricore_Tc.lsl   链接脚本
```

分层约定：`hal_*` 只碰寄存器与外设 → `mw_*` 只做算法与协议 → `app_*` 负责初始化与状态机。

---

## 三、控制链路（四层串级 + 定高并联）

`code/hal_interrupt.c` 中的 `CC60_Pit_Ch0_Callback()` 由 **2 ms PIT** 触发，
内部用计数器 `PID_Cnt` 分频，各环以不同周期运行：

| 环节 | 分频 | 实际周期 | 频率 | 输入 → 输出 |
| :--- | :---: | :---: | :---: | :--- |
| 角速度环（内环） | 每拍 | 2 ms | 500 Hz | 目标角速度、陀螺 → 四路 PWM 修正量 |
| 姿态解算 + 角度环（中环） | %3 | 6 ms | 167 Hz | 目标姿态、欧拉角 → 目标角速度 |
| 光流环（外环） | %12 | 24 ms | 42 Hz | 光流速度/位移 → 目标姿态角 |
| 定高环（并联） | %20 | 40 ms | 25 Hz | ToF 高度 → 基础油门 + 高度修正量 |
| 传感器采集 | %10 | 20 ms | 50 Hz | DL1B ToF 取数、按键扫描 |

**姿态解算**：Mahony 显式互补滤波四元数法（`attitude_update_quat_yaw_integrate_optimized`），
并对 yaw 单独做角速度积分以抑制漂移；配套自写快速 `inv_sqrt / sqrt / atan2 / asin` 近似与 `clamp` 限幅，
在无 FPU 高频调用场景下降低中断耗时。
工程内另保留 `attitude_update_complementary_euler`（一阶互补滤波）与
`attitude_update_quat_yaw_integrate`（非优化四元数）两条通路用于对比实验，
**实际运行的是优化四元数通路**，见 `code/日志.txt` 中 1/9 对三种方案的分析。

**PID 实现**（`mw_control.c` / `pid_controller_t`）：位置式 PID，逐环独立参数，
同时具备 **积分分离**（`sep_threshold`，误差大时暂停积分，避免大偏差下的积分饱和）
与 **双限幅**（`max_integral` 限制积分累积，`max_output` 限制总输出）。

**电机混控**（`control_motor_mixer`，四轴 X 构型）：

```
M1 = T − roll − pitch − yaw + height
M2 = T − roll + pitch + yaw + height
M3 = T + roll + pitch − yaw + height
M4 = T + roll − pitch + yaw + height
```

单路输出限幅 `[300, 850]`。三个姿态通道各自「两正两负」，符合 X 构型混控矩阵的数学要求。
电机物理编号与桨叶转向的对应关系见 `code/日志.txt`（1/29 记录：以单片机下载口方向为机头，
A=西北、B=东北、C=东南、D=西南）。

---

## 四、状态机与操作流程

六个状态（`sys_state_t`）：`INIT → READY → FLYING → LANDING → ERROR`，
另有 `DEBUG`（台架调参态，在 READY 下用蓝牙指令 `TEST` 进入）。
**上电进入 READY**（即飞行路径），详见 6.1 的说明。

| 操作 | 行为 |
| :--- | :--- |
| KEY1 长按 | 解锁（置 `PID_Flag`，电机进入可驱动状态） |
| KEY2 长按 | 上锁 |
| KEY3 | 一键降落（切入缓降，遥控失效） |
| 手柄左摇杆 Y | 油门 / 解锁（`rcdata.L_Y_Value` 到顶时允许切换 FLYING） |
| 手柄左摇杆 X | 偏航（yaw） |
| 手柄右摇杆 X / Y | 前后（pitch）/ 左右（roll） |

蜂鸣器按状态给出不同节奏的提示音（`code/日志.txt` 1/12 有完整定义）；
调试模式下可通过蓝牙串口发送 `A+/A−/B+/B−/C+/C−/D+/D−` 单独增减四路电机 PWM，
用于台架标定电调行程。实测电调启动/停止阈值（`pwm_set_duty` 原始值）：

| 电机 | 启动 | 停止 |
| :---: | :---: | :---: |
| A | 567 | 563 |
| B | 567 | 563 |
| C | 569 | 564 |
| D | 568 | 564 |

---

## 五、我的职责

本项目为**与队友共同开发**（代码共同编写、共同调试，未按模块硬性分工），
本人参与并熟悉控制部分的全部实现链路：姿态解算与滤波、四级 PID 串级结构、
光流/ToF 传感器接入与协议解析、四轴混控与电调标定、中断调度与整机联调。

---

## 六、功能恢复说明与已知限制

**已实机验证**：四轴整机完成「飞跃雷区」校赛赛程（约 70 s，十盏灯）。

### 6.1 已恢复的功能

原交付快照是为**单独调试光流与 ToF 链路**而改的，把飞行必需的初始化链注释掉了。
本仓库已把这条链路恢复，涉及两个文件、40 行：

| 位置 | 恢复内容 | 作用 |
| :--- | :--- | :--- |
| `hal_init.c` · `hal_spi_init()` | `spi_init(SPI1_NUM, ...)` | NRF24L01 的硬件 SPI1（IMU660RA 走 `SPI_0`，两者不冲突） |
| `app_system.c` · `system_init()` | `imu660ra_init()` + `IMU_Check(Gyro_err)` + 失败转 ERROR | 姿态解算的数据来源 |
| 同上 | `nrf24l01_init()` + `NRF24_RX_Mode()` | 遥控接收链路 |
| `app_system.c` · `system_update()` | `g_sys_status.tick` 刷新 + 溢出补偿 | 遥控失联保护、蜂鸣器状态音都依赖它 |
| 同上 | `mode_change_buzzer()` | 按飞行状态输出不同提示音 |
| 同上 · `SYS_STATE_READY` | NRF 中断读包 → `RxPacket_to_RCData()` → `control_attitude()` | 把遥控通道映射为 `target_attitude` |
| 同上 · `SYS_STATE_FLYING` | `attitude_get_euler()` + `Tof_GetData()` | 实时刷新姿态与高度，供姿态保护与状态切换判断 |
| 同上 | `RC_DataTypeDef rcdata = {0};` | 原为**未初始化局部变量**，而 READY 态在收到第一个遥控包之前就会读它（`rcdata.L_Y_Value >= 253`） |
| 同上 · `system_init()` 末 | 上电状态 `DEBUG` → **`READY`** | 见下方说明 |

恢复时核对并确认无误的两处返回值约定（两处 `if` 判断本身都是对的）：

- `imu660ra_init()`：`1-初始化失败 0-初始化成功` → `if (ret)` 判定失败，正确
- `nrf24l01_init()`：`1:成功, 0:失败` → `if (!ret)` 判定失败，正确

> **关于上电状态**：`SYS_STATE_READY` 是**飞行路径**（读遥控、驱动 `target_attitude`），
> `SYS_STATE_DEBUG` 是**台架调参路径**（蓝牙发 `PID` / `Go`，配合 `handle_tuning_command()` 在线改 PID）。
> 原快照上电进 DEBUG，而代码中**没有任何路径能从 DEBUG 回到 READY**
> （`SYS_STATE_READY` 只在 `FLYING`/`LANDING` 里被赋值），因此原快照实际上无法进入飞行。
> 本仓库改为上电进 READY；在 READY 下用蓝牙发送 `TEST` 仍可随时进入 DEBUG 做台架调试。

### 6.2 有意保持注释的代码

1. **`Luna_Init()`（TF-Luna 激光雷达）**：`mw_TFLuna.h` 与 `mw_LC307.h` **都占用 UART_3
   （P15.6 / P15.7）**，而光流 LC307 是水平位置环的唯一反馈源，两者不可同时启用。
   若改用 TF-Luna 测高，需要先把 `Flow_Init()` 及其 `SensorConfig_Init()` 迁到其他串口。
2. **`SYS_STATE_FLYING` 中的 `all_pid_reset()`**：该函数自身的文档说明其用途是
   「使电机怠速（处于地上）时不会因为地不平而积分累加」，即**地面态专用**。
   在飞行态每个主循环周期调用会把角度/角速度积分项持续清零，故不启用。
3. **`control_update_quaternion_loop()` 与 `pid_q1/q2/q3`**：四元数外环这条通路整体未启用；
   `app_config.h` 里的 `P_CONTROL_CIRCLE` 宏已定义但全工程无引用（惰性）。
   实际角度环走 `control_update_angle_loop()` 欧拉角通路。

### 6.3 交付快照中的既有缺陷（未修改，如实列出）

1. **`Flow_Init()` 是阻塞重试**：`do { Cfg = SensorConfig_Init(BF3901_60hz); printf("%d\n", Cfg); } while (Cfg != 0);`
   —— 上电时光流模块若无响应，会**一直卡在 `system_init()` 里，永远进不到主循环**。
   **接好光流模块之前不要烧录运行这个固件。**
2. **`hal_init.c` 的调试串口宏名有误导**：`hal_uart_init()` 使用的
   `UART1_DEBUG_NUM / UART1_PRINTF_BAUD / UART1_TX_PIN_NUM / UART1_RX_PIN_NUM`
   并不在本文件定义，而是由 `mw_LC307.h` 定义并指向 **UART_3 @ 19200**。
   即此处的「UART1」实际是光流串口，命名与芯片外设编号不一致。
3. **传感器自检失败会中止后续初始化**：IMU 或 NRF24L01 自检不过时，`system_init()` 会
   置 `SYS_STATE_ERROR` 后 `return`，**导致末尾的 `pit_ms_init()` 不执行**（2 ms 控制中断不启动）。
   这是原有的失效保护设计：蜂鸣器与状态机会停在 ERROR、电机不转，但也不会飞。
   调试时先确认模块在线即可。
4. **CPU1 未使用**：`user/cpu1_main.c` 为逐飞模板的空循环，全部逻辑运行在 CPU0；
   双核任务划分是后续可优化项。
5. **CAN / ADC 未实现**：`hal_can.c` 仅有函数框架（`hal_can_init()` 为空实现），
   `hal_adc_init()` 同样为占位。二者在本项目未使用。
6. **部分注释存在编码乱码**：`app_system.c` 等文件在 GBK/UTF-8 之间转换过，
   部分中文注释显示为乱码，**不影响编译与功能**。

### 6.4 编译状态

- 工程**必须导入 AURIX Development Studio 编译**。ADS 附带的 TASKING 非商业授权明确禁止
  独立调用编译器——直接运行 `cctc` 会报
  `F104: protection error: License does not support running as standalone`。
- 仓库中**不含 `Debug/`**（已由 `.gitignore` 排除）。历史上 `Debug/` 里生成的 makefile
  硬编码了**另一台机器的绝对路径**
  （`D:\12.Infineon\AURIX-Studio-1.10.28\AURIX_workspace_1\Flight Controller_v2.0\...`，
  含 `zf_device_config.a` 与全部 `-I` 路径），因此**不能靠残留的 `Debug/` 直接 `make`**；
  导入 ADS 后由构建系统重新生成即可。

---

## 七、构建与烧录

1. AURIX Development Studio → `File → Import → General → Existing Projects into Workspace`
2. Root directory 选本目录（`Flight Controller_v2.0`），工程会自动识别 `.cproject` / `.project`
   - **不要勾选 `Copy projects into workspace`**：勾了会把工程**复制一份**到工作区目录，
     之后在 IDE 里改的就不是本目录这份代码，两边不同步
   - 工作区（workspace）建议放在 ADS 安装目录**之外**，例如 `D:\AURIX_ws`，
     便于备份，也不会随 ADS 升级/重装一起丢失
3. 目标配置选 `Debug` → `Build Project`。烧录用工具栏 Debug 按钮，
   或右键工程 → `Debug As → Debug Configurations` 新建一个
   （`.launch` 是 IDE 本地产物，已由 `.gitignore` 排除，不入库）
4. **上电前确认三件事**：
   - **光流模块（LC307）已连接并供电**，否则 `Flow_Init()` 会阻塞（见 6.3 第 1 条）
   - IMU660RA 与 NRF24L01 已接好，否则 `system_init()` 会停在 ERROR（见 6.3 第 3 条）
   - 遥控器已上电并处于接收模式
5. 硬件接线与引脚分配见 `code/推荐IO分配.txt`；避免使用的引脚（boot 引脚）见 `code/尽量不要使用的引脚.txt`
6. 电调行程、混控、PID 参数等调试结论汇总在 `code/日志.txt`

---

## 八、第三方代码与许可

- `libraries/` 下为**成都逐飞科技 TC264 开源库**（GPL-3.0）与**英飞凌 iLLD / SDK**，
  版权归原作者所有，未作修改的许可声明已随库保留（见 `libraries/doc/`）。
- `user/isr.c`、`user/cpu0_main.c` 等文件基于逐飞模板改写，已保留原始版权声明。
- `code/`、`user/` 下的飞控应用逻辑为本项目自研。

---

## 九、开发日志

`code/日志.txt` 是 2026.01.05 – 05.21 的完整开发日志，记录了：
三种姿态解算方案的横向对比与选型、混控公式的三代演进、遥控通道映射、
蜂鸣器状态音定义、电调行程实测值、pitch 内外环 PID 的逐轮调参与取舍
（2/11 与 2/23 两轮记录中，外环 P 稳定在 3.2 附近、激进可到 5 以上，内环 P 稳定在 0.44 附近、
激进可到 0.6 以上，并据此加入了积分死区），
以及一条被反复强调的教训：**不要在中断中调用串口打印函数**（会阻塞中断、导致变量不更新）。

各环最终固化的 PID 参数（`mw_control.c:283-305`）：

| 环 | Kp | Ki | Kd | 积分上限 | 输出上限 | 积分分离阈值 |
| :--- | ---: | ---: | ---: | ---: | ---: | ---: |
| 定高 | 0.36 | 0.18 | 0.06 | 10000 | 120 | 1350 |
| 光流 roll / pitch | 0.072 | 0.005 | 0 | 500 | 10 | 80 |
| 角度 roll / pitch / yaw | 10.5 / 11.0 / 8.5 | 0 | 0 | 2000 / 8000 / 2000 | 200 | 80 / 70 / 180 |
| 角速度 roll / pitch / yaw | 0.92 / 0.95 / 0.75 | 0.05 / 0.05 / 0.08 | 0.01 / 0.017 / 0 | 1500 | 300 | 200 / 200 / 100 |
