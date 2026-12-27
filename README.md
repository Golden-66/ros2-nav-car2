# ros2-nav-car2：底盘控制固件重构与 SIL/ROS 2 联调

基于 [wqh001-edu/ros2-nav-car](https://github.com/wqh001-edu/ros2-nav-car) 的嵌入式主线重构工程：采用 **STM32F407（原生 bxCAN 1 Mbps）主控 + 成品 CAN 无刷/FOC 伺服模组** 分层架构，围绕纯 CMSIS 寄存器驱动、全静态 FreeRTOS 确定性调度、真实相电流故障保护、固件在环仿真（SIL）与 ROS 2 链路诊断构建可验证的个人工程闭环。

**当前状态**：纯 C 控制/协议/CAN 伺服核心、纯 CMSIS `bxCAN1`/DMA 串口/DWT 底层、裸机与全静态 FreeRTOS 双入口、ASan/UBSan 单测及双伺服虚拟 CAN SIL 已完成编译与自动化验证；**实物硬件台架待按清单核对上板并回填实测数据**。

---

## 仓库结构（单一事实源）

```text
common/               # 共享纯 C99 协议 (CRC16-CCITT-FALSE, seq, DWT/CAN/栈水位遥测) 与 CAN 伺服编解码 (can_servo.c)
firmware_stm32/
  App/                # 零寄存器/OS 依赖的控制核 (app.c, pid.c, config.h), 单片机与 PC SIL 共用
  Src/ Inc/           # 纯 CMSIS 寄存器级 BSP (168MHz 时钟, bxCAN1 1Mbps, DMA 串口, DWT, 裸机/FreeRTOS 双入口)
tests/                # 宿主机 C11 + ASan/UBSan 单元测试 (协议 2000万字节 fuzz / 13-bit 多圈展开 / 电流堵转与CAN离线)
sim/                  # 固件在环仿真 (virtual_mcu.py 编译真实 C 固件核心 + 双路虚拟 CAN FOC 伺服接入 PTY 与 Nav2)
scripts/              # 台架速度+相电流阶跃记录 (step_test.py) 与 DWT/CAN/栈水位/看门狗卡死验收工具 (bench_metrics.py)
ros2_ws/              # ROS 2 Humble 底盘驱动 (断线重连 + /diagnostics 全链路监控 + 非零协方差)、URDF、Nav2
docs/                 # bxCAN 接线、终端电阻、电调标定与烧录前检查清单
```

*(已移除未完成的 `hmi_lvgl/` 目录。)*

---

## 一、STM32 嵌入式主线架构

* **原生 bxCAN1（1 Mbps）+ 成品 CAN 伺服分层（纯 CMSIS 寄存器级，无 HAL）**：
  * 时钟树：8 MHz HSE → 168 MHz PLL（待实板确认晶振丝印；`APB1 = 42 MHz`），HSE 失败自动回退 HSI+PLL 并置位 `PROTO_ST_HSE_FAILED`。
  * `bxCAN1`（[firmware_stm32/Src/can.c](firmware_stm32/Src/can.c)）：`BRP=3, TS1=11tq, TS2=2tq, SJW=1tq` 精确 1.000 Mbps（采样点 85.7%）；Filter Bank 0 配置 16-bit ID List 硬件过滤仅放行 `0x201/0x202` 进入 FIFO0；**禁用盲目自动恢复（`ABOM=0`）**，在软件侧实现受控冷却 Bus-Off 恢复并计数上报；提供 `make CAN_LOOPBACK=1` 裸板内部回环自测模式。
  * 双环分工与真实电流保护（[common/can_servo.c](common/can_servo.c)、[firmware_stm32/App/app.c](firmware_stm32/App/app.c)）：伺服电调执行 20 kHz FOC 电流内环，F407 主控执行 100 Hz 速度外环（微分先行增量式 PID 输出目标转矩电流 `Iq`）与 13-bit 磁编码器多圈展开；基于真实相电流、转速、温度与 CAN 心跳实现三级锁存保护（`|Iq| >= 4.0 A` 且低速持续 `500 ms` 堵转、`|Iq| >= 7.5 A` 持续 `100 ms` 过流、任一伺服 `100 ms` 离线或 Bus-Off、电机 `>= 80 °C` 过温），故障立即下发 `0x200` 零电流帧，仅零速 + CAN 在线 + 温度正常 + 带魔数清故障命令可解除。
  * DMA 异步串口：`USART1`（`PB6/PB7`, `115200 8N1`），RX 采用 `DMA2 Stream2` Circular + `HT/TC/IDLE` + `EIE` 硬件错误统计，TX 采用 `DMA2 Stream7` 非阻塞发送。
* **裸机基线 vs. 全静态 FreeRTOS 双构建**：
  * `make`：编译裸机基线固件（`firmware.bin`），内置 `DWT->CYCCNT` 周期最大偏差与 WCET 统计；
  * `make RTOS=1`：编译全静态 FreeRTOS 固件（`firmware_rtos.bin`，关闭动态分配 `pvPortMalloc=0`），`TIM6` 中断通知 `ControlTask`、`USART1/DMA` 通知 `CommTask`、`MonitorTask` 负责受控 Bus-Off 恢复 + 汇总多任务心跳位图喂 IWDG + 采集各任务栈最低剩余量（HighWaterMark）。

### 编译与台架验收

```bash
cd firmware_stm32
make deps                 # 拉取 CMSIS 5.9.0 / cmsis_device_f4 / FreeRTOS-Kernel V11.1.0
make                      # 裸机基线 firmware.bin
make RTOS=1               # 全静态 FreeRTOS firmware_rtos.bin
make CAN_LOOPBACK=1       # 裸板 bxCAN 内部回环自测 (无需收发器/电机)
```

烧录与上电前必须按 [docs/hardware_wiring.md](docs/hardware_wiring.md) 核对晶振丝印、CAN 终端电阻并执行分步上电；**打断点前必须断开伺服动力电源**。

```bash
# 1. 采集裸机基线或 FreeRTOS 的 DWT 时序、bxCAN 状态与栈最低剩余量
python3 scripts/bench_metrics.py --port /dev/ttyUSB0 --mode monitor --seconds 60 --cmd-hz 20

# 2. 逐个人为卡死每个任务 (1=Control, 2=Comm, 3=Monitor) 验证位图 IWDG 复位
python3 scripts/bench_metrics.py --port /dev/ttyUSB0 --mode hang-test --task 1

# 3. 架空电机记录速度阶跃 + 真实相电流 Iq 双曲线 (CSV + PNG)
python3 scripts/step_test.py --port /dev/ttyUSB0 --speed 0.3 --kp 12 --ki 1.5 --out bench_run1
```

---

## 二、宿主单测、双伺服 SIL 与 ROS 2 链路诊断

```bash
# 1. 宿主机 C11 + ASan/UBSan 单元测试 (protocol + can_servo + app)
make -C tests test

# 2. 虚拟单片机 (编译真实 C 固件核心 + 双路虚拟 CAN 伺服电调接入 /tmp/car)
python3 sim/virtual_mcu.py
```

ROS 2 `base_driver`（[base_driver.cpp](ros2_ws/src/car_bringup/src/base_driver.cpp)）在原有串口协议驱动基础上补齐：部分写重试、1 s 无有效帧自动重连、退出主动发零速帧、非零里程计协方差、`wheel_debug`（含真实相电流 `Iq`）以及 `/diagnostics`（实时上报上下行丢帧、CRC 错、CAN 错误/Bus-Off 次数、电机最高温度、DWT 抖动/WCET 与 RTOS 栈水位）。

```bash
bash scripts/setup_env.sh && source /opt/ros/humble/setup.bash
cd ros2_ws && colcon build && source install/setup.bash && cd ..
bash sim/run.sh static 10     # 或 box / moving
```

### 历史 2D 动态避障对照实验（归档）

此前在 6m×4m 房间进行的 2D 仿真与 `yield_node` 预测让行对照实验数据保留在 `sim/results/`（不加让行 37/50 无碰撞，开启 `yield_node` 47/50 无碰撞，Fisher 精确检验 p≈0.012；`collision_monitor` 对照组 16/20 vs 16/20 未见改善，默认关闭）。
