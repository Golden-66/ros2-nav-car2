# ROS 2 差速小车底盘控制与导航（STM32F407 + ROS 2）

基于 [wqh001-edu/ros2-nav-car](https://github.com/wqh001-edu/ros2-nav-car) 重构：以 **STM32F407 纯 CMSIS 嵌入式固件与硬件台架实测** 为主线，**固件在环仿真（SIL）与 ROS 2 链路诊断/导航** 为扩展。

**当前状态**：固件分层、DMA 串口、CRC16/帧序号协议、TB6612 堵转保护、裸机/全静态 FreeRTOS 双入口、DWT 时序统计及宿主单测/SIL 已完成代码实现；**实物硬件台架待按清单核对上板并回填实测数据**。

---

## 仓库结构（单一事实源）

```text
common/               # 共享二进制协议 (CRC16-CCITT-FALSE, seq, 故障/复位位, DWT/栈水位遥测)
firmware_stm32/
  App/                # 零寄存器依赖的纯 C 控制核心 (app.c, pid.c, config.h), 单片机与 PC 共用
  Src/ Inc/           # 纯 CMSIS 寄存器级 BSP (168MHz 时钟, DMA 串口, TB6612, 编码器, DWT, 裸机/FreeRTOS 双入口)
tests/                # 宿主机 C11 单元测试 (ASan/UBSan + 2000 万字节协议 fuzz + 堵转/清故障/指标用例)
sim/                  # 固件在环仿真 (virtual_mcu.py 编译真实 App/ 与 common/ 接入虚拟串口与 Nav2)
scripts/              # 台架阶跃响应 (step_test.py) 与 DWT/栈水位/看门狗卡死验收工具 (bench_metrics.py)
ros2_ws/              # ROS 2 Humble 底盘驱动 (断线重连 + /diagnostics + 非零协方差)、URDF、Nav2
docs/                 # 硬件接线、编码器三态规范与烧录前检查清单
```

*(已移除未完成的 `hmi_lvgl/` 目录。)*

---

## 一、STM32 嵌入式主线设计

* **纯 CMSIS 寄存器级 BSP（无 HAL）**：
  * 时钟：8 MHz HSE → 168 MHz PLL（待实板确认晶振丝印），HSE 起振超时自动退回 HSI+PLL 并置位 `PROTO_ST_HSE_FAILED`。
  * 电机驱动：TB6612 `TIM1` 16.8 kHz PWM（`< 100 kHz` 上限），默认 `PWMB` 迁至 `PE11` 避开 `PA9`（待实板确认），正反转过零防毛刺，零速短路刹车，故障锁存拉低 `STBY (PC0)` 硬件断电。
  * 串口通信：`USART1`（`PB6/PB7`, `115200 8N1`），RX 采用 `DMA2 Stream2` Circular + `HT/TC` + `IDLE` + `EIE` 错误统计，TX 采用 `DMA2 Stream7` 非阻塞发送。
  * 编码器：`TIM2/TIM3` 4 倍频正交解码，84 MHz 适配滤波窗（`ICxF=8`），默认关闭内部上拉防 5V 推挽倒灌（三态规范见 [docs/hardware_wiring.md](docs/hardware_wiring.md)）。
* **TB6612 软件堵转保护与安全锁存**（[firmware_stm32/App/config.h](firmware_stm32/App/config.h)）：
  * 因 TB6612 无电流采样，采用 `|pwm| >= 600/1000` 且 10 ms 周期 `|delta_cnt| <= 1` 连续持续 `500 ms`（起步前 `200 ms` 屏蔽）判定堵转；
  * 触发后立即置位 `PROTO_ST_STALL` 并拉低 `STBY (PC0)` 切断动力，故障锁存，仅在目标速度为 `0` 且收到带校验魔数的 `PROTO_SYS_CLEAR_FAULT` 后解除。
* **裸机基线 vs. 全静态 FreeRTOS 双构建**：
  * `make`：编译裸机基线固件（`firmware.bin`），内置 `DWT->CYCCNT` 周期最大偏差（Jitter）与最大执行时间（WCET）统计；
  * `make RTOS=1`：编译全静态 FreeRTOS 固件（`firmware_rtos.bin`，`configSUPPORT_DYNAMIC_ALLOCATION = 0`），`TIM6` ISR 直接读取编码器并通过任务通知唤醒 `ControlTask`，`MonitorTask` 汇总所有关键任务心跳位图后才喂 IWDG，并周期上报各任务栈最低剩余量（HighWaterMark）。

### 编译与烧录前检查

```bash
cd firmware_stm32
make deps          # 拉取 CMSIS 5.9.0 / cmsis_device_f4 / FreeRTOS-Kernel V11.1.0
make               # 构建裸机基线 firmware.bin
make RTOS=1        # 构建全静态 FreeRTOS firmware_rtos.bin
```

**上板烧录前必须执行 [docs/hardware_wiring.md](docs/hardware_wiring.md) 中的两项检查**：
1. 核对板载晶振频率（8 MHz vs 25 MHz）；
2. 先断开电机电源核实串口遥测与无 `HSE_FAILED`，示波器核实 16.8 kHz PWM，最后架空车轮再上电机电源；**打断点前必须断开电机电源**。

### 台架验收命令（裸机基线 → FreeRTOS 对比 → 看门狗逐任务卡死 → PID 阶跃）

```bash
# 1. 采集裸机或 FreeRTOS 的 DWT 时序、串口负载与栈最低剩余量
python3 scripts/bench_metrics.py --port /dev/ttyUSB0 --mode monitor --seconds 60 --cmd-hz 20

# 2. 逐个人为卡死每个任务 (1=Control, 2=Comm, 3=Monitor), 确认均触发 IWDG 复位并上报 IWDG_RESET
python3 scripts/bench_metrics.py --port /dev/ttyUSB0 --mode hang-test --task 1

# 3. 架空车轮记录 PID 阶跃响应曲线 (CSV + PNG)
python3 scripts/step_test.py --port /dev/ttyUSB0 --speed 0.3 --kp 400 --ki 30 --out bench_run1
```

---

## 二、宿主单元测试与固件在环仿真（SIL）

```bash
# 1. 宿主机 C11 + ASan/UBSan 单元测试 (CRC16/2000万字节fuzz/堵转锁存与清故障/指标帧/微分先行PID)
make -C tests test

# 2. 单独启动虚拟单片机 (将真实 common/ 与 firmware_stm32/App/ 编译为动态库接入 /tmp/car)
python3 sim/virtual_mcu.py
```

### ROS 2 上位机驱动与 Nav2 仿真（Ubuntu 22.04 / ROS 2 Humble）

`base_driver` 支持协议 v2、部分写重试、1 秒无有效帧自动重连、退出主动发零速停车帧、非零里程计协方差以及 `/diagnostics`（`diagnostic_msgs/DiagnosticArray`，上报断连状态、上下行丢帧、CRC 错误、MCU 故障/复位字、DWT 时序与 RTOS 任务栈水位）。

```bash
bash scripts/setup_env.sh && source /opt/ros/humble/setup.bash
cd ros2_ws && colcon build && source install/setup.bash && cd ..
bash sim/run.sh static 10     # 或 box / moving
```

### 历史 2D 动态避障对照实验（归档）

此前在 6m×4m 房间进行的 2D 仿真与 `yield_node` 预测让行对照实验原始数据保留在 `sim/results/`（不加让行 37/50 无碰撞，开启 `yield_node` 47/50 无碰撞，Fisher 精确检验 p≈0.012；`collision_monitor` 对照组 16/20 vs 16/20 未见改善，默认关闭）。
