# STM32F427 麦轮底盘电控（自写控制链路）

基于 RoboVigor 战队 RoboMaster 训练工程模板，从零手写的四轮麦轮底盘控制代码：DBUS 遥控器接收 → 麦轮逆解 → 四路速度环 PI → CAN 电流指令，带断联保护、三层限幅和 VOFA+ 波形调试。

> 说明：本仓库**只包含本人编写的应用层代码**（`user/infantry/`），不含战队提供的基础库（StdPeriph 库、`config.h` / `handle.h` / `protocol.h`、FreeRTOS 等）。代码为训练工程中实际运行的版本，编译需放回原模板工程的 `template/user/infantry/` 目录并加入 Keil 工程。

## 控制链路

```mermaid
flowchart LR
    RC["遥控器 DBUS<br/>100 kbps / 18 B 每帧"] --> DBUS["DBUS.c<br/>USART1 + DMA + IDLE 中断解包"]
    DBUS --> NORM["DBUS_GetVelocity<br/>归一化 / 死区 / 断联保护 / 斜推限幅"]
    NORM --> SOLVE["Chassis_Solve_Speed<br/>麦轮逆解 v0..v3"]
    SOLVE --> MOTOR["Motor_Set_Speed<br/>m/s → rpm / 限速 / PI / 限幅"]
    MOTOR --> CAN["CAN.c<br/>CAN1 0x200 四路电流"]
    CAN --> ESC["4 × C620 电调 + M3508 电机"]
    ESC -- "0x201~0x204 回传 rpm / 电流" --> CAN
    CAN -- "motor_rpm[4]" --> MOTOR
    MOTOR -- "Motor_Debug: tar / fb / cur" --> UART["USART2 115200<br/>VOFA+ FireWater"]
```

主循环（`main.c`）每 ~1 ms 跑一次：

```c
DBUS_GetVelocity(&vx, &vy, &vw);
Chassis_UPDATE(&ChassisDATA, vx, vy, vw);
Chassis_Solve_Speed(&ChassisDATA, v);
Motor_Set_Speed(v);
Motor_Debug();
Tick_ms(1);
```

## 硬件与引脚

| 功能 | 外设 | 引脚 | 备注 |
|---|---|---|---|
| DBUS 接收 | USART1 + DMA2_Stream2 | PB7 (AF7) | 100 kbps, 8N1, 18 字节/帧, IDLE 中断 |
| 调试串口 | USART2 | TX=PD5, RX=PD6 | 115200, A 板 J18「预留蓝牙串口」pin4/pin3, GND=pin2 |
| CAN 总线 | CAN1 | PD0/PD1 (AF9) | 1 Mbps（APB1 45 MHz / Prescaler 3 / 15 tq） |
| LED / 按键 | GPIO | PG1~PG4, PB2(EXTI2) | 调试指示用 |
| 电机顺序 | — | — | `0=左上 FL, 1=左下 BL, 2=右下 BR, 3=右上 FR` |

## 文件说明

| 文件 | 作用 |
|---|---|
| `main.c` | 初始化 + 1 ms 控制主循环 |
| `DBUS.c/.h` | USART1+DMA 接收、IDLE 中断解包、归一化、死区、断联保护、斜推限幅 |
| `Chassis.c/.h` | 底盘速度结构体 + 麦轮逆解 |
| `Motor.c/.h` | m/s→rpm 换算、限速、四路 PI 调用、CAN 下发、VOFA 调试输出 |
| `PID.c/.h` | 增量式 PI（可选 D 项）+ 变化率限幅 + 总量限幅 + 静止泄放 |
| `CAN.c/.h` | CAN1 初始化、四路电流帧发送、0x201~0x204 反馈解析 |
| `Tick.c/.h` | SysTick 1 ms 时基（替代底库 `delay`，避免 `SysTick_Handler` 重名） |
| `uart.c/.h` | USART2 初始化与阻塞发送 |
| `GPIO.c/.h` | LED/按键 GPIO 与 EXTI 初始化 |
| `interrupt.c` | 原底库中断文件：注释掉已迁移到 `DBUS.c` / `CAN.c` 的旧版 handler，保留陀螺仪等中断（含一段 EXTI2 测试代码） |

## 关键实现

### 1. DBUS 解包

DJI DBUS 每帧 18 字节，4 个通道各 11 bit，小端位拼接：

```c
r2 = (buf[0]      | buf[1] << 8)                & 0x07FF;
r1 = (buf[1] >> 3 | buf[2] << 5)                & 0x07FF;
l1 = (buf[2] >> 6 | buf[3] << 2 | buf[4] << 10) & 0x07FF;
l2 = (buf[4] >> 1 | buf[5] << 7)                & 0x07FF;
```

`USART1_IRQHandler` 里的两个要点：

- STM32F4 的 IDLE 标志必须**先读 SR 再读 DR** 才能清除；
- 用 `DMA_GetCurrDataCounter() == 0` 判断是否收满 18 字节，半帧直接丢弃，否则会解析出错乱通道值。

### 2. 摇杆映射与归一化（`DBUS_GetVelocity`）

本车实测通道：左摇杆纵 `l1` → 前后 `vx`，左摇杆横 `l2` → 左右 `vy`，右摇杆横 `r2` → 自转 `vw`（取负）。

- 归一化：`(raw - 1024) / 660`，限幅 ±1；中点 ±30 死区；`raw < 100 || raw > 1947` 视为无效值归零（上电未配对时防止疯转）。
- 断联保护：超过 **100 ms** 没收到新帧，`vx/vy/vw` 全部清零。
- 斜推限幅：`sqrt(vx²+vy²) > 1` 时按比例缩回，斜走不需要额外公式，同时给 `vx`、`vy` 即可。

### 3. 麦轮逆解（`Chassis_Solve_Speed`）

取 x 向前、y 向左、ω 逆时针，左右轮镜像安装，右列整体取反（`k = A + B = 半轴距 + 半轮距`，当前 A = B = 0.15 m）：

```c
v[0] =  vx - vy - k*vw;   // 左上
v[1] =  vx + vy - k*vw;   // 左下
v[2] = -(vx - vy + k*vw); // 右下
v[3] = -(vx + vy + k*vw); // 右上
```

### 4. 速度环与限幅（`Motor.c` / `PID.c`）

- 换算：`rpm = v / R * 9.5493 * 19.2`（R = 0.076 m，M3508 减速比 19.2）；
- 三层限幅：摇杆输出限幅 → 目标转速 ±`RPM_MAX` → 电流 ±`CUR_MAX`（C620 量程 ±16384）；
- 增量式 PI：`Δu = (p+i)·e(k) − p·e(k−1)`，每拍变化不超过 `PID_OUT_STEP`，总量不超过 `PID_OUT_MAX`；
- 当前参数：`p = 2.25, i = 0.03, d = 2.0`。速度环加入 D 项会放大整数 rpm 反馈的二阶量化噪声，试验完建议把 `PID_D_INIT` 改回 `0.0f`；
- 静止泄放：目标与反馈都接近 0 时输出每拍 ×0.9，解决增量式在 `e=0` 时残留上一次电流指令、松杆后电机嗡嗡/轻抖的问题。

### 5. CAN 协议

- 发送：标准帧 `0x200`，8 字节，4 路 `int16` 电流指令按**大端**排列（高字节在前），对应电调 ID 1~4；
- 反馈：`0x201~0x204`，`Data[2..3]` 为转子转速 rpm（大端），`Data[4..5]` 为实际转矩电流；
- 初始化打开 `CAN_ABOM`，否则没接电调时控制器会停在离线状态；
- 发送前清空 `StdId/ExtId`，判断 `CAN_Transmit` 是否返回 `CAN_TxStatus_NoMailBox`，并对 `CAN_TransmitStatus` 做有限等待。

### 6. 调试输出（VOFA+ FireWater）

每 20 个控制周期发一行文本（约 20 ms）：

```
tar:120,fb:95,cur:3000
```

| 通道 | 含义 | 量程 |
|---|---|---|
| `tar` | 左上轮目标转速 (rpm) | ±300 左右 |
| `fb` | 左上轮反馈转速 (rpm，CAN 回传) | 同 tar |
| `cur` | 发给电调的电流指令 | ±16384 |

上电先发一行 `BOOT OK`，用于确认固件、串口接线和 USB-TTL 链路正常。

## 调试中踩过的坑

- **DBUS 全 0**：ISR 内局部变量遮蔽全局变量 → 改为全局 `volatile` 定义。
- **上电 1~2 s 后突然疯转**：遥控器未配对时原始值无效，被归一化成满量程 → 加无效值判断和断联保护。
- **电机不转（PID 有输出）**：增量式 PI 在 `i=0` 时只在第一拍输出一次 `p·e`，之后输出不再变化，电流太小带不动 → `i` 给非零值。
- **i 越大越抖**：积分每拍累加，增益过大会撞限幅后反复积分形成等幅振荡；`p` 决定响应，`i` 只负责消静差。
- **Keil 编译/打开弹窗 `Delay` 重名**：自写 `Delay.c` 与底库 `library/atom/delay` 冲突，且底库同样定义 `SysTick_Handler` → 改名 `Tick.c`，从工程移除底库 `delay.c`，并保留 `delay_ms()` 兼容包装。
- **串口收不到数据**：一开始用 USART6，实际 TTL 接在 A 板 J18（USART2，PD5/PD6），改外设后正常；DBUS/CAN 中断也因此从 `interrupt.c` 迁到各自模块。

## 已知待办

- 参数（`p/i/d`、`RPM_MAX`）未做系统整定，`PID_D_INIT` 仍是试验值；
- `interrupt.c` 里有一段 EXTI2 按键测试代码（`flag != flag` 等残留），待清理；
- 陀螺仪 / 小陀螺旋转未接入，目前只有平移和自转；
- 无电流环、无裁判系统/发射机构，属于底盘最小闭环。

## 编译方式

1. 将 user/infantry/ 下的 .c/.h 放入训练工程 template/user/infantry/；
2. 在 Keil MDK 工程中把 `main.c / DBUS.c / Chassis.c / Motor.c / PID.c / CAN.c / Tick.c / uart.c / GPIO.c` 加入 `user/infantry` 分组，并从分组中移除底库 `delay.c`；
3. 确认包含路径中 `user/infantry` 优先，使用 ARMCC 5.06u6 编译，0 Error 0 Warning；
4. 下载后复位：VOFA+ 选串口 115200 / FireWater，先看到 `BOOT OK`，随后 `tar/fb/cur` 按 20 ms 刷新。
