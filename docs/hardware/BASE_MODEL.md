# STEP / MC130 差速底盘模型与标定

## 已确认的模型参数

| 参数 | 当前值 | 依据 |
|---|---:|---|
| 轮径 D | 0.0664 m | STEP 转换记录 |
| 轮半径 R | 0.0332 m | STEP、URDF、仿真 controllers.yaml 一致 |
| 轮距 B（两轮中心距） | 0.15631239107433037 m | 仿真配置；URDF 两轮 y=±0.0781561955 |
| 轮周长 C | 0.20860175219836227 m | πD |
| 电机 | MC130，1:48 | 用户最终确认 |
| 编码器分辨率 N | 左右均 2496 ticks/输出轴圈 | MC130 手册第 8 页：13×48×4 |
| 每米计数 | 左右均 11965.383673414783 ticks/m | N/C |
| 每计数距离 | 约 0.0835744 mm | C/N |
| 编码器 VCC | 3.3V | 用户最终确认；手册允许 3.3–5V |

之前曾误报为 1:90，已按用户最新确认修正。1:90 的 4680 ticks/圈不用于当前配置；手工一圈得到的约 2500 计数只作一致性检查，不覆盖手册分辨率。

几何源在 `tools/cad/model_config.json`、`robowheels_description/urdf/robot_control.urdf` 与 `robowheels_sim/config/controllers.yaml`。真机配置为 `robowheels/config/motor.yaml`；`tools/validation/validate_drive_model.py` 会校验三者的 R/B 和编码器单位换算。

## 运动学与控制链

坐标约定：x 向前，y 向左，绕 z 逆时针为正；左右轮正转都表示推动整车前进。关节名与仿真保持 `left_wheel_joint`、`right_wheel_joint`，帧使用 `odom` 和 `base_footprint`。

```mermaid
flowchart LR
  J["手柄 /cmd_vel · v,ω"] --> I["差速逆解"]
  I --> L["左右轮目标速度 · m/s"]
  L --> C["保持曲率的限幅 + 加速度限制"]
  C --> P["PWM 映射 · 上限20%"]
  P --> M["左B/右A · AT8236 + MC130"]
  M --> E["GPIO v2 双边沿事件 · 四倍频计数"]
  E --> S["轮角、轮速 · rad / rad/s / m/s"]
  S --> O["正解 + 精确圆弧积分 · /odom"]
  S --> V["RViz 目标速度 / 实测速度 / 原始计数"]
```

逆解：

```text
v_left  = v - B*ω/2
v_right = v + B*ω/2
ω_left  = v_left/R
ω_right = v_right/R
```

正解与编码器换算：

```text
v = (v_right + v_left)/2
ω = (v_right - v_left)/B
Δφ_i = 2π*Δticks_i/N
Δs_i = R*Δφ_i
v_i = Δs_i/Δt
```

`differential_drive.py` 实现正逆解、保持曲率的轮速限幅和 SE(2) 圆弧积分。混合前进与转向时，如果外侧轮超过 0.3 m/s 目标上限，会同比缩小两轮目标，保持转弯比例。轮速变化上限 0.5 m/s²；明确的停车和指令超时立即停机，不等待减速斜坡。

例：直行 v=0.3、ω=0 时，两轮目标均 0.3 m/s，即约 9.03614 rad/s。两轮各累计 2496 个正向计数，模型计算的行驶距离是 0.208602 m、轮角各 2π rad。

## 硬件方向映射

- 右轮 A：IN2/BOARD29 前进，IN1/BOARD27 后退，E2=15/16。
- 左轮 B：IN1/BOARD31 前进，IN2/BOARD33 后退，E1=11/13。
- GPIO 事件模块内部计数与轮子正向一致；兼容的 `/rdk_debug/encoder_counts` 保留原始电气符号和 `[E1,E2]` 顺序。

## 本次标定过程与精度边界

最初 sysfs 轮询在手转五圈测试中出现约 5% 左右差异，复测同一轮又变化约 11%，因此这些值作废，没有用来校准 N。

改为 Linux GPIO v2 内核边沿事件队列后，按内核时间戳合并事件，并使用逐引脚序号诊断丢失；保留 5ms 重排窗口，避免多核下全局序号到达乱序被误判为丢失。无硬件回归测试见 `tools/validation/validate_encoder_events.py`。手转单圈记录：

| 轮子 | 第一次 | 重复核对 | 软件诊断 |
|---|---:|---:|---|
| 左 | 2565 | 2508 | 非法跳变 0，队列丢失 0 |
| 右 | 2561 | 2540 | 非法跳变 0，队列丢失 0 |

人工标记回位仍有约 0.8–2.2% 的重复差异。采用厂家 2496 ticks/圈建立理论换算，不把人工均值当成精确硬件分辨率。GPIO 事件序号可以报告内核队列丢失，但不能证明电气信号或进入内核前的边沿永远不丢；仍需实地距离复核。

当前属于 **STEP 几何 + 厂家分辨率的参数化标定**。尚未用卷尺长距离行驶去拟合有效滚动半径、左右轮半径差和有效轮距。载荷、轮胎压缩、打滑、齿隙不包含在刚性几何模型中。

## 真机运行验证

已在相机、点云恢复运行的状态下完成短时前进/后退验证：两轮方向正确，轮角与 2496 ticks/圈换算一致，逐引脚事件队列丢失为 0，0.5 秒指令超时后四路 PWM 均禁用并归零。手柄恢复前已检查 RB 松开且摇杆回中，并已恢复控制；仍保留 0.3 m/s 指令与 20% PWM 上限。

## 控制与测试边界

- 当前使用开环 PWM 映射，`use_pid: false`；目标轮速、实际轮速与里程计已按同一套模型换算。没有声称已完成电机动力学辨识或地面 PI 调参。
- 线速度指令和单轮目标限 0.3 m/s，PWM 限 20%；实际速度是否跟随目标需要载荷下验证，不能仅凭指令上限保证实际车速。
- MC130 手册第 5 页标注电机额定 6V、建议 3–9V。此前电池标称 10.8V；用户在本轮验证前已确认电机 VM 降压到不超过 9V。PWM 限幅不是电源稳压。编码器供电则独立要求符合 3.3V GPIO 接口，用户已确认用 3.3V。
- 对应配置状态为 `mc130_48_datasheet_step_geometry_ground_check_pending`，保留地面检查待办。

验证入口：

```bash
# Mac / 本地：无电机动作，验证模型与 STEP/仿真一致
python3 tools/validation/validate_drive_model.py

# X5：手工一圈采样，只读计数；先暂停手柄、确保电机停机
python3 tools/hardware/base/calibrate_encoder_turns.py begin left --turns 1
python3 tools/hardware/base/calibrate_encoder_turns.py finish left
```

模型验证覆盖：正逆解往返、直行/倒车/原地旋转、保持曲率的限幅、圆弧积分、一圈到 2π rad 与周长的换算。原始测量和运行验证报告在被忽略的 `.local/validation/` 中。

### X5 开机低电平预设

本车 BOARD 29 / 31 / 32 / 33 分别接 AIN1 / AIN2 / BIN1 / BIN2。空闲时四路以 GPIO 输出低电平。硬件 PWM 后端先配置占空比再切换到 PWM 复用，停止时先切回 GPIO 低电平，再关闭 PWM。

新接线热重启验证时两个电机插头均已拔出。PWM0 和 PWM3 均已加载，底盘后端成功初始化四路通道，PWM 保持禁用且占空比为零。开机服务在内核启动后约 8.08 秒记录四路 GPIO 输出 LOW。冷上电波形与带电机运行仍待验证。

X5 上可安装仓库的 `deploy/systemd/robowheels-motor-idle.service` 到 `/etc/systemd/system/`，然后执行 `systemctl daemon-reload` 和 `systemctl enable --now robowheels-motor-idle`。服务使用 `/root/RoboWheels` 下的源码和 X5 的 pinctrl debugfs。首次安装时隔离电机供电，并停止底盘驱动。此服务在 Linux 启动阶段运行，上电瞬间的电平仍需在 AT8236 输入端实测。若启动早期出现高电平或毛刺，需按实际驱动板电路确认硬件下拉或电机供电使能时序。

旧接线（BOARD 27 / 29 / 31 / 33）热重启实测：加入 `/boot/config.txt` GPIO 预设与设备树 overlay 后，运行中的设备树已切换这四路的默认复用，架空的双轮仍转动约 10 秒。内核启动约 10.59 秒后，停转服务开始执行，约 11.22 秒记录四路输出 LOW。启动期间 AT8236 输入端的实际电平尚未采集。

拔掉两个电机插头后，将停转服务改为在 `sysinit.target` 前执行。热重启后，内核日志时钟约 7.24 秒启动服务，8.48 秒记录四路输出 LOW。由旧服务升级时使用 `systemctl reenable robowheels-motor-idle.service` 更新启动目标。此次复测确认了服务提前执行，启动阶段的驱动板输入波形仍待采集。

后续冷上电观察：双轮先转约 7–8 秒，短暂停止，再转约 7–8 秒后稳定。最近一次可查的冷启动中，停转服务在内核启动后 7.55 秒开始、8.23 秒成功退出。联网后四路为输出低电平，未发现运行中的底盘节点或已启用的 PWM。两段转动是否跨越一次早期复位，现有日志无法确认；内核计时也不能直接与通电时刻对齐。

复测时先拔掉两个电机插头，保留 X5 与驱动板供电，用逻辑分析仪记录 H1 的 AIN1、AIN2、BIN1、BIN2 相对驱动板 GND 的波形，覆盖上电至停转服务执行。若确认 X5 在此期间主动输出高电平，驱动输入需加默认禁用的硬件门控，或让电机驱动电源在四路确认低电平后才接通。
