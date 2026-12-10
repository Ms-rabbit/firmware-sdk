# 模块说明书：`sdk::motion`（关节运动学融合、外环控制器与单轴执行器编排）

- **CMake Target**：`sdk::motion`（C++17 静态库，`-fno-exceptions -fno-rtti`，`PUBLIC` 依赖 `sdk::motor`、`sdk::encoder`、`plat::base`）
- **设计定位**：零 MCU/RTOS 依赖、零库内全局实例、单轴独立实例化，天然支持单指板、双自由度指板、掌板等多轴并行装配。

---

## 一、模块结构

| 头文件 | 核心职责 |
| :--- | :--- |
| `sdk/motion/joint_types.hpp` | 值类型（`JointMode`、`JointFault`、`JointCommand`、`JointState`、`JointConfig`）与 `constexpr` 单位换算（`urad <-> deg`、`urad/s <-> rpm`） |
| `sdk/motion/joint.hpp` | `Joint`：纯运动学与双编码器/纯电机融合模型（零 I/O） |
| `sdk/motion/joint_controller.hpp` | `JointController`：纯 1kHz 外环控制器（轨迹斜率整形 + 微分先行 PID + 死区 + 条件抗饱和 + 过流积分冻结 + 开环退化） |
| `sdk/motion/joint_actuator.hpp` | `JointActuator`：单轴编排门面（生命周期转发 + 16 位序号半窗去重 + 目标超时保持 + 单一真值源限位同步 + PID 诊断观测） |

---

## 二、核心契约与数学模型

### 1. 坐标系与严格互逆公式

记关节极性 $d \in \{+1, -1\}$、减速比 $g > 0$：

- **双编码器轴（`use_external_encoder = true`）**：
  - 已标定且外部编码器新鲜时：
    $$\theta_{\text{joint}} = d \cdot \operatorname{wrap}(\theta_{\text{enc}} - \theta_{\text{enc,0}})$$
    $$\text{offset}_{\text{mj}} = \theta_{\text{motor}} - \operatorname{round}(\theta_{\text{joint}} \cdot g \cdot d)$$
    （当 `encoder_full_scale_urad > 0` 时对角差按半圈最短角回绕至 $[-L/2, +L/2)$；`0` 表示多圈线性编码器不做回绕。）
  - 外部编码器超时离线时，利用最近对齐的 $\text{offset}_{\text{mj}}$ 无缝降级至电机内部编码器：
    $$\theta_{\text{joint}} = \operatorname{round}\!\left(\frac{\theta_{\text{motor}} - \text{offset}_{\text{mj}}}{g} \cdot d\right)$$
- **纯电机轴（`use_external_encoder = false`）**：
  - 全程以电机内部编码器为唯一位置/速度反馈源，调用 `JointActuator::tick(now_ms)` 即可，无需接入外部编码器。
- **下行指令换算（与上行严格互逆）**：
  - 位置：$\theta_{\text{motor,cmd}} = \text{offset}_{\text{mj}} + \operatorname{round}(\operatorname{clamp}(\theta_{\text{joint,cmd}}) \cdot d \cdot g)$（`int64_t` 饱和防溢出，避免多圈下 `float` 精度损失）
  - 速度：$\omega_{\text{motor,cmd}} = \operatorname{round}(\operatorname{clamp}(\omega_{\text{joint,cmd}}) \cdot d \cdot g)$
  - 力矩：$I_{\text{cmd}} = \operatorname{round}\!\left(\frac{d \cdot \operatorname{clamp}(\tau_{\text{cmd}})}{K_t \cdot g}\right)$，上行力矩反馈同样乘以 $d$ 保证正负号一致。

### 2. 未标定开环策略与无扰切换

- **未标定阶段（`!calibrated`）**：
  - `Joint` 自动以首次在线电机位置锁存开环临时零偏，输出连续的相对关节角，同时报告 `JointFault::NotCalibrated`；
  - `JointController` 自动切入**开环模式**（`output.open_loop == true`）：清零积分与微分，不做外环闭环修正；
    - `PositionTrim` 下直通软限位与斜率整形后的参考角，支持安全的未标定开环位置控制；
    - `VelocityCascade` 下安全输出 `0 rpm`（同时仍允许直接发送 `JointMode::Velocity` / `JointMode::Torque` 点动寻零）。
- **无扰防跳变保证**：
  - 使能进入活跃态（`Enabled` / `Running`）、`calibrateZero()` 标零、`Velocity/Torque -> Position` 模式切换时，自动递增 `generation_` 触发控制器锁存当前物理角；
  - 目标超时（`has_target: true -> false`）时，控制器自动在边沿锁存当前整形参考 `ref_deg_` 作为原地保持点，既不倒车回开机点，也不会在重力/外力下逐拍漂移。

---

## 三、多轴装配示例（双编码器轴 + 纯电机轴混编）

```cpp
// 轴 0：双编码器（Gaia 电机 + MA600 外部编码器）
sdk::motion::JointConfig cfg0{};
cfg0.direction               = 1;
cfg0.use_external_encoder    = true;
cfg0.gear_ratio              = 50.0f;
cfg0.encoder_full_scale_urad = 6283185;
cfg0.soft_min_urad           = sdk::motion::degToUrad(-10.0f);
cfg0.soft_max_urad           = sdk::motion::degToUrad(95.0f);

// 轴 1：纯电机轴（无外部编码器）
sdk::motion::JointConfig cfg1{};
cfg1.direction            = -1;
cfg1.use_external_encoder = false;
cfg1.gear_ratio           = 30.0f;

sdk::motion::JointActuator axis0{motor0, cfg0};
sdk::motion::JointActuator axis1{motor1, cfg1};

// 1kHz 控制任务
void controlTick1kHz(uint32_t now_ms) {
    sdk::encoder::EncoderReading enc0{};
    (void)ma600_0.read(enc0);
    axis0.tick(now_ms, enc0);
    axis1.tick(now_ms); // 纯电机轴便捷入口
}
```


## 2. `sdk::motion_algo`（独立纯 C11 通用运动控制算法库）

- **头文件**：
  - `sdk/motion/pid_controller.h`：测量值微分 + 一阶低通 PID，防首帧微分尖峰，支持任意 `wrap_period` 过零归一化；
  - `sdk/motion/quintic_scurve.h`：量纲无关 C2 连续五次多项式 S 曲线规划器；
  - `sdk/motion/admittance_controller.h`：量纲无关二阶导纳柔顺控制器，支持双向与单向可配限幅、一阶退化、无符号防回绕与 NaN 自动冻结。
- **CMake Target**：`sdk::motion_algo`（纯 C11，仅依赖 `plat::base`，可供纯 C 工程独立链接；同时已被 `sdk::motion` 公开传递依赖）。
