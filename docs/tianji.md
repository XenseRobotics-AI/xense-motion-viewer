# 天机 M6-40 离线仿真

在 Viewer 的机型选择器中选择天机。Elite 和天机共用 FK、IK、Follow 窗口，Rerun 显示所选工位的关节反馈、TCP 和跟踪目标。天机适配器固定启动 `NativeTianjiController(simulate=True)` 并启用原生 Pink/Pinocchio。此入口没有设备地址、相机、手部驱动或硬件模式参数。

| 机型 | 显示模型及 TCP | 默认碰撞保护 |
| --- | --- | --- |
| Tianji M6-40 · Wuji Hand 2 | Xense 双臂、左右 Wuji 手、腕相机、底座、支架和工作台。工具沿物理法兰 Z 轴 −80 mm | 配套配置覆盖臂、腕、掌、转接件、相机及工位。活动手指保持中立姿态，未接入独立手指监测 |
| Tianji M6-40 · TacCap | Xense 双臂 TacCap 总装，配方指定法兰 TCP | 当前参考配置无 TacCap 硬碰撞保护，Qt 明示状态 |
| Tianji M6-40 · Bare flange | XMV 保存的 Marvin M6 URDF，使用左右物理法兰 | 当前参考配置无裸臂工位保护，Qt 明示状态 |

## 启动与安装

按[仓库安装说明](../README.md#安装)安装天机 SDK、总装资产、原生过滤器及共享的 RoboGuard 0.2.0。在与 Elite 相同的虚拟环境中启动：

```sh
source .venv/bin/activate
xmv-qt --station tianji-wuji
# 同时保存仿真反馈
xmv-qt --station tianji-wuji --save recordings/tianji.rrd
```

启用碰撞保护时，适配器通过天机控制器的 `set_command_filter()`把 RoboGuard 接入天机的原生控制循环。每个运动步都检查双臂从上次接受位置到候选位置的路径，遇到碰撞风险时双臂保持。这个 C++ 适配层单独打包为 `lerobot-tianji-roboguard-filter`，源码来自 lerobot-xensehand，运行 Qt 无需安装 LeRobot。

Wuji 和 TacCap 总装来自 `xense_description.get_assembly_urdf`，裸法兰使用 XMV 管理的 `marvin_m6.urdf`。也可用 `--assembly /path/to/assets/assemblies/humanoid-tianji-m6ccs` 指定总装目录，保留其相对网格路径。默认 Wuji 总装使用 XMV 的 `assets/stations/tianji-wuji/collision.json`。显式指定总装目录时，自动模式从该目录的 `collision/collision.json` 读取配套配置。支持显式配置路径，原生过滤器校验总装 URDF 哈希，适配器核验必要的硬碰撞部件。启用保护时，缺件、配置不匹配或初始姿态不安全都会阻止启动。显式 `--collision-profile off` 可运行无保护仿真，面板持续显示关闭状态。

## 操作

三个天机机型均采用 LeRobot 的双臂启动姿态。`src/lerobot/robots/tianji_arm/config_tianji_arm.py` 中的 `left_home_joint_position_rad`、`right_home_joint_position_rad` 对应下表。原生模拟器启动后先运行双臂 Home 轨迹，Wuji 在启用保护时先进行路径预检。收到到位反馈后才显示窗口并写入运动帧。

| 度，按 J1–J7 | J1 | J2 | J3 | J4 | J5 | J6 | J7 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 左臂 | 90 | −60 | −90 | −90 | 60 | 0 | 0 |
| 右臂 | −90 | −60 | 90 | −90 | −60 | 0 | 0 |

1. **FK** 拖动左右臂的关节滑条或输入角度。单侧动作保持另一侧，双臂 FK 和“双臂回启动姿态”都会预检整条关节线段（启用 RoboGuard 时）。轨迹时长默认 3 秒，规划器可按速度限制延长。
2. **IK** 在左右 TCP 滑条设置工位坐标 XYZ（米）和固定轴 RPY（弧度）。SDK 执行 IK，页面显示实际 TCP 和 IK 状态。Wuji 的手动 IK 和 Follow 共用原生插补，平移上限为 50 mm/s，旋转上限为 20°/s。
3. **Follow** 拖动左右虚拟手柄，让 TCP 相对实际抓取时的位置跟随平移或旋转。Wuji 手指保持中立。Elite 的夹爪指令、逐周期 JSON 回放和 Elite 08 布局的测试场景只在相应的 Elite 模型上提供。
4. **停止并同步反馈** 会取消双臂目标，等原生规划器释放目标且模拟反馈停稳后更新编辑框。从 TCP 切回关节控制时先点此按钮。发生碰撞或 IK 拒绝时，窗口提示双臂保持。同步后可指定安全回退，之后再操作另一臂。碰撞包络按钮只改变 Rerun 显示。
5. 使用 `--save` 时，RRD 中的 `tianji/events` 保存保护状态、预检拒绝和原生拦停事件。原生拦停记录含 14 轴接受值（弧度）、失败轨迹序号和净余量（米）。可先关闭 Rerun，再退出控制面板，录制文件会在退出时写完。

双臂向量顺序为 A 左臂 `Joint1_L…Joint7_L`，再到 B 右臂 `Joint1_R…Joint7_R`。控制与碰撞使用弧度、米。总装以 `q235_base_link` 为世界根，从 URDF 获取 `world_from_Base_L/R`，同时包含左右安装旋转及平移。该工位两臂基座中心约为 (0, ±0.037, 1.203) m。总装法兰到物理法兰相差局部 Z 方向 +7 mm，Wuji 的总装法兰到指令 TCP 为 −73 mm。裸臂直接使用 SDK 的 `TCP_Link_L/R`。仿真读取同一份反馈关节算出的原生 TCP。

## 离线复现

```sh
QT_QPA_PLATFORM=offscreen .venv/bin/python tests/tianji_qt_probe.py evidence --record
.venv/bin/python -m rerun rrd verify evidence/tianji.rrd
.venv/bin/python -m pytest -q tests/test_tianji.py
QT_QPA_PLATFORM=offscreen .venv/bin/python -m pytest -q
```

Qt 探针从机型选择器打开 Wuji，核对双臂 Home、关节编辑值及 TCP。探针使用 FK 将右臂 J7 移至 2°，在 IK 页分别一次提交沿工位 X 移动 30 mm 的左右 TCP 目标，再在 Follow 页实际拖动左手柄。随后给左 J6/J7 设置 59.76°/89.67°，分别验证双臂轨迹预检和单臂原生拦停。此路线会触发左 Link7 与 Link5 的碰撞包络；细分物体对与拦停角度随控制周期变化。Home 附近腕部几何体的净余量约为 1.1 mm。实时拦停显示的是最后接受步的最小余量对。触发拦停的约束还可能来自路径上的其他物体。例如从 Home 将左 J1 从 90° 调到 135°，沿途左腕会接近工作台，约在 110° 时侵入工位要求的安全距离。探针核对双臂接受姿态、拦停后另一臂的约束、安全回退和再次 Home。读数写入 `evidence/tianji-ui.json`，各页截图保存为 `evidence/tianji-shared-*.png`。

历史探针记录的来源为 lerobot-xensehand `c448b578`、libpytianji `0be15685`、当时的 xense-roboguard `cea04bc0`、xense-description `ab310cff`。仿真覆盖 405 个硬碰撞几何体、7,435 对候选物体。实机仍需核验左右零位、安装与工具标定、实际手指姿态、现场桌面及软垫高度，以及厂商 J6/J7 联动限位、通信延迟和制动距离。
