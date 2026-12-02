# 天机 M6-40 离线仿真

在 Viewer 的机型选择器中选择天机。Elite 和天机共用 FK、IK、Follow 窗口，Rerun 显示所选工位的关节反馈、TCP 和跟踪目标。XMV 持有双臂关节状态，使用天机 SDK 的 Pink/Pinocchio 计算运动学。此入口没有设备地址、相机、手部驱动或硬件模式参数。

| 机型 | 显示模型及 TCP | 默认碰撞保护 |
| --- | --- | --- |
| Tianji M6-40 · Wuji Hand 2 | Xense 双臂、左右 Wuji 手、腕相机、底座、支架和工作台。工具沿物理法兰 Z 轴 −80 mm | 配套配置覆盖臂、腕、掌、转接件、相机及工位。活动手指保持中立姿态，未接入独立手指监测 |
| Tianji M6-40 · TacCap | Xense 双臂 TacCap 总装，配方指定法兰 TCP | 当前参考配置无 TacCap 硬碰撞保护，Qt 明示状态 |
| Tianji M6-40 · Bare flange | XMV 保存的 Marvin M6 URDF，使用左右物理法兰 | 当前参考配置无裸臂工位保护，Qt 明示状态 |

## 启动与安装

按[仓库安装说明](../README.md#安装)安装天机 SDK、总装资产及共享的 RoboGuard 0.2.0。在与 Elite 相同的虚拟环境中启动：

```sh
source .venv/bin/activate
xmv-qt --station tianji-wuji
# 同时保存仿真反馈
xmv-qt --station tianji-wuji --save recordings/tianji.rrd
```

XMV 每 10 ms 推进一步。Wuji 与 Elite 共用 RoboGuard 控制循环。TCP 和 Follow 使用 SDK 插值及 IK 生成关节参考，RoboGuard 先投影参考，XMV 再按关节速度上限向投影位置推进，最后由 RoboGuard 认证整个运动步。FK 使用 SDK 的五次插值生成关节轨迹，由同一循环认证。Qt 与录制均使用实际获准的位置。

Wuji 离线 TCP 的上限是 0.25 m/s 和 1 rad/s。天机的位置伺服每拍限制关节位移，允许下一拍直接反向。对速度上限 `v` 和周期 `T`，传给 RoboGuard 的仿真命令差分上限为 `2v/T`（加速度）和 `4v/T²`（加加速度）。实机控制需要使用设备的动力学参数。

Wuji 和 TacCap 总装来自 `xense_description.get_assembly_urdf`，裸法兰使用 XMV 管理的 `marvin_m6.urdf`。也可用 `--assembly /path/to/assets/assemblies/humanoid-tianji-m6ccs` 指定总装目录，保留其相对网格路径。默认 Wuji 总装使用 XMV 的 `assets/stations/tianji-wuji/collision.json`。显式指定总装目录时，自动模式从该目录的 `collision/collision.json` 读取配套配置。支持显式配置路径，RoboGuard 校验总装 URDF 哈希，适配器核验必要的硬碰撞部件。启用保护时，缺件、配置不匹配或初始姿态不安全都会阻止启动。显式 `--collision-profile off` 可运行无保护仿真，面板持续显示关闭状态。

## 操作

三个天机机型均采用 LeRobot 的双臂启动姿态。`src/lerobot/robots/tianji_arm/config_tianji_arm.py` 中的 `left_home_joint_position_rad`、`right_home_joint_position_rad` 对应下表。启动时 XMV 将模拟双臂从零位逐步推进到 Home，启用保护时先预检整条关节路径，到位后再显示窗口。

| 度，按 J1–J7 | J1 | J2 | J3 | J4 | J5 | J6 | J7 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 左臂 | 90 | −60 | −90 | −90 | 60 | 0 | 0 |
| 右臂 | −90 | −60 | 90 | −90 | −60 | 0 | 0 |

1. **FK** 拖动左右臂的关节滑条或输入角度。单侧动作保持另一侧，双臂 FK 和“双臂回启动姿态”都会预检整条关节线段（启用 RoboGuard 时）。轨迹时长默认 3 秒，规划器可按速度限制延长。
2. **IK** 在左右 TCP 滑条设置工位坐标 XYZ（米）和固定轴 RPY（弧度）。SDK 执行 IK，页面显示实际 TCP 和 IK 状态。Wuji 的手动 IK 和 Follow 与 `elite-taccap` 默认工位采用相同的 TCP 速度上限：平移 250 mm/s，旋转 1 rad/s（约 57.3°/s）。实际运动还受天机关节速度、IK 和碰撞检查约束。
3. **Follow** 拖动左右虚拟手柄，让 TCP 相对实际抓取时的位置跟随平移或旋转。XMV 在每个 10 ms 控制步开始时采样最新手柄位置。Wuji 手指保持中立。Elite 的夹爪指令、逐周期 JSON 回放和 Elite 08 布局的测试场景只在相应的 Elite 模型上提供。
4. **停止并同步反馈** 会取消双臂目标，以最后接受的仿真位置更新编辑框。提交有效的关节目标可接替当前 TCP 目标。RoboGuard 拦停、IK 无解或候选超出关节限位时，双臂保持在最后获准位置，原目标取消。可直接拖回手柄、提交新的关节或 TCP 目标，或操作另一臂。每个新运动步都重新检查。碰撞包络按钮只改变 Rerun 显示。
5. 使用 `--save` 时，RRD 中的 `tianji/events` 保存保护状态、预检拒绝和逐步拦停事件。逐步拦停记录含 14 轴接受值（弧度）、失败轨迹序号和净余量（米）。可先关闭 Rerun，再退出控制面板，录制文件会在退出时写完。

双臂向量顺序为 A 左臂 `Joint1_L…Joint7_L`，再到 B 右臂 `Joint1_R…Joint7_R`。控制与碰撞使用弧度、米。总装以 `q235_base_link` 为世界根，从 URDF 获取 `world_from_Base_L/R`，同时包含左右安装旋转及平移。该工位两臂基座中心约为 (0, ±0.037, 1.203) m。总装法兰到物理法兰相差局部 Z 方向 +7 mm，Wuji 的总装法兰到指令 TCP 为 −73 mm。裸臂直接使用 SDK 的 `TCP_Link_L/R`。仿真读取同一份反馈关节算出的原生 TCP。

## 离线复现

```sh
QT_QPA_PLATFORM=offscreen .venv/bin/python tests/tianji_qt_probe.py evidence --record
.venv/bin/python -m rerun rrd verify evidence/tianji.rrd
.venv/bin/python -m pytest -q tests/test_tianji.py
QT_QPA_PLATFORM=offscreen .venv/bin/python -m pytest -q
```

Qt 探针从机型选择器打开 Wuji，核对双臂 Home、右 J7 转动、左右 TCP 各沿工位 X 移动 30 mm 和左手 Follow 拖动，再测试危险目标的预检、运动中拦停、退回与重新 Home。左 J6/J7 折至 59.76°/89.67° 时，装配 URDF 的 Link5 和 Link7 原始 STL 确实相交。面板区分候选路径的检查结果和已接受姿态的最近几何对。另以 FK 滑条将左 J6 从 Home 调到 −25°，验证运动到位且没有触发拦停。探针读数和各页截图写入 `evidence/`。

Wuji 的腕部自碰检测按源网格分片拟合 Link5 和 Link7，将叉形关节的内表面与法兰颈部分开。以 Home 左 J6 转到 −20° 为例，原始 STL 相距 2.50 mm，旧凸包测得 0.365 mm，新凸包测得 2.22 mm。自碰硬余量为 0.5 mm，跨臂和环境余量为 10 mm，预测缓冲为 1 mm。目前工位有 591 个硬几何体，16,255 对候选物体。实机停距、装配误差和活动手指姿态需另行测量。[几何回归](../tests/test_tianji_collision_profile.py)
