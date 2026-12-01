# 天机 M6-40 离线仿真

在仓库根目录启动 `xmv-qt`，选择天机机型。Qt 面板提交目标，Rerun 显示工位、关节反馈、TCP 和跟踪目标。天机适配器固定启动 `NativeTianjiController(simulate=True)` 并启用原生 Pink/Pinocchio。此入口没有设备地址、相机、手部驱动或硬件模式参数。

| 机型 | 显示模型及 TCP | 默认碰撞保护 |
| --- | --- | --- |
| Tianji M6-40 · Wuji Hand 2 | Xense 双臂、左右 Wuji 手、腕相机、底座、支架和工作台。工具沿物理法兰 Z 轴 −80 mm | 配套配置覆盖臂、腕、掌、转接件、相机及工位。活动手指保持中立姿态，未接入独立手指监测 |
| Tianji M6-40 · TacCap | Xense 双臂 TacCap 总装，配方指定法兰 TCP | 当前参考配置无 TacCap 硬碰撞保护，Qt 明示状态 |
| Tianji M6-40 · Bare flange | SDK 自带 Marvin M6 URDF，使用左右物理法兰 | 当前参考配置无裸臂工位保护，Qt 明示状态 |

## 启动与安装

本机交付工作区已备好两套 Python 3.12 环境。Elite 依赖 RoboGuard 0.2.0，天机过滤器依赖 0.1.0。以下命令在同一选型窗口打开任一机型。

```sh
cd /home/olorin/orca/workspaces/xense-motion-viewer/tianji-viewer-sim
source .venv/bin/activate
xmv-qt --tianji-python .venv/tianji/bin/python
```

只启动天机可直接使用天机环境。下例打开 Wuji 并录制 RRD。加 `--no-viewer` 可只显示 Qt 并继续录制。

```sh
source .venv/tianji/bin/activate
xmv-qt --model tianji-wuji --save recordings/tianji.rrd
```

其他机器可在独立的 Python 3.12 环境中安装 Viewer 和天机依赖。准备匹配的 SDK、过滤器、RoboGuard wheel，以及包含 Wuji 碰撞资产的 xense-description 包。此工作区在 `vendor/wheels/` 保留了三个本机 Linux x86-64 wheel。RoboGuard wheel 由参考环境已安装文件按 RECORD 校验后重新封包，原生库 SHA-256 为 `dd5133c67367aa2457f71ce737451a27cfdc28b027796bb48dae105f8819274c`。

```sh
python -m pip install /path/to/xense_description-*.whl vendor/wheels/libpytianji-*.whl \
  vendor/wheels/lerobot_tianji_roboguard_filter-*.whl vendor/wheels/xense_roboguard-0.1.0-*.whl
python -m pip install -e '.[tianji,qt,rerun,test]'
python -m pip check
xmv-qt --model tianji-wuji
```

模型来自 `get_assembly_urdf`。也可用 `--assembly /path/to/assets/assemblies/humanoid-tianji-m6ccs` 指定总装目录，保留其相对网格路径。Wuji 默认读取该目录下的 `collision/collision.json`。支持显式配置路径，原生过滤器校验总装 URDF 哈希，适配器核验必要的硬碰撞部件。启用保护时，缺件、配置不匹配或初始姿态不安全都会阻止启动。显式 `--collision-profile off` 可运行无保护仿真，面板持续显示关闭状态。

## 操作

1. 在“关节 / 轨迹”页以度输入 J1–J7。单侧“提交关节目标”保持另一臂当前反馈，原生发送过滤器逐步核验候选状态。“运行双臂轨迹”和“双臂回 Home”还会先认证整条关节线段。时长默认为 3 秒，原生规划器可按关节速度限制延长。
2. 在“工位坐标 TCP”页设置 XYZ（米）及固定轴 RPY（度），点击对应侧的“跟踪 TCP 目标”。界面持续发送已选择的目标，SDK 执行 IK。反馈行给出实际关节角、TCP 平移、轨迹完成序号和 IK 统计。
3. 点击“停止并同步反馈”。关节和 TCP 目标输入会暂时锁定，等原生规划器确认两臂均释放目标、模拟反馈停稳后，编辑框与停稳位置同步。此时可以编辑新目标，或原样重提交。RoboGuard 拦停会显示物体对和净余量，IK 拒绝会显示双臂保持。两种情况下都要先停止同步，再指定安全回退或另一臂的新目标。碰撞包络复选框只改变 Rerun 显示。
4. 使用 `--save` 时，RRD 中的 `tianji/events` 保存保护状态、预检拒绝和原生拦停事件。原生拦停记录含 14 轴接受值（弧度）、失败轨迹序号和净余量（米）。可先关闭 Rerun，再退出控制面板，录制文件会在退出时写完。

双臂向量顺序为 A 左臂 `Joint1_L…Joint7_L`，再到 B 右臂 `Joint1_R…Joint7_R`。控制与碰撞使用弧度、米。总装以 `q235_base_link` 为世界根，从 URDF 获取 `world_from_Base_L/R`，同时包含左右安装旋转及平移。该工位两臂基座中心约为 (0, ±0.037, 1.203) m。总装法兰到物理法兰相差局部 Z 方向 +7 mm，Wuji 的总装法兰到指令 TCP 为 −73 mm。裸臂直接使用 SDK 的 `TCP_Link_L/R`。仿真读取同一份反馈关节算出的原生 TCP。

## 离线复现

```sh
QT_QPA_PLATFORM=offscreen .venv/tianji/bin/python tests/tianji_qt_probe.py evidence --record
.venv/tianji/bin/python -m rerun rrd verify evidence/tianji.rrd
.venv/tianji/bin/python -m pytest -q tests/test_tianji.py
QT_QPA_PLATFORM=offscreen .venv/bin/python -m pytest -q --ignore=tests/test_tianji.py
```

Qt 探针从选型窗口点击 Wuji，操作真实编辑框与按钮。在双臂 J4 分别到达 −25°、−20° 后，探针让左右 TCP 各沿工位 X 移动 8 mm。随后将左 J6/J7 设为 59.76°/89.67°，先点击双臂轨迹观察预检拦截，再点击左臂关节目标观察逐步拦停。它比较接受状态与保持后的反馈、检查安全净余量，并用新目标退回。完整读数和界面截图保存在 `evidence/tianji-ui.json`、`evidence/tianji-hold.png`。

本机一次运行中，目标姿态的左 Link7/Link5 净余量为 −14.617 mm。原生过滤器报告 `Link7_L/0/bearing/14` 与 `Link5_L/0/bearing/26`，将左 J6/J7 保持在 22.849°/33.938°。该轨迹序号为 2，完成序号保持 1。保持姿态独立查询的净余量为 +1.269 mm。过滤器可在实际接触前缩短指令并停止，逐周期边界及细分物体对随运行时序变化。运行使用原生模拟反馈、真实工位资产和 C++ RoboGuard 过滤器。

本次验证的来源为 lerobot-xensehand `c448b578`、libpytianji `0be15685`、天机分支引用的 xense-roboguard `cea04bc0`、xense-description `ab310cff`。仿真覆盖 405 个硬碰撞几何体、7,435 对候选物体。实机仍需核验左右零位、安装与工具标定、实际手指姿态、现场桌面及软垫高度，以及厂商 J6/J7 联动限位、通信延迟和制动距离。
