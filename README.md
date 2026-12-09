# Xense Motion Viewer

在 Rerun 中对照双臂机器人的运动目标与反馈。可以用 Qt 手动操作离线仿真，也可以观察策略轨迹、录制运动过程，并沿时间轴回看。

## 当前支持

`--station` 按「本体-末端」命名。用 `xmv-qt --list-models` 或 `xmv-policy --list-models` 可查看对应入口的机型清单。

| 机型 | `--station` | Qt 离线控制 | 离线策略仿真 | xense-openpi 在线显示 |
| --- | --- | --- | --- | --- |
| Elite CS66 + TacCap | `elite-taccap` | FK、IK、Follow、夹爪 | 支持 | 已接入 |
| Elite CS66 + DH AG95 | `elite-dh-ag95` | FK、IK、Follow、夹爪 | 支持 | 未提供 |
| 天机 M6-40 + Wuji Hand 2 | `tianji-wuji` | FK、IK、Follow，手指保持中立 | 未提供 | 未提供 |
| 天机 M6-40 + TacCap | `tianji-taccap` | FK、IK、Follow | 未提供 | 未提供 |
| 天机 M6-40 裸法兰 | `tianji-bare` | FK、IK、Follow | 未提供 | 未提供 |

## 安装

Linux x86-64，CPython 3.12。使用具有 XMV 和 xense-description 读取权限的 GitHub 账号。递归克隆取回 Qt 所需的 URDF 和网格，跳过 Git LFS 中的 CAD、USD 文件。向团队获取[清单](vendor/README.md)中的三个原生 wheel，放到仓库外的同一目录。pip 从该目录安装它们，从包索引下载 Qt、Rerun 等通用依赖。

```sh
GIT_LFS_SKIP_SMUDGE=1 git clone --recurse-submodules git@github.com:XenseRobotics-AI/xense-motion-viewer.git
cd xense-motion-viewer
python3.12 -m venv .venv
source .venv/bin/activate
export XMV_WHEEL_DIR=/absolute/path/to/xmv-wheels  # 换成本机实际目录
(cd "$XMV_WHEEL_DIR" && sha256sum -c -) < vendor/SHA256SUMS
python -m pip install -r requirements-qt.txt
xmv-qt --station tianji-wuji
```

已有工作树可在当前分支执行 `GIT_LFS_SKIP_SMUDGE=1 git submodule update --init --recursive`，再从创建或激活虚拟环境开始安装。复用旧环境且替换了同版本 wheel 时，按维护说明强制重装。[wheel 清单、校验和更新方法](vendor/README.md)

## 模型与控制

公共 URDF 和网格来自 [xense-description 子模块](third_party/xense-description)，并应统一通过其 Python API 按稳定资源 ID 加载。XMV 在[工位资源目录](src/xense_motion_viewer/assets/stations)维护控制链、外参配置与碰撞配置。Qt 用 `libpyelite` 或 `libpytianji` 控制仿真，有碰撞保护的工位把实际加载的 URDF 和对应的 `collision.json` 一起交给 **RoboGuard 0.2.0（build 4）**。

| 工位 | 仿真使用的 URDF / 资源 ID | 默认碰撞保护 |
| --- | --- | --- |
| `elite-taccap` | `xense_description.get_assembly_urdf("assembly.diagonal_elite_cs66_taccap_el05_table")`（带桌 EL05 标准总装）与 XMV 单臂控制链 | XMV 的 `elite-taccap/collision.json` |
| `elite-dh-ag95` | XMV 的双臂总装和单臂控制链，网格引用子模块 | XMV 的 `elite-dh-ag95/collision.json` |
| `tianji-wuji` | `xense_description.get_assembly_urdf("assembly.humanoid_tianji_m6ccs_wujihand2_table")`（带桌标准总装） | XMV 的 `tianji-wuji/collision.json` |
| `tianji-taccap` | `xense_description.get_assembly_urdf("assembly.humanoid_tianji_m6ccs_taccap")` | 无配套配置 |
| `tianji-bare` | XMV 的 `tianji-bare/urdf/marvin_m6.urdf`，臂体网格引用子模块 | 无配套配置 |

### 使用 `xense-description` 模型的规范

在 XMV 中接入或升级机器人模型时，必须遵循 `xense-description` 的标准资产接口：

1. **子模块同步**：克隆或更新子模块时使用 `GIT_LFS_SKIP_SMUDGE=1 git submodule update --init --recursive`，获取 URDF 与网格同时跳过 Git LFS 中的大体积 STEP/CAD 原件；更新后若以可编辑模式安装，无需重复拷贝资产。
2. **通过 Python API + 稳定资源 ID 加载**：总装模型统一调用 `xense_description.get_assembly_urdf(assembly_id)`，单个部件调用 `xense_description.get_asset_urdf(asset_id, variant="default")`。**禁止**硬编码 `third_party/xense-description/assets/...` 内部路径，也**禁止**在 `assets/stations/` 下创建指向子模块内部网格的软链接（上游目录调整或版本演进时会产生悬空软链）。
3. **显式选择 `-table` 与末端变体**：
   - 无后缀装配默认**不含工作台**；需要桌面渲染与桌面防碰的工位（如 `tianji-wuji`、`elite-taccap`）必须选用带桌变体 `*_table`（对应 `*-table.urdf`）。
   - TacCap 从爪默认入口对应新版 **RS00**（`slave-v2026.12.05`）；若工位实机或控制配方使用公开版 **EL05**（`slave-v0.3.0`），必须显式选择 `*_el05` / `*_el05_table` 变体，并核对 TCP 变换与夹爪开度标定一致。
   - 平台去编号后的标准前缀为 `assembly.diagonal_elite_cs66_*`、`assembly.diagonal_flexiv_rizon4_*`、`assembly.forward_flexiv_rizon4s_*`、`assembly.forward_flexiv_rizon4r_*`，新接入请直接使用规范 ID 而非旧编号别名。
4. **RoboGuard `collision.json` 严格对齐**：切换或升级装配 URDF 后，必须核对 `collision.json` 的 `urdf_sha256`、所有碰撞体绑定 `frame` 名称及局部坐标系（如 RealSense 相机切换 ROS 坐标系后的位姿、支架分件与带桌 `worktable_link`/`worktable_120cm_base`、以及适配器 link 重命名），确保硬帧校验、预警与拦截覆盖完整，不得通过删减碰撞体或放宽裕度绕过检查。

## 快速开始

| 我想做什么 | 在已激活的环境中运行 |
| --- | --- |
| 打开机型选择器 | `xmv-qt` |
| 手动操作 Elite 或天机 | `xmv-qt --station elite-taccap` 或 `xmv-qt --station tianji-wuji` |
| 在 Elite 仿真中运行内置双臂轨迹 | `xmv-policy --station elite-taccap` |
| 录制前 5 秒的策略参考和仿真反馈 | `xmv-policy --station elite-taccap --duration 5 --no-viewer --save recordings/demo.rrd` |
| 单独回放刚才的录制，或打开已有的 RRD | `xmv-policy-replay recordings/demo.rrd` |

Qt 打开后，可在 FK 页调整关节，在 IK 页移动工具中心点（TCP），在 Follow 页拖动虚拟手柄。回放 RRD 只需要录制文件。在线观察真实策略时，在 xense-openpi 的推理任务中启用可视化。[Follow 操作](docs/follow.md) · [在线显示](docs/live.md)

## 接入新的机械臂

1. **描述模型。** 优先通过 `xense_description.get_assembly_urdf(assembly_id)`（需要工作台时选 `*_table`，按实机末端选默认 RS00 或 `*_el05`）加载标准装配 URDF，核对关节名称与顺序、左右臂基座（`world_from_base`）及 TCP 变换，并同步校验配套 `collision.json` 与所有硬帧。用一个已知姿态核对 SDK 与 Viewer 中的左右臂、关节方向和工具位置。
2. **适配离线控制。** 用 `RobotDescription` 描述模型，用 `RobotState` 返回仿真反馈。声明支持的关节组、目标和限位，由适配器把 Qt 输入交给 SDK；规划、碰撞检查和运动结果由仿真提供。[适配器示例](docs/adapters.md)
3. **接到 Qt 入口。** 在工位目录登记「本体-末端」名称，并把该机型分发到对应适配器。验证机型选择、一次关节或 TCP 动作以及录制回放，再更新上方支持表。[工位目录](src/xense_motion_viewer/stations.py) · [Qt 入口](src/xense_motion_viewer/qt.py)

## 接入新的策略

- **在线推理，在宿主项目接入。** 以 xense-openpi 为例，宿主负责模型推理、机器人连接和动作执行。将策略输出转换为带时间戳的世界坐标 TCP 参考，从 SDK 独立采样关节和 TCP 反馈，通过 `LiveFrame` 发布给 XMV。验收时对照同一时刻的参考和实测轨迹。未来接入天机在线策略也走这条路径。[在线接口与 Elite 接入方式](docs/live.md#xense-openpi-接入)
- **离线验证，在 XMV 接入。** 需要策略驱动仿真时，将输出转换为具名关节的绝对位置或世界坐标 TCP 位姿，按原始时间组织成 `PolicyChunk`。通过 `PolicyInput` 将选中目标提交给工位适配器，记录仿真反馈，用一段已知轨迹核对单位、时序和左右臂映射。[策略输入、数据导入与回放](docs/policy.md)
