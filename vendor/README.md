# 安装包与更新

[Qt 安装清单](../requirements-qt.txt)从子模块安装模型目录，从仓库外的 `XMV_WHEEL_DIR` 目录安装下列 Linux x86-64 / CPython 3.12 二进制包。运行 Qt 的用户只需按[主 README](../README.md#安装)安装。

| wheel | 用途 | 来源 |
| --- | --- | --- |
| libpyelite 0.1.0 | Elite 原生规划、运动学和发送限制 | [libpyelite](https://github.com/XenseRobotics-AI/libpyelite) · [构建标识](libpyelite-provenance.json) |
| libpytianji 0.1.4 | 天机运动学和轨迹插补 | [libpytianji · 0be1568](https://github.com/XenseRobotics-AI/libpytianji/tree/0be1568530c1162d878874848ddd98845f599533) |
| xense-roboguard 0.2.0，build 4 | 双臂工位碰撞检查 | [xense-roboguard · d7cf400](https://github.com/XenseRobotics-AI/xense-roboguard/tree/d7cf40042e47896c449a6ee3e6abb8b8605b466d) |

Elite 与天机的离线仿真都由 XMV 推进。机械臂 SDK 提供运动计算，XMV 把每一步候选关节位置交给 RoboGuard 检查，再发布获准的位置。[天机仿真说明](../docs/tianji.md)

## 更新 wheel

1. 从上游获取或构建 wheel，通过团队内部渠道分发。将本机使用的包放到仓库外的 `XMV_WHEEL_DIR` 目录。
2. 在 XMV 中更新 `requirements-qt.txt` 的文件名和 `pyproject.toml` 的版本约束。用已验证构建生成或替换 `vendor/SHA256SUMS` 中对应的记录，每行保留 SHA-256 和文件名。在仓库根目录执行以下命令核对全部安装包。

   ```sh
   (cd "$XMV_WHEEL_DIR" && sha256sum -c -) < vendor/SHA256SUMS
   ```

3. 在新环境运行主 README 的安装命令和 `python -m pip check`。若复用环境且包版本号相同，先用 `python -m pip install --force-reinstall --no-deps "/实际目录/更新后的文件名.whl"` 重装每个已替换的包。分别打开 Elite 和天机 Qt 工位，验证运动目标、反馈和碰撞拦停。

## 更新工位资源

子模块固定在 `ba13f80`，其 Wuji 总装与当前碰撞配置的 URDF SHA-256 匹配。升级时，在子模块检出目标远端提交，核对 URDF、网格、工具坐标和碰撞配置，再提交 XMV 的子模块指针。其他检出用 `git submodule update --init --recursive` 跟随该版本。[xense-description](../third_party/xense-description)

XMV 的补充文件放在 [assets/stations](../src/xense_motion_viewer/assets/stations)。Elite 双臂标定总装、单臂控制链、夹爪标定和碰撞配置以表中 libpyelite 构建为来源。裸法兰 URDF、底座与支架来自表中 libpytianji 构建。两者保留原 URDF 字节，所引用的相同网格通过相对符号链接复用子模块。Wuji 碰撞配置以资源提交 `ab310cf` 为基础，XMV 使用固定子模块的原始 STL 重新拟合双臂肩部与腕部的内部碰撞包络。合并分块时，脚本验证外包络包含所有原始细分凸体。维护者在装有 NumPy、SciPy 的环境运行 `python scripts/refit_tianji_wrist.py` 可重建这些包络。[拟合脚本](../scripts/refit_tianji_wrist.py)更新时，配套 URDF 与碰撞配置一起验证，由 RoboGuard 核对 URDF 哈希。天机 TacCap 和裸法兰当前无配套工位碰撞配置。
