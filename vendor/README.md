# 安装包与更新

[Qt 安装清单](../requirements-qt.txt)从子模块安装模型目录，从仓库外的 `XMV_WHEEL_DIR` 目录安装下列 Linux x86-64 / CPython 3.12 二进制包。运行 Qt 的用户只需按[主 README](../README.md#安装)安装。

| wheel | 用途 | 来源 |
| --- | --- | --- |
| libpyelite 0.1.0 | Elite 原生规划、运动学和发送限制 | [libpyelite](https://github.com/XenseRobotics-AI/libpyelite) · [构建标识](libpyelite-provenance.json) |
| libpytianji 0.1.4 | 天机运动学、轨迹插补和仿真反馈 | [libpytianji · 0be1568](https://github.com/XenseRobotics-AI/libpytianji/tree/0be1568530c1162d878874848ddd98845f599533) |
| xense-roboguard 0.2.0，build 4 | 双臂工位碰撞检查 | [xense-roboguard · d7cf400](https://github.com/XenseRobotics-AI/xense-roboguard/tree/d7cf40042e47896c449a6ee3e6abb8b8605b466d) |
| lerobot-tianji-roboguard-filter 0.1.0+rg0.2.0 | 在天机原生控制循环中执行同版本碰撞检查 | [过滤器源码 · c448b57](https://github.com/XenseRobotics-AI/lerobot-xensehand/tree/c448b5780ac45fb6491005509de32ffee1d4f249/native/tianji_roboguard) |

Elite 由 XMV 逐步调用 RoboGuard。天机在 SDK 内部生成运动步，启用碰撞保护的工位通过第四个包把 RoboGuard 接到控制器的 `set_command_filter()` 接口。目前默认使用该接口的工位是 `tianji-wuji`。[天机仿真说明](../docs/tianji.md)

## 更新 wheel

1. 从上游获取或构建 wheel，通过团队内部渠道分发。将本机使用的包放到仓库外的 `XMV_WHEEL_DIR` 目录。过滤器静态链接 RoboGuard 核心，升级核心时需同步更新构建脚本中的源码版本并重建过滤器。[过滤器构建脚本](../scripts/build_tianji_filter.sh)
2. 在 XMV 中更新 `requirements-qt.txt` 的文件名和 `pyproject.toml` 的版本约束。用已验证构建生成或替换 `vendor/SHA256SUMS` 中对应的记录，每行保留 SHA-256 和文件名。在仓库根目录执行以下命令核对全部安装包。

   ```sh
   (cd "$XMV_WHEEL_DIR" && sha256sum -c -) < vendor/SHA256SUMS
   ```

3. 在新环境运行主 README 的安装命令和 `python -m pip check`。若复用环境且包版本号相同，先用 `python -m pip install --force-reinstall --no-deps "/实际目录/更新后的文件名.whl"` 重装每个已替换的包。分别打开 Elite 和天机 Qt 工位，验证运动目标、反馈和碰撞拦停。

## 更新工位资源

子模块固定在 `ba13f80`，其 Wuji 总装与当前碰撞配置的 URDF SHA-256 匹配。升级时，在子模块检出目标远端提交，核对 URDF、网格、工具坐标和碰撞配置，再提交 XMV 的子模块指针。其他检出用 `git submodule update --init --recursive` 跟随该版本。[xense-description](../third_party/xense-description)

XMV 的补充文件放在 [assets/stations](../src/xense_motion_viewer/assets/stations)。Elite 双臂标定总装、单臂控制链、夹爪标定和碰撞配置以表中 libpyelite 构建为来源。裸法兰 URDF、底座与支架来自表中 libpytianji 构建。两者保留原 URDF 字节，所引用的相同网格通过相对符号链接复用子模块。Wuji 的碰撞配置取自已验证的本地资源提交 `ab310cf`，文件随 XMV 分发。更新时，配套 URDF 与碰撞配置一起验证，由 RoboGuard 核对 URDF 哈希。天机 TacCap 和裸法兰当前无配套工位碰撞配置。
