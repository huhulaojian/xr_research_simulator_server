# Mac 本机 ROS 联调环境

2026-11-06：将联调依赖从临时目录迁移到固定目录。这里只构建 `crb_ros_msg`，不构建整个机器人控制工作空间，也不覆盖 Linux 产物。

## 固定目录

默认假定几个项目是同级目录，Conda 位于 `~/miniconda3`。

| 内容 | 路径（相对 Projects） |
| --- | --- |
| 消息源码 | `casbot_ws/src/crb_ros_msg` |
| Mac 构建缓存 | `casbot_ws/build_macos` |
| Mac 消息安装 | `casbot_ws/install_macos` |
| colcon 构建日志 | `casbot_ws/log_macos` |
| 本机模型、遥操配置、遥测配置、新记录及日志 | `xr_research_simulator_server/.local/macos` |

## Conda 环境与服务对应关系

`xr_research_runtime` 是本机已有的 **Conda 环境名称**，供 Research 四端联调中的遥操服务端与仿真服务端共用。它包含 Python 3.11、ROS2 Humble、MuJoCo/dm_control 及 IK 依赖，已用于此前的四端联调。本机路径为 `/Users/wangyaoting/miniconda3/envs/xr_research_runtime`。

| Conda 环境 | 用途 | Python |
| --- | --- | --- |
| `xr_research_runtime` | 遥操服务端、仿真服务端 | 3.11 |
| `xr_research_telemetry` | 遥测服务端、Mac ROS 消息编译 | 3.11 |
| `xr_teleop_macos` | 保留的早期遥操基础环境；四端 ROS 联调使用上面的 `xr_research_runtime` | 3.10 |

手动激活并核对解释器：

```bash
source ~/miniconda3/etc/profile.d/conda.sh
conda activate xr_research_runtime
python -c 'import sys; print(sys.executable)'
```

Conda 激活负责选择 Python 和依赖；Mac 自定义 ROS 消息还需加载 `casbot_ws/install_macos/local_setup.bash`。下方统一启动脚本会自动激活对应环境并加载消息库，四端联调优先复用这些已有环境与入口。

Mac 消息库为 arm64 / Python 3.11，使用 `xr_research_telemetry` 环境的 ROS2 Humble 与编译工具构建。两个四端服务环境统一加载 `install_macos/local_setup.bash`。

`casbot_ws/build`、`install`、`log` 中的 Linux 产物保持原样。不要在 Mac 上 source 原 `install`。旧的测试数据、日志仍保留在原目录，新记录写入 `.local/macos/records`。

## 编译与启动

在仿真端项目目录执行：

```bash
bash scripts/build_macos_messages.sh
```

分别在三个终端启动（先结束旧实例，避免重复监听）：

```bash
bash scripts/run_macos_server.sh simulator
bash scripts/run_macos_server.sh telemetry
bash scripts/run_macos_server.sh teleop
```

端口分别为 50062、50061、50051。默认 `ROS_DOMAIN_ID=73`，`ROS_LOCALHOST_ONLY=1`，遥操发现广播限制在 loopback。该入口启动三个 PC 服务；HTC 的 ADB 映射与发现广播仍使用既有 USB 测试流程。

独立命令也可复用同一环境：

```bash
bash scripts/macos_env.sh runtime python -c 'from crb_ros_msg.msg import UpperJointData; print(UpperJointData())'
bash scripts/macos_env.sh telemetry python -c 'from crb_ros_msg.msg import UpperJointData; print(UpperJointData())'
```

环境脚本在子进程内清除旧 ROS/Python overlay，激活对应 Conda 环境，再加载 Mac 消息库；不会改变调用者的 shell。使用 `local_setup.bash`，避免安装目录的完整 `setup.bash` 链入构建环境。可通过 `CASBOT_WS`、`XR_CONDA_ROOT`、`XR_MACOS_RUN_DIR` 覆盖默认位置；更换安装位置或 Python ABI 后应重新构建，不能直接移动已有二进制。

## 本机模型与配置快照

`.local/macos/teleop-configs` 和 `casbot_02_7dof_pin34.bin` 来自此前实际联调的配置与已验证 Pinocchio 3.4 模型。本次只替换模型和存储的绝对路径，没有调整 IK、控制或保护参数；迁移来源和文件校验值见 `.local/macos/migration-manifest.json`。

这是本机配置快照，不自动追随遥操仓库配置更新。新机器需准备兼容的模型与配置，不能仅凭消息构建脚本启动全部服务；本机现有快照已固定保存。遥操上次成功配置仍由遥操项目的 `.local/xr_last_selections.json` 管理。

历史 `tmp/fulltest-20261104/run_server.zsh` 已转发到新入口。旧测试报告中的临时目录路径是历史记录，不是新启动入口的依赖。仿真在运行时生成临时组合场景文件属于正常行为，与持久保存的消息库和模型无关。

## 验证

新库已在两个 Conda 环境完成 `UpperJointData` 导入、序列化/反序列化，以及独立 ROS 域中的跨环境 DDS 发布/订阅。验证输出保存在 `.local/macos/validation`。消息安装目录不引用旧 `/private/tmp/xr-fulltest-20261104`。


## 2026-11-21：smoothing 默认值兼容与原环境复验

`JointSmoothingConfig` 的两个映射默认值现采用 `field(default_factory=dict)`，并沿用原 `__post_init__` 冻结；该最小兼容修复按用户确认保留，不调整限速、限加速度或其他遥操逻辑。原环境 `xr_research_runtime`（Python 3.11.18）和 `xr_research_telemetry`（Python 3.11.13）可启动三个服务，HTC Unity 宿主已再次通过真实 gRPC/ROS 四端验证：4 个练习及 12 个正式试次生命周期、重采、暂停/恢复、练习转正式及收尾。输入为合成 XR/眼动信号，记录写入 `.local/macos/smoothing-compatible-startup/records`，ROS 测试域为 97；验证后测试服务已停止，修复保留。

本轮 smoothing 测试 7/7，四端运行测试 1/1；环境和归档核对见 `.local/macos/smoothing-compatible-startup/four-end-summary.json`。当前遥操启动还使用项目已有依赖 `httpx==0.28.1`，上一轮已在原环境补齐，本轮未重新创建环境。
