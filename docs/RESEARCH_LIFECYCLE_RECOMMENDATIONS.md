# Research 生命周期与交互调整建议（2026-11-02 历史方案）

> 2026-11-04 后续调整已实施：Trial 间 X 确认定位、A 同步暂停实验时间、遥测幂等重试与终态保留。下文保留原方案背景，其中 X 无绑定、暂停继续计时、仅 HTC 改动等限制已被新需求取代；现行行为以 [实验流程](EXPERIMENT_FLOW.md) 为准。

> 当前验收状态（2026-11-23）：本地三服务与HTC USB已完成12 Trial/12份最终TLX，含末题评分与Session正常完成。下文“联调待完成”仅是11月初的历史状态；现行流程与剩余检查见[实验流程](EXPERIMENT_FLOW.md)和[最新研究报告](../../xr_research_analysis/reports/research-study-readiness/index.html)。

历史方案日期：2026-11-02。已确认采用一个 Research Session 包含多个 Trial、每个 Trial 使用独立 Teleop session 的方案；HTC 已实施本方案，真实三服务和设备联调仍待完成；当前代码行为见 [实验流程](EXPERIMENT_FLOW.md)。

**ARGUS 提供通用控制能力，HTC Research 决定按键如何影响 Trial，Teleop 执行控制状态转换。** MainScene 和 ARGUS 不引入 Research 概念。本方案的代码修改限定于 HTC Research 的流程编排、会话资源管理、UI 和按键逻辑；Simulator、Telemetry、Teleop 服务及 ARGUS 复用现有接口和行为，无需为此修改代码。

研究没有试次间媒体必须连续或切换必须很快的要求，因此采用逐 Trial 建立和关闭 Teleop session。HTC 自动完成这些操作，用户仍只需等待准备完成后按 A。这样可以沿用 Simulator 的关闭模式后才能加载/重置的契约，不再需要会话存续期间加载/重置的特殊握手。

## 已确认的 Trial 准备边界

- 一个 Research Session 包含多个 Trial；每个 Trial 使用独立 Teleop session。会话从该 Trial 的准备阶段开始，结束于其收尾阶段，不与正式记录窗口完全重合。失败后重建会话须使用新 session ID。
- Simulator 是每个 Trial 初始物理状态的唯一负责人：统一重置机器人关节位置/速度、任务物体位姿/速度、任务判定、任务计时和旧任务事件，并建立重置后的保持目标。
- HTC 串行完成上一 Teleop session 的关闭、模拟 Trial 和记录收尾，之后才准备下一 Trial。StopTeleop 成功表示模式已关闭；失败或结果不确定时不得继续加载、重置或建立下一会话。
- 每个 Trial 都执行统一重置。首次或任务/场景配置变化时加载；同一场景可以复用，但不能跳过重置。为减少首轮改动，也可沿用每次 LoadTask 后 ResetTrial，按需加载不是本方案的前提。
- 仿真加载/重置在 StartTeleop 之前完成；随后自动建立本 Trial 的会话、绑定机器人和输入、同步场景并建立媒体。会话绑定后只重新应用客户端 SceneConfig，不再次加载/重置服务端。
- Trial 切换不调用 Teleop ResetControl，也不使用 Pause → 准备任务 → Resume。Pause/Resume 只用于当前 Trial 内的控制暂停/恢复。
- 准备不打开下一 Trial 的遥测窗口，不启动任务计时或控制。准备完成仍等待新的 A，不缓存准备期间的 A 请求，不自动开始。

`TrialPreparing`、`TrialReady` 是目标流程阶段名，不表示当前代码已有同名状态。TrialReady 至少要求仿真重置成功、当前会话的场景/机器人绑定及配置同步完成、Teleop READY、重置后的新鲜实测反馈及有效输入。相对模式 READY 不产生 solved preview，不能等待不存在的预览。A 按下时重新检查就绪条件；重置或 StartTeleop 回包成功不能单独构成 TrialReady。

任务判定和计时在准备时处于未开始状态；物理与反馈可继续运行。A 后才注册遥测、启动模拟 Trial/流并请求 StartControl。StartControl 的成功回包不等同于已经 TRACKING。

## 已确认的交互方向

| 操作 | HTC Research 的目标行为 | 控制能力 |
| --- | --- | --- |
| A，TrialReady 且就绪条件有效 | 注册遥测、启动模拟 Trial/流、开始控制；失败由研究编排收尾 | StartControl |
| A，当前 Trial 运行且 TRACKING | 暂停控制，按权威状态更新 UI | PauseTeleop |
| A，当前 Trial 运行且 PAUSED | 请求重新接管，等待权威状态 | ResumeTeleop |
| A，准备、接管、收尾或恢复中 | 不派发冲突操作，不积压稍后自动开始的请求 | 研究流程门控 |
| B | 退出研究会话，取消后续自动准备；中止/归档活动 Trial 并释放资源 | 当前会话只发 StopTeleop，不预先补发 StopControl |
| X | 不用于暂停/恢复，也不绑定任何 Trial 操作 | 无 Research Trial 动作 |
| 任务终态或研究界面的完成/失败/中止 | 关闭本 Trial 的 Teleop session，结束模拟和记录；按队列策略自动准备下一 Trial，等待 A | StopTeleop，不预先补发 StopControl |

正常 Trial 结束和 B 都复用 StopTeleop，但编排意图不同：前者允许继续队列，后者退出研究。HTC 必须保留退出意图，避免迟到的收尾回调在 B 后再次启动准备。没有活动会话时 B 不需要发送无效的停止请求；创建会话尚在进行时，应处理其最终结果并清理可能已创建的会话。

X 的其他非 Research 功能（例如组合键切相机）不在本方案范围。A 不再以“运行中再次按下即中止 Trial”的方式工作。任务结果和研究界面负责 Trial 编排。

StopTeleop 内部先停止控制，再关闭会话及 ROS 模式；模式关闭失败会传播为失败结果。HTC 应检查最终操作结果，不能只看 RPC 已返回或本地已显示停止。独立 StopControl 仍是通用的保留会话停止能力，但不用于本方案的正常 Trial 切换。见 [Teleop runtime](../../xr_teleop_server_lite/runtime/teleop_runtime_session.py)。

### 按键实施与暂停边界

ResearchUIManager 已将 A 统一为开始/暂停/恢复，取消 X 的 Research 绑定；任务终态与研究 UI 负责结束 Trial。

当前 Pause 只影响 Teleop 控制，模拟物理、任务倒计时和采集继续。A/B 操作习惯不决定实验暂停政策；若以后要求冻结任务时间，应另行定义并评估接口需求，不纳入此次仅调整 Research 编排的范围。

## 已处理的原有冲突及证据

| 组件 | 调整前实现或服务端契约 | 原有影响 |
| --- | --- | --- |
| HTC `LaunchResearchAsync` | 先准备模拟任务，建立 Teleop 会话后再次调用 `PrepareResearchSimulationTrial` | 第二次 `LoadTask` 发生在 ROS 模式已开启之后 |
| HTC `FinishTrialCoreAsync` | `StopControl` 成功后结束研究 Trial，直接准备下一任务，保留 Teleop 会话 | 下一次 `LoadTask`/`ResetTrial` 仍处于已开启模式 |
| Teleop `fake_joints` / `joint_base` | `start_session` 调用 `activate`；`stop_session` 调用 `deactivate`；`stop_control` 只处理命令发布 | 停止控制不等于退出 ROS 遥操模式 |
| Simulator `SimulationEngine` | 加载、试次复位及 viewer 复位都要求 `teleoperation_enabled == false` | 模式未关闭时返回 `Stop teleoperation before loading or resetting a scene` |

代码入口：

- [HTC ResearchUIManager](../../XRTELEOPHTC/Assets/Scripts/ResearchUIManager.cs)：`LaunchResearchAsync`、`FinishTrialCoreAsync`、`PrepareResearchSimulationTrial`。
- [HTC ResearchTeleopSession](../../XRTELEOPHTC/Assets/Scripts/Research/ResearchTeleopSession.cs)：`LaunchAsync`、`StopControlAsync`、`EndAsync`。
- [fake_joints transport](../../xr_teleop_server_lite/server/ros_adapters/teleop_transport_ros_fake_joints.py)、[joint_base transport](../../xr_teleop_server_lite/server/ros_adapters/teleop_transport_ros_joint_base.py)：会话激活/关闭与控制发布分别管理。
- [SimulationEngine](../src/simulator_server/core/engine.py)：`_require_teleoperation_disabled_locked`、`load_task`、`reset_trial`。

这些原有冲突由 HTC 的逐 Trial 关闭/重建和客户端 SceneConfig 重新应用处理。服务端契约保持不变；Editor 模拟响应测试仍不能代替真实 ROS 链路验收。

## 推荐的生命周期组织

```text
上一 Trial 结束（首个 Trial 跳过上一段收尾）
  → StopTeleop 成功：控制停止、模式关闭、会话清理
  → 停止上一模拟 Trial/流和客户端采集 / EndTrial
  → TrialPreparing：LoadTask（可按需）/ Simulator 统一 ResetTrial
  → 自动 StartTeleop：新 session ID / 绑定输入和机器人 / 建立媒体
  → 重新应用客户端 SceneConfig / 配置同步 / 新实测反馈和输入就绪
  → TrialReady，等待新的 A
  → A：RegisterTrialContext / StartTrial 和流 / StartControl
  → Trial 内 A：Pause / Resume
  → 任务结果或研究界面结束，进入下一轮收尾
```

首个 Trial 同样先加载/重置模拟，再建立会话，以提供会话启动所需反馈；无需先创建空会话再停止。正常结束当前 Trial 后，只释放本 Trial 的会话资源，保留 Research Session、参与者、任务队列和必要的服务连接。最后一个 Trial 收尾后进入研究完成状态，不再建立会话。

网络连接可以复用，但连接存活不等于 Teleop session 保留。输入同步、媒体、模型引用、会话流和回调归属须按新 session 重新建立，不能复用旧 session ID 或旧就绪证据。关闭会话不能被当作消除所有迟到消息的证明；仍需使用现有模式检查、缓冲清理以及 HTC 的会话/Trial 归属检查，隔离旧命令、旧事件与异步回调。

准备失败保留研究上下文并阻止 A。若已创建或可能已创建 Teleop session，应先完成其清理，再重试仿真加载/重置；关闭失败进入恢复流程，不盲目重新创建。注册之后的启动失败需要收尾已打开的模拟/记录窗口。上一 Trial 的记录收尾失败也不得推进下一 Trial，避免活动窗口重叠。

## 已实施范围：HTC Research

1. 将正常 Trial 结束改为结束本 Trial 的 Teleop session；复用 ResearchTeleopSession.EndAsync 的通用关闭能力，核对失败结果并串行完成模拟、采集和记录收尾。
2. 分离“结束本 Trial 会话”和“退出整个研究”的编排。当前完整退出还会关闭服务连接和研究资源，不能直接把整套退出流程用于每个 Trial。B 及研究退出取消后续准备，正常结束才按队列继续。
3. 统一首次及后续 Trial 的准备流程：先模拟加载/重置，再 LaunchAsync 建立新会话。补充缓存 SceneConfig 的客户端重新应用入口，移除 Launch 后重复服务端准备。
4. 管理每次会话的输入同步、模型、媒体和回调，保留 Research Session 和队列；使用当前会话/Trial 归属阻止迟到回调推进错误阶段。
5. 调整 UI 和 A/B/X 绑定、就绪门控、重复终态防护及失败恢复。用户无需手动为每个 Trial 点击 Launch 或建立连接。

Simulator 保留现有 disabled-mode 检查和 LoadTask/ResetTrial/StartTrial/StopTrial；Telemetry 保留 RegisterTrialContext/EndTrial 和被动记录；Teleop 保留 StartTeleop/StopTeleop 及 Start/Pause/Resume 控制契约。无需新增会话内重置协议，也无需让服务端、MainScene 或 ARGUS 理解 Research Trial。文档同步不代表这些仓库需要代码修改。

## 后续验证要求

1. 连续多个 Trial 使用不同 Teleop session ID；每次正常结束只发 StopTeleop，不冗余发送 StopControl，退出确认前不加载/重置或重建。
2. 首次和后续 Trial 均在模式关闭时统一重置机器人、物体、任务计时与事件；会话建立后不重复服务端加载/重置。相同任务也必须复位，不调用 ResetControl。
3. A 在准备完成、TRACKING、PAUSED、接管和收尾阶段仅执行对应操作；X 无暂停/恢复和 Trial 动作；准备完成不自动开始。
4. B 在准备、会话启动、运行和收尾期间均取消队列推进，已创建会话被正确清理，不被迟到回调重新启动。
5. 注入 StopTeleop 失败、准备/启动失败、记录收尾失败、断线和迟到数据，确认不跨阶段推进、不重用旧会话证据，重试前清理完成。
6. 验证会话资源释放与重新绑定、两种 ROS transport 的模式关闭及旧命令隔离、重置后新反馈及输入门控；不要求媒体跨 Trial 连续。
7. 核对每个已注册 Trial 一次记录结束、准备阶段不计入下一 Trial、任务时钟从 StartTrial 开始、终态及实际归档文件。完成真实三服务与 HTC 设备联调。

HTC 已实施上述流程、资源管理和按键修改，Simulator、Telemetry、Teleop 服务及 ARGUS 未改代码。Research EditMode 测试覆盖连续 Trial、失败收尾、退出竞争和按键；真实三服务及设备联调待完成。具体实现和验证记录见 [HTC 文档](../../XRTELEOPHTC/docs/README.md)。
