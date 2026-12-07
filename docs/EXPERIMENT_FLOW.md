# Current Research Experiment Flow

Updated: 2026-11-23. This document describes the current HTC client orchestration and the contracts implemented by the three services. It is the shared flow reference; service internals remain in each repository. The agreed preparation boundary is summarized below and detailed in [Research Lifecycle Recommendations](RESEARCH_LIFECYCLE_RECOMMENDATIONS.md). The local three-service/HTC USB normal flow has completed one layout-blocked L4 hardware pilot: 12/12 Trials and 12/12 final TLX responses, including the last Trial, with matching local/remote records and a completed Session. New insertion rules and post-pilot UI/position changes still require targeted device retesting; fault injection and the task-blocked order are separate checks. See the [current readiness report](../../xr_research_analysis/reports/research-study-readiness/index.html).

HTC ends each Teleop session successfully before simulator load/reset and starts the next session afterwards. This uses the existing disabled-mode guard. The former retained-session and post-Launch reload conflicts are addressed in the client; Teleop server and ARGUS code remain unchanged. The pause-clock and retry changes require updated Research Simulator and Research Telemetry services.

## System Responsibilities

| Project | Current responsibility |
| --- | --- |
| `XRTELEOPHTC` | Research scene, participants, experiment queue, spatial conditions, trial orchestration, visualization, eye and interaction capture |
| `ARGUS` | Shared V3 selection, inputs, command synchronization, control coordination, configuration UI and media; no Research-specific protocols or experiment logic |
| `xr_teleop_server_lite` | Robot capabilities and exclusive Teleop session, input processing and robot control; does not own Research trial IDs |
| `xr_research_simulator_server` | dm_control/MuJoCo physics, scene load/reset, task state, countdown, joint/object state and task events |
| `xr_research_telemetry_server` | One global active trial, Unity data ingestion, passive ROS recording, raw JSON/JSONL storage and frozen asset archival |
| `xr_research_analysis` | Offline integrity/clock audits, calibration, AOI, features, statistics/information theory, Rerun and reports |

Unity connects to Teleop V3 at the selected discovery endpoint, and to `ResearchTelemetryService` and `ResearchSimulationService` at ports `50061` and `50062` by default. HTC derives the Research addresses from the selected Teleop host unless configured otherwise. Creating a client channel alone does not prove service availability.

Services do not orchestrate one another through gRPC. Teleop controls the simulator through ROS2 service calls and command topics; telemetry subscribes passively. Neither producer waits for telemetry acknowledgements.

HTC currently provides three tasks (`pick_place`, `push_t`, `insert_block`) for `CASBOT_02_7DA / brainco_hand`, crossed with five spatial conditions to form 15 planned Trials, arranged in layout-blocked or task-blocked groups with saved allocation and order. The HTC client places the robot on the operator’s left (+30°) or right (−30°) for the two side-by-side conditions. Both use the same simulator task assets and joint controls. Simulator additionally supports `empty` and W1 + F90 assets; that does not provide W1 Research task prefabs in HTC. See the [HTC Research description](../../XRTELEOPHTC/docs/RESEARCH_PROJECT_DESCRIPTION.md) for scene configuration and layout.

## Distinct Lifecycles

| Boundary | Current meaning |
| --- | --- |
| Experiment Session | HTC participant/session metadata, saved group/order and planned Trial queue; separate practice/formal purposes |
| Teleop `StartTeleop` / `StopTeleop` | Resource session and ROS mode activation/deactivation; client and Teleop session IDs identify requests |
| Teleop `StartControl` / `StopControl` | Control execution inside the Teleop session; stopping control does not deactivate the ROS mode |
| Telemetry `RegisterTrialContext` / `EndTrial` | Recording window for one Research trial |
| Simulator `StartTrial` / `StopTrial` | Trial attribution and task lifecycle, including starting the task clock; does not enable/disable ROS mode or start/stop physics |

The experiment session ID, Teleop session ID and Research trial ID are separate. ROS messages without trial IDs are attributed by telemetry's active recording window. Physics and measured joint feedback continue after scene load, including while commands are stopped or stale.

## Trial Preparation Boundary

One Research Session contains multiple trials, each with its own Teleop session.
HTC creates and ends those sessions. After each finalized formal Trial, users submit its six-item TLX, rest as needed, return to their starting position and press left-controller X or click the continuation button to confirm the next layout; after preparation/readiness, press A to start. The first trial is prepared by Launch. Continuous media and very fast transitions between trials are not required.
Simulator owns the complete initial physical state before **every** trial: robot
positions/velocities, task-object poses/velocities, task evaluation, clock and events.
An unchanged scene may be reused, but reset is mandatory. Keeping LoadTask followed
by ResetTrial for every trial is also valid; conditional loading is optional.

```text
Finish Trial N (skip prior-trial cleanup for the first trial)
  -> StopTeleop succeeds: control stopped, mode disabled, session cleaned up
  -> stop previous simulator trial/streams/capture and finalize EndTrial
  -> Formal Trial: answer six Raw NASA-TLX items, review and submit (also after Trial 12)
  -> Non-final Trial: rest, then X or click continuation; capture the current HMD anchor
  -> Final Trial: completion after TLX; no thirteenth Teleop session
  -> TrialPreparing: LoadTask as needed; Simulator resets robot and task objects
  -> automatically StartTeleop with a new session ID; bind inputs/model/media
  -> reapply client SceneConfig; synchronize fresh measured feedback and inputs
  -> TrialReady: wait for a new A action
  -> A: RegisterTrialContext -> StartTrial/streams -> StartControl
```

Session lifetime includes preparation and cleanup; it is not identical to the
recording window. Recreating a failed session requires a new session ID. Network
connections and Research Session context may persist, while session-owned resources
and callback ownership must be renewed.

TrialPreparing and TrialReady describe UI/orchestration phases rather than enum names. Readiness
requires reset success, current-session bindings/config synchronization, Teleop READY,
fresh post-reset feedback and valid input. Relative READY produces no solved preview;
do not wait for it. Recheck on A and do not queue early presses. Initial preparation
also precedes StartTeleop. Reapplying client SceneConfig after binding must not reload
or reset the server. Preparation opens no next-trial recording window or task clock;
physics and feedback may continue.

Normal trial completion uses StopTeleop, which stops control internally; do not send
an extra StopControl. Task results finish the current Trial. Formal Trials then collect TLX; X or clicking continuation confirms preparation after submission.
B also uses StopTeleop but exits the research session and cancels further preparation.
A starts/pauses/resumes within the appropriate phase. X only confirms the next trial between trials; early presses are ignored. ResetControl is not used for trial preparation. MainScene and ARGUS remain
unaware of Research.

StopTeleop success confirms mode shutdown; failure or uncertainty blocks load/reset
and session recreation. Any session allocated during failed preparation must be
cleaned up before retry. Finalize any opened recording window before proceeding.
Keep existing mode guards/buffer clearing and reject stale session/trial callbacks;
teardown alone is not proof that all in-flight data has disappeared.

Research Simulator additionally exposes SetTrialPaused for task time/evaluation. Research Telemetry supports registration/finalization retries. Teleop and ARGUS remain unchanged; no live-session reset handshake is needed.
See the [implementation recommendations](RESEARCH_LIFECYCLE_RECOMMENDATIONS.md).

## Current HTC Call Sequence

1. Connect to the three services, select the robot/capability/options and subject metadata. Launch initializes or continues the research queue.
2. Prepare the task prefab and spatial layout. With no active/recovery Teleop session and no pending previous-trial cleanup, await Simulator LoadTask and ResetTrial. HTC currently performs both for every trial.
3. StartTeleop for this trial, bind input/model/media and observe measured state. Restore cached client SceneConfig after Teleop binding without reloading the server. Wait for authoritative READY, fresh input/command evidence and a measured frame received within 0.5 seconds. Relative READY does not require solved preview.
4. A registers telemetry, rechecks readiness, starts the simulator trial and streams, then calls StartControl. Registration opens capture; StartTrial starts the task clock. A successful StartControl response is not evidence of TRACKING. A during an active trial pauses/resumes control and experiment time. HTC freezes the simulator task clock before PauseTeleop and resumes it only after authoritative TRACKING following ResumeTeleop. Physics and recording continue; timeout and stable-success time exclude pauses. Failed synchronization blocks progression and requires B cleanup.
5. Task results or the Research UI call StopTeleop, then stop the simulator trial/streams and capture, and EndTrial. After successful cleanup, each formal Trial opens its six-item TLX. Submission opens rest/continuation for non-final Trials; X or clicking continuation captures the new participant anchor and prepares a new session. A cannot bypass questionnaire submission or explicit continuation. The last Trial also collects TLX; submission completes the Session without another launch. The terminal outcome is latched before StopTeleop so any cleanup failure/B recovery retains it. Failed EndTrial keeps the original result/window for retry; failed simulation/session cleanup blocks advancement.
6. B records exit intent before waiting for the active transition and cancels pending Teleop operations and telemetry registration. It closes any allocated session and recording, then releases Trial resources and clears the queue, returning home with service connections and configuration choices retained. Disconnect separately closes the connections after successful cleanup. Late callbacks cannot restart preparation. StopTeleop already stops control; HTC does not send an additional StopControl.

Simulation lifecycle RPCs are awaited asynchronously with a 10-second deadline so B can be received during preparation. Exit waits for the in-flight outcome and cleanup. Failed preparation can be retried with Launch once any allocated session is closed; failed simulation/control start finalizes the registered trial before an explicit next preparation. Stream generations and trial IDs reject stale simulator data; Teleop preparation callbacks and measured readiness are reset per session.

Telemetry unary calls use a 10-second deadline. A registration attempt retains its context/timestamp across retries and B cleanup, even if no acknowledgement arrived. Repeating the same active registration reuses its writer; repeating an acknowledged finalization returns success without rewriting its result. Conflicting context/results are rejected. Cleanup of an unregistered trial remembers cancellation so a late registration cannot reopen it. Retry history is in memory; this is not restart recovery.

The completed hardware pilot verifies the normal full-session path, including all 12 questionnaires. Four insertions originally timed out; re-evaluation with `round_insert_v2` yields success for overlap/side_by_side and timeout for side_facing/face_to_face. Original outcomes and TLX remain unchanged. This recorded-state re-evaluation does not replace the revised rule's device retest. Disconnect/fault scenarios remain separate from this successful normal-flow acceptance.

## ROS and Recording Contracts

The current C02 Teleop configuration selects `fake_joints`; `joint_base` is another supported profile. These are transport alternatives, not different Research protocols.

| Transport | Mode service (`std_srvs/srv/SetBool`) | Command topic and type |
| --- | --- | --- |
| `fake_joints` | `/switch_teleoperation` | `/joint_data`, `sensor_msgs/JointState` |
| `joint_base` | `/motion/upper_body_debug` | `/control_mux/input/teleop/joint_cmd`, `crb_ros_msg/UpperJointData`; separate `/control_mux/input/teleop/cmd_vel`, `geometry_msgs/Twist` |

Both simulator mode services and command subscribers exist at server startup. Enabling requires loaded robot physics. The services share one enable state and command buffer; use one transport at a time. Fixed-base simulation ignores validated configured base pseudo-joints and does not consume Twist base motion.

Simulator publishes measured `/joint_states` after scene load, by default at 50 Hz, plus configured aggregate/split feedback topics. `/motion/status` publishes mode feedback at 10 Hz and on mode changes. See [Simulator ROS contracts](ARCHITECTURE.md#teleopserver-ros2-contract) and [Telemetry transport profiles](../../xr_research_telemetry_server/README.md#ros2-integration-principle).

`SceneConfig.robot_config.joint_names`, joint limits and gRPC/aggregate feedback describe the control joints followed by configured additional feedback joints. C02 has 38 command targets and 39 scene/feedback joints, including feedback-only `waist_yaw_joint`. Simulator uses its own `configs/robot_c02_brainco_arms.yaml` and `configs/robot_w1_f90_arms.yaml` snapshots; there is no runtime dependency on an external Teleop checkout.

Teleop RL does not publish `/orig_command`; HTC Research supplies raw controller poses, buttons and axes through its telemetry client. Simulator publishes `/research/sim/state` through ROS2 using `std_msgs/String` and the versioned `simulation_state_v1` payload. Telemetry archives matching active-trial samples and derives task-state transition records; no separate `/research/sim/event` publisher is implemented. HTC continues to consume its own simulator gRPC API. Telemetry also records configured ROS commands, measured joints, Unity eye/interaction data, trial context and result.

`RegisterTrialContext` opens the single active recording window and `EndTrial` closes it. Samples outside that window are ignored. JSON/JSONL are the raw records; `manifest.json` lists actual files and counts. All offline processing and Rerun belong to [xr_research_analysis](../../xr_research_analysis/docs/OFFLINE_ANALYSIS.md); no analysis process runs in trial finalization.

## Documentation Ownership

- [HTC Research description](../../XRTELEOPHTC/docs/RESEARCH_PROJECT_DESCRIPTION.md): client behavior, scene configuration and experiment UI.
- [Simulator architecture](ARCHITECTURE.md) and [task specifications](TASKS.md): physics, ROS contract and task behavior.
- [Telemetry architecture](../../xr_research_telemetry_server/docs/ARCHITECTURE.md): recording and storage contracts.
- [Teleop XR protocol](../../xr_teleop_server_lite/protocal/proto/xr_teleop.proto): session and control protocol.
- [ARGUS documentation](../../ARGUS/Documentation~/README.md): shared client APIs and platform boundaries.
- [Lifecycle recommendations](RESEARCH_LIFECYCLE_RECOMMENDATIONS.md): historical rationale for simulator-owned trial reset, per-trial Teleop sessions and A/B/X behavior; the current flow and acceptance status are maintained here.

Cross-repository links assume sibling checkouts under the same parent directory. Historical migration and test records describe their dated revisions; they do not establish current three-service acceptance.
