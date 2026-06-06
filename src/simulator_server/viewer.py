from __future__ import annotations

from simulator_server.core.engine import SimulationEngine
from simulator_server.tasks.config import load_task_config
from simulator_server.tasks.registry import create_task_adapter


def load_viewer_task(engine: SimulationEngine, task_type: str, robot_type: str) -> None:
    registry_entry = (engine.config.tasks.get("registry") or {}).get(task_type)
    if registry_entry is None:
        raise ValueError(f"Unknown viewer task: {task_type}")
    task_config = load_task_config(
        engine.config.simulation.asset_root,
        task_type,
        registry_entry,
    )
    task = create_task_adapter(task_type, task_config)
    scene = engine.runtime.load_task(robot_type, task_type, task)
    engine.active_task = task
    engine.current_scene = scene
    engine.latest_frame = None
    engine.mark_scene_reloaded_sync()


class ViewerEnvironment:
    def __init__(self, engine: SimulationEngine):
        self.engine = engine

    def reset(self):
        return self.engine.reset_environment_sync()

    def step(self, action):
        return self.engine.step_action_sync(action)

    def action_spec(self):
        return self.engine.action_spec_sync()

    def __getattr__(self, name):
        environment = self.engine.runtime.environment
        if environment is None:
            raise AttributeError(name)
        return getattr(environment, name)


class CommandBufferPolicy:
    def __init__(self, engine: SimulationEngine):
        self.engine = engine

    def __call__(self, _time_step):
        return self.engine.action_from_latest_command_sync()


class HLSiImApp:
    def __init__(self, engine: SimulationEngine, title: str):
        from dm_control.viewer import application

        class _Application(application.Application):
            def __init__(self, reload_engine: SimulationEngine, *args, **kwargs):
                super().__init__(*args, **kwargs)
                self._reload_engine = reload_engine
                self._seen_scene_revision = reload_engine.scene_revision_sync()

            def _tick(self):
                scene_revision = self._reload_engine.scene_revision_sync()
                if scene_revision != self._seen_scene_revision:
                    self._seen_scene_revision = scene_revision
                    self._on_reload(zoom_to_scene=True)
                return super()._tick()

        self._app = _Application(engine, title=title)

    def launch(self, environment_loader, policy) -> None:
        self._app.launch(environment_loader=environment_loader, policy=policy)


def run_viewer(
    engine: SimulationEngine,
    *,
    task_type: str,
    robot_type: str,
    load_task: bool = True,
) -> None:
    if load_task:
        load_viewer_task(engine, task_type, robot_type)
    app = HLSiImApp(
        engine,
        title=f"XR Research Simulator - {task_type}",
    )
    app.launch(
        ViewerEnvironment(engine),
        policy=CommandBufferPolicy(engine),
    )
