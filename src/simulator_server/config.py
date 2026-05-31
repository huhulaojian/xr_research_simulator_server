from __future__ import annotations

import argparse
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import yaml


@dataclass(frozen=True)
class ServerConfig:
    host: str
    simulation_port: int


@dataclass(frozen=True)
class SimulationConfig:
    timestep: float
    default_stream_rate_hz: float
    max_stream_rate_hz: float
    asset_root: Path
    headless: bool


@dataclass(frozen=True)
class TelemetryConfig:
    enabled: bool
    event_address: str


@dataclass(frozen=True)
class AppConfig:
    server: ServerConfig
    simulation: SimulationConfig
    telemetry: TelemetryConfig
    tasks: dict[str, Any]


def load_config(path: str | Path) -> AppConfig:
    config_path = Path(path)
    with config_path.open("r", encoding="utf-8") as f:
        data = yaml.safe_load(f) or {}

    server = data.get("server", {}) or {}
    simulation = data.get("simulation", {}) or {}
    telemetry = data.get("telemetry", {}) or {}
    tasks = data.get("tasks", {}) or {}

    asset_root = Path(simulation.get("asset_root", "assets"))
    if not asset_root.is_absolute():
        asset_root = (config_path.parent.parent / asset_root).resolve()

    return AppConfig(
        server=ServerConfig(
            host=server.get("host", "0.0.0.0"),
            simulation_port=int(server.get("simulation_port", 50062)),
        ),
        simulation=SimulationConfig(
            timestep=float(simulation.get("timestep", 0.005)),
            default_stream_rate_hz=float(simulation.get("default_stream_rate_hz", 60)),
            max_stream_rate_hz=float(simulation.get("max_stream_rate_hz", 120)),
            asset_root=asset_root,
            headless=bool(simulation.get("headless", True)),
        ),
        telemetry=TelemetryConfig(
            enabled=bool(telemetry.get("enabled", False)),
            event_address=telemetry.get("event_address", "localhost:50063"),
        ),
        tasks=tasks,
    )


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="XR Research Simulator Server")
    parser.add_argument(
        "--config",
        default="configs/simulator_server.yaml",
        help="Path to simulator server YAML config.",
    )
    return parser.parse_args()
