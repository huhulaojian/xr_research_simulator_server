"""Launch the local ROS teleop server with the validated Mac configuration."""

import os
import sys
from pathlib import Path

simulator_repository = Path(__file__).resolve().parents[1]
teleop_repository = simulator_repository.parent / "xr_teleop_server_lite"
run_directory = Path(os.environ.get("XR_MACOS_RUN_DIR", simulator_repository / ".local/macos"))
config_directory = run_directory / "teleop-configs"
if not config_directory.is_dir():
    raise SystemExit(f"Missing validated Mac teleop configuration: {config_directory}")

os.chdir(teleop_repository)
sys.path.insert(0, str(teleop_repository))

from app.teleop_application import TeleopApplication
from configs.TeleopConfig import TeleopConfig
from server.runtime.argus_robot_registry import ArgusRobotRegistry
from teleop.teleop_utils import optimize_fn

configuration = TeleopConfig()
configuration.broadcast_network = "127.0.0.0/8"
registry = ArgusRobotRegistry(config_directory)
optimize_fn.init_numba()
application = TeleopApplication(robot_registry=registry)
try:
    application.start()
except KeyboardInterrupt:
    pass
finally:
    application.close()
