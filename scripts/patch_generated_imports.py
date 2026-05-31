from __future__ import annotations

import pathlib
import sys


def main() -> None:
    out_dir = pathlib.Path(sys.argv[1])
    for path in out_dir.glob("*_pb2_grpc.py"):
        text = path.read_text()
        text = text.replace(
            "import research_simulation_pb2",
            "from simulator_server.generated import research_simulation_pb2",
        )
        path.write_text(text)


if __name__ == "__main__":
    main()
