from pathlib import Path


def test_project_layout():
    root = Path(__file__).resolve().parents[1]
    assert (root / "protos" / "research_simulation.proto").exists()
    assert (root / "src" / "simulator_server" / "main.py").exists()
    assert (root / "docs" / "PROJECT_DESCRIPTION.md").exists()
