"""Launch the integrated CSC16 desktop viewer (no remote-driving console)."""
from pathlib import Path
import runpy
import subprocess
import sys

GUI_DIRECTORY = Path(__file__).resolve().parent / "telemetry_gui"


def main():
    viewer = GUI_DIRECTORY / "dashboard.py"
    if not viewer.is_file():
        raise SystemExit("Missing telemetry_gui/dashboard.py inside the repository")
    candidates = (GUI_DIRECTORY / ".venv" / "Scripts" / "python.exe",
                  GUI_DIRECTORY / ".venv" / "bin" / "python")
    python = next((path for path in candidates if path.is_file()), Path(sys.executable))
    if python.resolve() != Path(sys.executable).resolve():
        raise SystemExit(subprocess.call([str(python), str(viewer), *sys.argv[1:]], cwd=GUI_DIRECTORY))
    sys.path.insert(0, str(GUI_DIRECTORY))
    runpy.run_path(str(viewer), run_name="__main__")


if __name__ == "__main__":
    main()
