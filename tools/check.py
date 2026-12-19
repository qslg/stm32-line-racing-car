"""Host regression suite. No Bluetooth, board, source edits or flashing."""
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[1]
FW = ROOT / "CODE8_FINAL"
APP, TESTS = FW / "App", FW / "tests"


def run(*cmd):
    subprocess.run(list(map(str, cmd)), cwd=ROOT, check=True)


def main():
    if not shutil.which("gcc"):
        sys.exit("gcc is required (use MinGW-w64 on Windows).")
    units = [APP / f"{name}.c" for name in ("follow_core", "final_course", "sensor_math")]
    with tempfile.TemporaryDirectory() as work:
        for src in sorted(TESTS.glob("*_test.c")):
            exe = Path(work) / (src.stem + ".exe")
            extra = [] if src.name == "gyro_diag_test.c" else units
            print(f"Checking {src.name}", flush=True)
            run("gcc", "-std=c99", "-Wall", "-Wextra", "-Werror", "-I", APP,
                src, *extra, "-o", exe)
            run(exe)
    python = [sys.executable, "-B", "-X", "utf8"]
    run(*python, "-m", "unittest", "discover", "-s", "ml_demo", "-p", "test_*.py")
    run(*python, ROOT / "tools" / "review.py")
    run(*python, TESTS / "replay_hex.py")
    print("Host checks complete. No firmware was built or flashed.")


if __name__ == "__main__":
    main()
