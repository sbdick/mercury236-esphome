"""Compile the production component against a minimal, offline ESPHome UART."""
from pathlib import Path
import subprocess
import tempfile
import sys

root = Path(__file__).resolve().parents[1]
with tempfile.TemporaryDirectory() as tmp:
    for name in ("components/sensor/sensor.h", "components/uart/uart.h",
                 "core/preferences.h", "core/component.h", "core/hal.h", "core/log.h"):
        path = Path(tmp, "esphome", name)
        path.parent.mkdir(parents=True, exist_ok=True)
        path.touch()
    binary = Path(tmp, "test")
    flags = []
    if sys.platform == "darwin":
        sdk = subprocess.check_output(["xcrun", "--show-sdk-path"], text=True).strip()
        flags = ["-isystem", str(Path(sdk, "usr/include/c++/v1"))]
    subprocess.run(["c++", *flags, "-std=c++17", "-I", tmp, "-I", root / "my_components/mercury236",
                    root / "tests/test.cpp", "-o", binary], check=True)
    subprocess.run([binary], check=True)
