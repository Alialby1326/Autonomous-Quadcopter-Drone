"""Where recordings live, so every tool agrees without being told.

    <repo>/data/telemetry/   IMU captures (record_log.py default)
    <repo>/data/timing/      loop-timing captures (record_log.py --timing)

data/ sits at the repo root, beside Core/ and rpi_scripts/. Paths are anchored
to this file, not the current directory, so the tools behave the same whether
they are run from rpi_scripts/ or anywhere else.
"""

from __future__ import annotations

import time
from pathlib import Path

DATA_DIR = Path(__file__).resolve().parents[2] / "data"  # droneviz -> rpi_scripts -> repo
TELEMETRY_DIR = DATA_DIR / "telemetry"
TIMING_DIR = DATA_DIR / "timing"


def output_path(name: str | None, folder: Path) -> Path:
    """Where a new recording goes.

    A bare file name lands in `folder`; anything with a directory part is used
    as given. No name means a timestamped one, so captures never overwrite each
    other.
    """
    if not name:
        name = time.strftime("capture_%Y%m%d-%H%M%S.log")
    path = Path(name)
    if path.parent == Path("."):
        path = folder / path
    return path


def find_log(name: str) -> Path:
    """Resolve a recording to replay: as given, else by bare name in data/."""
    path = Path(name)
    if path.exists() or path.parent != Path("."):
        return path
    for folder in (TELEMETRY_DIR, TIMING_DIR):
        if (folder / path).exists():
            return folder / path
    return path  # let the caller report it missing, with the name the user typed
