"""Where recordings are saved and found (droneviz/paths.py)."""

from pathlib import Path

from droneviz import paths


def test_folders_live_under_the_repo_root():
    repo = Path(__file__).resolve().parents[2]
    assert (repo / "CMakeLists.txt").exists()  # really the repo root
    assert paths.TELEMETRY_DIR == repo / "data" / "telemetry"
    assert paths.TIMING_DIR == repo / "data" / "timing"


def test_bare_name_goes_into_the_folder(tmp_path):
    assert paths.output_path("flight.log", tmp_path) == tmp_path / "flight.log"


def test_path_with_a_directory_is_used_as_given(tmp_path):
    assert paths.output_path("elsewhere/flight.log", tmp_path) == Path("elsewhere/flight.log")


def test_no_name_is_timestamped(tmp_path):
    out = paths.output_path(None, tmp_path)
    assert out.parent == tmp_path
    assert out.name.startswith("capture_") and out.suffix == ".log"


def test_find_log_searches_telemetry_then_timing(tmp_path, monkeypatch):
    telemetry, timing = tmp_path / "telemetry", tmp_path / "timing"
    telemetry.mkdir()
    timing.mkdir()
    monkeypatch.setattr(paths, "TELEMETRY_DIR", telemetry)
    monkeypatch.setattr(paths, "TIMING_DIR", timing)
    (timing / "t.log").write_text("")
    (telemetry / "both.log").write_text("")
    (timing / "both.log").write_text("")

    assert paths.find_log("t.log") == timing / "t.log"
    assert paths.find_log("both.log") == telemetry / "both.log"
    assert not paths.find_log("missing.log").exists()


def test_the_committed_capture_is_findable_by_name():
    assert paths.find_log("IMU_SPI_run") == paths.TELEMETRY_DIR / "IMU_SPI_run"
