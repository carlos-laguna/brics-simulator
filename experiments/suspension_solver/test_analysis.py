"""Independent synthetic references for the spike's measurements."""

import math
from pathlib import Path

import pytest

from .analysis import compare, estimate_period_s, force_summary, write_json


def test_period_interpolates_downward_crossings() -> None:
    times = [index * 0.013 for index in range(800)]
    angles = [0.05 * math.cos(2 * math.pi * time / 2.1) for time in times]
    assert estimate_period_s(times, angles) == pytest.approx(2.1, abs=2e-6)


def test_period_counts_exact_zero_once() -> None:
    assert estimate_period_s(list(range(9)), [1, 0, -1, 0, 1, 0, -1, 0, 1]) == 4


def test_missing_period_is_not_zero() -> None:
    assert estimate_period_s([0, 1, 2], [1, 1, 1]) is None


@pytest.mark.parametrize("times, values", [([0, 0], [1, 2]), ([0], [1, 2])])
def test_period_rejects_unaligned_times(times: list, values: list) -> None:
    with pytest.raises(ValueError):
        estimate_period_s(times, values)


def test_force_summary_preserves_compression_and_unavailability() -> None:
    assert force_summary([None, None]) is None
    result = force_summary([None, 0.0, -2.0, 10.0])
    assert result == {
        "sample_count": 3,
        "minimum_n": -2.0,
        "maximum_n": 10.0,
        "mean_n": pytest.approx(8 / 3),
        "zero_fraction": pytest.approx(1 / 3),
        "compression_count": 1,
    }


def test_comparison_checks_all_fields_and_time_alignment() -> None:
    first = [{"time_s": 0.0, "position_world_m": [0.0, 0.0, -1.0], "force_n": None}]
    second = [{"time_s": 0.0, "position_world_m": [0.0, 0.1, -1.0], "force_n": None}]
    result = compare(first, second)
    assert not result["exact"]
    assert result["max_abs_difference"]["position_world_m"] == 0.1
    assert compare(first, first)["exact"]
    with pytest.raises(ValueError):
        compare(first, [{**second[0], "time_s": 1.0}])
    with pytest.raises(ValueError):
        compare(first, [])


@pytest.mark.parametrize("value", [float("nan"), float("inf"), -float("inf")])
def test_nonfinite_values_cannot_pass_measurement(value: float, tmp_path: Path) -> None:
    with pytest.raises(ValueError):
        force_summary([value])
    with pytest.raises(ValueError):
        estimate_period_s([0.0, 1.0], [0.0, value])
    with pytest.raises(ValueError):
        compare(
            [{"time_s": 0.0, "force_n": value}], [{"time_s": 0.0, "force_n": value}]
        )
    with pytest.raises(ValueError):
        write_json(tmp_path / "bad.json", {"value": value})
    assert not (tmp_path / "bad.json").exists()


def test_json_retains_missing_values_and_refuses_overwrite(tmp_path: Path) -> None:
    path = tmp_path / "result.json"
    write_json(path, {"force_n": None, "outcome": "unsupported"})
    assert '"force_n": null' in path.read_text()
    with pytest.raises(FileExistsError):
        write_json(path, {"force_n": 0})
