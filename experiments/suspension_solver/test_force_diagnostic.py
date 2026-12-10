"""Reference cases for selecting the native tendon force channel."""

import pytest

from .force_diagnostic import tendon_limit_force_n


def test_extracts_only_named_tendon_active_limit_rows() -> None:
    assert (
        tendon_limit_force_n(
            [4, 3, 4, 4],
            [7, 7, 8, 7],
            [9.81, 100.0, 200.0, 300.0],
            active_count=3,
            tendon_id=7,
            limit_type=4,
        )
        == 9.81
    )


@pytest.mark.parametrize("active_count", [0, 1])
def test_verified_channel_without_active_limit_has_zero_force(
    active_count: int,
) -> None:
    assert (
        tendon_limit_force_n(
            [3, 4],
            [7, 7],
            [100.0, 200.0],
            active_count=active_count,
            tendon_id=7,
            limit_type=4,
        )
        == 0.0
    )


def test_extraction_preserves_negative_force_instead_of_clamping() -> None:
    assert (
        tendon_limit_force_n(
            [4],
            [7],
            [-0.25],
            active_count=1,
            tendon_id=7,
            limit_type=4,
        )
        == -0.25
    )


def test_rejects_active_count_beyond_allocated_rows() -> None:
    with pytest.raises(ValueError, match="active_count"):
        tendon_limit_force_n(
            [4],
            [7],
            [9.81],
            active_count=2,
            tendon_id=7,
            limit_type=4,
        )
