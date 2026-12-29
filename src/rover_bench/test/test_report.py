import pytest

from rover_bench.report import chance_of_luck, likely_range


def test_likely_range_matches_known_values():
    assert likely_range(90, 100) == pytest.approx((0.826, 0.945), abs=0.001)
    assert likely_range(0, 100)[1] == pytest.approx(0.037, abs=0.001)


def test_six_wins_and_no_losses_is_the_smallest_convincing_result():
    assert chance_of_luck(5, 0) > 0.05
    assert chance_of_luck(6, 0) < 0.05
    assert chance_of_luck(3, 3) == 1.0
