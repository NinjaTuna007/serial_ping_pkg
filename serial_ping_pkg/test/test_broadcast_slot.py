"""quiet_at keeps a send out of the leader's busy window (pure, no ROS)."""

import pytest

from serial_ping_pkg.common.broadcast_slot import BroadcastSlot, quiet_at


def test_quiet_time_is_now() -> None:
    slot = BroadcastSlot(interval_s=4, offset_s=0.0, busy_s=0.5)
    assert quiet_at(slot, 1_000_001.0) == 1_000_001.0
    assert quiet_at(slot, 1_000_000.5) == 1_000_000.5   # the window is half open


def test_busy_time_moves_to_the_end_of_the_window() -> None:
    slot = BroadcastSlot(interval_s=4, offset_s=0.0, busy_s=0.5)
    assert quiet_at(slot, 1_000_000.0) == pytest.approx(1_000_000.5)
    assert quiet_at(slot, 1_000_004.2) == pytest.approx(1_000_004.5)


def test_offset_moves_the_window() -> None:
    # A second leader one period after the first: combined interval 2, offset 1.
    slot = BroadcastSlot(interval_s=2, offset_s=1.0, busy_s=0.5)
    assert quiet_at(slot, 1_000_000.2) == 1_000_000.2
    assert quiet_at(slot, 1_000_001.3) == pytest.approx(1_000_001.5)


def test_a_send_that_would_run_into_the_next_broadcast_goes_after_it() -> None:
    for offset_s in (0.0, 1.0):
        slot = BroadcastSlot(interval_s=2, offset_s=offset_s, busy_s=0.5)
        base_s = 1_000_000.0 + offset_s
        assert quiet_at(slot, base_s + 0.2, quiet_for_s=1.0) == pytest.approx(base_s + 0.5)
        assert quiet_at(slot, base_s + 0.9, quiet_for_s=1.0) == pytest.approx(base_s + 0.9)
        assert quiet_at(slot, base_s + 1.2, quiet_for_s=1.0) == pytest.approx(base_s + 2.5)


def test_a_send_longer_than_the_quiet_time_is_refused() -> None:
    slot = BroadcastSlot(interval_s=1, offset_s=0.0, busy_s=0.5)
    with pytest.raises(ValueError, match='needs 1.0s'):
        quiet_at(slot, 1_000_000.7, quiet_for_s=1.0)


def test_a_schedule_with_no_quiet_time_or_period_is_refused() -> None:
    with pytest.raises(ValueError, match='interval_s'):
        BroadcastSlot(interval_s=0, offset_s=0.0, busy_s=0.0)
    with pytest.raises(ValueError, match='busy_s'):
        BroadcastSlot(interval_s=2, offset_s=0.0, busy_s=2.0)
    with pytest.raises(ValueError, match='busy_s'):
        BroadcastSlot(interval_s=2, offset_s=0.0, busy_s=-0.1)
