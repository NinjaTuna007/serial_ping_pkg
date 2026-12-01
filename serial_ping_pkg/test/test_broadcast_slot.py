"""quiet_at keeps a send out of the leader's busy window (pure, no ROS)."""

import pytest

from serial_ping_pkg.common.broadcast_slot import (
    BroadcastSlot,
    _default_broadcast_busy_s,
    quiet_at,
)
from succorfish_driver.nm3_frame import data_packet_duration_s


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
    with pytest.raises(ValueError, match='needs 1.000s'):
        quiet_at(slot, 1_000_000.7, quiet_for_s=1.0)


def test_default_busy_holds_a_send_past_the_time_hil2_saw_dropped() -> None:
    busy_s = _default_broadcast_busy_s()
    assert busy_s == pytest.approx(0.04 + data_packet_duration_s(24) + 0.10)
    assert busy_s > 0.73
    slot = BroadcastSlot(interval_s=2, offset_s=0.0, busy_s=busy_s)
    # A send at 0.5 s is where the old 0.5 s window let one out, and the modem dropped it.
    assert quiet_at(slot, 1_000_000.5) == pytest.approx(1_000_000.0 + busy_s)
    # A 1 s echo wait still fits in the quiet time at interval 2.
    quiet_at(slot, 1_000_000.0, quiet_for_s=1.0)


def test_a_schedule_with_no_quiet_time_or_period_is_refused() -> None:
    with pytest.raises(ValueError, match='interval_s'):
        BroadcastSlot(interval_s=0, offset_s=0.0, busy_s=0.0)
    with pytest.raises(ValueError, match='busy_s'):
        BroadcastSlot(interval_s=2, offset_s=0.0, busy_s=2.0)
    with pytest.raises(ValueError, match='busy_s'):
        BroadcastSlot(interval_s=2, offset_s=0.0, busy_s=-0.1)
