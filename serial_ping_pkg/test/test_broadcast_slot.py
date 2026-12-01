"""quiet_at keeps a send out of the leader's busy window, as long as the leader frames heard (pure, no ROS)."""

import pytest

from serial_ping_pkg.common.broadcast_slot import (
    BroadcastSlot,
    _busy_s_for_payload,
    _due_key_s,
    _in_pose_lead,
    _key_after_predecessor,
    quiet_at,
)
from succorfish_driver.nm3_frame import data_packet_duration_s

_POSE = bytes(range(13))   # the DCCL Pose is 13 bytes, any value
# A locked leader pose on air is 24 bytes, a holdover one 33 (the firmware's envelopes).
_LOCKED_FRAME = b'#B00124T04|003A|P|' + _POSE
_HOLDOVER_FRAME = b'#B00133T04|003A|H|0000000B|' + _POSE
_LOCKED_BUSY_S = _busy_s_for_payload(24)
_HOLDOVER_BUSY_S = _busy_s_for_payload(33)
_T0_S = 1_000_000.0


def _slot_hearing(frame: bytes, interval_s: int = 4, offset_s: float = 0.0) -> BroadcastSlot:
    slot = BroadcastSlot(interval_s=interval_s, offset_s=offset_s)
    slot.note_leader_frame(frame, _T0_S + offset_s + 0.7)
    return slot


def test_quiet_time_is_now() -> None:
    slot = _slot_hearing(_LOCKED_FRAME)
    assert quiet_at(slot, _T0_S + 1.0) == _T0_S + 1.0
    assert quiet_at(slot, _T0_S + _LOCKED_BUSY_S) == _T0_S + _LOCKED_BUSY_S   # the window is half open


def test_busy_time_moves_to_the_end_of_the_window() -> None:
    slot = _slot_hearing(_LOCKED_FRAME)
    assert quiet_at(slot, _T0_S) == pytest.approx(_T0_S + _LOCKED_BUSY_S)
    assert quiet_at(slot, _T0_S + 4.2) == pytest.approx(_T0_S + 4.0 + _LOCKED_BUSY_S)


def test_offset_moves_the_window() -> None:
    # A second leader one period after the first: combined interval 2, offset 1.
    slot = _slot_hearing(_LOCKED_FRAME, interval_s=2, offset_s=1.0)
    assert quiet_at(slot, _T0_S + 0.2) == _T0_S + 0.2
    assert quiet_at(slot, _T0_S + 1.3) == pytest.approx(_T0_S + 1.0 + _LOCKED_BUSY_S)


def test_a_send_that_would_run_into_the_next_broadcast_goes_after_it() -> None:
    for offset_s in (0.0, 1.0):
        slot = _slot_hearing(_LOCKED_FRAME, interval_s=2, offset_s=offset_s)
        base_s = _T0_S + offset_s
        assert quiet_at(slot, base_s + 0.2, quiet_for_s=1.0) == pytest.approx(base_s + _LOCKED_BUSY_S)
        assert quiet_at(slot, base_s + 0.9, quiet_for_s=1.0) == pytest.approx(base_s + 0.9)
        assert quiet_at(slot, base_s + 1.2, quiet_for_s=1.0) == pytest.approx(base_s + 2.0 + _LOCKED_BUSY_S)


def test_a_send_longer_than_the_quiet_time_is_refused() -> None:
    slot = BroadcastSlot(interval_s=1, offset_s=0.0)
    with pytest.raises(ValueError, match='needs 1.000s'):
        quiet_at(slot, _T0_S + 0.7, quiet_for_s=1.0)


def test_the_locked_pose_holds_a_send_past_the_time_hil2_saw_dropped() -> None:
    assert _LOCKED_BUSY_S == pytest.approx(0.04 + data_packet_duration_s(24) + 0.10)
    assert _LOCKED_BUSY_S > 0.73
    slot = _slot_hearing(_LOCKED_FRAME, interval_s=2)
    # A send at 0.5 s is where the old 0.5 s window let one out, and the modem dropped it.
    assert quiet_at(slot, _T0_S + 0.5) == pytest.approx(_T0_S + _LOCKED_BUSY_S)


def test_before_any_frame_is_heard_the_window_is_the_holdover_pose() -> None:
    slot = BroadcastSlot(interval_s=2, offset_s=0.0)
    assert slot.busy_s(_T0_S) == pytest.approx(_HOLDOVER_BUSY_S)
    assert _HOLDOVER_BUSY_S > _LOCKED_BUSY_S
    # A send at 0.8 s would land on a holdover pose still on the air.
    assert quiet_at(slot, _T0_S + 0.8) == pytest.approx(_T0_S + _HOLDOVER_BUSY_S)
    # A 1 s echo wait still fits in the quiet time at interval 2.
    quiet_at(slot, _T0_S, quiet_for_s=1.0)


def test_the_window_grows_on_a_holdover_frame_and_shrinks_when_frames_are_short_again() -> None:
    slot = BroadcastSlot(interval_s=4, offset_s=0.0)
    slot.note_leader_frame(_LOCKED_FRAME, _T0_S + 0.7)
    assert slot.busy_s(_T0_S + 1.0) == pytest.approx(_LOCKED_BUSY_S)
    slot.note_leader_frame(_HOLDOVER_FRAME, _T0_S + 4.7)
    assert slot.busy_s(_T0_S + 5.0) == pytest.approx(_HOLDOVER_BUSY_S)
    for k in range(2, 6):
        slot.note_leader_frame(_LOCKED_FRAME, _T0_S + 4 * k + 0.7)
    # Four periods (16 s) after the holdover frame it still counts...
    assert slot.busy_s(_T0_S + 20.7) == pytest.approx(_HOLDOVER_BUSY_S)
    # ...and after that only the locked frames do.
    assert slot.busy_s(_T0_S + 21.0) == pytest.approx(_LOCKED_BUSY_S)


def test_a_leader_gone_quiet_goes_back_to_the_holdover_pose() -> None:
    slot = _slot_hearing(_LOCKED_FRAME)
    assert slot.busy_s(_T0_S + 16.7) == pytest.approx(_LOCKED_BUSY_S)
    assert slot.busy_s(_T0_S + 17.0) == pytest.approx(_HOLDOVER_BUSY_S)


def test_the_modems_broadcast_echo_is_the_length_it_keyed() -> None:
    # A leader never hears its own #B. The $B<nn> echo is that key.
    slot = BroadcastSlot(interval_s=2, offset_s=0.0)
    slot.note_leader_frame(b'$B33\r\n', _T0_S + 0.04)
    assert slot.busy_s(_T0_S + 1.0) == pytest.approx(_HOLDOVER_BUSY_S)
    slot.note_leader_frame(_LOCKED_FRAME, _T0_S + 2.7)
    assert slot.busy_s(_T0_S + 3.0) == pytest.approx(_HOLDOVER_BUSY_S)


def test_frames_without_the_envelope_are_not_leader_frames() -> None:
    slot = _slot_hearing(_LOCKED_FRAME)
    slot.note_leader_frame(b'#B00309' + b'\x01' * 9, _T0_S + 2.0)   # a command or an ack
    slot.note_leader_frame(b'#OWTT,1234', _T0_S + 2.0)
    slot.note_leader_frame(b'#U33T04|003A|H|0000000B|' + _POSE, _T0_S + 2.0)   # unicast, not a broadcast
    assert slot.busy_s(_T0_S + 2.5) == pytest.approx(_LOCKED_BUSY_S)


def test_a_heard_frame_that_leaves_no_quiet_second_is_refused() -> None:
    long_frame = b'#B00164T04|003A|H|0000000B|' + b'x' * 44
    slot = _slot_hearing(long_frame, interval_s=2)
    assert slot.busy_s(_T0_S + 1.0) == pytest.approx(_busy_s_for_payload(64))
    with pytest.raises(ValueError, match='needs 1.000s'):
        quiet_at(slot, _T0_S + 1.5, quiet_for_s=1.0)


def test_a_schedule_with_no_period_is_refused() -> None:
    with pytest.raises(ValueError, match='interval_s'):
        BroadcastSlot(interval_s=0, offset_s=0.0)


def test_the_first_leader_is_due_only_in_the_lead_before_its_second() -> None:
    # Period 4 keys at 0, 4, 8. The lead is the 0.2 s before, and not the key itself.
    assert _due_key_s(3.7, 4) is None
    assert _due_key_s(3.8, 4) == 4.0
    assert _due_key_s(3.95, 4) == 4.0
    assert _due_key_s(4.0, 4) is None
    assert _due_key_s(4.1, 4) is None
    assert _due_key_s(7.85, 4) == 8.0


def test_a_round_robin_leader_keys_one_period_after_the_epoch_it_heard() -> None:
    # Heard at 4.3 s, period 2: the board's epoch is 4, so it keys at 6.
    assert _key_after_predecessor(4.3, 2) == 6.0
    assert _key_after_predecessor(4.0, 2) == 6.0
    assert _in_pose_lead(5.85, 6.0)
    assert not _in_pose_lead(5.7, 6.0)
    assert not _in_pose_lead(6.0, 6.0)


def test_slot_index_and_start_name_the_same_slot() -> None:
    """Every time in a slot has its index; the index gives back the slot's start."""
    slot = BroadcastSlot(interval_s=2, offset_s=0.5)
    assert slot.slot_index(0.5) == 0 and slot.slot_index(2.49) == 0 and slot.slot_index(2.5) == 1
    assert slot.slot_index(0.4) == -1
    assert slot.slot_start_s(slot.slot_index(_T0_S + 1.3)) == pytest.approx(_T0_S + 0.5)
