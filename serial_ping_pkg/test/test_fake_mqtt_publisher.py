"""owtt_fake_mqtt as a process: it stops on SIGINT even when started with SIGINT ignored."""

import os
import select
import signal
import subprocess
import sys
import time

import pytest

# The loop sleeps at most --period (1 s) between reports, so one SIGINT should
# stop it well inside this.
_EXIT_WITHIN_S = 3.0
# Wall-clock bound on waiting for its first report, so a hung fake cannot hang the test.
_FIRST_REPORT_WITHIN_S = 10.0


def _wait_for_output(fake: subprocess.Popen, text: bytes, within_s: float) -> bool:
    """Read the fake's raw output until it contains ``text``; False if it does not within ``within_s``.

    Raw reads on the pipe, so select never waits on lines already buffered in Python.
    """
    deadline_s = time.monotonic() + within_s
    seen = b''
    while (left_s := deadline_s - time.monotonic()) > 0.0:
        readable, _, _ = select.select([fake.stdout], [], [], left_s)
        if not readable:
            return False
        chunk = os.read(fake.stdout.fileno(), 4096)
        if not chunk:
            return False
        seen += chunk
        if text in seen:
            return True
    return False


def test_sigint_stops_it_when_started_with_sigint_ignored() -> None:
    """bash starts a script's background job with SIGINT ignored; the fake still stops on one SIGINT."""
    fake = subprocess.Popen(
        # Port 1 on localhost refuses at once: no broker needed, and paho keeps retrying.
        [sys.executable, '-u', '-m', 'serial_ping_pkg.owtt_beacon.fake_mqtt_publisher',
         '--autostart', '--mqtt-host', 'localhost', '--mqtt-port', '1'],
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        preexec_fn=lambda: signal.signal(signal.SIGINT, signal.SIG_IGN),
    )
    try:
        assert _wait_for_output(fake, b'beacon @', _FIRST_REPORT_WITHIN_S), 'the fake never printed a report line'
        fake.send_signal(signal.SIGINT)
        try:
            out, _ = fake.communicate(timeout=_EXIT_WITHIN_S)
        except subprocess.TimeoutExpired:
            pytest.fail(f'the fake ignored SIGINT: still running {_EXIT_WITHIN_S} s later')
        assert b'Ctrl+C received; stopping.' in out
    finally:
        if fake.poll() is None:
            fake.kill()
            fake.wait()
