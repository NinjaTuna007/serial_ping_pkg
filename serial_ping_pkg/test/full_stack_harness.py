"""Shared full-stack pty harness for the serial_ping_pkg node tests.

The nodes do not open the serial port: the ``succorfish_driver`` owns it and
everyone else talks to it over ROS. So a faithful integration test wires up the
*whole* path:

    fake device  <--pty-->  succorfish_driver  <--ROS-->  serial_ping_pkg node
    (this file)             (subprocess)                  (subprocess)

* ``FakeSerialPort`` is a pseudo-terminal that emulates the thing on the far end
  of the driver. The driver opens the pty *slave*; this owns the *master*. A
  background reader records every command the driver writes (so a test can make
  TX assertions) and, given a ``responder``, writes protocol replies back. Tests
  can also ``inject`` unsolicited lines (a broadcast, an ``#I`` delta, ...).
* ``teensy_replies`` (imported from ``succorfish_driver.backends``) is the
  driver's own pretend Teensy, so the two cannot drift: it maps an inbound command
  line to the reply line(s) the OWTT front-end would emit (``$Y...`` -> ``#A...``
  then ``#Y,OK,...``, or ``#E,Y,<reason>,...`` for a config the board refuses,
  the modem's ``$B<nn>`` echo for a broadcast it takes, and its ``#R`` for a
  ping). ``fake_teensy`` is that as a responder.
* ``RosProbe`` joins the same ROS graph from the test process so a test can
  subscribe to a node's outputs and publish its inputs.

Everything is skipped automatically (``DRIVER_AVAILABLE``) when the packages are
not built/sourced, so the pure-logic tests in the same files still run.
"""

import os
import select
import shutil
import signal
import subprocess
import tempfile
import threading
import time
from typing import Any

try:
    from ament_index_python.packages import get_package_prefix
except Exception:  # pragma: no cover - ament missing
    get_package_prefix = None

try:
    from succorfish_driver.backends import teensy_replies
    from succorfish_driver.nm3_frame import broadcast_echo
except ImportError:  # pragma: no cover - driver not built; its tests skip on DRIVER_AVAILABLE
    teensy_replies = None
    broadcast_echo = None


# --------------------------------------------------------------------------- #
# Executable discovery                                                        #
# --------------------------------------------------------------------------- #

def exe(name, package='serial_ping_pkg'):
    """Return the installed path of a package executable, or ``None``."""
    if get_package_prefix is None:
        return None
    try:
        path = os.path.join(get_package_prefix(package), 'lib', package, name)
    except Exception:
        return None
    return path if os.path.exists(path) else None


DRIVER_EXE = exe('succorfish_driver_node', package='succorfish_driver')
SOCAT = shutil.which('socat')
# The fake serial port is a socat-linked pty pair (see ``FakeSerialPort``), so
# the full-stack tests need both the built driver *and* socat on PATH.
DRIVER_AVAILABLE = DRIVER_EXE is not None and SOCAT is not None and teensy_replies is not None

# Range the fake modem answers any $P with; these tests do not ping.
_FAKE_PING_RANGE_M = 100.0
_FAKE_SOUND_VELOCITY_MPS = 1500.0


def fake_teensy(command: str) -> list[str]:
    """``teensy_replies`` as a ``FakeSerialPort`` responder, answering pings at ``_FAKE_PING_RANGE_M``."""
    return teensy_replies(command, _FAKE_PING_RANGE_M, _FAKE_SOUND_VELOCITY_MPS)


def _baud_for(profile):
    """The two bundled hardware profiles: Teensy is 115200, Succorfish 9600."""
    return 115200 if profile == 'teensy' else 9600


# --------------------------------------------------------------------------- #
# Generic waiting                                                             #
# --------------------------------------------------------------------------- #

def wait_until(predicate, timeout=10.0, period=0.05):
    """Poll ``predicate`` until it is truthy or ``timeout`` elapses."""
    end = time.time() + timeout
    while time.time() < end:
        if predicate():
            return True
        time.sleep(period)
    return bool(predicate())


def inject_until(fake, frames_for, predicate, timeout=10.0, period=0.5):
    """Inject ``frames_for(attempt)`` every ``period`` until ``predicate``.

    A node that opens a publisher on the first frame it sees publishes on it at
    once, before discovery with the test's subscriber has finished, so that
    first message can be lost. A real leader repeats its broadcast every
    period; this does the same instead of betting on one frame. The frames
    take the attempt number so a test can move the leader each time: the OWTT
    follower mutes a leader whose position repeats.
    """
    end = time.time() + timeout
    attempt = 0
    while time.time() < end:
        for frame in frames_for(attempt):
            fake.inject(frame)
        if wait_until(predicate, timeout=period):
            return True
        attempt += 1
    return bool(predicate())


# --------------------------------------------------------------------------- #
# Fake serial port (socat-linked pty pair)                                    #
# --------------------------------------------------------------------------- #

# '$B' and two length digits, then at most 99 payload bytes.
_BROADCAST_HEAD_LEN = 4
_BROADCAST_MAX_LEN = _BROADCAST_HEAD_LEN + 99


def _pop_command(buf: bytes) -> tuple[str | None, bytes]:
    """The next whole command in ``buf`` and what is left after it.

    A ``$B`` broadcast ends where it is whole, the point at which the modem
    would echo it (its payload may hold a newline), and is decoded Latin-1 so
    a binary payload keeps its length. Any other command runs to its newline.
    ``None`` while the command is still arriving.
    """
    if buf.startswith(b'$B'):
        for end in range(len(buf) + 1):
            if broadcast_echo(buf[:end]) is not None:
                return buf[:end].decode('latin-1'), buf[end:]
        # Otherwise it would stall the port, and the test fail on an unrelated timeout.
        if (len(buf) >= _BROADCAST_HEAD_LEN and not buf[2:_BROADCAST_HEAD_LEN].isdigit()) \
                or len(buf) > _BROADCAST_MAX_LEN:
            raise AssertionError(f'node wrote a $B that can never be whole: {buf[:40]!r}')
        return None, buf
    if b'\n' not in buf:
        return None, buf
    raw_line, rest = buf.split(b'\n', 1)
    return raw_line.decode(errors='ignore').rstrip('\r'), rest


class FakeSerialPort:
    """A virtual serial line: one end the driver opens, the other this drives.

    Backed by a ``socat`` pair of linked ptys rather than a bare
    ``pty.openpty()``. A bare pty read through pyserial 3.5 intermittently trips
    ``device reports readiness to read but returned no data``, which the driver
    treats as a disconnect and reconnects in a loop -- dropping commands and
    making the tests flap. socat relays bytes between two real ptys and keeps
    both masters open, so the device the driver opens behaves like an actual
    modem tty.
    """

    def __init__(self, responder=None):
        self._tmp = tempfile.mkdtemp(prefix='fakeserial_')
        # The driver opens ``slave_name``; the harness owns the other end.
        self.slave_name = os.path.join(self._tmp, 'driver')
        self._host_name = os.path.join(self._tmp, 'host')
        self._socat = _track(subprocess.Popen(
            [SOCAT,
             f'pty,raw,echo=0,link={self.slave_name}',
             f'pty,raw,echo=0,link={self._host_name}'],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL))
        end = time.time() + 5.0
        while time.time() < end and not (
                os.path.exists(self.slave_name) and os.path.exists(self._host_name)):
            if self._socat.poll() is not None:
                raise RuntimeError('socat exited before creating the pty pair')
            time.sleep(0.02)
        if not (os.path.exists(self.slave_name) and os.path.exists(self._host_name)):
            raise RuntimeError('socat did not create the pty links in time')
        self._fd = os.open(self._host_name, os.O_RDWR | os.O_NOCTTY)
        self._responder = responder
        self._commands = []        # complete lines the driver wrote to the wire
        self._raw = bytearray()    # everything received, undecoded
        self._buf = b''
        self._lock = threading.Lock()
        self._running = True
        self._reader = threading.Thread(target=self._read_loop, daemon=True)
        self._reader.start()

    def _read_loop(self):
        while self._running:
            try:
                ready, _, _ = select.select([self._fd], [], [], 0.1)
            except (OSError, ValueError):
                break
            if not ready:
                continue
            try:
                chunk = os.read(self._fd, 4096)
            except OSError:
                break
            if not chunk:
                continue
            replies = []
            with self._lock:
                self._raw.extend(chunk)
                self._buf += chunk
                while True:
                    line, self._buf = _pop_command(self._buf)
                    if line is None:
                        break
                    if line == '':
                        continue
                    self._commands.append(line)
                    if self._responder is not None:
                        try:
                            replies.extend(self._responder(line) or [])
                        except Exception:
                            pass
            for reply in replies:
                self.write_line(reply)

    def write_line(self, line):
        """Push a single line to the driver (the harness adds CRLF).

        ``bytes`` are written as-is plus CRLF (binary ``#B`` frames). Always
        append, never test the last byte: a DCCL CRC byte can be ``0x0A``, and
        a frame ending in it would otherwise go out unterminated and swallow
        the next frame as its trailer.
        """
        if isinstance(line, (bytes, bytearray)):
            payload = bytes(line) + b'\r\n'
        else:
            payload = (line + '\r\n').encode()
        try:
            os.write(self._fd, payload)
        except OSError:
            pass

    # A test "injects" an unsolicited device line (broadcast, #I delta, ...).
    inject = write_line

    def raw_text(self):
        with self._lock:
            return bytes(self._raw).decode(errors='ignore')

    def commands(self):
        with self._lock:
            return list(self._commands)

    def raw_bytes(self):
        with self._lock:
            return bytes(self._raw)

    def wait_for_command(self, predicate, timeout=8.0):
        """Wait until any received command satisfies ``predicate`` (str or fn)."""
        if isinstance(predicate, str):
            sub = predicate
            def predicate(cmd, _sub=sub):  # noqa: E306
                return _sub in cmd
        return wait_until(
            lambda: any(predicate(c) for c in self.commands()), timeout=timeout)

    def close(self):
        self._running = False
        try:
            self._reader.join(timeout=1.0)
        except Exception:
            pass
        try:
            os.close(self._fd)
        except OSError:
            pass
        if self._socat is not None:
            try:
                self._socat.terminate()
                self._socat.wait(timeout=2.0)
            except Exception:
                try:
                    self._socat.kill()
                except Exception:
                    pass
        shutil.rmtree(self._tmp, ignore_errors=True)


# --------------------------------------------------------------------------- #
# Process spawning                                                            #
# --------------------------------------------------------------------------- #

# Every spawned subprocess is tracked here so a test that fails *before* it can
# call ``Stack.stop()`` does not leak an orphaned driver/node (those keep running
# and pollute the ROS graph + load the machine). ``reap_spawned`` -- wired to an
# autouse fixture in conftest.py -- guarantees teardown after each test.
_SPAWNED = []


def _track(proc):
    _SPAWNED.append(proc)
    return proc


def reap_spawned():
    """Force-kill any spawned subprocess still alive (safety net for failures)."""
    for proc in _SPAWNED:
        if proc.poll() is None:
            try:
                proc.kill()
            except Exception:
                pass
            try:
                proc.wait(timeout=3.0)
            except Exception:
                pass
    _SPAWNED.clear()


def _namespace_args(namespace: str) -> list[str]:
    """ROS args that put a process in ``namespace`` (none for the root namespace)."""
    return ['-r', f'__ns:=/{namespace}'] if namespace else []


def spawn_driver(slave, profile='succorfish', reconnect_delay_s=0.5, env=None, namespace=''):
    """Launch the driver bound to the pty slave at the given hardware profile."""
    return _track(subprocess.Popen(
        [DRIVER_EXE, '--ros-args',
         '-p', 'serial.port:=' + slave,
         '-p', 'serial.port_fallback:=' + slave,
         '-p', f'serial.baudrate:={_baud_for(profile)}',
         '-p', f'reconnect_delay_s:={reconnect_delay_s}'] + _namespace_args(namespace),
        stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, env=env))


def spawn_node(exe_path, extra_args=None, env=None, namespace=''):
    """Launch a serial_ping_pkg node (it discovers the driver over ROS)."""
    return _track(subprocess.Popen(
        [exe_path, '--ros-args'] + _namespace_args(namespace) + (extra_args or []),
        stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, env=env))


def stop(proc, sig=signal.SIGINT, timeout=8):
    """Signal a process and return its merged stdout/stderr."""
    if proc is None:
        return ''
    proc.send_signal(sig)
    try:
        return proc.communicate(timeout=timeout)[0]
    except subprocess.TimeoutExpired:
        proc.kill()
        return proc.communicate()[0]


# --------------------------------------------------------------------------- #
# In-process ROS probe                                                        #
# --------------------------------------------------------------------------- #

_PROBE_SEQ = [0]

# Humble only: how long collect_matched lets a publisher that is on the graph
# match the new subscription, since Humble cannot report the match itself.
_HUMBLE_MATCH_SETTLE_S = 1.0


class RosProbe:
    """A spun-up rclpy node in the test process to observe/drive node topics."""

    def __init__(self, name=None, namespace=''):
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.node import Node

        if name is None:
            _PROBE_SEQ[0] += 1
            name = f'full_stack_probe_{_PROBE_SEQ[0]}'
        self._rclpy = rclpy
        self._owns_init = not rclpy.ok()
        if self._owns_init:
            rclpy.init()
        self.node = Node(name, namespace=f'/{namespace}' if namespace else '')
        self._exec = SingleThreadedExecutor()
        self._exec.add_node(self.node)
        self._spin = threading.Thread(target=self._exec.spin, daemon=True)
        self._spin.start()

    def collect(self, msg_type, topic, depth=10):
        """Subscribe to ``topic`` and return a growing list of received msgs."""
        received = []
        self.node.create_subscription(
            msg_type, topic, lambda m: received.append(m), depth)
        return received

    def collect_matched(self, msg_type: type, topic: str, timeout: float = 10.0) -> list[Any]:
        """``collect``, returned once a publisher of ``topic`` has matched the subscription.

        A node that publishes an act once loses it if the subscription has not
        matched yet. Raises ``TimeoutError`` naming ``topic`` when nothing matches.
        """
        received = []
        sub = self.node.create_subscription(msg_type, topic, received.append, 10)
        # Humble's rclpy has no Subscription.get_publisher_count (Iron added
        # it): there the best is a publisher on the graph and a short settle.
        if hasattr(sub, 'get_publisher_count'):
            matched = wait_until(lambda: sub.get_publisher_count() > 0, timeout=timeout)
        else:
            matched = wait_until(lambda: self.node.count_publishers(topic) > 0, timeout=timeout)
            if matched:
                time.sleep(_HUMBLE_MATCH_SETTLE_S)
        if not matched:
            raise TimeoutError(f'no publisher matched {topic} within {timeout} s')
        return received

    def publisher(self, msg_type, topic, depth=10):
        return self.node.create_publisher(msg_type, topic, depth)

    def shutdown(self):
        try:
            self._exec.shutdown()
        except Exception:
            pass
        try:
            self.node.destroy_node()
        except Exception:
            pass
        if self._owns_init and self._rclpy.ok():
            try:
                self._rclpy.shutdown()
            except Exception:
                pass


# --------------------------------------------------------------------------- #
# Stack lifecycle                                                             #
# --------------------------------------------------------------------------- #

# Each Stack runs on its own ROS_DOMAIN_ID so concurrent (or back-to-back) tests
# never share the ``succorfish/*`` topics. Without this, a lingering driver from
# one test can swallow the next test's commands.
# Cycle through a small band of domain ids per process.
_DOMAIN_SEQ = [0]
_DOMAIN_BASE = 71
_DOMAIN_SPAN = 25


def _next_domain():
    _DOMAIN_SEQ[0] += 1
    return _DOMAIN_BASE + (_DOMAIN_SEQ[0] % _DOMAIN_SPAN)


class Stack:
    """Owns the fake port + driver + node (+ optional ROS probe) for one test.

    The whole stack is pinned to a private ``ROS_DOMAIN_ID`` for isolation.
    ``namespace`` puts the driver, node and probe in one robot namespace, as the
    launch files do with ``robot_name``, so relative names still line up.
    """

    def __init__(self, responder=None, profile='succorfish', namespace=''):
        self.profile = profile
        self.namespace = namespace
        self.fake = FakeSerialPort(responder=responder)
        self.driver = None
        self.node = None
        self.probe = None
        self.domain = _next_domain()
        self._env = dict(os.environ, ROS_DOMAIN_ID=str(self.domain))
        # The in-process probe reads ROS_DOMAIN_ID at rclpy.init time, so the
        # process env must match the subprocesses; saved/restored around the run.
        self._saved_domain = os.environ.get('ROS_DOMAIN_ID')
        os.environ['ROS_DOMAIN_ID'] = str(self.domain)

    def start_driver(self, warmup=1.5):
        self.driver = spawn_driver(
            self.fake.slave_name, profile=self.profile, env=self._env, namespace=self.namespace)
        time.sleep(warmup)  # let the driver open the port + become discoverable
        return self

    def start_probe(self):
        self.probe = RosProbe(namespace=self.namespace)
        return self

    def start_node(self, exe_path, args=None):
        self.node = spawn_node(exe_path, args, env=self._env, namespace=self.namespace)
        return self

    def stop(self):
        """Tear everything down; return ``(node_output, driver_output)``."""
        node_out = stop(self.node)
        driver_out = stop(self.driver)
        if self.probe is not None:
            self.probe.shutdown()
        self.fake.close()
        if self._saved_domain is None:
            os.environ.pop('ROS_DOMAIN_ID', None)
        else:
            os.environ['ROS_DOMAIN_ID'] = self._saved_domain
        return node_out, driver_out
