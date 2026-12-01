"""The loggers the package hands around all fit ``NodeLogger``, and MqttClient logs through one."""

import pytest
import rclpy.logging

from serial_ping_pkg.common.node_logger import NodeLogger
from serial_ping_pkg.owtt_beacon.command_channel import cmd_topic
from serial_ping_pkg.owtt_beacon.fake_mqtt_publisher import _StdoutLogger
from serial_ping_pkg.owtt_beacon.mqtt_helper import MqttClient

from recording_logger import RecordingLogger


def test_rclpy_logger_and_recording_logger_are_node_loggers() -> None:
    """The pure classes take either; runtime_checkable checks the four methods are there."""
    assert isinstance(rclpy.logging.get_logger('node_logger_test'), NodeLogger)
    assert isinstance(RecordingLogger(), NodeLogger)
    assert isinstance(_StdoutLogger(), NodeLogger)


def test_mqtt_client_refuses_an_empty_broker() -> None:
    """An empty host or a port of 0 is not a broker."""
    with pytest.raises(ValueError, match='mqtt.host'):
        MqttClient('', 1883, logger=RecordingLogger())
    with pytest.raises(ValueError, match='mqtt.host'):
        MqttClient('localhost', 0, logger=RecordingLogger())


def test_mqtt_disconnect_warns_through_the_logger() -> None:
    """A broker drop is a warning; a handler that raises is an error, and the loop thread lives on."""
    log = RecordingLogger()
    client = MqttClient('localhost', 1883, logger=log)

    def broken_handler(topic: str, payload: str) -> None:
        raise ValueError('bad json')

    class _Message:
        topic = cmd_topic('tuper/owtt_beacon', 'lolo')
        payload = b'{'

    client.set_message_handler(broken_handler)
    client._on_disconnect(None, None, 7)
    client._on_message(None, None, _Message())
    assert log.lines == [('warning', '[mqtt] disconnected (rc=7); will auto-reconnect'),
                         ('error', f'[mqtt] message handler error on {_Message.topic}: bad json')]


def test_mqtt_disconnect_prints_through_the_fake_publishers_logger(capsys) -> None:
    """The fake publisher's stdout logger takes MqttClient's warning (it used to raise AttributeError)."""
    MqttClient('localhost', 1883, logger=_StdoutLogger())._on_disconnect(None, None, 7)
    assert 'WARN: [mqtt] disconnected (rc=7); will auto-reconnect' in capsys.readouterr().out
