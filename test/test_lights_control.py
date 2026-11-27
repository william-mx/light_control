from time import monotonic
from uuid import uuid4

import pytest
import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import UInt16MultiArray

from light_control.lights_control import LightingControl


def spin_until(executor, condition, timeout=5.0):
    deadline = monotonic() + timeout
    while not condition() and monotonic() < deadline:
        executor.spin_once(timeout_sec=0.01)
    assert condition(), 'Timed out waiting for ROS delivery or a timer callback'


@pytest.fixture
def controller():
    context = Context()
    rclpy.init(context=context)
    namespace = 'light_test_' + uuid4().hex
    node = Node('controller', namespace=namespace, context=context)
    observer = Node('observer', namespace=namespace, context=context)
    lights = LightingControl(node)
    received = {'lights': [], 'status': []}
    observer.create_subscription(UInt16MultiArray, 'lights', lambda msg: received['lights'].append(list(msg.data)), 10)
    observer.create_subscription(UInt16MultiArray, 'brake_light', lambda msg: received['status'].append(list(msg.data)), 10)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    executor.add_node(observer)
    try:
        spin_until(executor, lambda: lights.lights_pub.get_subscription_count() == 1 and lights.status_pub.get_subscription_count() == 1)
        yield lights, node, executor, received
    finally:
        executor.shutdown()
        observer.destroy_node()
        node.destroy_node()
        context.shutdown()


def test_payload_order_and_topic_isolation(controller):
    lights, _, executor, received = controller
    lights.lights_config.update(
        headlights=2, highbeam_ms_on=101, highbeam_ms_off=202, highbeam_cycles=3,
        indicators=1, indicators_ms_on=303, indicators_ms_off=404, indicator_cycles=5, rear_light=2,
    )
    lights.update_lights()
    spin_until(executor, lambda: len(received['lights']) == 1)
    assert received['lights'][0] == [2, 101, 202, 3, 1, 303, 404, 5, 2]
    assert received['status'] == []
    lights.set_status('w', ms_on=123, ms_off=456, cycles=7)
    spin_until(executor, lambda: len(received['status']) == 1)
    assert received['status'][0] == [255, 80, 80, 123, 456, 7]


@pytest.mark.parametrize('method, expected_mode', [('headlights_on', 1), ('headlights_off', 0), ('highbeam_on', 2)])
def test_headlight_commands_clear_previous_flash(controller, method, expected_mode):
    lights, _, executor, received = controller
    lights.headlight_flash(250)
    spin_until(executor, lambda: len(received['lights']) == 1)
    assert received['lights'][0][:4] == [2, 250, 0, 1]
    getattr(lights, method)()
    spin_until(executor, lambda: len(received['lights']) == 2)
    assert received['lights'][-1][:4] == [expected_mode, 0, 0, 0]


@pytest.mark.parametrize('method, mode', [('indic_left_on', 1), ('indic_right_on', 2), ('warning_lights_on', 3)])
def test_indicator_commands_and_off(controller, method, mode):
    lights, _, executor, received = controller
    getattr(lights, method)(ms_on=100, ms_off=200, cycles=4)
    spin_until(executor, lambda: len(received['lights']) == 1)
    assert received['lights'][0][4:8] == [mode, 100, 200, 4]
    lights.indic_off()
    spin_until(executor, lambda: len(received['lights']) == 2)
    assert received['lights'][-1][4:8] == [0, 0, 0, 0]


@pytest.mark.parametrize('cycles, expected_indicator, expected_status', [(None, 65534, 0), (-1, 65534, 65534), (0, 0, 0)])
def test_cycle_semantics(controller, cycles, expected_indicator, expected_status):
    lights, _, executor, received = controller
    lights.warning_lights_on(cycles=cycles)
    lights.set_status(cycles=cycles)
    spin_until(executor, lambda: received['lights'] and received['status'])
    assert received['lights'][-1][7] == expected_indicator
    assert received['status'][-1][5] == expected_status


def test_timed_brake_is_nonblocking_and_releases_once(controller):
    lights, node, executor, received = controller
    heartbeats = []
    node.create_timer(0.01, lambda: heartbeats.append(True))
    lights.push_brake(duration_s=0.5)
    assert lights.lights_config['rear_light'] == 2
    spin_until(executor, lambda: len(received['lights']) == 2)
    assert [msg[8] for msg in received['lights']] == [2, 0]
    assert heartbeats
    assert lights.brake_timer is None
    count = len(received['lights'])
    deadline = monotonic() + 0.6
    spin_until(executor, lambda: monotonic() >= deadline)
    assert len(received['lights']) == count


@pytest.mark.parametrize('command', ['release_brake', 'lights_off', 'push_brake'])
def test_new_brake_command_cancels_pending_release(controller, command):
    lights, _, executor, received = controller
    lights.push_brake(duration_s=0.5)
    old_timer = lights.brake_timer
    spin_until(executor, lambda: len(received['lights']) == 1)
    getattr(lights, command)()
    spin_until(executor, lambda: len(received['lights']) == 2)
    assert lights.brake_timer is None
    assert old_timer not in list(lights.node.timers)
    deadline = monotonic() + 0.6
    spin_until(executor, lambda: monotonic() >= deadline)
    assert len(received['lights']) == 2
    assert received['lights'][-1][8] == (2 if command == 'push_brake' else 0)


def test_retrigger_brake_replaces_timer(controller):
    lights, _, executor, received = controller
    lights.push_brake(duration_s=0.1)
    old_timer = lights.brake_timer
    spin_until(executor, lambda: len(received['lights']) == 1)
    lights.push_brake(add_brake_light=False, duration_s=60.0)
    spin_until(executor, lambda: len(received['lights']) == 2)
    assert old_timer not in list(lights.node.timers)
    deadline = monotonic() + 0.2
    spin_until(executor, lambda: monotonic() >= deadline)
    assert received['lights'][-1][8] == 1
    assert len(received['lights']) == 2
    lights.release_brake()
    spin_until(executor, lambda: len(received['lights']) == 3)
    assert received['lights'][-1][8] == 0


def test_lights_off_resets_both_payloads(controller):
    lights, _, executor, received = controller
    lights.lights_config.update(headlights=2, indicators=3, rear_light=2)
    lights.status_config.update(R=255, ms_on=100, cycles=10)
    lights.lights_off()
    spin_until(executor, lambda: received['lights'] and received['status'])
    assert received['lights'] == [[0] * 9]
    assert received['status'] == [[0] * 6]
