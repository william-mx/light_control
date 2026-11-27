from time import monotonic

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from light_control.lights_control import LightingControl


def main(args=None):
    rclpy.init(args=args)
    node = Node('lights_example')
    lights = LightingControl(node)
    steps = iter([
        (2.0, 'All lights off', lights.lights_off),
        (6.0, 'Front headlights', lights.headlights_on),
        (6.0, 'High beam', lights.highbeam_on),
        (2.0, 'All lights off', lights.lights_off),
        (6.0, 'Left indicators', lambda: lights.indic_left_on(ms_on=750, ms_off=750, cycles=4)),
        (2.0, 'All lights off', lights.lights_off),
        (6.0, 'Right indicators', lambda: lights.indic_right_on(ms_on=750, ms_off=750, cycles=4)),
        (2.0, 'All lights off', lights.lights_off),
        (6.0, 'All three brake lights', lambda: lights.push_brake(add_brake_light=True)),
        (2.0, 'All lights off', lights.lights_off),
        (5.0, 'Rear LED red', lambda: lights.set_status('r', ms_on=5000, ms_off=0, cycles=1)),
        (5.0, 'Rear LED green', lambda: lights.set_status('g', ms_on=5000, ms_off=0, cycles=1)),
        (5.0, 'Rear LED blue', lambda: lights.set_status('b', ms_on=5000, ms_off=0, cycles=1)),
        (2.0, 'All lights off', lights.lights_off),
    ])
    deadline = monotonic() + 10.0
    next_step = 0.0
    started = False
    finished = False
    node.get_logger().info('Waiting up to 10 seconds for subscribers on both light topics.')

    def _advance_demo():
        nonlocal started, finished, next_step
        now = monotonic()
        if not started:
            if lights.lights_pub.get_subscription_count() and lights.status_pub.get_subscription_count():
                started = True
                node.get_logger().info('Starting light demonstration.')
            elif now >= deadline:
                node.get_logger().error('Light subscribers were not discovered; no commands sent.')
                finished = True
                return
            else:
                return
        if now < next_step:
            return
        step = next(steps, None)
        if step is None:
            node.get_logger().info('Light demonstration finished.')
            finished = True
            return
        delay, label, action = step
        node.get_logger().info(label)
        action()
        next_step = now + delay

    node.create_timer(0.05, _advance_demo)
    try:
        while rclpy.ok() and not finished:
            rclpy.spin_once(node, timeout_sec=0.1)
        if finished and not started:
            raise SystemExit(1)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if started and node.context.ok():
            lights.lights_off()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
