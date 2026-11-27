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
        (1.0, lights.lights_off),
        (2.0, lights.highbeam_on),
        (4.0, lambda: lights.warning_lights_on(ms_on=500, ms_off=500, cycles=4)),
        (1.0, lights.lights_off),
        (3.5, lambda: lights.push_brake(duration_s=3.0)),
        (2.0, lambda: lights.set_status('r', ms_on=500, ms_off=500, cycles=2)),
        (2.0, lambda: lights.set_status('g', ms_on=500, ms_off=500, cycles=2)),
        (2.0, lambda: lights.set_status('b', ms_on=500, ms_off=500, cycles=2)),
        (1.0, lights.lights_off),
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
        delay, action = step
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
