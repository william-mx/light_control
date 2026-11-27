from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import UInt16MultiArray


class LightingControl:
    """Publish the existing MCU light protocol using an application's ROS 2 node."""

    def __init__(self, node):
        self.node = node
        self.brake_timer = None
        self.c_inf = 65534  # Legacy long-running cycle value; firmware semantics need verification.
        self.basic_colors = {
            'r': (255, 0, 0), 'g': (0, 255, 0), 'b': (0, 0, 255),
            'c': (0, 255, 255), 'm': (255, 0, 255), 'y': (255, 70, 0),
            'o': (255, 40, 0), 'p': (255, 5, 5), 'w': (255, 80, 80),
        }
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE)
        self.lights_pub = node.create_publisher(UInt16MultiArray, 'lights', qos)
        self.status_pub = node.create_publisher(UInt16MultiArray, 'brake_light', qos)

        # Insertion order is the MCU's positional array layout.
        self.lights_config = dict(
            headlights=0, highbeam_ms_on=0, highbeam_ms_off=0, highbeam_cycles=0,
            indicators=0, indicators_ms_on=0, indicators_ms_off=0, indicator_cycles=0, rear_light=0,
        )
        self.status_config = dict(R=0, G=0, B=0, ms_on=0, ms_off=0, cycles=0)

    def update_lights(self):
        msg = UInt16MultiArray(data=list(self.lights_config.values()))
        self.lights_pub.publish(msg)
        self.node.get_logger().debug(f'Published {list(msg.data)} to {self.lights_pub.topic_name}')

    def update_status(self):
        msg = UInt16MultiArray(data=list(self.status_config.values()))
        self.status_pub.publish(msg)
        self.node.get_logger().debug(f'Published {list(msg.data)} to {self.status_pub.topic_name}')

    def lights_off(self):
        if self.brake_timer is not None:
            self.node.destroy_timer(self.brake_timer)
            self.brake_timer = None
        for key in self.lights_config:
            self.lights_config[key] = 0
        for key in self.status_config:
            self.status_config[key] = 0
        self.update_lights()
        self.update_status()

    def headlights_on(self):
        self.lights_config.update(headlights=1, highbeam_ms_on=0, highbeam_ms_off=0, highbeam_cycles=0)
        self.update_lights()

    def headlights_off(self):
        self.lights_config.update(headlights=0, highbeam_ms_on=0, highbeam_ms_off=0, highbeam_cycles=0)
        self.update_lights()

    def highbeam_on(self):
        self.lights_config.update(headlights=2, highbeam_ms_on=0, highbeam_ms_off=0, highbeam_cycles=0)
        self.update_lights()

    def set_indic_pulse(self, ms_on, ms_off, cycles):
        self.lights_config['indicators_ms_on'] = ms_on
        self.lights_config['indicators_ms_off'] = ms_off
        self.lights_config['indicator_cycles'] = self.c_inf if cycles is None or cycles == -1 else cycles

    def indic_off(self):
        self.lights_config['indicators'] = 0
        self.set_indic_pulse(0, 0, 0)
        self.update_lights()

    def indic_left_on(self, ms_on=1000, ms_off=1000, cycles=None):
        self.lights_config['indicators'] = 1
        self.set_indic_pulse(ms_on, ms_off, cycles)
        self.update_lights()

    def indic_right_on(self, ms_on=1000, ms_off=1000, cycles=None):
        self.lights_config['indicators'] = 2
        self.set_indic_pulse(ms_on, ms_off, cycles)
        self.update_lights()

    def warning_lights_on(self, ms_on=1000, ms_off=1000, cycles=None):
        self.lights_config['indicators'] = 3
        self.set_indic_pulse(ms_on, ms_off, cycles)
        self.update_lights()

    def headlight_flash(self, duration):
        """Request one high-beam flash; duration is in milliseconds."""
        self.lights_config.update(headlights=2, highbeam_ms_on=duration, highbeam_ms_off=0, highbeam_cycles=1)
        self.update_lights()

    def push_brake(self, add_brake_light=True, duration_s=None):
        """Set brake lights immediately and optionally schedule their release."""
        if self.brake_timer is not None:
            self.node.destroy_timer(self.brake_timer)
            self.brake_timer = None
        self.lights_config['rear_light'] = 2 if add_brake_light else 1
        self.update_lights()
        if duration_s is not None:
            self.brake_timer = self.node.create_timer(duration_s, self.release_brake)

    def release_brake(self):
        if self.brake_timer is not None:
            self.node.destroy_timer(self.brake_timer)
            self.brake_timer = None
        self.lights_config['rear_light'] = 0
        self.update_lights()

    def set_status(self, c='r', ms_on=1000, ms_off=1000, cycles=None):
        red, green, blue = self.basic_colors[c]
        self.status_config.update(
            R=red, G=green, B=blue, ms_on=ms_on, ms_off=ms_off,
            cycles=self.c_inf if cycles == -1 else (0 if cycles is None else cycles),
        )
        self.update_status()
