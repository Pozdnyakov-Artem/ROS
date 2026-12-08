"""Bridge camera images to bounded TwistStamped commands and visual feedback."""

from dataclasses import asdict
import math
import time

import cv2
from geometry_msgs.msg import TwistStamped, Vector3Stamped
from lane_controller.detector import DetectorConfig, debug_panel, detect
from lane_controller.image_codec import from_bgr, to_bgr
from lane_controller.pid import PID, PidConfig
from lane_controller.speed import SpeedConfig, SpeedPlanner
from rcl_interfaces.msg import SetParametersResult
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image


class LaneController(Node):
    def __init__(self):
        super().__init__('lane_controller')
        self.defaults = dict(asdict(DetectorConfig()), **asdict(PidConfig()),
                             **asdict(SpeedConfig()), image_timeout=0.35, wall_timeout=1.1)
        for name, value in self.defaults.items():
            self.declare_parameter(name, list(value) if isinstance(value, tuple) else value)
        self.settings = {name: self.get_parameter(name).value for name in self.defaults}
        self.detector, pid_config, speed_config = self.parse(self.settings)
        self.pid = PID(pid_config)
        self.planner = SpeedPlanner(speed_config)
        self.camera = self.create_subscription(
            Image, 'color/image', self.on_image,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.command = self.create_publisher(TwistStamped, 'cmd_vel', 1)
        self.debug = self.create_publisher(Image, '~/debug/image', 1)
        self.telemetry = self.create_publisher(Vector3Stamped, '~/telemetry', 10)
        # x — направление полосы впереди (рад), y — число дуг в цепочке,
        # z — 0 пара, -1/+1 одна линия (справа/слева)
        self.lookahead = self.create_publisher(Vector3Stamped, '~/lookahead', 10)
        self.last_received = None
        self.last_stamp = None
        self.last_clock = None
        self.last_status = ''
        # направление цели прошлого кадра: подсказка детектору при выборе ленты
        self.hint = None
        self.wall_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.watchdog = self.create_timer(0.05, self.on_watchdog, clock=self.wall_clock)
        self.add_on_set_parameters_callback(self.validate_update)
        self.add_post_set_parameters_callback(self.apply_update)

    @staticmethod
    def parse(values):
        detector = DetectorConfig(**{
            key: tuple(values[key]) if isinstance(default, tuple) else values[key]
            for key, default in asdict(DetectorConfig()).items()
        })
        pid_config = PidConfig(**{key: values[key] for key in asdict(PidConfig())})
        speed_config = SpeedConfig(**{key: values[key] for key in asdict(SpeedConfig())})
        detector.validate()
        pid_config.validate()
        speed_config.validate()
        for key in ('image_timeout', 'wall_timeout'):
            if not math.isfinite(values[key]) or values[key] <= 0:
                raise ValueError(f'{key} must be finite and positive')
        return detector, pid_config, speed_config

    def candidate(self, parameters):
        return self.settings | {p.name: p.value for p in parameters if p.name in self.defaults}

    def validate_update(self, parameters):
        try:
            self.parse(self.candidate(parameters))
        except (TypeError, ValueError) as exc:
            return SetParametersResult(successful=False, reason=str(exc))
        return SetParametersResult(successful=True)

    def apply_update(self, parameters):
        candidate = self.candidate(parameters)
        if candidate == self.settings:
            return
        self.settings = candidate
        self.detector, pid_config, speed_config = self.parse(candidate)
        self.pid = PID(pid_config)
        self.planner = SpeedPlanner(speed_config)
        self.stop('parameters changed; waiting for a new frame')

    def simulation_time(self):
        now = self.get_clock().now().nanoseconds / 1e9
        if self.last_clock is not None and now < self.last_clock:
            self.last_stamp = None
            self.last_received = None
            self.stop('clock moved backwards')
        self.last_clock = now
        return now

    def publish(self, status, error=None, linear=0.0, angular=0.0, look=None):
        """Команда и телеметрия; error None — полоса не видна (в телеметрии NaN)."""
        command = TwistStamped()
        command.header.stamp = self.get_clock().now().to_msg()
        command.header.frame_id = 'base_link'
        twist = command.twist
        twist.linear.x = float(linear)
        twist.angular.z = float(angular)
        self.command.publish(command)
        trace = Vector3Stamped()
        trace.header.stamp = command.header.stamp
        trace.vector.x = float('nan') if error is None else error
        trace.vector.y = twist.angular.z
        trace.vector.z = twist.linear.x
        self.telemetry.publish(trace)
        if look is not None:
            extra = Vector3Stamped()
            extra.header.stamp = command.header.stamp
            extra.vector.x, extra.vector.y, extra.vector.z = (float(v) for v in look)
            self.lookahead.publish(extra)
        if status != self.last_status:
            self.get_logger().info(status)
            self.last_status = status

    def stop(self, reason):
        self.pid.reset()
        self.planner.reset()
        self.hint = None
        self.publish(reason)

    def on_watchdog(self):
        now = self.simulation_time()
        if (self.last_received is None or self.last_stamp is None
                or time.monotonic() - self.last_received > self.settings['wall_timeout']
                or now - self.last_stamp > self.settings['image_timeout']):
            self.stop('camera timeout')

    def on_image(self, message):
        received = time.monotonic()
        now = self.simulation_time()
        stamp = message.header.stamp.sec + message.header.stamp.nanosec / 1e9
        if now <= 0 or stamp <= 0 or abs(now - stamp) > self.settings['image_timeout']:
            self.stop('invalid or stale image timestamp')
            return
        if self.last_stamp is not None and stamp <= self.last_stamp:
            self.stop('non-increasing image timestamp')
            return
        self.last_stamp = stamp
        self.last_received = received
        try:
            image = to_bgr(message)
            result = detect(image, self.detector, self.hint)
        except (cv2.error, ValueError, TypeError) as exc:
            self.get_logger().warning(f'Invalid camera frame: {exc}', throttle_duration_sec=2.0)
            self.stop('invalid image')
            return
        if result.error is None:
            held = self.planner.lost(stamp)
            if held is None:
                self.stop('lane lost')
                label = 'STOP: lane lost'
            else:
                # короткий пропуск: едем по последней команде
                self.publish('lane lost, holding last command', None, *held)
                label = f'HOLD  v={held[0]:.2f}  w={held[1]:+.3f} rad/s'
        else:
            self.hint = result.angle
            angular = self.pid.update(result.error, stamp)
            linear = self.planner.update(result.error, result.ahead, angular, stamp)
            code = {'pair': 0.0, 'right': -1.0, 'left': 1.0}[result.mode]
            self.publish('tracking lane', result.error, linear, angular,
                         look=(result.ahead, len(result.pairs), code))
            label = f'e={result.error:+.3f} v={linear:.2f} w={angular:+.3f} {result.mode}'
        if self.debug.get_subscription_count():
            preview = debug_panel(image, result, self.detector, label)
            self.debug.publish(from_bgr(preview, message.header))


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = LaneController()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            if rclpy.ok():
                node.stop('controller shutdown')
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
