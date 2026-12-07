"""Узел стейт-машины: между регулятором полосы и защитным остановом."""

import cv2
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from robocar_mission import light, mission
from sensor_msgs.msg import Image
from std_msgs.msg import String


def top_bgr(msg, fraction):
    """Верхняя часть кадра rgb8/bgr8 как массив BGR (учитывает step)."""
    if msg.encoding not in ('rgb8', 'bgr8'):
        raise ValueError(f'кодировка {msg.encoding} не поддерживается')
    rows = max(1, int(fraction * msg.height))
    data = np.frombuffer(msg.data, np.uint8, count=rows * msg.step)
    image = data.reshape(rows, msg.step)[:, :msg.width * 3].reshape(rows, msg.width, 3)
    # срез [..., ::-1] даёт несмежный массив, на нём cv2 считает неверно
    if msg.encoding == 'rgb8':
        return cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
    return np.ascontiguousarray(image)


class MissionNode(Node):

    def __init__(self):
        super().__init__('mission')
        m, lc = mission.MissionConfig(), light.LightConfig()
        for name in ('green_frames', 'runup_speed', 'brake_distance', 'stop_margin',
                     'stop_time', 'still_speed'):
            self.declare_parameter(name, getattr(m, name))
        for name in ('top_fraction', 'min_saturation', 'min_value', 'min_pixels'):
            self.declare_parameter('light_' + name, getattr(lc, name))
        for name in ('red_hue', 'yellow_hue', 'green_hue'):
            self.declare_parameter('light_' + name, list(getattr(lc, name)))
        self.declare_parameter('start_state', mission.WAIT_GREEN)

        get = self.get_parameter
        self.mission_cfg = mission.MissionConfig(**{
            name: get(name).value for name in ('green_frames', 'runup_speed', 'brake_distance',
                                               'stop_margin', 'stop_time', 'still_speed')})
        self.mission_cfg.validate()
        values = {name: get('light_' + name).value for name in (
            'top_fraction', 'min_saturation', 'min_value', 'min_pixels')}
        values.update({name: tuple(get('light_' + name).value)
                       for name in ('red_hue', 'yellow_hue', 'green_hue')})
        self.light_cfg = light.LightConfig(**values)
        self.light_cfg.validate()
        self.mission = mission.Mission(self.mission_cfg, get('start_state').value)
        self.last_light = None
        self.last_state = None

        self.create_subscription(Image, '/camera/image_raw', self.on_image,
                                 qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.create_subscription(TwistStamped, 'lane/cmd_vel', self.on_lane, 10)
        self.publisher = self.create_publisher(TwistStamped, 'cmd_vel_raw', 10)
        self.state_pub = self.create_publisher(String, 'mission/state', 10)
        self.report()

    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def report(self):
        state = self.mission.state
        if state != self.last_state:
            extra = f', путь {self.mission.path:.2f} м' if state != mission.WAIT_GREEN else ''
            self.get_logger().info(f'состояние {state}{extra}')
            self.last_state = state
        self.state_pub.publish(String(data=state))

    def on_image(self, msg):
        if self.mission.state != mission.WAIT_GREEN:
            return
        try:
            counts = light.light_counts(top_bgr(msg, self.light_cfg.top_fraction),
                                        self.light_cfg)
        except ValueError as exc:
            self.get_logger().warning(str(exc), throttle_duration_sec=2.0)
            return
        state = light.light_state(counts, self.light_cfg)
        if state != self.last_light:
            self.get_logger().info(f'светофор: {state} {counts}')
            self.last_light = state
        self.mission.on_light(state)
        self.report()

    def on_odom(self, msg):
        p = msg.pose.pose.position
        self.mission.on_odom(self.now(), p.x, p.y, msg.twist.twist.linear.x)

    def on_lane(self, msg):
        linear, angular = self.mission.command(self.now(), msg.twist.linear.x,
                                               msg.twist.angular.z)
        out = TwistStamped()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = msg.header.frame_id or 'base_link'
        out.twist.linear.x = float(linear)
        out.twist.angular.z = float(angular)
        self.publisher.publish(out)
        self.report()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = MissionNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
