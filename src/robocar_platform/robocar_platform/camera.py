"""Камера настоящего robocar: USB-камера через OpenCV (V4L2, MJPG) -> /camera/image_raw, bgr8."""

# На роботе драйвера камеры в пакетах курса нет, а наш стек слушает /camera/image_raw.
# Камера по умолчанию отдаёт 90 кадров/с; просим fps и дополнительно прореживаем сами.
import threading
import time

import cv2
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from robocar_platform import camera_controls
from robocar_platform.lens import rectify, rectify_maps
from sensor_msgs.msg import Image


class Camera(Node):

    def __init__(self):
        super().__init__('camera')
        self.device = self.declare_parameter('device', '/dev/video0').value
        self.width = int(self.declare_parameter('width', 640).value)
        self.height = int(self.declare_parameter('height', 480).value)
        self.fps = float(self.declare_parameter('fps', 15.0).value)
        self.fourcc = str(self.declare_parameter('fourcc', 'MJPG').value)
        self.frame_id = self.declare_parameter('frame_id', 'camera_optical_frame').value
        # выпрямление (lens.py); lens_f = 0 — кадр как есть
        lens_f = float(self.declare_parameter('lens_f', 0.0).value)
        lens_k = float(self.declare_parameter('lens_k', 0.0).value)
        hfov = float(self.declare_parameter('hfov', 2.0071286).value)
        self.maps = rectify_maps(self.width, self.height, hfov, lens_f, lens_k) \
            if lens_f > 0 else None
        # закреплённые баланс белого (К) и выдержка (в 0.1 мс); 0 — как настроена камера
        self.white_balance = int(self.declare_parameter('white_balance', 0).value)
        self.exposure = int(self.declare_parameter('exposure', 0).value)
        self.publisher = self.create_publisher(Image, '/camera/image_raw', qos_profile_sensor_data)
        self.running = True
        self.sent = 0
        self.thread = threading.Thread(target=self.loop, daemon=True)
        self.thread.start()
        self.create_timer(10.0, self.report)

    def open_camera(self):
        # V4L2 в OpenCV открывает устройство только по номеру: /dev/video0 -> 0
        source = self.device
        if isinstance(source, str) and source.startswith('/dev/video') and source[10:].isdigit():
            source = int(source[10:])
        cap = cv2.VideoCapture(source, cv2.CAP_V4L2)
        if not cap.isOpened():
            return None
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*self.fourcc))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.width)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)
        # с запасом: при равной частоте прореживание из-за дрожания выбрасывало каждый второй кадр
        cap.set(cv2.CAP_PROP_FPS, 2 * self.fps)
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        # после первого кадра: часть камер при запуске потока сбрасывает настройки
        cap.grab()
        note = camera_controls.apply(cap, self.white_balance, self.exposure)
        if note:
            self.get_logger().info(note)
        self.get_logger().info(
            f'{self.device}: {int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))}x'
            f'{int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))}, '
            f'камера {cap.get(cv2.CAP_PROP_FPS):.0f} к/с, публикуем до {self.fps:.0f} к/с')
        return cap

    def loop(self):
        cap = None
        period = 1.0 / self.fps if self.fps > 0 else 0.0
        due = 0.0
        while self.running and rclpy.ok():
            if cap is None:
                cap = self.open_camera()
                if cap is None:
                    self.get_logger().warning(f'не открылась {self.device}, повтор через 1 с')
                    time.sleep(1.0)
                    continue
            # grab() без декодирования: лишние кадры камеры (до 90 к/с) не тратят процессор
            if not cap.grab():
                self.get_logger().warning('кадр не прочитан, переоткрываю камеру')
                cap.release()
                cap = None
                time.sleep(0.5)
                continue
            now = time.monotonic()
            if now < due:
                continue
            ok, frame = cap.retrieve()
            if not ok or frame is None:
                continue
            due = max(due + period, now + 0.5 * period)
            if frame.shape[1] != self.width or frame.shape[0] != self.height:
                frame = cv2.resize(frame, (self.width, self.height))
            if self.maps is not None:
                frame = rectify(frame, self.maps)
            msg = Image()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = self.frame_id
            msg.height, msg.width = frame.shape[:2]
            msg.encoding = 'bgr8'
            msg.is_bigendian = 0
            msg.step = msg.width * 3
            msg.data = frame.tobytes()
            self.publisher.publish(msg)
            self.sent += 1
        if cap is not None:
            cap.release()

    def report(self):
        self.get_logger().info(f'кадров за 10 с: {self.sent} ({self.sent / 10.0:.1f} к/с)')
        self.sent = 0

    def destroy_node(self):
        self.running = False
        self.thread.join(timeout=2.0)
        super().destroy_node()


def main():
    rclpy.init()
    node = Camera()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
