import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import Int32


class ColorDetectorNode(Node):
    def __init__(self):
        super().__init__('m0609_color_detector')

        self.bridge = CvBridge()
        self.min_pixels = 500       # 색상으로 인정할 최소 픽셀 수
        self.latest_msg = None      # 가장 최근에 받은 /rgb 프레임 저장

        # OpenCV HSV 색상 범위 (H: 0~179, S: 0~255, V: 0~255)
        self.blue_lower = np.array([100, 160, 50], dtype=np.uint8)
        self.blue_upper = np.array([130, 255, 255], dtype=np.uint8)

        self.green_lower = np.array([35, 100, 50], dtype=np.uint8)
        self.green_upper = np.array([85, 255, 255], dtype=np.uint8)

        # PC A(Isaac Sim)에서 발행하는 손목 카메라 영상 구독
        self.image_sub = self.create_subscription(
            Image,
            '/rgb',
            self.image_callback,
            qos_profile_sensor_data,
        )

        # 감지된 색상 번호 발행 (파랑=1, 초록=2)
        self.color_pub = self.create_publisher(Int32, '/color_id', 10)

        # 5초마다 한 번씩 색상 감지 및 발행
        self.timer = self.create_timer(3.0, self.detect_timer_callback)

        self.get_logger().info('색상 감지 노드 시작 (5초 주기 감지: /rgb -> /color_id)')

    def image_callback(self, msg: Image):
        # 가장 최신 영상만 저장하고, 실제 감지는 5초 타이머에서 실행
        self.latest_msg = msg

    def detect_timer_callback(self):
        if self.latest_msg is None:
            self.get_logger().info('수신된 /rgb 영상 없음 (대기 중)')
            return

        msg = self.latest_msg
        self.latest_msg = None

        # ROS Image -> OpenCV BGR -> HSV 변환
        bgr_img = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        hsv_img = cv2.cvtColor(bgr_img, cv2.COLOR_BGR2HSV)

        # 파란색 / 초록색 마스크 및 픽셀 수 계산
        blue_mask = cv2.inRange(hsv_img, self.blue_lower, self.blue_upper)
        green_mask = cv2.inRange(hsv_img, self.green_lower, self.green_upper)

        blue_pixels = cv2.countNonZero(blue_mask)
        green_pixels = cv2.countNonZero(green_mask)

        if blue_pixels >= self.min_pixels or green_pixels >= self.min_pixels:
            color_id = 1 if blue_pixels >= green_pixels else 2
            out_msg = Int32()
            out_msg.data = color_id
            self.color_pub.publish(out_msg)

            if color_id == 1:
                self.get_logger().info(f'[5초 감지] 파란색 -> /color_id = 1 ({blue_pixels}px)')
            else:
                self.get_logger().info(f'[5초 감지] 초록색 -> /color_id = 2 ({green_pixels}px)')
        else:
            self.get_logger().info(f'[5초 감지] 큐브 없음 (blue={blue_pixels}px, green={green_pixels}px)')


def main(args=None):
    rclpy.init(args=args)
    node = ColorDetectorNode()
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