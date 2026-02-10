import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Float64MultiArray
from cv_bridge import CvBridge
import cv2
import numpy as np

IMAGE_TOPIC = '/image'


class VisionArucoNode(Node):
    """
    Vision en ligne IBVS
    Ordre géométrique :
    haut-gauche, haut-droite, bas-droite, bas-gauche
    """

    def __init__(self):
        super().__init__('vision_aruco_node')

        self.bridge = CvBridge()
        self.window_created = False

        self.sub = self.create_subscription(
            Image,
            IMAGE_TOPIC,
            self.image_callback,
            10
        )

        self.pub = self.create_publisher(
            Float64MultiArray,
            '/ibvs/s',
            10
        )

        self.aruco_dict = cv2.aruco.getPredefinedDictionary(
            cv2.aruco.DICT_4X4_50
        )
        self.aruco_params = cv2.aruco.DetectorParameters()

        self.get_logger().info('Node vision ArUco lancé')

    def image_callback(self, msg):
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')

        if not self.window_created:
            cv2.namedWindow('IBVS - Vision en ligne', cv2.WINDOW_NORMAL)
            self.window_created = True

        corners, ids, _ = cv2.aruco.detectMarkers(
            frame,
            self.aruco_dict,
            parameters=self.aruco_params
        )

        centers = []

        if ids is not None and len(corners) == 4:
            cv2.aruco.drawDetectedMarkers(frame, corners, ids)

            for c in corners:
                pts = c[0]
                center = np.mean(pts, axis=0)
                centers.append(center)

                cv2.circle(
                    frame,
                    (int(center[0]), int(center[1])),
                    5,
                    (0, 0, 255),
                    -1
                )

            centers_sorted_v = sorted(centers, key=lambda p: p[1])
            top = sorted(centers_sorted_v[:2], key=lambda p: p[0])
            bottom = sorted(centers_sorted_v[2:], key=lambda p: p[0])

            ordered_centers = [
                top[0],
                top[1],
                bottom[1],
                bottom[0]
            ]

            s = []
            for c in ordered_centers:
                s.append(float(c[0]))
                s.append(float(c[1]))

            msg_out = Float64MultiArray()
            msg_out.data = s
            self.pub.publish(msg_out)

        cv2.imshow('IBVS - Vision en ligne', frame)
        cv2.waitKey(1)


def main(args=None):
    rclpy.init(args=args)
    node = VisionArucoNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    cv2.destroyAllWindows()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
