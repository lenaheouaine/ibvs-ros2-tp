import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2
import numpy as np
import os
import json

IMAGE_TOPIC = '/image'
SAVE_PATH = os.path.expanduser('~/s_star.json')


class DesiredArucoReferenceNode(Node):
    """
    Node UTILITAIRE IBVS
    - Définit la consigne visuelle s*
    - Ordre géométrique : haut-gauche, haut-droite, bas-droite, bas-gauche
    - Appuyer sur 's' pour enregistrer
    """

    def __init__(self):
        super().__init__('desired_aruco_reference_node')

        self.bridge = CvBridge()
        self.window_created = False

        self.sub = self.create_subscription(
            Image,
            IMAGE_TOPIC,
            self.image_callback,
            10
        )

        self.aruco_dict = cv2.aruco.getPredefinedDictionary(
            cv2.aruco.DICT_4X4_50
        )
        self.aruco_params = cv2.aruco.DetectorParameters()

        self.centers = []

        self.get_logger().info('Node consigne IBVS')
        self.get_logger().info('→ Place les 4 ArUco')
        self.get_logger().info('→ Appuie sur [s] pour enregistrer')

    def image_callback(self, msg):
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')

        if not self.window_created:
            cv2.namedWindow('IBVS - Image désirée', cv2.WINDOW_NORMAL)
            self.window_created = True

        corners, ids, _ = cv2.aruco.detectMarkers(
            frame,
            self.aruco_dict,
            parameters=self.aruco_params
        )

        self.centers.clear()

        if ids is not None:
            cv2.aruco.drawDetectedMarkers(frame, corners, ids)

            for c in corners:
                pts = c[0]                      # (4,2)
                center = np.mean(pts, axis=0)   # numpy.float32
                self.centers.append(center)

                cv2.circle(
                    frame,
                    (int(center[0]), int(center[1])),
                    6,
                    (0, 0, 255),
                    -1
                )

        cv2.imshow('IBVS - Image désirée', frame)

        key = cv2.waitKey(1) & 0xFF

        if key == ord('s'):
            if len(self.centers) == 4:

                # --- ORDRE GÉOMÉTRIQUE ---
                centers_sorted_v = sorted(self.centers, key=lambda p: p[1])

                top = sorted(centers_sorted_v[:2], key=lambda p: p[0])
                bottom = sorted(centers_sorted_v[2:], key=lambda p: p[0])

                ordered_centers = [
                    top[0],        # haut-gauche
                    top[1],        # haut-droite
                    bottom[1],     # bas-droite
                    bottom[0]      # bas-gauche
                ]

                # --- CONVERSION EN float PYTHON ---
                s_star = []
                for c in ordered_centers:
                    s_star.append(float(c[0]))
                    s_star.append(float(c[1]))

                self.save_s_star(s_star)
                self.get_logger().info('Nouvelle consigne s* ENREGISTRÉE')
                self.get_logger().info(f's* = {s_star}')

            else:
                self.get_logger().warn(
                    '4 ArUco requis — consigne NON enregistrée'
                )

    def save_s_star(self, s_star):
        with open(SAVE_PATH, 'w') as f:
            json.dump(s_star, f)

        self.get_logger().info(f'Consigne sauvegardée dans {SAVE_PATH}')


def main(args=None):
    rclpy.init(args=args)
    node = DesiredArucoReferenceNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    cv2.destroyAllWindows()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
