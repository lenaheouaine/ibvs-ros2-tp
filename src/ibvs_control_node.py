import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray
import numpy as np
import json
import os

S_STAR_PATH = os.path.expanduser('~/s_star.json')


class IBVSControlNode(Node):

    def __init__(self):
        super().__init__('ibvs_control_node')

        # Charger s*
        self.s_star = self.load_s_star()
        if self.s_star is None:
            self.get_logger().error('s* non trouvé')
            return

        self.s_star = np.array(self.s_star)

        # Subscriber des features visuelles
        self.sub = self.create_subscription(
            Float64MultiArray,
            '/ibvs/s',
            self.s_callback,
            10
        )

        # Publisher de v_c
        self.pub_vc = self.create_publisher(
            Float64MultiArray,
            '/ibvs/v_c',
            10
        )

        # Paramètres IBVS
        self.lambda_gain = 0.8
        self.Z = 0.5

        self.get_logger().info('ibvs_control_node lancé (publie /ibvs/v_c)')

    def s_callback(self, msg):
        s = np.array(msg.data)

        if s.shape != self.s_star.shape:
            self.get_logger().warn('Dimension s != s*')
            return

        # Erreur visuelle
        e = s - self.s_star

        n = int(len(s) / 2)

        # Matrice d’interaction simplifiée (IBVS translation x,y)
        L = []
        for i in range(n):
            L.append([-1/self.Z, 0])
            L.append([0, -1/self.Z])
        L = np.array(L)

        # Commande IBVS (vx, vy)
        v_xy = -self.lambda_gain * np.linalg.pinv(L) @ e

        # Torsion caméra complète (6D)
        v_c = np.zeros(6)
        v_c[0] = v_xy[0]
        v_c[1] = v_xy[1]
        # v_c[2:6] = 0 (par choix pour l’instant)

        # Publication de v_c
        msg_out = Float64MultiArray()
        msg_out.data = v_c.tolist()
        self.pub_vc.publish(msg_out)

        self.get_logger().info(
            f'v_c publié : {np.round(v_c,3).tolist()}'
        )

    def load_s_star(self):
        if os.path.exists(S_STAR_PATH):
            with open(S_STAR_PATH, 'r') as f:
                return json.load(f)
        return None


def main(args=None):
    rclpy.init(args=args)
    node = IBVSControlNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
