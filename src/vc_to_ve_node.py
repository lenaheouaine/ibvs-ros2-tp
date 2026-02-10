import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray
import numpy as np


def skew(p):
    return np.array([
        [0, -p[2], p[1]],
        [p[2], 0, -p[0]],
        [-p[1], p[0], 0]
    ])


class VcToVeNode(Node):

    def __init__(self):
        super().__init__('vc_to_ve_node')

        # Subscriber v_c
        self.sub = self.create_subscription(
            Float64MultiArray,
            '/ibvs/v_c',
            self.vc_callback,
            10
        )

        # Publisher v_e
        self.pub = self.create_publisher(
            Float64MultiArray,
            '/ibvs/v_e',
            10
        )

        # Rotation caméra -> tool0 : -30° autour de X
        self.R = np.array([
            [1.0,  0.0,    0.0],
            [0.0,  0.866,  0.5],
            [0.0, -0.5,    0.866]
        ])

        # Translation caméra -> tool0 (m)
        self.p = np.array([0.0, -0.040, 0.0135])

        self.get_logger().info('vc_to_ve_node lancé')

    def vc_callback(self, msg):
        v_c = np.array(msg.data)

        Ad = np.zeros((6, 6))
        Ad[0:3, 0:3] = self.R
        Ad[3:6, 3:6] = self.R
        Ad[3:6, 0:3] = skew(self.p) @ self.R

        v_e = Ad @ v_c

        out = Float64MultiArray()
        out.data = v_e.tolist()
        self.pub.publish(out)

        self.get_logger().info(
            f'v_c = {np.round(v_c,3).tolist()} -> v_tool0 = {np.round(v_e,3).tolist()}'
        )


def main(args=None):
    rclpy.init(args=args)
    node = VcToVeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
