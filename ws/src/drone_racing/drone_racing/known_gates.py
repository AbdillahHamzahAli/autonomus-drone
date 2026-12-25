"""Mode tanpa kamera: menerbitkan posisi gate langsung dari file lintasan."""
import rclpy
from rclpy.node import Node
from vision_msgs.msg import Detection3DArray

from .drone import BASE_HEIGHT
from .messages import LATCHED, gates_to_msg
from .track import Gate, load_track


class KnownGates(Node):
    def __init__(self):
        super().__init__('known_gates')
        track = load_track(self.declare_parameter('track', '').value)
        # Titik nol PX4 = badan drone saat di darat, bukan permukaan tanah
        gates = {i: Gate(g.center - [0, 0, BASE_HEIGHT], g.yaw) for i, g in enumerate(track.gates)}
        pub = self.create_publisher(Detection3DArray, 'gates', LATCHED)
        pub.publish(gates_to_msg(gates, self.get_clock().now().to_msg()))
        self.get_logger().info(f'{len(track.gates)} gate dari lintasan "{track.name}"')


def main():
    rclpy.init()
    try:
        rclpy.spin(KnownGates())
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
