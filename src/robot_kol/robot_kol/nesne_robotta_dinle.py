import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PointStamped


class NesneRobottaDinle(Node):
    def __init__(self):
        super().__init__('nesne_robotta_dinle')
        self.declare_parameter('topic_name', '/kavrama/nesne_robotta')
        topic = str(self.get_parameter('topic_name').value)
        self.create_subscription(PointStamped, topic, self._on_msg, 10)
        self.get_logger().info(f'Dinleniyor: {topic}')

    def _on_msg(self, msg: PointStamped):
        frame = msg.header.frame_id or '(bos)'
        sec = msg.header.stamp.sec
        nanosec = msg.header.stamp.nanosec
        x = msg.point.x
        y = msg.point.y
        z = msg.point.z
        self.get_logger().info(
            f'frame_id={frame} | stamp={sec}.{nanosec:09d} | '
            f'x={x:.4f}, y={y:.4f}, z={z:.4f} | z*2={z * 2.0:.4f}'
        )


def main():
    rclpy.init()
    node = NesneRobottaDinle()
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
