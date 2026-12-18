
import rclpy
from rclpy.node import Node


class DeltaDigitalTwin(Node):

    def __init__(self):
        super().__init__('delta_digital_twin_node')

        self.get_logger().info(
            'Delta Digital Twin - ROS 2 Humble started'
        )

        self.timer = self.create_timer(
            1.0,
            self.timer_callback
        )

    def timer_callback(self):
        self.get_logger().info(
            'Digital Twin system is running...'
        )


def main(args=None):

    rclpy.init(args=args)

    node = DeltaDigitalTwin()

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
