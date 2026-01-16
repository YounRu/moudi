import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64


class arm_one_two_bridge(Node):
    
    def __init__(self):
        super().__init__('arm_one_two_bridge')
        self.publisher = self.create_publisher(Float64, 'arm_one_two_bridge_joint', 10)
        self.subscriber = self.create_subscription(Float64, 'arm_one_joint', self.arm_one_callback, 10)

    def arm_one_callback(self, msg):
        angle = Float64()
        angle.data = -msg.data
        self.publisher.publish(angle)


def main():
    rclpy.init()

    arm_one_two_bridge_node = arm_one_two_bridge()

    rclpy.spin(arm_one_two_bridge_node)

    rclpy.shutdown()


if __name__ == '__main__':
    main()