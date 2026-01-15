#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from interfaces_pkg.srv import QrCodeReader


class QrCodeClient(Node):
    def __init__(self):
        super().__init__('qr_code_recognition_client')
        self.client = self.create_client(QrCodeReader, '/perception/qr_code_recognition')
        while not self.client.wait_for_service(timeout_sec=5.0):
            self.get_logger().info('等待二维码识别服务上线...')
    
    def send_request(self):
        req = QrCodeReader.Request()
        req.camera_id = 1
        self.future = self.client.call_async(req)
        rclpy.spin_until_future_complete(self, self.future)
        
        return self.future.result()


def main(args=None):
    rclpy.init(args=args)
    client = QrCodeClient()
    response = client.send_request()
    if response.success:
        client.get_logger().info(f"识别成功！饲料类型：{response.feed_type}，产地：{response.origin}")
    else:
        client.get_logger().error(f"识别失败：{response.error_msg}")
    client.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()