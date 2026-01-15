import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2
from pyzbar import pyzbar
from interfaces_pkg.srv import QrCodeReader

class QRScannerNode(Node):
    def __init__(self):
        super().__init__('qr_scanner_node')
        
        # 初始化 CvBridge
        self.bridge = CvBridge()
        
        # 订阅摄像头图像话题
        self.image_sub = self.create_subscription(
            Image,
            '/camera_1',
            self.image_callback,
            10)

        self.success = False                            # 识别是否成功
        self.raw_qr_content = "无"                      # 原始二维码内容（如"helinyimu-20260104-corn-hebei-other_info"）
        # 解析后的结构化饲料信息（对应二维码各字段）
        self.brand = "无"                               # 品牌/牧场名（如helinyimu）
        self.production_date = "无"                     # 生产日期（如20260104）
        self.feed_type = "无"                           # 饲料类型（如corn）
        self.origin = "无"                              # 产地（如hebei）
        self.other_info = "无"                          # 其他补充信息（如other_info）
        self.stamp = self.get_clock().now().to_msg()    # 识别时间戳
        self.error_msg = "数据尚未开始处理"                # 错误信息（识别失败时填充，如"未检测到二维码"）


        self.server = self.create_service(QrCodeReader, '/perception/qr_code_recognition', self.send_info_response)

        self.get_logger().info("qrcode_reader_server已启动，正在监听 /camera_1 ...")

    def image_callback(self, msg):
        try:
            # 将 ROS 图像消息转换为 OpenCV 格式 (bgr8)
            cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as e:
            self.success = False
            self.error_msg = f"图像转换失败:{e}"
            self.get_logger().error(self.error_msg)
            return

        # 使用 pyzbar 扫描二维码，返回一个列表，列表长度为扫描到传入图像中的二维码数量
        barcodes = pyzbar.decode(cv_image)

        if not barcodes:
            self.success = False
            self.error_msg = "未检测到二维码"
            self.get_logger().error(self.error_msg)
            return
        elif len(barcodes) != 1:
            self.success = False
            self.error_msg = "检测到多个二维码"
            self.get_logger().error(self.error_msg)
            return
        else:
            barcode = barcodes[0]
            # 提取二维码的字符串内容
            qr_data = barcode.data.decode("utf-8")      # 将二维码由二进制数据还原为字符串
            qr_type = barcode.type
            parts = qr_data.split('-')
            self.get_logger().info(f"发现 {qr_type}! 内容: {qr_data}")
            if len(parts) != 5:
                self.success = False
                self.error_msg = "二维码数据格式错误"
                self.get_logger().error(self.error_msg)                
            # 如果格式正确，安全地解包（Unpacking）
            try:
                self.raw_qr_content = qr_data                   # 原始二维码内容（如"helinyimu-20260104-corn-hebei-other_info"）
                self.brand, self.production_date, self.feed_type, self.origin, self.other_info = parts                
                self.stamp = self.get_clock().now().to_msg()    # 识别时间戳
                self.error_msg = "无"                           # 错误信息（识别失败时填充，如"未检测到二维码"）
                self.success = True                             # 识别是否成功
            except Exception as e:
                self.success = False
                self.error_msg = f"解析过程发生未知错误: {e}"
                self.get_logger().error(self.error_msg)

    def send_info_response(self, request, response):
        if not self.success:
            response.success = self.success
            response.error_msg = self.error_msg
            return response
        else:
            response.success = self.success                     # 估算是否成功
            response.raw_qr_content = self.raw_qr_content       # 原始二维码内容（如"helinyimu-20260104-corn-hebei-other_info"）
            # 解析后的结构化饲料信息（对应二维码各字段）
            response.brand = self.brand                         # 品牌/牧场名（如helinyimu）
            response.production_date = self.production_date     # 生产日期（如20260104）
            response.feed_type = self.feed_type                 # 饲料类型（如corn）
            response.origin = self.origin                       # 产地（如hebei）
            response.other_info = self.other_info               # 其他补充信息（如other_info）
            response.stamp = self.stamp                         # 识别时间戳
            response.error_msg = self.error_msg                 # 错误信息（识别失败时填充，如"未检测到二维码"）

        return response


def main(args=None):
    rclpy.init(args=args)
    node = QRScannerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()