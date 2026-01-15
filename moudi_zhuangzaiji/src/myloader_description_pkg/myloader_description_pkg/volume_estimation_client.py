# volume_estimation_client.py
#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
# 导入自定义服务接口（需确保srv文件已正确编译）
from interfaces_pkg.srv import VolumeEstimation
# 导入时间和几何消息类型
from builtin_interfaces.msg import Time
from geometry_msgs.msg import Point32

class VolumeEstimationClient(Node):
    """装载机主控端体积估算服务客户端"""
    def __init__(self):
        super().__init__('volume_estimation_client')
        # 创建服务客户端，指定服务名称和接口类型
        self.client = self.create_client(
            VolumeEstimation,
            '/perception/volume_estimation'     # 服务名，需与服务端保持一致
            )
        # 等待服务端上线（超时10秒）
        while not self.client.wait_for_service(timeout_sec=10.0):
            self.get_logger().info('体积估算服务未上线，等待中...')
        self.get_logger().info('体积估算服务已就绪')


    def send_estimation_request(self, task_name: str = "volume_estimation"):
        """
        发送体积估算请求
        :param task_name: 任务名称，默认值为"volume_estimation"
        :return: 服务响应结果
        """
        # 构造服务请求
        request = VolumeEstimation.Request()
        request.task_name = task_name
        # 异步发送请求，并设置回调函数
        self.future = self.client.call_async(request)
        # 等待请求处理完成
        rclpy.spin_until_future_complete(self, self.future)

        # 处理响应结果
        if self.future.result() is not None:
            response = self.future.result()
            self.get_logger().info(f"体积估算结果：")
            self.get_logger().info(f"- 成功状态: {response.success}")
            if response.success:
                self.get_logger().info(f"- 料堆体积: {response.volume:.2f} 立方米")
                self.get_logger().info(f"- 料堆中心点: ({response.center_point.x:.2f}, {response.center_point.y:.2f}, {response.center_point.z:.2f})")
                self.get_logger().info(f"- 料堆尺寸: 宽 {response.width:.2f}m,长 {response.length:.2f}m, 高 {response.height:.2f}m")
                self.get_logger().info(f"- 料堆距离: 前 {response.front_distance:.2f}m, 后 {response.back_distance:.2f}m")
                self.get_logger().info(f"- 料堆距离: 左 {response.left_distance:.2f}m, 右 {response.right_distance:.2f}m")
                self.get_logger().info(f"- 估算时间戳: {response.stamp.sec}.{response.stamp.nanosec}")
            else:
                self.get_logger().error(f"- 错误信息: {response.error_msg}")
            return response
        else:
            self.get_logger().error(f"服务调用失败: {self.future.exception()}")
        return None
    


def main(args=None):
    # 初始化ROS2节点
    rclpy.init(args=args)
    try:
        # 创建客户端实例
        client_node = VolumeEstimationClient()
        # 场景1：按需触发估算（装载机到达指定位置后调用）
        # 实际使用时，可在装载机定位完成的回调函数中调用此方法
        response = client_node.send_estimation_request()
        # 后续逻辑：根据估算体积调整铲取量
        if response and response.success:
            # 示例：目标铲取重量（kg）
            target_weight = 1000
            volume = response.volume
            # 假设草料密度约为150 kg/m³（可根据实际情况调整）
            estimated_weight = volume * 150
            if estimated_weight >= target_weight:
                client_node.get_logger().info(f"料堆体积充足，执行铲取{target_weight}kg操作")
            else:
                client_node.get_logger().warning(f"料堆体积不足，仅能铲取{estimated_weight:.0f}kg")
    except KeyboardInterrupt:
        client_node.get_logger().info("客户端被手动终止")
    finally:
        # 销毁节点，关闭ROS2
        client_node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()