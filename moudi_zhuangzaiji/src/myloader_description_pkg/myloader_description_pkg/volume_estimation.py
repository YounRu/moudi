import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
import sensor_msgs_py.point_cloud2 as pc2
import open3d as o3d
import numpy as np
from visualization_msgs.msg import Marker, MarkerArray
import yaml
import os
from ament_index_python.packages import get_package_share_directory
from interfaces_pkg.srv import VolumeEstimation
from geometry_msgs.msg import Point32


class HaystackDetector(Node):
    def __init__(self):
        super().__init__('haystack_detector')

        # 动态获取包的安装路径
        package_share_directory = get_package_share_directory('myloader_description_pkg')
        yaml_path = os.path.join(package_share_directory, 'config', 'volume_estimation_params.yaml')
        
        try:
            with open(yaml_path, 'r') as f:
                config = yaml.safe_load(f)
        except FileNotFoundError:
            self.get_logger().error(f"找不到配置文件: {yaml_path}")
        self.compartment_x = config['volume_estimation_params']['ros__parameters']['silo_params']['compartment_x']
        self.compartment_y = config['volume_estimation_params']['ros__parameters']['silo_params']['compartment_y']

        self.x_point_max = config['volume_estimation_params']['ros__parameters']['silo_params']['compartment_x_dist']
        self.x_point_min = 0
        self.y_point_max = config['volume_estimation_params']['ros__parameters']['silo_params']['compartment_y_dist']
        self.y_point_min = -config['volume_estimation_params']['ros__parameters']['silo_params']['compartment_y_dist']
        self.z_point_max = config['volume_estimation_params']['ros__parameters']['z_max']
        self.z_point_min = config['volume_estimation_params']['ros__parameters']['z_min']

        self.x_car_max = config['x_car_max']
        self.x_car_min = 0
        self.y_car_max = config['y_car_max']
        self.y_car_min = config['y_car_min']
        self.z_car_max = config['z_car_max']
        self.z_car_min = config['z_car_min']

        self.lidar_topic = config['volume_estimation_params']['ros__parameters']['lidar_topic']

        self.DBSCAN_eps = config['volume_estimation_params']['ros__parameters']['DBSCAN_eps']
        self.DBSCAN_min_points = config['volume_estimation_params']['ros__parameters']['DBSCAN_min_points']


        self.success = False                                # 估算是否成功
        self.volume = 0.0                                   # 料堆体积（单位：立方米）
        self.center_point = Point32()                       # 料堆中心点
        self.width = 0.0                                    # 料堆宽度
        self.length = 0.0                                   # 料堆长度
        self.height = 0.0                                   # 料堆高度，最高处距离地面的距离
        self.front_distance = 0.0                           # 料堆距离，料堆距离料仓门口的最短距离
        self.back_distance = 0.0                            # 料堆距离，料堆距离料仓后面一堵墙的最短距离
        self.left_distance = 0.0                            # 料堆距离，料堆距离料仓左边墙壁的最短距离
        self.right_distance = 0.0                           # 料堆距离，料堆距离料仓右边墙壁的最短距离
        self.stamp = self.get_clock().now().to_msg()        # 估算时间戳
        self.error_msg = "数据尚未开始处理"                               # 错误信息



        self.subscription = self.create_subscription(
            PointCloud2,
            self.lidar_topic,
            self.listener_callback,
            10)

        self.server = self.create_service(VolumeEstimation, '/perception/volume_estimation', self.send_estimation_response)

        self.marker_pub = self.create_publisher(MarkerArray, 'detected_objects_markers', 10)

        self.get_logger().info('检测节点已启动...')


    def create_object_marker(self, aabb, obj_id):
        marker = Marker()
        marker.header.frame_id = "lidar_helios_link"
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = "farm_objects"
        marker.id = obj_id
        marker.type = Marker.CUBE
        marker.action = Marker.ADD

        # 1. 设置位置 (aabb 中心)
        marker.pose.position.x = float(aabb.get_center()[0])
        marker.pose.position.y = float(aabb.get_center()[1])
        marker.pose.position.z = float(aabb.get_center()[2])

        # 2. 设置姿态 (将 Open3D 的旋转矩阵转为四元数)
        # 构造一个 4x4 变换矩阵
        marker.pose.orientation.x = 0.0
        marker.pose.orientation.y = 0.0
        marker.pose.orientation.z = 0.0
        marker.pose.orientation.w = 1.0

        # 3. 设置尺寸 (aabb 的长宽高)
        marker.scale.x = float(aabb.get_extent()[0])
        marker.scale.y = float(aabb.get_extent()[1])
        marker.scale.z = float(aabb.get_extent()[2])

        # 4. 设置颜色
        marker.color.r = 0.8  # 草黄色
        marker.color.g = 0.7
        marker.color.b = 0.2
        marker.color.a = 0.6  # 半透明

        marker.lifetime = rclpy.duration.Duration(seconds=0.5).to_msg() # 自动消失，避免重影
        
        return marker
    

    def listener_callback(self, msg):
        # 读取 ROS2 PointCloud2 并转换为 NumPy 数组 (x, y, z)，再转换为 open3d 的 PointCloud 对象
        points = []
        for p in pc2.read_points(msg, field_names=("x", "y", "z"), skip_nans=True):
            points.append([p[0], p[1], p[2]])
        if len(points) == 0:
            self.success = False
            self.error_msg = '无点云数据'
            self.get_logger().error(self.error_msg)
            return        
        cloud = o3d.geometry.PointCloud()
        cloud.points = o3d.utility.Vector3dVector(np.array(points))

        # 预处理：直通滤波（限定牧场大致范围，剔除远处的干扰）
        # 先裁剪出大盒子（保留牧场不包括地面）
        farm_bbox = o3d.geometry.AxisAlignedBoundingBox(min_bound=(self.x_point_min, self.y_point_min, self.z_point_min), max_bound=(self.x_point_max, self.y_point_max, self.z_point_max))
        cloud = cloud.crop(farm_bbox)
        # 定义车身的小盒子
        car_bbox = o3d.geometry.AxisAlignedBoundingBox(min_bound=(self.x_car_min, self.y_car_min, self.z_car_min), max_bound=(self.x_car_max, self.y_car_max, self.z_car_max))
        # 找出落在小盒子里的点索引
        indices_to_remove = car_bbox.get_point_indices_within_bounding_box(cloud.points)
        # 执行“挖掉”动作 (invert=True 表示保留索引之外的点)
        cloud_no_ground = cloud.select_by_index(indices_to_remove, invert=True)

        # 聚类分析 (DBSCAN)
        # eps: 邻域半径，min_points: 形成簇的最小点数
        labels = np.array(cloud_no_ground.cluster_dbscan(eps=self.DBSCAN_eps, min_points=self.DBSCAN_min_points))
        if labels.size == 0:
            self.success = False
            self.error_msg = "聚类失败"
            self.get_logger().error(self.error_msg)
            return

        max_label = labels.max()

        # 识别草堆
        marker_array = MarkerArray() # 用于存放所有的 marker
        if max_label > 0:
            self.success = False
            self.error_msg = "聚类结果有多个料堆"
            self.get_logger().error(self.error_msg)
            return
        else:
            cluster_indices = np.where(labels == 0)[0]
            cluster_pcd = cloud_no_ground.select_by_index(cluster_indices)
            # 将料堆表面点云投影至地面以及后墙并进行合并
            points = np.asarray(cluster_pcd.points)
            ground_points = points.copy()
            back_points = points.copy()
            ground_points[:, 2] = self.z_point_min
            back_points[:, 0] = self.x_point_max
            all_points = np.vstack((points, ground_points, back_points))
            temp_pcd = o3d.geometry.PointCloud()
            temp_pcd.points = o3d.utility.Vector3dVector(all_points)
            # 计算包围盒
            aabb = temp_pcd.get_axis_aligned_bounding_box()
            center = aabb.get_center()  # [x, y, z]
            extent = aabb.get_extent()  # [length, width, height]
            # 发布marker对象可视化
            marker = self.create_object_marker(aabb, 0)
            marker_array.markers.append(marker)
            self.marker_pub.publish(marker_array)
            # 计算料堆体积
            if temp_pcd is None or temp_pcd.is_empty():
                self.success = False
                self.error_msg = "接收到空点云或聚类后点云为空，跳过本次处理。"
                self.get_logger().error(self.error_msg)
                return
            try:
                hull, _ = temp_pcd.compute_convex_hull()
                volume = hull.get_volume()
                self.get_logger().info(f'发现草料堆！体积: {volume:.2f} m³')
            except RuntimeError as e:
                self.success = False
                self.error_msg = f"体积计算失败（网格非封闭）: {e}"
                self.get_logger().error(self.error_msg)
                return

            self.volume = float(volume)                                         # 料堆体积（单位：立方米）
            self.center_point.x = float(center[0])                              # 料堆中心点
            self.center_point.y = float(center[1])                              # 料堆中心点
            self.center_point.z = float(center[2])                              # 料堆中心点
            self.length = float(extent[0])                                      # 料堆长度
            self.width = float(extent[1])                                       # 料堆宽度
            self.height = float(extent[2])                                      # 料堆高度，最高处距离地面的距离
            self.front_distance = float(self.compartment_x - self.length)       # 料堆距离，料堆距离料仓门口的最短距离
            self.back_distance = float(0)                                       # 料堆距离，料堆距离料仓后面一堵墙的最短距离
            self.left_distance = float(0)                                       # 料堆距离，料堆距离料仓左边墙壁的最短距离
            self.right_distance = float(0)                                      # 料堆距离，料堆距离料仓右边墙壁的最短距离
            self.stamp = self.get_clock().now().to_msg()                        # 估算时间戳
            self.error_msg = "无"                                               # 错误信息
            self.success = True                                                 # 估算是否成功
    
    def send_estimation_response(self, request, response):
        # 检查数据是否已经聚类成功
        if not self.success:
            response.success = self.success
            response.error_msg = self.error_msg
            return response
        else:
            response.success = self.success                 # 估算是否成功
            response.volume = self.volume                   # 料堆体积（单位：立方米）
            response.center_point = self.center_point       # 料堆中心点
            response.width = self.width                     # 料堆宽度
            response.length = self.length                   # 料堆长度
            response.height = self.height                   # 料堆高度，最高处距离地面的距离
            response.front_distance = self.front_distance   # 料堆距离，料堆距离料仓门口的最短距离
            response.back_distance = self.back_distance     # 料堆距离，料堆距离料仓后面一堵墙的最短距离
            response.left_distance = self.left_distance     # 料堆距离，料堆距离料仓左边墙壁的最短距离
            response.right_distance = self.right_distance   # 料堆距离，料堆距离料仓右边墙壁的最短距离
            response.stamp = self.stamp                     # 估算时间戳
            response.error_msg = "无"                       # 错误信息

        # 如果数据已就绪，执行计算逻辑
        return response


def main(args=None):
    rclpy.init(args=args)
    detector = HaystackDetector()
    rclpy.spin(detector)
    detector.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()