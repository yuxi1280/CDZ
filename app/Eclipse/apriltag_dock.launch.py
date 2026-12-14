from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import ExecuteProcess

def generate_launch_description():
    return LaunchDescription([
        # 相机驱动
        Node(
            package='v4l2_camera',
            executable='v4l2_camera_node',
            name='v4l2_camera',
            output='screen',
            parameters=[{
                'video_device': '/dev/video0',
                'image_size': [640, 480],
                'fps': 30
            }],
            # 重映射为统一话题，给AprilTag使用
            remappings=[
                ('image_raw', '/usb_cam/image_raw'),
                ('camera_info', '/usb_cam/camera_info')
            ]
        ),

        # 2. AprilTag 检测节点
        Node(
            package='apriltag_ros',
            executable='apriltag_node',
            name='apriltag_detector',
            output='screen',
            # 导入外部参数
            parameters=["/home/fire/f_ws/src/firebot_dragon/driver/driver_bringup/config/apriltag_config.yaml"],
            # 话题重映射
            remappings=[
                ('image', '/usb_cam/image_raw'),
                ('image_rect', '/usb_cam/image_raw'),
                ('camera_info', '/usb_cam/camera_info')
            ]
        ),

        # 3. 姿态转换节点（发布 Nav2 对接必需的 /detected_dock_pose）
        ExecuteProcess(
            cmd=['python3', '/home/fire/f_ws/src/firebot_dragon/driver/script/dock_pose_converter.py'],
            output='screen',
            shell=True,
            emulate_tty=True,
        ),
    ])