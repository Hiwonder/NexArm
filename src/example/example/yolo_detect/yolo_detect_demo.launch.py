import os
from ament_index_python.packages import get_package_share_directory
from launch_ros.actions import Node
from launch import LaunchDescription
from launch.substitutions import LaunchConfiguration
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource

def launch_setup(context, *args, **kwargs):
    compiled = os.environ.get('need_compile', 'False')
    machine_type = os.environ.get('MACHINE_TYPE', 'Standard')

    model_name_str = context.perform_substitution(LaunchConfiguration('model_name'))
    conf_val = float(context.perform_substitution(LaunchConfiguration('conf')))
    model_size_val = int(context.perform_substitution(LaunchConfiguration('model_size')))

    if 'Pro' in machine_type:
        topic_name = '/usb_cam/image_raw'
    else:
        topic_name = '/depth_cam/rgb/image_raw'

    if compiled == 'True':
        pkg_path = get_package_share_directory('peripherals')
    else:
        pkg_path = '/home/ubuntu/ros2_ws/src/peripherals'

    camera_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_path, 'launch/depth_camera.launch.py')
        )
    )

    yolo_node = Node(
        package='example',
        executable='yolo_detect_demo',
        name='yolo_detect_demo',
        parameters=[
            {'start': True},
            {'image_topic': topic_name},
            {'model_name': model_name_str},
            {'conf_threshold': conf_val},
            {'model_size': model_size_val}
        ],
        output='screen'
    )

    return [camera_launch, yolo_node]

def generate_launch_description():
    conf_arg = DeclareLaunchArgument('conf', default_value='0.5')
    model_name_arg = DeclareLaunchArgument('model_name', default_value='yolo26n')
    model_size_arg = DeclareLaunchArgument('model_size', default_value='640')
    return LaunchDescription([
        conf_arg,
        model_name_arg,
        model_size_arg,
        OpaqueFunction(function=launch_setup)
    ])