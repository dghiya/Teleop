import os
import yaml
import xacro
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import ExecuteProcess, TimerAction
from ament_index_python.packages import get_package_share_directory

def load_file(package_name, file_path):
    package_path = get_package_share_directory(package_name)
    absolute_file_path = os.path.join(package_path, file_path)
    try:
        with open(absolute_file_path, 'r') as file:
            return file.read()
    except EnvironmentError:
        return None

def load_yaml(package_name, file_path):
    package_path = get_package_share_directory(package_name)
    absolute_file_path = os.path.join(package_path, file_path)
    try:
        with open(absolute_file_path, 'r') as file:
            return yaml.safe_load(file)
    except EnvironmentError:
        return None

def generate_launch_description():
    pkg_name = 'robot_spawn'

    # 1. Load the Robot URDF (assuming ur5_camera.urdf.xacro is your main file)
    xacro_file = os.path.join(get_package_share_directory(pkg_name), 'urdf', 'ur5_camera.urdf.xacro')
    doc = xacro.process_file(xacro_file)
    robot_description = {'robot_description': doc.toxml()}

    # 2. Load the Collision Matrix (SRDF)
    robot_description_semantic = {
        'robot_description_semantic': load_file(pkg_name, 'moveit_config/ur.srdf')
    }

    # 3. Load the Kinematics Math
    kinematics_yaml = load_yaml(pkg_name, 'moveit_config/kinematics.yaml')

    # 4. Load the Servo Parameters
    servo_yaml = load_yaml(pkg_name, 'moveit_config/servo.yaml')
    servo_params = {'moveit_servo': servo_yaml}

    # 5. Boot the MoveIt Servo Engine!
    servo_node = Node(
        package='moveit_servo',
        executable='servo_node_main',
        parameters=[
            {"use_sim_time": True},
            servo_params,
            robot_description,
            robot_description_semantic,
            kinematics_yaml,
        ],
        output='screen'
    )
    
    start_servo = TimerAction(
    period=3.0,
    actions=[
        ExecuteProcess(
            cmd=['ros2', 'service', 'call', 
                 '/servo_node/start_servo', 
                 'std_srvs/srv/Trigger', '{}'],
            output='screen'
        )
    ]
)

    return LaunchDescription([
        servo_node,
        start_servo,
        
    ])