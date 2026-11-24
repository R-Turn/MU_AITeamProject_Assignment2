from interbotix_xs_modules.xs_common import (
    get_interbotix_xsarm_models,
)
from interbotix_xs_modules.xs_launch import (
    declare_interbotix_xsarm_robot_description_launch_arguments,
)
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    LaunchConfiguration,
    PathJoinSubstitution,
)
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

import os
from ament_index_python import get_package_share_directory


def launch_setup(context, *args, **kwargs):

    pointcloud_enable_launch_arg = LaunchConfiguration('rs_camera_pointcloud_enable')
    rbg_camera_profile_launch_arg = LaunchConfiguration('rs_camera_rbg_camera_profile')
    depth_module_profile_launch_arg = LaunchConfiguration('rs_camera_depth_module_profile')
    logging_level_launch_arg = LaunchConfiguration('rs_camera_logging_level')
    output_location_launch_arg = LaunchConfiguration('rs_camera_output_location')
    initial_reset_launch_arg = LaunchConfiguration('rs_camera_initial_reset')
    filter_ns_launch_arg = LaunchConfiguration('filter_ns')
    filter_params_launch_arg = LaunchConfiguration('filter_params')
    use_pointcloud_tuner_gui_launch_arg = LaunchConfiguration('use_pointcloud_tuner_gui')
    enable_pipeline_launch_arg = LaunchConfiguration('enable_pipeline')
    cloud_topic_launch_arg = LaunchConfiguration('cloud_topic')
    use_rviz_launch_arg = LaunchConfiguration('use_rviz')
    rvizconfig_launch_arg = LaunchConfiguration('rvizconfig')


    rx200_launch = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(get_package_share_directory('interbotix_xsarm_moveit'),
                             'launch',
                             'xsarm_moveit.launch.py')
            ),
            launch_arguments={
                'use_moveit_rviz' : 'false',
                'robot_model': 'rx200',
                'hardware_type': LaunchConfiguration('hardware_type')
            }.items()
        )


    rs_camera_launch_include = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('realsense2_camera'),
                'launch',
                'rs_launch.py',
            ])
        ]),
        launch_arguments={
            'camera_name': 'camera',
            'rgb_camera.profile': rbg_camera_profile_launch_arg,
            'depth_module.profile': depth_module_profile_launch_arg,
            'pointcloud.enable': pointcloud_enable_launch_arg,
            'initial_reset': initial_reset_launch_arg,
            'log_level': logging_level_launch_arg,
            'output': output_location_launch_arg,
        }.items()
    )


    pc_filter_launch_include = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('interbotix_perception_modules'),
                'launch',
                'pc_filter.launch.py',
            ])
        ]),
        launch_arguments={
            'filter_ns': filter_ns_launch_arg,
            'filter_params': filter_params_launch_arg,
            'enable_pipeline': enable_pipeline_launch_arg,
            'cloud_topic': cloud_topic_launch_arg,
            'use_pointcloud_tuner_gui': use_pointcloud_tuner_gui_launch_arg,
        }.items(),
    )


    xsarm_perception_rviz2_node = Node(
        package='rviz2',
        executable='rviz2',
        namespace='rx200',
        arguments=[
            '-f', 'rx200/base_link',
            '-d', rvizconfig_launch_arg,
        ],
        output={'both': 'log'},
        condition=IfCondition(use_rviz_launch_arg.perform(context)),
<<<<<<< Updated upstream
=======
    )


    gripper_camera_tf = Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='gripper_to_camera_tf',
            arguments=[
                '--x', '-0.005', '--y', '-0.005', '--z', '0.115',
                '--yaw', '0.0', '--pitch', '0.0', '--roll', '0.0',
                '--frame-id', 'rx200/gripper_link',
                '--child-frame-id', 'camera_link'
            ]
        )
    # GUI part
    
    cube_gui_node = Node(
            package='object_detection',
            executable='cube_gui',
            name='cube_control_gui',
            output='screen'
>>>>>>> Stashed changes
    )
    #'--x', '0.02', '--y', '0.035', '--z', '0.1',
    #                '--yaw', '0.0', '--pitch', '0.78', '--roll', '0.0',
    #                '--frame-id', 'rx200/gripper_link',
    #                '--child-frame-id', 'camera_link'



    gripper_camera_tf = Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='gripper_to_camera_tf',
            arguments=[
                '--x', '-0.005', '--y', '-0.005', '--z', '0.115',
                '--yaw', '0.0', '--pitch', '0.0', '--roll', '0.0',
                '--frame-id', 'rx200/gripper_link',
                '--child-frame-id', 'camera_link'
            ]
        )

    #'--x', '0.02', '--y', '0.035', '--z', '0.1',
    #                '--yaw', '0.0', '--pitch', '0.78', '--roll', '0.0',
    #                '--frame-id', 'rx200/gripper_link',
    #                '--child-frame-id', 'camera_link'


    # Moveit action client node launch
    moveit_client = Node(
            package='rx200_moveit_client',
            executable='rx200_moveit_control',
        )

    return [
        rs_camera_launch_include,
        pc_filter_launch_include,
        xsarm_perception_rviz2_node,
        gripper_camera_tf,
        rx200_launch,
        moveit_client,
<<<<<<< Updated upstream
=======
        cube_gui_node
>>>>>>> Stashed changes
    ]


def generate_launch_description():
    declared_arguments = []

    declared_arguments.append(
        DeclareLaunchArgument(
            'hardware_type',
            default_value='actual',
            description='RX200 robot type'
        )
    )

    
    declared_arguments.append(
        DeclareLaunchArgument(
            'robot_model',
            default_value='rx200',
            choices=get_interbotix_xsarm_models(),
            description='model type of the Interbotix Arm such as `wx200` or `rx150`.',
        )
    )


    declared_arguments.append(
        DeclareLaunchArgument(
            'robot_name',
            default_value='rx200',
            description=(
                'name of the robot (typically equal to `robot_model`, but could be anything).'
            ),
        )
    )


    declared_arguments.append(
        DeclareLaunchArgument(
            'load_configs',
            default_value='true',
            choices=('true', 'false'),
            description=(
                'a boolean that specifies whether or not the initial register values (under the '
                "'motors' heading) in a Motor Config file should be written to the motors; as the "
                "values being written are stored in each motor's EEPROM (which means the values "
                'are retained even after a power cycle), this can be set to false after the first '
                'time using the robot. Setting to false also shortens the node startup time by a '
                'few seconds and preserves the life of the EEPROM.'
            ),
        )
    )


    declared_arguments.append(
        DeclareLaunchArgument(
            'xs_driver_logging_level',
            default_value='INFO',
            choices=('DEBUG', 'INFO', 'WARN', 'ERROR', 'FATAL'),
            description='set the logging level of the X-Series Driver.'
        )
    )


    declared_arguments.append(
        DeclareLaunchArgument(
            'rs_camera_pointcloud_enable',
            default_value='true',
            choices=('true', 'false'),
            description="enables the RealSense camera's pointcloud.",
        )
    )


    declared_arguments.append(
        DeclareLaunchArgument(
            'rs_camera_rbg_camera_profile',
            default_value='640x480x30',
            description='profile for the rbg camera image stream, in `<width>x<height>x<fps>`.',
        )
    )


    declared_arguments.append(
        DeclareLaunchArgument(
            'rs_camera_depth_module_profile',
            default_value='640x480x30',
            description='profile for the depth module stream, in `<width>x<height>x<fps>`.',
        )
    )


    declared_arguments.append(
        DeclareLaunchArgument(
            'rs_camera_logging_level',
            default_value='info',
            choices=('debug', 'info', 'warn', 'error', 'fatal'),
            description='set the logging level for the realsense2_camera launch include.',
        )
    )


    declared_arguments.append(
        DeclareLaunchArgument(
            'rs_camera_output_location',
            default_value='screen',
            choices=('screen', 'log'),
            description='set the logging location for the realsense2_camera launch include.',
        )
    )


    declared_arguments.append(
        DeclareLaunchArgument(
            'rs_camera_initial_reset',
            default_value='false',
            choices=('true', 'false'),
            description=(
                'On occasions the RealSense camera is not closed properly and due to firmware '
                'issues needs to reset. If set to `true`, the device will reset prior to usage.'
            ),
        )
    )


    declared_arguments.append(
        DeclareLaunchArgument(
            'filter_ns',
            default_value='pc_filter',
            description='namespace where the pointcloud related nodes and parameters are located.',
        )
    )


    declared_arguments.append(
        DeclareLaunchArgument(
            'filter_params',
            default_value=PathJoinSubstitution([
                FindPackageShare('interbotix_xsarm_perception'),
                'config',
                'filter_params.yaml'
            ]),
            description=(
                'file location of the parameters used to tune the perception pipeline filters.'
            ),
        )
    )


    declared_arguments.append(
        DeclareLaunchArgument(
            'use_pointcloud_tuner_gui',
            default_value='false',
            choices=('true', 'false'),
            description='whether to show a GUI that a user can use to tune filter parameters.',
        )
    )


    declared_arguments.append(
        DeclareLaunchArgument(
            'enable_pipeline',
            default_value=LaunchConfiguration('use_pointcloud_tuner_gui'),
            choices=('true', 'false'),
            description=(
                'whether to enable the perception pipeline filters to run continuously; to save '
                'computer processing power, this should be set to `false` unless you are actively '
                'trying to tune the filter parameters; if `false`, the pipeline will only run if '
                'the `get_cluster_positions` ROS service is called.'
            ),
        )
    )


    declared_arguments.append(
        DeclareLaunchArgument(
            'cloud_topic',
            default_value='/camera/camera/depth/color/points',
            description='the absolute ROS topic name to subscribe to raw pointcloud data.',
        )
    )

    
    declared_arguments.append(
        DeclareLaunchArgument(
            'camera_color_topic',
            default_value='/camera/camera/color/image_raw',
            description='the absolute ROS topic name to subscribe to color images.',
        )
    )


    declared_arguments.append(
        DeclareLaunchArgument(
            'camera_info_topic',
            default_value='/camera/camera/color/camera_info',
            description='the absolute ROS topic name to subscribe to the camera color info.',
        )
    )


    declared_arguments.append(
        DeclareLaunchArgument(
            'use_rviz',
            default_value='true',
            choices=('true', 'false'),
            description='launches RViz if set to `true`.',
        )
    )


    declared_arguments.append(
        DeclareLaunchArgument(
            'rvizconfig',
            default_value=PathJoinSubstitution([
                FindPackageShare('interbotix_xsarm_perception'),
                'rviz',
                'xsarm_perception.rviz'
            ]),
            description='filepath to the RViz config file.',
        )
    )


<<<<<<< Updated upstream
    return LaunchDescription(declared_arguments + [OpaqueFunction(function=launch_setup)])
=======
    return LaunchDescription(declared_arguments + [OpaqueFunction(function=launch_setup)])
>>>>>>> Stashed changes
