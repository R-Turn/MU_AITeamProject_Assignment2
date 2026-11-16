# MU_AITeamProject_Assignment2


### research
ros2 run realsense2_camera realsense2_camera_node
ros2 run interbotix_perception_pipelines pointcloud_pipeline

ros2 launch interbotix_xsarm_perception xsarm_perception.launch.py robot_model:=rx200 use_pointcloud_tuner_gui:=true

!!! displays objects positons and colours
ros2 service call /pc_filter/get_cluster_positions interbotix_perception_msgs/srv/ClusterInfoArray

### Launch Interbotix and Action Client
Real Robot: ros2 launch moveit_launch moveit_launch.launch.py

Fake Robot: ros2 launch moveit_launch moveit_launch.launch.py hardware_type:=fake


### Interbox launch
ros2 launch interbotix_xsarm_moveit xsarm_moveit.launch.py robot_model:=rx200 hardware_type:=actual

### Moveit Action Client
ros2 run rx200_moveit_client rx200_moveit_control


### Manuall call move command service
ros2 service call /move_command custom_interfaces/srv/MoveCommand "{goal: [0.3, 0.2, 0.3]}"

### Manuall call move command service
ros2 service call /grip_command custom_interfaces/srv/GripCommand "{grip: false}"



## Group 7 Members
Sophia "Rowan" Turner

Sai Wunna Htoo

Brandon Young

Tommy Bunokas