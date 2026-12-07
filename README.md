# MU_AITeamProject_Assignment2

MSc Robotics and Embedded AI - AI Team Project Assignment 2

## Implementation

The implementation is split between four packages: object_detection, rx200_moveit_client, moveit_launch and CustomInterfaces.

### Object_Detection

This package is central to the functionality of the project. It recieves information from all nodes, processes it, and sends commands through the moveit client to move the desired cubes. It also holds the functionality for the GUI, which allows the user to choose the order for the blocks to be stacked. It has a built in sequence for picking and placing.This package uses Open CV to detect the colours, orientations and locations of the cubes. It has a subscription which recieves input from the camera, and a service that sends the orientations and centres of the cubes when requested. The orientation information defaults to 0.0 if the cube of a the desired colour is not detected in the node. The centres default to -1.0 if the cube is not detected.

### rx200_moveit_client

This package sends movement commands to the robot and recieves its feedback.

### Custom_Interfaces

This package contain 3 services 

Cubeinfo - cube orientation and centres for object_detection

Grip and Move Command - For rx200_moveit_client 

### moveit_launch 

This package contain launch file and tuned filter parameters, 

## Launch

Step 1
```source ~/interbotix_ws/install/setup.bash```

Step 2
```colon build```

Step 3 
```source install/setup.bash```

Step 4

Run from the launch file using:

```ros2 launch moveit_launch moveit_launch.launch.py``` It will run Rviz and GUI 


open another terminal and type in:

```Source install/setup.bash```

then:

```ros2 run object_detection object_detection```


Input the desired block order through the GUI, selecting the buttons in the desired order.

__Note:__ When shutting down, make sure to close the GUI using the x button.

## Group 7 Members

Rowan Turner

Sai Wunna Htoo

Brandon Young

Tommy Bunokas
