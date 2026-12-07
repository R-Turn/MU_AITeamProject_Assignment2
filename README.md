# MU_AITeamProject_Assignment2

MSc Robotics and Embedded AI - AI Team Project Assignment 2

## Implementation

The implementation is split between three packages: object detection, moveit client, and colour & orientation.

### Object Detection

This package is central to the functionality of the project. It recieves information from all nodes, processes it, and sends commands through the moveit client to move the desired cubes. It also holds the functionality for the GUI, which allows the user to choose the order for the blocks to be stacked.

### Moveit Client

This package sends movement commands to the robot and recieves its feedback. It has a built in sequence for picking and placing.

### Colour and Orientation

This package uses Open CV to detect the colours, orientations and locations of the cubes. It has a subscription which recieves input from the camera, and a service that sends the orientations and centres of the cubes when requested. The orientation information defaults to 0.0 if the cube of a the desired colour is not detected in the node. The centres defaul to -1.0 if the cube is not detected.

## Launch

Run from the launch file using:
```ros2 launch moveit_launch moveit_launch.launch.py```

Input the desired block order through the GUI, selecting the buttons in the desired order.

__Note:__ When shutting down, make sure to close the GUI using the x button.

## Group 7 Members

Rowan Turner

Sai Wunna Htoo

Brandon Young

Tommy Bunokas
