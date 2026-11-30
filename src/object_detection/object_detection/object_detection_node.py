# ========================================
#                 Modules
# ========================================
import threading
import rclpy
from rclpy.node import Node
from rclpy.duration import Duration
from rclpy.time import Time
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor

from std_msgs.msg import String
import numpy as np
from interbotix_perception_msgs.srv import ClusterInfoArray
import tf2_ros

from rclpy.action import ActionClient
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import MotionPlanRequest, Constraints, JointConstraint

from custom_interfaces.srv import MoveCommand, GripCommand

import numpy as np
import cv2 as cv



# ========================================
#                   Class
# ========================================
class ObjectDetection(Node):
    # ========== Initialize Class ==========
    def __init__(self):
        super().__init__('command_request_services')
        self.cb_group = ReentrantCallbackGroup()

        # GUI State & Subscribers
        self.stack_order = []
        self.is_running = False
        self.create_subscription(String, '/stack_sequence', self.seq_cb, 10, callback_group=self.cb_group)
        self.create_subscription(String, '/robot_command', self.cmd_cb, 10, callback_group=self.cb_group)

        # Position Service to Action Client
        self.move_cli = self.create_client(MoveCommand, 'move_command') 
        while not self.move_cli.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('[Command Request] MoveCommand service not available, waiting again...')

        # Gripper Service to Action Client
        self.grip_cli = self.create_client(GripCommand, 'grip_command')
        while not self.grip_cli.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('[Command Request] GripCommand service not available, waiting again...')

        # Clusters Position Service Client
        self.pos_cli = self.create_client(ClusterInfoArray, '/pc_filter/get_cluster_positions', callback_group=self.cb_group)
        while not self.pos_cli.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('[Command Request] Object detection service not available, waiting again...')

        # TF2 transform (for camera)
        self.tf2_buffer = tf2_ros.Buffer()
        self.tf2_listener = tf2_ros.TransformListener(self.tf2_buffer, self)


        self.get_logger().info('[Object Detection] Command Client Initialized')

    # ========== Move Command ==========
    def move_command(self, goal_pose):
        request = MoveCommand.Request()
        request.goal = goal_pose
        # Send Position Request
        return self.move_cli.call_async(request)

    # ========== Grip Command ==========
    def grip_command(self, grip_state):
        request = GripCommand.Request()
        request.grip = grip_state
        # Send Gripper Request
        return self.grip_cli.call_async(request)
    
    # ========== GUI Callbacks ==========
    def seq_cb(self, msg):
        self.stack_order = [c.strip().lower() for c in msg.data.split(',') if c.strip()]
        print('Stacking order:', self.stack_order)

    def cmd_cb(self, msg):
        cmd = msg.data.strip().lower()
        if cmd == 'start':
            if not self.stack_order:
                self.get_logger().warn('[GUI] Select stacking order first!')
                return
            if not self.is_running:
                self.is_running = True
                threading.Thread(target=self.control, daemon=True).start()
        elif cmd == 'stop':
            self.is_running = False
            print('STOP command received')

    # ========== Color Helper ==========
    def get_color_name(self, c):
        r, g, b = float(c.r), float(c.g), float(c.b)
        if max(r, g, b) <= 1.0:
            r, g, b = r * 255.0, g * 255.0, b * 255.0
        if b > r and b > g:
            return 'blue'
        if r > 150 and g > 150 and b < 120:
            return 'yellow'
        if r > g and r > b:
            return 'red'
        return 'unknown'

    # ========================================
    #           Get Cluster Postions
    # ========================================
    def get_pos(self):
        '''
        Get point cloud objects (positoins, colours, number of points).
        Inputs: N/A
        Outputs: list of cluster objects.
        '''
        request = ClusterInfoArray.Request()
        return self.pos_cli.call_async(request)

    # ========================================
    #        Get Cam to Base Transform
    # ========================================
    def get_transform(self):
        '''
        Get transform form camera to base (for cluster position conversion).
        Inputs: N/A
        Outputs: camera to base transform.
        '''
        for count in range(5):
            can_transfrom = self.tf2_buffer.can_transform("rx200/base_link", "camera_depth_optical_frame", Time(), Duration(seconds=1.0))
            if (not can_transfrom) and (count == 4):
                self.get_logger().error('[Object Detection] Transform not obtained')
                return -1

        return self.tf2_buffer.lookup_transform("rx200/base_link", "camera_depth_optical_frame", Time(), Duration(seconds=5.0))

    # ========================================
    #         Get Transformed Postions
    # ========================================
    def pos_transform(self, point, transform):
        '''
        Convert object postion to new frame
        Inputs: object point, transform
        Outputs: new point
        '''
        t = transform.transform.translation
        r = transform.transform.rotation
        tx, ty, tz = t.x, t.y, t.z
        rx, ry, rz, rw = r.x, r.y, r.z, r.w

        p = np.array(point)
        p = np.append(p, 1)

        # Convert Translation and Quaternion to homogenous matrix
        homogeneous = np.array([[1-2*(ry**2 + rz**2), 2*(rx*ry - rw*rz), 2*(rx*rz + rw*ry), tx],
                                [2*(rx*ry + rw*rz), 1-2*(rx**2 + rz**2), 2*(ry*rz - rw*rx), ty],
                                [2*(rx*rz - rw*ry), 2*(ry*rz + rw*rx), 1-2*(rx**2 + ry**2), tz],
                                [0,                  0,                  0,                  1]])

        new_pos = homogeneous @ p
        return new_pos[:3]

    # ========================================
    #           Main Control Node
    # ========================================
    def control(self):

        # ========== Move Command ==========
        self.get_logger().info('[Object Detection] Moving to Capture Postion')
        seq = [['move', 0.3, 0.0, 0.3]]

        # Move overhead (for capture)
        response = movement_seq(self, seq)

        # ========== Get Cluster Postions ==========
        future = self.get_pos()
        rclpy.spin_until_future_complete(self, future)

        result = future.result().clusters
        if len(result) == 0:
            self.get_logger().error('[Object Detection] No Objects Detected')
            return -1

        # ========== Get Transform ==========
        transform = self.get_transform()
        if transform == -1:
            return -1

        # ========== Transform Postions ==========
        objects = []
        for items in result:
            pos = [items.position.x, items.position.y, items.position.z]
            print(f'\nObject #{result.index(items)}:')
            print(f'a) position [x, y, z]: {pos}', )
            print('b) color: ', items.color)
            print('b) num_points: ', items.num_points)
            # Calculate new postion
            new_pos = self.pos_transform(pos, transform)
            objects.append(new_pos, items.color, items.num_points)
            print(f'a) new position [x, y, z]: [{new_pos[0]}, {new_pos[1]}, {new_pos[2]}]', )

        #cubes = {}
        #for item in result:
        #    color = self.get_color_name(item.color)
        #    point = [item.position.x, item.position.y, item.position.z]
        #    cubes[color] = self.pos_transform(point, transform)
        #    print(f'[{color.upper()}] base_link: {cubes[color]}')

        #cube_height = 0.04 #need to measure the cube size 

        #Grab second block & place on first block
        #if len(self.stack_order) >= 2 and self.is_running:
        #    base_c, second_c = self.stack_order[0], self.stack_order[1]
        #    if base_c in cubes and second_c in cubes:
        #        target = [cubes[base_c][0], cubes[base_c][1], cubes[base_c][2] + cube_height]
        #        print(f'Pick {second_c} at {cubes[second_c]} -> Place on {base_c} at {target}')

        #Grab third block & place on second block
        #if len(self.stack_order) >= 3 and self.is_running:
        #    base_c, third_c = self.stack_order[0], self.stack_order[2]
        #    if base_c in cubes and third_c in cubes:
        #        target = [cubes[base_c][0], cubes[base_c][1], cubes[base_c][2] + (2 * cube_height)]
        #        print(f'Pick {third_c} at {cubes[third_c]} -> Place on {second_c} at {target}')

        #self.go_to_initial_pose()
        #self.is_running = False
        #self.get_logger().info('[Object Detection] Stacking sequence complete!')



# ========================================
#           Movement Sequencer
# ========================================
def movement_seq(node, seq):
    # ========== Sequencer ==========
    for i in range(len(seq)):
        # Gripper Command Request
        if seq[i][0] == 'grip':
            grip_state = seq[i][1]
            node.get_logger().info(f'[Command Request] Step {i+1} - {"Close" if grip_state == False else "Open"} Gripper')

            future = node.grip_command(grip_state)
            rclpy.spin_until_future_complete(node, future)
            reseponse = future.result()
            result = reseponse.status

            # Action Client result not successful
            if result != 1:
                node.get_logger().info(f'[Command Request] Request Failed (Code: {result}, Exiting Sequence...)')
                return -1

            node.get_logger().info(f'[Command Request] Request Successful')

        # Arm Command Request
        elif seq[i][0] == 'move':
            x = seq[i][1]
            y = seq[i][2]
            z = seq[i][3]
            node.get_logger().info(f'[Command Request] Step {i+1} - Sending Goal: ({x}, {y}, {z})')

            future = node.move_command([x, y, z])
            rclpy.spin_until_future_complete(node, future)
            reseponse = future.result()
            result = reseponse.status

            # Action Client result not successful
            if result != 1:
                node.get_logger().info(f'[Command Request] Request Failed (Code: {result}, Exiting...)')
                return result

            node.get_logger().info(f'[Command Request] Request Successful')

    node.get_logger().info(f'[Command Request] Sequenced Completed Successfully.')
    return 1



# ========================================
#                   Main
# ========================================
def main(args=None):
    rclpy.init(args=args)
    node = ObjectDetection()
    
    node.control()
    
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()