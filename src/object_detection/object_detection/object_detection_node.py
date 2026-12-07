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

from custom_interfaces.srv import MoveCommand, GripCommand, CubeInfo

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
        self.stopped = False
        self.create_subscription(String, '/stack_sequence', self.seq_cb, 10, callback_group=self.cb_group)
        self.create_subscription(String, '/robot_command', self.cmd_cb, 10 ,callback_group=self.cb_group)

        # Position Service to Action Client
        self.move_cli = self.create_client(MoveCommand, 'move_command') 
        while not self.move_cli.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('[Command Request] MoveCommand service not available, waiting again...')

        # Gripper Service to Action Client
        self.grip_cli = self.create_client(GripCommand, 'grip_command')
        while not self.grip_cli.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('[Command Request] GripCommand service not available, waiting again...')

        # Clusters Position Service Client
        self.pos_cli = self.create_client(ClusterInfoArray, '/pc_filter/get_cluster_positions')
        while not self.pos_cli.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('[Cluster Pos] Cluster detection service not available, waiting again...')

        # Orienation Service Client
        self.orient_cli = self.create_client(CubeInfo, 'orientation')
        while not self.orient_cli.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('[Orientation] Object orientation service not available, waiting again...')

        # TF2 transform (for camera)
        self.tf2_buffer = tf2_ros.Buffer()
        self.tf2_listener = tf2_ros.TransformListener(self.tf2_buffer, self)

        # Set initial Pose
        seq = [['move', 0.15, 0.0, 0.25, 0.0, 0.0],
               ['move', 0.15, 0.0, 0.15, 0.0, 0.0]]
        response = movement_seq(self, seq)
        if response != 1:
            self.get_logger().error('[Object Detection] Failure to Home')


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

    def cmd_cb(self, msg):
        cmd = msg.data.strip().lower()
        # Program Start
        if cmd == 'start':
            self.stopped = False
            self.get_logger().warn('[GUI] Starting')
            if not self.stack_order:
                self.get_logger().warn('[GUI] Select stacking order first!')
                return
            if not self.is_running:
                self.is_running = True
                response = self.control()

                # Failure Exit
                if response == -1:
                    self.is_running = False
                    seq = [['move', 0.15, 0.0, 0.25, 0.0, 0.0],
                           ['move', 0.15, 0.0, 0.15, 0.0, 0.0]]
                    response = movement_seq(self, seq)
                    if response != 1:
                        self.get_logger().error('[Object Detection] Failure to Home after Error')
                        return -1

        # Program stop
        elif cmd == 'stop':
            
            self.is_running = False
            self.get_logger().warn('[GUI] Stoping')
            # Send return home if failure
            seq = [['move', 0.15, 0.0, 0.25, 0.0, 0.0],
                   ['move', 0.15, 0.0, 0.15, 0.0, 0.0]]
            response = movement_seq(self, seq)
            if response != 1:
                self.get_logger().error('[Object Detection] Failure to Home after Stop')
                return -1
            self.stopped = True


    # ========== Color Helper ==========
    def colour_class(self, colour):
            r, g, b = colour.r, colour.g, colour.b
            if r > b+g:
                return 'red'
            elif b*2 > r+g:
                return 'blue'
            elif r+g > b*2:
                return 'yellow'
            else:
                return -1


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
    #           Get Orientation
    # ========================================
    def get_orient(self):
        '''
        Get opencv object orientation (r,y,b orienation).
        Inputs: N/A
        Outputs: list of objects orientation (ryb).
        '''
        request = CubeInfo.Request()
        return self.orient_cli.call_async(request)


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
        # ========== Move to Capture ==========
        self.get_logger().info('[Object Detection] Moving to Capture Postion')
        seq = [['move', 0.0, 0.0, 0.25, 55.0, 0.0]]

        # Move overhead (for capture)
        response = movement_seq(self, seq)
        if response != 1:
            self.get_logger().error('[Object Detection] Failure to move to Capture Pose')
            return -1

        # ========== Get Cluster Postions ==========
        future = self.get_pos()
        rclpy.spin_until_future_complete(self, future)

        result_pos = future.result().clusters
        if len(result_pos) == 0:
            self.get_logger().error('[Object Detection] No Objects Detected')
            return -1

        if len(result_pos) < 3:
            self.get_logger().info('[Object Detection] Area Wipe.')
            seq = [['move', 0.2, 0.15, 0.15, 90.0, 0.0],
                   ['move', 0.2, 0.15, 0.035, 90.0, 0.0],
                   ['move', 0.3, -0.15, 0.035, 90.0, 0.0],
                   ['move', 0.3, 0.15, 0.035, 90.0, 0.0],
                   ['move', 0.2, -0.15, 0.035, 90.0, 0.0],
                   ['move', 0.2, -0.15, 0.15, 90.0, 0.0],
                   ['move', 0.0, 0.0, 0.25, 55.0, 0.0]
                   ]
    
            # Move overhead (for capture)
            response = movement_seq(self, seq)
            if response != 1:
                self.get_logger().error('[Object Detection] Failure to move to Capture Pose')
                return -1

            # Check positions again
            future = self.get_pos()
            rclpy.spin_until_future_complete(self, future)
            if len(result_pos) < 3:
                self.get_logger().error('[Object Detection] Failed to Detect All objects')
                return -1

        
        # ========== Get Transform ==========
        transform = self.get_transform()
        if transform == -1:
            self.get_logger().error('[Object Detection] Transform Not Obtained')
            return -1


        # ========== Get cv orientation ==========
        seq = [['move', 0.15, 0.0, 0.25, 90.0, 0.0]]
        
        # Move overhead (for capture)
        response = movement_seq(self, seq)
        if response != 1:
            self.get_logger().error('[Object Detection] Failure to move to Orientation Capture Pose')
            return -1
        
        future = self.get_orient()
        rclpy.spin_until_future_complete(self, future)
        result_orient = future.result().orientations
        #print(result_orient)
        rq = result_orient[0]
        yq = result_orient[1]
        bq = result_orient[2]


        # ========== Transform Postions ==========
        objects = []
        for items in result_pos:
            pos = [items.position.x, items.position.y, items.position.z]
            new_pos = self.pos_transform(pos, transform)
            new_pos[0] +=0.01
            colour = self.colour_class(items.color)
            orientation = None
            if colour == 'red':
                orientation = rq
            elif colour == 'yellow':
                orientation = yq
            elif colour == 'blue':
                orientation = bq

            objects.append([new_pos, colour, items.num_points, orientation])


        # ========== Detection checks ==========
        if len(objects) < 3:
            self.get_logger().error('[Object Detection] 3 Cubes not Located.')
            return -1

        # Check object not too far away
        for cube in objects:
            x = cube[0][0] * 10
            y = cube[0][1] * 10
            if np.sqrt(x**2 + y**2) > 3.5:
                self.get_logger().error(f'[Object Detection] {cube[1]} cube too far.')
                return -1


        # ========== Get stack positions ==========
        pick_order = []

        # Add cube pick positions in order of stacking
        for cube in self.stack_order:
            for ob_c in objects:
                if ob_c[1] == cube:
                    pick_order.append([ob_c[0], ob_c[3]])
                    continue
        
        c1, c2, c3 = pick_order[0][0], pick_order[1][0], pick_order[2][0]
        q1, q2, q3 = pick_order[0][1], pick_order[1][1], pick_order[2][1]
        p = [0, -0.2]

        # ========== Pick & Place Sequence ==========
        seq = [# Pnp 1
               ['move', c1[0], c1[1], 0.15, 90, q1], # Move above 1st cube
               ['grip', True],                      # Open Gripper
               ['move', c1[0], c1[1], 0.02, 90, q1], # Move down to cube
               ['grip', False],                     # Close Gripper
               ['move', c1[0], c1[1], 0.15, 90, q1], # Move up
               ['move', p[0], p[1], 0.25, 90, -90],   # Move to place hover
               ['move', p[0], p[1], 0.02, 90, -90],   # Place 1st block
               ['grip', True],                      # Open Gripper
               ['move', p[0], p[1], 0.25, 90, -90],   # Move up
               # Pnp 1
               ['move', c2[0], c2[1], 0.15, 90, q2], # Move above 1st cube
               ['grip', True],                      # Open Gripper
               ['move', c2[0], c2[1], 0.02, 90, q2], # Move down to cube
               ['grip', False],                     # Close Gripper
               ['move', c2[0], c2[1], 0.15, 90, q2], # Move up
               ['move', p[0], p[1], 0.25, 90, -90],   # Move to place hover
               ['move', p[0], p[1], 0.06, 90, -90],   # Place 1st block
               ['grip', True],                      # Open Gripper
               ['move', p[0], p[1], 0.25, 90, -90],   # Move up
               # Pnp 3
               ['move', c3[0], c3[1], 0.15, 90, q3], # Move above 3rd cube
               ['grip', True],                      # Open Gripper
               ['move', c3[0], c3[1], 0.02, 90, q3], # Move down to cube
               ['grip', False],                     # Close Gripper
               ['move', c3[0], c3[1], 0.15, 90, q3], # Move up
               ['move', p[0], p[1], 0.25, 90, -90],   # Move to place hover
               ['move', p[0], p[1], 0.10, 90, -90],   # Place 1st block
               ['grip', True],                      # Open Gripper
               ['move', p[0], p[1], 0.25, 90, -90],   # Move up
               ]
        
        response = movement_seq(self, seq)
        if response == -1:
            return -1

        return -1



# ========================================
#           Movement Sequencer
# ========================================
def movement_seq(node, seq):
    # ========== Sequencer ==========
    for i in range(len(seq)):
        # Check if stopped
        if node.stopped == True:
            node.get_logger().warn('[Command Request] Stop recieved, ending sequencer early.')
            return -1


        # Gripper Command Request
        if seq[i][0] == 'grip':
            grip_state = seq[i][1]
            node.get_logger().info(f'[Command Request] Step {i+1} - {"Close" if grip_state == False else "Open"} Gripper')

            future = node.grip_command(grip_state)
            rclpy.spin_until_future_complete(node, future)
            reseponse = future.result()
            result = reseponse.status

            # Client Busy
            if result == -4:
                i -= 1
                node.get_logger().warn(f'[Command Request] Action Client Busy, Retrying...')
                continue

            # Action Client result not successful
            if result != 1:
                node.get_logger().info(f'[Command Request] Request Failed (Code: {result}, Exiting Sequence...)')
                return -1

            node.get_logger().info(f'[Command Request] Request Successful')

        # Arm Command Request
        elif seq[i][0] == 'move':
            x = float(seq[i][1])
            y = float(seq[i][2])
            z = float(seq[i][3])
            pitch = float(seq[i][4])
            yaw = float(seq[i][5])
            goal = [x, y, z, pitch, yaw]
            
            node.get_logger().info(f'[Command Request] Step {i+1} - Sending Goal: {goal}')
            future = node.move_command(goal)
            rclpy.spin_until_future_complete(node, future)
            reseponse = future.result()
            result = reseponse.status

            # Client Busy
            if result == -4:
                i -= 1
                node.get_logger().warn(f'[Command Request] Action Client Busy, Retrying...')
                continue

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
    rclpy.spin(node)
    
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()