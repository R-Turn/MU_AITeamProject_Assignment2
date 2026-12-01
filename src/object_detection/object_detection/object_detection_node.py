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
            print('Start command received')
            if not self.stack_order:
                self.get_logger().warn('[GUI] Select stacking order first!')
                return
            if not self.is_running:
                self.is_running = True
                response = self.control()
                if response == -1:
                    self.is_running = False
                    future = self.move_command([0.15, 0.0, 0.15, 0.0, 0.0])
                    rclpy.spin_until_future_complete(self, future)

        elif cmd == 'stop':
            self.is_running = False
            print('STOP command received')
            # Send return home if failure
            future = self.move_command([0.15, 0.0, 0.15, 0.0, 0.0])
            rclpy.spin_until_future_complete(self, future)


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
        seq = [['move', 0, 0, 0.25, 60, 0]]

        # Move overhead (for capture)
        response = movement_seq(self, seq)
        if response == -1:
            return -1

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
            self.get_logger().error('[Object Detection] Transform Not Obtained')
            return -1


        # ========== Transform Postions ==========
        objects = []
        for items in result:
            pos = [items.position.x, items.position.y, items.position.z]
            new_pos = self.pos_transform(pos, transform)
            new_pos[0] +=0.01
            colour = self.colour_class(items.color)
            objects.append([new_pos, colour, items.num_points])

            print(f'\nObject #{result.index(items)}:')
            print(f'a) Cam Pos [x, y, z]: {pos}', )
            print(f'a) Base Pos [x, y, z]: [{new_pos[0]}, {new_pos[1]}, {new_pos[2]}]')
            print('b) rgb: ', items.color)
            print('b) colour: ', colour)
            print('b) num_points: ', items.num_points)
            

        # ========== Get cv colour / orientation ==========
        rq = 0
        yq = 0
        bq = 0

        # ========== Get stack positions ==========
        #self.stack_order
        pick_order = []

        # Add cube pick positions in order of stacking
        for cube in self.stack_order:
            for ob_c in objects:
                if ob_c[1] == cube:
                    print(cube, ob_c[0])
                    pick_order.append(ob_c[0])
                    continue

        c1, c2, c3 = pick_order[0], pick_order[1], pick_order[2]
        p = [0, -0.2]

        # ========== Pickup & Place Second Block ==========
        #seq = [['move', c2[0], c2[1], 0.15, 90, 0],
        #       ['grip', True],
        #       ['move', c2[0], c2[1], 0.02, 90, 0],
        #       ['grip', False],
        #       ['move', c2[0], c2[1], 0.15, 90, 0],
        #       ['move', c1[0], c1[1], 0.15, 90, 0],
        #       ['move', c1[0], c1[1], 0.06, 90, 0],
        #       ['grip', True],
        #       ['move', c1[0], c1[1], 0.2, 90, 0],
        #       ['move', c3[0], c3[1], 0.2, 90, 0],
        #       ['move', c3[0], c3[1], 0.02, 90, 0],
        #       ['grip', False],
        #       ['move', c1[0], c1[1], 0.22, 90, 0],
        #       ['move', c1[0], c1[1], 0.1, 90, 0],
        #       ['grip', True],
        #       ['move', c1[0], c1[1], 0.22, 90, 0],
        #       ]

        seq = [# Pnp 1
               ['move', c1[0], c1[1], 0.15, 90, 0],
               ['grip', True],
               ['move', c1[0], c1[1], 0.02, 90, 0],
               ['grip', False],
               ['move', c1[0], c1[1], 0.15, 90, 0],
               ['move', p[0], p[1], 0.15, 90, 0],
               ['move', p[0], p[1], 0.02, 90, 0],
               ['grip', True],
               ['move', p[0], p[1], 0.15, 90, 0],
               # Pnp 1
               ['move', c2[0], c2[1], 0.15, 90, 0],
               ['grip', True],
               ['move', c2[0], c2[1], 0.02, 90, 0],
               ['grip', False],
               ['move', c2[0], c2[1], 0.15, 90, 0],
               ['move', p[0], p[1], 0.15, 90, 0],
               ['move', p[0], p[1], 0.02, 90, 0],
               ['grip', True],
               ['move', p[0], p[1], 0.15, 90, 0],
               # Pnp 1
               ['move', c3[0], c3[1], 0.15, 90, 0],
               ['grip', True],
               ['move', c3[0], c3[1], 0.02, 90, 0],
               ['grip', False],
               ['move', c3[0], c3[1], 0.15, 90, 0],
               ['move', p[0], p[1], 0.15, 90, 0],
               ['move', p[0], p[1], 0.02, 90, 0],
               ['grip', True],
               ['move', p[0], p[1], 0.15, 90, 0],
               ]
        
        response = movement_seq(self, seq)
        if response == -1:
            return -1

        return -1


        # ========== Pickup Thrid Block ==========


        # ========== Place Third Block ==========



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
            x = float(seq[i][1])
            y = float(seq[i][2])
            z = float(seq[i][3])
            pitch = float(seq[i][4])
            yaw = float(seq[i][5])
            goal = [x, y, z, pitch, yaw]
            print(goal)
            node.get_logger().info(f'[Command Request] Step {i+1} - Sending Goal: {goal}')
            future = node.move_command(goal)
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
    rclpy.spin(node)
    
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()