# ========================================
#                 Modules
# ========================================
import threading
import rclpy
from rclpy.node import Node
from rclpy.duration import Duration
from rclpy.time import Time
<<<<<<< HEAD
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor

from std_msgs.msg import String
=======

from std_msgs.msg import String

>>>>>>> a522bc96b7ae0a9b5a6063c3fd07d37b0a7928a1
import numpy as np
from interbotix_perception_msgs.srv import ClusterInfoArray
import tf2_ros

from rclpy.action import ActionClient
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import MotionPlanRequest, Constraints, JointConstraint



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

        # Position Service Client
        self.move_cli = self.create_client(ClusterInfoArray, '/pc_filter/get_cluster_positions', callback_group=self.cb_group)
        while not self.move_cli.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('[Command Request] Object detection service not available, waiting again...')

        # tf2
        self.tf2_buffer = tf2_ros.Buffer()
        self.tf2_listener = tf2_ros.TransformListener(self.tf2_buffer, self)

<<<<<<< HEAD
        # MoveIt Action Client & Initial Capture Pose
        self.look_cli = ActionClient(self, MoveGroup, '/move_action', callback_group=self.cb_group)
        self.look_cli.wait_for_server()
        self.go_to_initial_pose()

        self.get_logger().info('[Object Detection] Command Client Initialized')

    # ========== Initial Capture Pose ==========
    def go_to_initial_pose(self):
        # RX200 joints: [waist, shoulder, elbow, wrist_angle (1.57 rad = 90 deg down), wrist_rotate]
        joints = [('waist', 0.0), ('shoulder', -0.45), ('elbow', 0.35), ('wrist_angle', 1.57), ('wrist_rotate', 0.0)]

        goal = MoveGroup.Goal(request=MotionPlanRequest(
            group_name='interbotix_arm',
            max_velocity_scaling_factor=0.4,
            max_acceleration_scaling_factor=0.2,
            allowed_planning_time=5.0,
        ))
        goal.request.goal_constraints.append(Constraints(joint_constraints=[
            JointConstraint(joint_name=n, position=p, tolerance_above=0.01, tolerance_below=0.01, weight=1.0)
            for n, p in joints
        ]))
        self.look_cli.send_goal_async(goal)
=======
        self.get_logger().info('[Object Detection] Command Client Initialized')

>>>>>>> a522bc96b7ae0a9b5a6063c3fd07d37b0a7928a1

    # ========== GUI Callbacks ==========
    def seq_cb(self, msg):
        self.stack_order = [c.strip().lower() for c in msg.data.split(',') if c.strip()]
        print('Stacking order:', self.stack_order)

    def cmd_cb(self, msg):
        cmd = msg.data.strip().lower()
        if cmd == 'start':
<<<<<<< HEAD
            if not self.stack_order:
                self.get_logger().warn('[GUI] Select stacking order first!')
                return
            if not self.is_running:
                self.is_running = True
                threading.Thread(target=self.control, daemon=True).start()
=======
            self.is_running = True

            # get sequence order?
            # execture control node
            
>>>>>>> a522bc96b7ae0a9b5a6063c3fd07d37b0a7928a1
        elif cmd == 'stop':
            self.is_running = False
            print('STOP command received')


    # ========== Move Command ==========
    def get_pos(self):
        '''
        Get List of Point Cloud objects from camera (positions in camera ref frame)
        Input: N/A
        Output: List Of Cluster Objects
        '''
        request = ClusterInfoArray.Request()
        return self.move_cli.call_async(request)

<<<<<<< HEAD
    # ========== Get Transform ==========
    def get_transform(self):
        for count in range(5):
            can_transfrom = self.tf2_buffer.can_transform("rx200/base_link", "camera_depth_optical_frame", Time(), Duration(seconds=1.0))
            if (not can_transfrom) and (count == 4):
                self.get_logger().error('[Object Detection] Transform not obtained')
                return -1

        return self.tf2_buffer.lookup_transform("rx200/base_link", "camera_depth_optical_frame", Time(), Duration(seconds=5.0))

    # ========== Transform position ==========
    def pos_transform(self, point, transform):
        t = transform.transform.translation
        r = transform.transform.rotation
        tx, ty, tz = t.x, t.y, t.z
        rx, ry, rz, rw = r.x, r.y, r.z, r.w

        p = np.array(point)
        p = np.append(p, 1)

        homogeneous = np.array([[1-2*(ry**2 + rz**2), 2*(rx*ry - rw*rz), 2*(rx*rz + rw*ry), tx],
                                [2*(rx*ry + rw*rz), 1-2*(rx**2 + rz**2), 2*(ry*rz - rw*rx), ty],
                                [2*(rx*rz - rw*ry), 2*(ry*rz + rw*rx), 1-2*(rx**2 + ry**2), tz],
                                [0,                  0,                  0,                  1]])

        new_pos = homogeneous @ p
        return new_pos[:3]

    # ========== Main Control Node ==========
    def control(self):
        # 1. Get object positions
        future = self.get_pos()
        while not future.done() and self.is_running:
            pass
        if not self.is_running:
            return

        result = future.result().clusters
        if not result:
            self.get_logger().error('[Object Detection] No Objects Detected')
            self.is_running = False
            return

        # 2. Get transform & 3. Transform object positions
        transform = self.get_transform()
        if transform == -1:
            self.is_running = False
            return

        cubes = {}
        for item in result:
            color = self.get_color_name(item.color)
            point = [item.position.x, item.position.y, item.position.z]
            cubes[color] = self.pos_transform(point, transform)
            print(f'[{color.upper()}] base_link: {cubes[color]}')

        cube_height = 0.04

        # 4. Grab second block & place on first block
        if len(self.stack_order) >= 2 and self.is_running:
            base_c, second_c = self.stack_order[0], self.stack_order[1]
            if base_c in cubes and second_c in cubes:
                target = [cubes[base_c][0], cubes[base_c][1], cubes[base_c][2] + cube_height]
                print(f'Pick {second_c} at {cubes[second_c]} -> Place on {base_c} at {target}')

        # 5. Grab third block & place on second block
        if len(self.stack_order) >= 3 and self.is_running:
            base_c, third_c = self.stack_order[0], self.stack_order[2]
            if base_c in cubes and third_c in cubes:
                target = [cubes[base_c][0], cubes[base_c][1], cubes[base_c][2] + (2 * cube_height)]
                print(f'Pick {third_c} at {cubes[third_c]} -> Place on {second_c} at {target}')

        self.go_to_initial_pose()
        self.is_running = False
        self.get_logger().info('[Object Detection] Stacking sequence complete!')
=======

    # ========== Get Transform ==========
    def get_transform(self):
        '''
        Obtain transfrom from camera to base frame (If Availible)
        Input: N/A
        Output: if found: tf2 Transform object (Translation & Rotation Quarternion)
                if error: -1
        '''
        # Attempt to cycle buffer
        for count in range(5):
            can_transfrom = self.tf2_buffer.can_transform("rx200/base_link", "camera_depth_optical_frame", Time(), Duration(seconds=1.0))
            if (not can_transfrom) and (count == 4):
                self.get_logger().error('[Object Detection] Transform not obtained')
                return -1

        return self.tf2_buffer.lookup_transform("rx200/base_link", "camera_depth_optical_frame", Time(), Duration(seconds=5.0))
>>>>>>> a522bc96b7ae0a9b5a6063c3fd07d37b0a7928a1


    # ========== Transform position ==========
    def pos_transform(self, point, transform):
        '''
        Take object positon and convert to new frame using transform
        Input: Point-List[x,y,z], transform-tf2 transform object
        Output: List Of Cluster Objects
        '''
        t = transform.transform.translation
        r = transform.transform.rotation
        tx, ty, tz = t.x, t.y, t.z
        rx, ry, rz, rw = r.x, r.y, r.z, r.w

        p = np.array(point)
        p = np.append(p, 1)

        # Convert Quaternion + Translation to homogeneous transform (for matrix multiplication)
        homogeneous = np.array([[1-2*(ry**2 + rz**2), 2*(rx*ry - rw*rz), 2*(rx*rz + rw*ry), tx],
                                [2*(rx*ry + rw*rz), 1-2*(rx**2 + rz**2), 2*(ry*rz - rw*rx), ty],
                                [2*(rx*rz - rw*ry), 2*(ry*rz + rw*rx), 1-2*(rx**2 + ry**2), tz],
                                [0,                  0,                  0,                  1]])

        new_pos = homogeneous @ p
        new_pos = new_pos[:3]

        return new_pos


    def control(self):
        '''
        Main Control Node for object detection and Pick n Place
        Input: 
        Output:
        '''
        
        # Move to capture pose
        # get objects positon
        # get transform
        # transform object positions
        # grab second block
        # place on first block
        # grab thrid block
        # place on second block
        pass

# ========================================
#                   Main
# ========================================
def main(args=None):
    rclpy.init(args=args)
    node = ObjectDetection()
<<<<<<< HEAD
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    finally:
        node.destroy_node()
        rclpy.shutdown()
=======

    # !!!temp
    future = node.get_pos()
    rclpy.spin_until_future_complete(node, future)
    reseponse = future.result()
    result = reseponse.clusters

    if len(result) == 0:
        node.get_logger().error('[Object Detection] No Objects Detected')

    print(type(result[0]))
    for items in result:
        print(f'\nObject #{result.index(items)}:')
        print(f'a) position [x, y, z]: [{items.position.x}, {items.position.y}, {items.position.z}]', )
        print('b) color: ', items.color)
        print('b) num_points: ', items.num_points)

    transform = node.get_transform()

    for object in result:
        point = [object.position.x, object.position.y, object.position.z]
        new_pos = node.pos_transform(point, transform)
        print(new_pos)


    rclpy.shutdown()
>>>>>>> a522bc96b7ae0a9b5a6063c3fd07d37b0a7928a1

if __name__ == '__main__':
    main()