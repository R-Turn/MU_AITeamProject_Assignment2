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

        # MoveIt & Gripper Service Clients (from RX200MoveItActionClient)
        self.ee_cli = self.create_client(MoveCommand, 'move_command', callback_group=self.cb_group)
        self.grip_cli = self.create_client(GripCommand, 'grip_command', callback_group=self.cb_group)
        while not self.ee_cli.wait_for_service(timeout_sec=1.0) or not self.grip_cli.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('[Command Request] Waiting for move_command / grip_command services...')

        # Position Service Client
        self.move_cli = self.create_client(ClusterInfoArray, '/pc_filter/get_cluster_positions', callback_group=self.cb_group)
        while not self.move_cli.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('[Command Request] Object detection service not available, waiting again...')

        # tf2
        self.tf2_buffer = tf2_ros.Buffer()
        self.tf2_listener = tf2_ros.TransformListener(self.tf2_buffer, self)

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

    # ========== Move & Grip Helpers ==========
    def move_arm(self, x, y, z):
        if not self.is_running:
            return False
        req = MoveCommand.Request()
        req.goal = [float(x), float(y), float(z)]
        future = self.ee_cli.call_async(req)
        while not future.done() and self.is_running:
            pass
        return future.done() and future.result().status == 1

    def set_gripper(self, open_grip: bool):
        if not self.is_running:
            return False
        req = GripCommand.Request()
        req.grip = open_grip
        future = self.grip_cli.call_async(req)
        while not future.done() and self.is_running:
            pass
        return future.done() and future.result().status == 1
   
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

    # ========== Move Command ==========
    def get_pos(self):
        request = ClusterInfoArray.Request()
        return self.move_cli.call_async(request)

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

    # ========== Pick & Stack Helper ==========
    def pick_and_place(self, pick_xyz, place_xyz):
        hover_offset = 0.08  # 8 cm not really sure yet

        # 1. Open gripper, hover above target, descend, grasp, and lift
        self.set_gripper(True)
        self.move_arm(pick_xyz[0], pick_xyz[1], pick_xyz[2] + hover_offset)
        self.move_arm(pick_xyz[0], pick_xyz[1], pick_xyz[2])
        self.set_gripper(False)
        self.move_arm(pick_xyz[0], pick_xyz[1], pick_xyz[2] + hover_offset)

        # 2. Hover above stack location, descend, release, and lift
        self.move_arm(place_xyz[0], place_xyz[1], place_xyz[2] + hover_offset)
        self.move_arm(place_xyz[0], place_xyz[1], place_xyz[2])
        self.set_gripper(True)
        self.move_arm(place_xyz[0], place_xyz[1], place_xyz[2] + hover_offset)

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

        cube_height = 0.04 #need to measure the cube size 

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


# ========================================
#                   Main
# ========================================
def main(args=None):
    rclpy.init(args=args)
    node = ObjectDetection()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()