# ========================================
#                 Modules
# ========================================
import rclpy
from rclpy.node import Node
from rclpy.duration import Duration
from rclpy.time import Time

from std_msgs.msg import String

import numpy as np
from interbotix_perception_msgs.srv import ClusterInfoArray
import tf2_ros



# ========================================
#                   Class
# ========================================
class ObjectDetection(Node):
    # ========== Initialize Class ==========
    def __init__(self):
        super().__init__('command_request_services')

        # GUI State & Subscribers
        self.stack_order = []
        self.is_running = False
        self.create_subscription(String, '/stack_sequence', self.seq_cb, 10)
        self.create_subscription(String, '/robot_command', self.cmd_cb, 10)

        # Position Service to Action Client
        self.move_cli = self.create_client(ClusterInfoArray, '/pc_filter/get_cluster_positions') 
        while not self.move_cli.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('[Command Request] Object detection service not available, waiting again...')

        # tf2
        self.tf2_buffer = tf2_ros.Buffer()
        self.tf2_listener = tf2_ros.TransformListener(self.tf2_buffer, self)

        self.get_logger().info('[Object Detection] Command Client Initialized')


    # ========== GUI Callbacks ==========
    def seq_cb(self, msg):
        self.stack_order = [c.strip().lower() for c in msg.data.split(',') if c.strip()]
        print('Stacking order:', self.stack_order)

    def cmd_cb(self, msg):
        cmd = msg.data.strip().lower()
        if cmd == 'start':
            self.is_running = True

            # get sequence order?
            # execture control node
            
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

if __name__ == '__main__':
    main()