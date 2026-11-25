# ========================================
#                 Modules
# ========================================
import rclpy
from rclpy.node import Node
from rclpy.duration import Duration
from rclpy.time import Time

from interbotix_perception_msgs.srv import ClusterInfoArray

import numpy as np
import tf2_ros


# ========================================
#                   Class
# ========================================
class ObjectDetection(Node):
    # ========== Initialize Class ==========
    def __init__(self):
        super().__init__('command_request_services')

        # tf2
        self.tf2_buffer = tf2_ros.Buffer()
        self.tf2_listener = tf2_ros.TransformListener(self.tf2_buffer, self)

        # Position Service to Action Client
        self.move_cli = self.create_client(ClusterInfoArray, '/pc_filter/get_cluster_positions') 
        while not self.move_cli.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('[Object Detection] Object detection service not available, waiting again...')



        self.get_logger().info('[Object Detection] Command Client Initialized')
   

    # ========== Move Command ==========
    def get_pos(self):
        request = ClusterInfoArray.Request()
        return self.move_cli.call_async(request)

    # ========== Get Transform ==========
    def get_transform(self):
        can_transfrom = self.tf2_buffer.can_transform("rx200/base_link", "camera_depth_optical_frame", Time(), Duration(seconds=5.0))
        if not can_transfrom:
            self.get_logger().error('[Object Detection] Transform not obtained')
        return self.tf2_buffer.lookup_transform("rx200/base_link", "camera_depth_optical_frame", Time(), Duration(seconds=5.0))

    # ========== Transform position ==========
    def pos_transform(self, point, transform):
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



# ========================================
#                   Main
# ========================================
def main(args=None):
    rclpy.init(args=args)
    node = ObjectDetection()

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