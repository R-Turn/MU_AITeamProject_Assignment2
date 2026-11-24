# ========================================
#                 Modules
# ========================================
import rclpy
from rclpy.node import Node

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

        # Position Service to Action Client
        self.move_cli = self.create_client(ClusterInfoArray, '/pc_filter/get_cluster_positions') 
        while not self.move_cli.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('[Command Request] Object detection service not available, waiting again...')



        self.get_logger().info('Object Detection] Command Client Initialized')
   

    # ========== Move Command ==========
    def get_pos(self):
        request = ClusterInfoArray.Request()

        return self.move_cli.call_async(request)

        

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
    if not result:
        print('No clusters found')
    else:
        print(type(result[0]))

    for items in result:
        print(f'\nObject #{result.index(items)}:')
        print(f'a) position [x, y, z]: [{items.position.x}, {items.position.y}, {items.position.z}]', )
        print('b) color: ', items.color)
        print('b) num_points: ', items.num_points)


    rclpy.shutdown()


if __name__ == '__main__':
    main()