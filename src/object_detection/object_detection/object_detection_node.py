# ========================================
#                 Modules
# ========================================
import rclpy
from rclpy.node import Node

from std_msgs.msg import String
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

        # ===========GUI State & Subscribers============
        
        self.stack_order = []
        self.is_running = False
        self.create_subscription(String, '/stack_sequence', self.seq_cb, 10)
        self.create_subscription(String, '/robot_command', self.cmd_cb, 10)

        # Position Service to Action Client
        self.move_cli = self.create_client(ClusterInfoArray, '/pc_filter/get_cluster_positions') 
        while not self.move_cli.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('[Command Request] Object detection service not available, waiting again...')

        self.get_logger().info('Object Detection] Command Client Initialized')

    # ========== GUI Callbacks ==========
    def seq_cb(self, msg):
        self.stack_order = [c.strip().lower() for c in msg.data.split(',') if c.strip()]
        print('Stacking order:', self.stack_order)

    def cmd_cb(self, msg):
        cmd = msg.data.strip().lower()
        if cmd == 'start':
            self.is_running = True
            future = self.get_pos()
            future.add_done_callback(self.process_clusters)
        elif cmd == 'stop':
            self.is_running = False
            print('STOP command received')

    # ========== Move Command ==========
    def get_pos(self):
        request = ClusterInfoArray.Request()

        return self.move_cli.call_async(request)

    # ========== Process Clusters ==========
    def process_clusters(self, future):
        if not self.is_running:
            return

        reseponse = future.result()
        result = reseponse.clusters
        if not result:
            print('No clusters found')
        else:
            print(type(result[0]))

        for items in result:
            print(f'\nObject #{result.index(items)}:')
            print(f'a) position [x, y, z]: [{items.position.x}, {items.position.y}, {items.position.z}]')
            print('b) color: ', items.color)
            print('b) num_points: ', items.num_points)


# ========================================
#                   Main
# ========================================
def main(args=None):
    rclpy.init(args=args)
    node = ObjectDetection()

    rclpy.spin(node)

    rclpy.shutdown()


if __name__ == '__main__':
    main()