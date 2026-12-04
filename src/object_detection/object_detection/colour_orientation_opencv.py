import rclpy
from rclpy.node import Node
from rclpy.callback_groups import ReentrantCallbackGroup

import cv2
from cv_bridge import CvBridge
from sensor_msgs.msg import Image

from custom_interfaces.srv import GetOrientation

RED_LOW_1 = (3, 110, 70)
RED_UP_1 = (10, 255, 255)
RED_LOW_2 = (140, 110, 70)
RED_UP_2 = (180, 255, 255)
YELLOW_LOW = (18, 90, 80)
YELLOW_UP = (38, 255, 255)
BLUE_LOW = (90, 80, 50)
BLUE_UP = (135, 255, 255)

class ColourOrientation(Node):
    def __init__(self):
        self.bridge = CvBridge()
        self._sub = self.create_subscription(Image, '/camera/camera/color/image_raw', self.image_callback, 10)

        self.orientation_cb = ReentrantCallbackGroup()
        self._srv = self.create_service(GetOrientation, 'orientation', self._orientation_cb)


    def image_callback(self):
        pass

    def _orientation_cb(self):
        pass



def main(args=None):
    rclpy.init(args=args)
    node = ColourOrientation()
    rclpy.spin_once(node)
    node.destroy_node()
    rclpy.shutdown

if __name__ == '__main__':
    main()
