#imports
import cv2
import math

import threading
import rclpy
from rclpy.node import Node
from rclpy.duration import Duration
from rclpy.time import Time
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor

from std_msgs.msg import Float64MultiArray
import numpy as np
from interbotix_perception_msgs.srv import ClusterInfoArray
import tf2_ros

from rclpy.action import ActionClient
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import MotionPlanRequest, Constraints, JointConstraint

# from custom_interfaces.srv import MoveCommand, GripCommand

from cv_bridge import CvBridge, CvBridgeError
from sensor_msgs.msg import Image

#the hue, saturation, and value ranges
#red needs two casue its wraps around the 0˚ hue boundary
LOWER_RED_1 = (0, 100, 70)
UPPER_RED_1 = (10, 255, 255)
LOWER_RED_2 = (140, 100, 70)
UPPER_RED_2 = (179, 255, 255)

LOWER_YELLOW = (18, 90, 80)
UPPER_YELLOW = (38, 255, 255)

LOWER_BLUE = (90, 80, 50)
UPPER_BLUE = (135, 255, 255)

RED = (0, 0, 255)
YELLOW = (0, 255, 255)
BLUE = (255, 120, 0)


class OpenCV(Node):
    def __init__(self):
        super().__init__('camera_cuh')
        self.bridge = CvBridge()
        self.subscriptioncuh = self.create_subscription(Image, '/camera/camera/color/image_raw', self.image_callback, 10) 
        
        # Orientation of Red, Yellow, Blue cubes
        self.orientations = [0.0, 0.0, 0.0]

        self.orientation_cb = ReentrantCallbackGroup()
        self._srv = self.create_service(Float64MultiArray, 'orientation', callback_group=self._orientation_cb)
        
        
    def image_callback(self, msg):
        print('camera cuh')
        frame = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        print('camera cuh cuh')
        annotated, detections = self.detect_squares(frame)
        print('camera cuh cuh cuh')
        cv2.imwrite('camera_cuh.jpg', annotated)
        cv2.imshow("Color square detector", annotated)
        print('camera cuh cuh cuh cuh')

    def get_orientations(self, detections):
        self.orientations = [detections[0][3], detections[1][3], detections[2][3]]
        # print(self.orientations)

    async def _orientation_cb(self, request, response):
        response.orientations = self.get_orientations()
        self.get_logger().info(f'[Colour Orientation Node] Sending Orientations: {response.orientations}' )
        return response
        
        

#takes the frame and also miminum area (this could be input for like object size taken from other code)
    def detect_squares(self, frame, min_area=700):
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (5, 5))
        detections = []
        #bitwise or the two masks
        red_mask = cv2.bitwise_or(
                cv2.inRange(hsv, LOWER_RED_1, UPPER_RED_1),
                cv2.inRange(hsv, LOWER_RED_2, UPPER_RED_2),
                )
        yellow_mask = cv2.inRange(hsv, LOWER_YELLOW, UPPER_YELLOW)
        blue_mask = cv2.inRange(hsv, LOWER_BLUE, UPPER_BLUE)
        detections = self.detect_colour("red", frame, red_mask, RED, kernel, min_area, detections)
        detections = self.detect_colour("yellow", frame, yellow_mask, YELLOW, kernel, min_area, detections)
        detections = self.detect_colour("blue", frame, blue_mask, BLUE, kernel, min_area, detections)
        self.get_orientations(detections)
        return frame, detections

    def detect_colour(self, color_name, frame, mask, bounding_colour, kernel, min_area, detections):

        #morphological open and close operations, and then finding shapes
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        for contour in contours:
            
            area = cv2.contourArea(contour)

            #if were using the object size thing here
            if area < min_area:
                continue

            #aproxximates the outline
            approx = cv2.approxPolyDP(contour, 0.035 * cv2.arcLength(contour, True), True)

            #if not square then leave and if not convex also leave
            if len(approx) != 4:
                continue
            if not cv2.isContourConvex(approx):
                continue

            #creates smallest rectancgle and the checks for invalid numbers and ratio
            rectangle = cv2.minAreaRect(contour)
            width, height = rectangle[1]
            if min(width, height) <= 0:
                continue
            if max(width, height) / min(width, height) > 1.5:
                continue

            #finds the centre and then the x and y coords
            moments = cv2.moments(contour)
            if moments["m00"] == 0:
                continue
            center_x = int(moments["m10"] / moments["m00"])
            center_y = int(moments["m01"] / moments["m00"])

            #calculation the orientation (IMPORTANT)
            box = cv2.boxPoints(rectangle).astype(int)
            edge_x = box[1][0] - box[0][0]
            edge_y = box[1][1] - box[0][1]
            orientation = math.degrees(math.atan2(edge_y, edge_x))
            orientation = orientation % 90.0 #modulus cause was getting angles over 90, which i dont think is necessary for this?

            #adds information to the detections list
            detections.append((color_name, center_x, center_y, orientation))

            #label just for visual reasons
            label = f"{color_name} ({center_x}, {center_y}) {orientation:.1f} deg"
            cv2.drawContours(frame, [box], 0, bounding_colour, 2)
            cv2.circle(frame, (center_x, center_y), 4, bounding_colour, -1)
            cv2.putText(frame, label, (int(box[0][0]), max(24, int(box[0][1]) - 8)),
            cv2.FONT_HERSHEY_SIMPLEX, 0.55, bounding_colour, 2, cv2.LINE_AA,)
            
        return detections



def main(args=None):
    #frame = bombaclatt
    #min_area = 300

    rclpy.init(args=args)
    node = OpenCV()
    rclpy.spin_once(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()