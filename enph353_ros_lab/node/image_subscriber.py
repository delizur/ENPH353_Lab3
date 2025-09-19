#!/usr/bin/env python3

## @package image_subscriber
#  This script creates a node that subscripes ROS camera image, 
#  uses image processing to identify the center of the line, 
#  then publishes Twist() commands to the robot, to make it line follow.

from __future__ import print_function

import roslib
import sys
import rospy
import cv2
from std_msgs.msg import String
from sensor_msgs.msg import Image
from geometry_msgs.msg import Twist
from cv_bridge import CvBridge, CvBridgeError

## Creates an image_subscriber class 
#  containing functions necessary to its functionality.
class image_subscriber:

  ## Function that defines all the necessary topics to subscribe and publish too
  #  @param self reference to its own class
  def __init__(self):
    self.image_pub = rospy.Publisher("image_topic_2",Image)

    self.bridge = CvBridge()
    self.image_sub = rospy.Subscriber("/robot/camera1/image_raw",Image,self.callback)

    self.move_pub = rospy.Publisher('/cmd_vel', Twist, queue_size=1)

  ## Function to process messages from the subscribers, and process/respond
  #  to the different topics.
  #  @param self reference to its own class 
  #  @param data the topic data
  def callback(self,data):
    
    # receive image stream and convert to monochrome
    try: 
      cv_image = self.bridge.imgmsg_to_cv2(data, "mono8")
    except CvBridgeError as e:
      print(e)

    # (rows,cols,channels) = cv_image.shape
    # if cols > 60 and rows > 60 :
    #   cv2.circle(cv_image, (50,50), 10, 255)

    threshold = 120
    _, binary_image = cv2.threshold(cv_image, threshold, 255, cv2.THRESH_BINARY)

    # Store the bottom row of pixels
    last_row_index = binary_image.shape[0] - 1
    binary_bottom_row = binary_image[last_row_index, :]

    # Find the midpoint of bottom row
    line_points = []
    for i in range(binary_bottom_row.shape[0]):
      if binary_bottom_row[i] == 0:
        line_points.append(i)

    if len(line_points)>0:
      line_midpoint = int(sum(line_points) / len(line_points))

    # Draw a circle on the bottom row (nice visual for the robot target position)
    radius = 10
    cv2.circle(cv_image, (line_midpoint, last_row_index-radius), radius, (0, 0, 255), -1)

    # line following code here:
    rate = rospy.Rate(2)
    move = Twist()
    screen_center = int(len(binary_bottom_row)/2)
    move.linear.x = 0.1

    if line_midpoint > screen_center:
        move.angular.z = -0.5

    if line_midpoint < screen_center:
        move.angular.z = 0.5

    if line_midpoint == screen_center:
        move.angular.z = 0.0

    self.move_pub.publish(move)

    # shows new image feed in a seperate window
    cv2.imshow("Image window", cv_image)
    cv2.waitKey(3)

    try:
      self.image_pub.publish(self.bridge.cv2_to_imgmsg(cv_image, "mono8"))
    except CvBridgeError as e:
      print(e)

## Main function where all code is run
#  @param args arguments of the main function   
def main(args):
  rospy.init_node('image_subscriber', anonymous=True)
  ic = image_subscriber()
  try:
    rospy.spin()
  except KeyboardInterrupt:
    print("Shutting down")
  cv2.destroyAllWindows()

if __name__ == '__main__':
    main(sys.argv)