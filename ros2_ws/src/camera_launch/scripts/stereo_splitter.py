#!/usr/bin/env python3
# MIT License – see LICENSE in repo root
"""Split a single combined-frame dual-lens USB camera image into left/right.

Many cheap USB "stereo" modules (e.g. the NOVATEK ASJ ZNX_NVT dual-lens
camera used in this project) expose only ONE real v4l2 capture node that
outputs both eyes concatenated into a single frame, not two independent
/dev/videoN devices. This node un-packs that combined frame.
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge


class StereoSplitter(Node):

    def __init__(self):
        super().__init__('stereo_splitter')
        self.declare_parameter('split_mode', 'side_by_side')  # or 'top_bottom'
        self.split_mode = self.get_parameter('split_mode').value

        self.bridge = CvBridge()
        self.left_pub = self.create_publisher(Image, 'left/image_raw', 10)
        self.right_pub = self.create_publisher(Image, 'right/image_raw', 10)
        self.sub = self.create_subscription(Image, 'combined/image_raw', self.on_image, 10)

    def on_image(self, msg: Image):
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough')
        height, width = frame.shape[:2]

        if self.split_mode == 'side_by_side':
            mid = width // 2
            left, right = frame[:, :mid], frame[:, mid:]
        elif self.split_mode == 'top_bottom':
            mid = height // 2
            left, right = frame[:mid, :], frame[mid:, :]
        else:
            self.get_logger().error(f"Unknown split_mode '{self.split_mode}'")
            return

        left_msg = self.bridge.cv2_to_imgmsg(left, encoding=msg.encoding)
        right_msg = self.bridge.cv2_to_imgmsg(right, encoding=msg.encoding)
        left_msg.header = msg.header
        right_msg.header = msg.header
        self.left_pub.publish(left_msg)
        self.right_pub.publish(right_msg)


def main():
    rclpy.init()
    node = StereoSplitter()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
