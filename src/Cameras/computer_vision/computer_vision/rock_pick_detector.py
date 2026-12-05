import rclpy
import tf2_geometry_msgs 
from rclpy.qos import QoSProfile, QoSReliabilityPolicy
from rclpy.duration import Duration
from tf2_ros import Buffer, TransformListener
from rclpy.node import Node
from zed_msgs.msg import ObjectsStamped, Object
from geometry_msgs.msg import PoseStamped, Pose, PointStamped

import numpy as np

from . import cv2_utils


class ZEDRockPickDetector(Node):
    def __init__(self):
        super().__init__("ZEDRockPickDetector")

        zed_qos = QoSProfile(depth=10, reliability=QoSReliabilityPolicy.RELIABLE)

        # tf2 transformation buffer
        self.buf = Buffer()
        self.listener = TransformListener(self.buf, self)

        # subscribe to the ZED object detection topic
        self.detection_sub = self.create_subscription(
            ObjectsStamped,
            "/zed/zed_node/obj_det/objects",
            self.detection_callback,
            zed_qos,
        )

    def detection_callback(self, msg: ObjectsStamped):
        rock_pick_object: Object
        header = msg.header

        # gets all items with the label "Rock Pick"
        rock_pick_objects = list([o for o in msg.objects if o.label == "rockpick"])

        if len(rock_pick_objects) < 1:
            self.get_logger().info("No rock pick detected")
            return

        elif len(rock_pick_objects) > 1:
            self.get_logger().warning(
                "Detecting more than one rock pick, using the most confident detection"
            )
            rock_pick_object = max(
                rock_pick_objects,
                key=lambda rock_pick_object: rock_pick_object.confidence,
            )
        else:
            rock_pick_object = rock_pick_objects[0]

        self.get_logger().info(
            f"Detecting Rock Pick. Confidence level: {rock_pick_object.confidence}"
        )

        rp_point = PointStamped()
        rp_point.header = header
        rp_point.point.x, rp_point.point.y, rp_point.point.z = rock_pick_object.position

        # gives you the coords of the rock pick in relation to the end effector.
        try:
            rp_tf = self.buf.transform(
                rp_point, "EndEffector", timeout=Duration(seconds=0.5)
            )
            x, y, z = rp_tf.point.x, rp_tf.point.y, rp_tf.point.z
            self.get_logger().info(
                f"Transformation complete, the point in EEF frame is at {x}, {y}, {z}",
                throttle_duration_sec=0.001,
            )
        except Exception as e:
            self.get_logger().error(
                f"Transformation error from camera rockpick coords to EEF: \n {e}",
                throttle_duration_sec=0.001,
            )

        # use 'base_link' for object in relation to the base, better for testing

        # Make the service call from here, for now, logging


def main(args=None):
    rclpy.init(args=args)
    node = ZEDRockPickDetector()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
