#!/usr/bin/env python3
"""ROS1 red/blue/yellow detection with optional aligned depth coordinates."""

import json

import cv2
import message_filters
import numpy as np
import rospy
from cv_bridge import CvBridge, CvBridgeError
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String


HSV = {
    "red": (((0, 90, 65), (10, 255, 255)), ((170, 90, 65), (179, 255, 255))),
    "blue": (((95, 80, 60), (130, 255, 255)),),
    "yellow": (((18, 85, 75), (38, 255, 255)),),
}
DRAW = {"red": (0, 0, 255), "blue": (255, 0, 0), "yellow": (0, 255, 255)}


class Detector:
    def __init__(self):
        self.bridge = CvBridge()
        self.info = None
        self.min_area = float(rospy.get_param("~min_area", 500))
        self.depth_aligned = bool(rospy.get_param("~depth_aligned", False))
        self.rgb_only = bool(rospy.get_param("~rgb_only", False))
        self.show = bool(rospy.get_param("~show", False))
        rgb_topic = rospy.get_param("~rgb_topic", "/rgbd_cam/color/image_raw")
        depth_topic = rospy.get_param("~depth_topic", "/rgbd_cam/depth/image_raw")
        info_topic = rospy.get_param("~info_topic", "/rgbd_cam/color/camera_info")

        self.image_pub = rospy.Publisher("/task_c/annotated", Image, queue_size=1)
        self.objects_pub = rospy.Publisher("/task_c/objects_json", String, queue_size=1)
        rospy.Subscriber(info_topic, CameraInfo, self.info_callback, queue_size=1)
        if self.rgb_only:
            rospy.Subscriber(rgb_topic, Image, self.rgb_callback, queue_size=1)
        else:
            rgb_sub = message_filters.Subscriber(rgb_topic, Image)
            depth_sub = message_filters.Subscriber(depth_topic, Image)
            self.sync = message_filters.ApproximateTimeSynchronizer(
                [rgb_sub, depth_sub], queue_size=10, slop=0.10
            )
            self.sync.registerCallback(self.callback)
        rospy.loginfo("Task C RGB=%s depth=%s info=%s", rgb_topic, depth_topic, info_topic)
        if not self.depth_aligned:
            rospy.logwarn("Depth alignment unconfirmed: 3D coordinates disabled. Use _depth_aligned:=true only after checking RGB/depth registration.")

    def info_callback(self, msg):
        self.info = msg

    def rgb_callback(self, msg):
        self.callback(msg, None)

    def depth_meters(self, depth, encoding, u, v, contour_mask):
        h, w = depth.shape
        radius = 5
        x0, x1 = max(0, u - radius), min(w, u + radius + 1)
        y0, y1 = max(0, v - radius), min(h, v + radius + 1)
        patch = depth[y0:y1, x0:x1]
        mask = contour_mask[y0:y1, x0:x1] > 0
        values = patch[mask]
        values = values[np.isfinite(values) & (values > 0)]
        if values.size == 0:
            return None
        z = float(np.median(values))
        if encoding in ("16UC1", "mono16"):
            z /= 1000.0
        elif encoding != "32FC1":
            rospy.logwarn_throttle(5, "Unsupported depth encoding: %s", encoding)
            return None
        return z if 0.05 < z < 5.0 else None

    def callback(self, rgb_msg, depth_msg):
        try:
            bgr = self.bridge.imgmsg_to_cv2(rgb_msg, desired_encoding="bgr8")
            depth = self.bridge.imgmsg_to_cv2(depth_msg, desired_encoding="passthrough") if depth_msg is not None else None
        except CvBridgeError as exc:
            rospy.logwarn_throttle(5, "Image conversion failed: %s", exc)
            return
        if depth is not None and depth.ndim != 2:
            rospy.logwarn_throttle(5, "Depth image must have one channel")
            return

        h, w = bgr.shape[:2]
        info = self.info
        geometry_ok = (
            self.depth_aligned
            and depth is not None
            and depth.shape == (h, w)
            and info is not None
            and info.width == w
            and info.height == h
            and info.K[0] > 0
            and info.K[4] > 0
        )
        if self.depth_aligned and not geometry_ok:
            rospy.logwarn_throttle(5, "RGB/depth/info dimensions or intrinsics do not match; XYZ unavailable")

        hsv = cv2.cvtColor(cv2.GaussianBlur(bgr, (5, 5), 0), cv2.COLOR_BGR2HSV)
        kernel = np.ones((5, 5), dtype=np.uint8)
        annotated = bgr.copy()
        objects = []
        for color, ranges in HSV.items():
            mask = np.zeros((h, w), dtype=np.uint8)
            for low, high in ranges:
                mask |= cv2.inRange(hsv, np.array(low, np.uint8), np.array(high, np.uint8))
            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
            mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
            found = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            contours = found[-2]
            for contour in contours:
                area = cv2.contourArea(contour)
                if area < self.min_area:
                    continue
                moments = cv2.moments(contour)
                if moments["m00"] == 0:
                    continue
                u = int(moments["m10"] / moments["m00"])
                v = int(moments["m01"] / moments["m00"])
                x, y, bw, bh = cv2.boundingRect(contour)
                obj = {"color": color, "center_px": [u, v], "bbox_px": [x, y, bw, bh], "area_px": round(area, 1), "camera_xyz_m": None}
                if geometry_ok:
                    contour_mask = np.zeros((h, w), dtype=np.uint8)
                    cv2.drawContours(contour_mask, [contour], -1, 255, -1)
                    z = self.depth_meters(depth, depth_msg.encoding, u, v, contour_mask)
                    if z is not None:
                        obj["camera_xyz_m"] = [
                            round((u - info.K[2]) * z / info.K[0], 4),
                            round((v - info.K[5]) * z / info.K[4], 4),
                            round(z, 4),
                        ]
                objects.append(obj)
                cv2.rectangle(annotated, (x, y), (x + bw, y + bh), DRAW[color], 2)
                cv2.circle(annotated, (u, v), 4, DRAW[color], -1)
                label = "{} ({},{})".format(color, u, v)
                if obj["camera_xyz_m"] is not None:
                    label += " Z={:.2f}m".format(obj["camera_xyz_m"][2])
                cv2.putText(annotated, label, (x, max(20, y - 8)), cv2.FONT_HERSHEY_SIMPLEX, 0.55, DRAW[color], 2)

        out = self.bridge.cv2_to_imgmsg(annotated, encoding="bgr8")
        out.header = rgb_msg.header
        self.image_pub.publish(out)
        self.objects_pub.publish(String(data=json.dumps({"frame_id": rgb_msg.header.frame_id, "objects": objects})))
        rospy.loginfo_throttle(1, "Detected %s", json.dumps(objects))
        if self.show:
            cv2.imshow("JetArm Task C", annotated)
            cv2.waitKey(1)


if __name__ == "__main__":
    rospy.init_node("jetarm_task_c_detect")
    Detector()
    rospy.spin()
