#!/usr/bin/env python3
# coding: utf-8
"""ROS1 JetArm: locate red, blue and green blocks in camera 3D coordinates.

Uses JetArm's calibrated LAB thresholds. Moves the arm once to the recorded
camera-down pose at startup. Coordinates are in the depth camera optical frame,
in metres.
"""

import json
import os
import sys
import threading

import cv2
import message_filters
import numpy as np
import rospy
from hiwonder_interfaces.msg import MultiRawIdPosDur
from jetarm_sdk import bus_servo_control
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String


HERE = os.path.dirname(os.path.abspath(__file__))
LIBRARY = os.path.abspath(os.path.join(HERE, "..", "Simple_library"))
sys.path.insert(0, LIBRARY)
try:
    import color_detection_base
except ImportError as exc:
    raise ImportError("Cannot import {}: {}".format(
        os.path.join(LIBRARY, "color_detection_base.py"), exc))

COLORS = ("red", "blue", "green")
DRAW_BGR = {"red": (0, 0, 255), "blue": (255, 0, 0), "green": (0, 255, 0)}
# Camera-down initial pose recorded and tested by the user on this JetArm.
INITIAL_POSE = ((1, 500), (2, 500), (3, 150), (4, 150), (5, 500), (10, 0))


def image_to_bgr(msg):
    """Decode a ROS color Image without the Python-2-only cv_bridge build."""
    channels = {"rgb8": 3, "bgr8": 3, "rgba8": 4, "bgra8": 4}
    encoding = msg.encoding.lower()
    if encoding not in channels:
        raise ValueError("Unsupported color encoding: {}".format(msg.encoding))
    count = channels[encoding]
    if msg.width <= 0 or msg.height <= 0 or msg.step < msg.width * count:
        raise ValueError("Invalid color image dimensions or stride")
    raw = np.frombuffer(msg.data, dtype=np.uint8)
    required = msg.step * msg.height
    if raw.size < required:
        raise ValueError("Color image data is too short")
    pixels = raw[:required].reshape(msg.height, msg.step)
    pixels = pixels[:, :msg.width * count].reshape(msg.height, msg.width, count)
    if encoding == "rgb8":
        return cv2.cvtColor(pixels, cv2.COLOR_RGB2BGR)
    if encoding == "rgba8":
        return cv2.cvtColor(pixels, cv2.COLOR_RGBA2BGR)
    if encoding == "bgra8":
        return cv2.cvtColor(pixels, cv2.COLOR_BGRA2BGR)
    return pixels.copy()


def image_to_depth_m(msg):
    """Decode 16UC1 millimetres or 32FC1 metres, honoring row padding."""
    encoding = msg.encoding.lower()
    if encoding not in ("16uc1", "mono16", "32fc1"):
        raise ValueError("Unsupported depth encoding: {}".format(msg.encoding))
    item_size = 4 if encoding == "32fc1" else 2
    if msg.width <= 0 or msg.height <= 0 or msg.step < msg.width * item_size:
        raise ValueError("Invalid depth image dimensions or stride")
    if msg.step % item_size:
        raise ValueError("Depth row stride is not sample-aligned")
    raw = np.frombuffer(msg.data, dtype=np.uint8)
    required = msg.step * msg.height
    if raw.size < required:
        raise ValueError("Depth image data is too short")
    dtype = (">f4" if msg.is_bigendian else "<f4") if item_size == 4 else (
        ">u2" if msg.is_bigendian else "<u2")
    values = np.ndarray((msg.height, msg.width), dtype=np.dtype(dtype),
                        buffer=raw, strides=(msg.step, item_size))
    depth_m = values.astype(np.float32)
    if item_size == 2:
        depth_m *= 0.001
    return depth_m


def align_color_to_depth(bgr, depth_shape):
    """Apply the RGB vertical crop used by JetArm's official Gemini example."""
    depth_h, depth_w = depth_shape
    color_h, color_w = bgr.shape[:2]
    if color_w != depth_w or color_h < depth_h:
        raise ValueError("RGB {}x{} and depth {}x{} need camera alignment".format(
            color_w, color_h, depth_w, depth_h))
    crop_top = (color_h - depth_h) // 2
    if color_h - depth_h not in (0, 80):
        raise ValueError("Unexpected RGB/depth height difference: {}".format(
            color_h - depth_h))
    return bgr[crop_top:crop_top + depth_h, :], crop_top


def median_object_depth(depth_m, contour, center, min_m, max_m):
    """Use valid depth near the contour center, avoiding its outer edge."""
    u, v = center
    h, w = depth_m.shape
    radius = 7
    x0, x1 = max(0, u - radius), min(w, u + radius + 1)
    y0, y1 = max(0, v - radius), min(h, v + radius + 1)
    if x0 >= x1 or y0 >= y1:
        return None
    interior = np.zeros((h, w), dtype=np.uint8)
    cv2.drawContours(interior, [contour], -1, 255, -1)
    interior = cv2.erode(interior, np.ones((3, 3), np.uint8), iterations=1)
    patch = depth_m[y0:y1, x0:x1]
    valid = (interior[y0:y1, x0:x1] > 0) & np.isfinite(patch)
    valid &= (patch >= min_m) & (patch <= max_m)
    values = patch[valid]
    return float(np.median(values)) if values.size >= 3 else None


def camera_xyz(u, v, z, info):
    fx, fy, cx, cy = info.K[0], info.K[4], info.K[2], info.K[5]
    if fx <= 0 or fy <= 0:
        raise ValueError("Invalid camera intrinsics fx/fy")
    return [(u - cx) * z / fx, (v - cy) * z / fy, z]


def bgr_to_image(bgr, header):
    result = Image()
    result.header = header
    result.height, result.width = bgr.shape[:2]
    result.encoding = "bgr8"
    result.is_bigendian = 0
    result.step = result.width * 3
    result.data = np.ascontiguousarray(bgr).tobytes()
    return result


class MultiColorRgbd:
    def __init__(self):
        self.detector = color_detection_base.color_detection()
        self.move_to_initial = bool(rospy.get_param("~move_to_initial", True))
        self.initial_duration_ms = int(rospy.get_param("~initial_duration_ms", 2500))
        self.min_area = float(rospy.get_param("~min_area", 500))
        self.min_depth_m = float(rospy.get_param("~min_depth_m", 0.15))
        self.max_depth_m = float(rospy.get_param("~max_depth_m", 3.0))
        self.show = bool(rospy.get_param("~show", True))
        self.lock = threading.Lock()
        self.latest = None
        self.depth_info = None
        if self.move_to_initial:
            self.set_initial_pose()
        color_topic = rospy.get_param("~color_topic", "/rgbd_cam/color/image_raw")
        depth_topic = rospy.get_param("~depth_topic", "/rgbd_cam/depth/image_raw")
        info_topic = rospy.get_param("~depth_info_topic", "/rgbd_cam/depth/camera_info")
        self.annotated_pub = rospy.Publisher("~annotated", Image, queue_size=1)
        self.objects_pub = rospy.Publisher("~objects_json", String, queue_size=1)
        self.info_sub = rospy.Subscriber(
            info_topic, CameraInfo, self.on_info, queue_size=1)
        self.color_sub = message_filters.Subscriber(
            color_topic, Image, queue_size=1, buff_size=2 ** 24)
        self.depth_sub = message_filters.Subscriber(
            depth_topic, Image, queue_size=1, buff_size=2 ** 24)
        self.sync = message_filters.ApproximateTimeSynchronizer(
            [self.color_sub, self.depth_sub], queue_size=5, slop=0.05)
        self.sync.registerCallback(self.on_pair)
        rospy.loginfo("RGB=%s depth=%s info=%s", color_topic, depth_topic, info_topic)
        rospy.loginfo("LAB thresholds from %s: %s",
                      color_detection_base.__file__, self.detector.color_threshold)

    def set_initial_pose(self):
        if self.initial_duration_ms < 1000:
            raise ValueError("initial_duration_ms must be at least 1000")
        self.pose_pub = rospy.Publisher("/controllers/multi_id_pos_dur",
                                        MultiRawIdPosDur, queue_size=1)
        deadline = rospy.Time.now() + rospy.Duration(10)
        while not rospy.is_shutdown() and self.pose_pub.get_num_connections() == 0:
            if rospy.Time.now() >= deadline:
                rospy.logwarn("No arm controller subscriber; initial pose not sent")
                return
            rospy.sleep(0.1)
        rospy.loginfo("Moving to calibrated camera-down pose: %s", INITIAL_POSE)
        bus_servo_control.set_servos(self.pose_pub, self.initial_duration_ms,
                                     INITIAL_POSE)
        rospy.sleep(self.initial_duration_ms / 1000.0 + 0.5)

    def on_info(self, msg):
        with self.lock:
            self.depth_info = msg

    def on_pair(self, color_msg, depth_msg):
        with self.lock:
            self.latest = (color_msg, depth_msg)

    def process(self, color_msg, depth_msg, info):
        try:
            color = image_to_bgr(color_msg)
            depth = image_to_depth_m(depth_msg)
            color, crop_top = align_color_to_depth(color, depth.shape)
        except ValueError as exc:
            rospy.logwarn_throttle(5, "Cannot use RGB-D pair: %s", exc)
            return

        geometry_ok = (info is not None and info.width == depth.shape[1]
                       and info.height == depth.shape[0]
                       and info.K[0] > 0 and info.K[4] > 0)
        if not geometry_ok:
            rospy.logwarn_throttle(5, "Depth camera_info missing/mismatched; XYZ unavailable")

        annotated = color.copy()
        mask_view = np.zeros_like(color)
        objects = []
        for name in COLORS:
            if name not in self.detector.color_threshold:
                rospy.logwarn_throttle(5, "Missing LAB threshold for %s", name)
                continue
            mask = self.detector.color_detection(name, color)
            mask_view[mask > 0] = DRAW_BGR[name]
            found = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            for contour in found[-2]:
                area = cv2.contourArea(contour)
                if area < self.min_area:
                    continue
                moments = cv2.moments(contour)
                if moments["m00"] == 0:
                    continue
                u = int(round(moments["m10"] / moments["m00"]))
                v = int(round(moments["m01"] / moments["m00"]))
                x, y, w, h = cv2.boundingRect(contour)
                z = median_object_depth(depth, contour, (u, v),
                                        self.min_depth_m, self.max_depth_m)
                xyz = camera_xyz(u, v, z, info) if z is not None and geometry_ok else None
                obj = {"color": name, "center_depth_px": [u, v],
                       "center_rgb_px": [u, v + crop_top],
                       "area_px": round(float(area), 1),
                       "camera_xyz_m": [round(a, 4) for a in xyz] if xyz else None}
                objects.append(obj)
                draw = DRAW_BGR[name]
                cv2.rectangle(annotated, (x, y), (x + w, y + h), draw, 2)
                cv2.circle(annotated, (u, v), 4, draw, -1)
                label = "{} ({},{})".format(name, u, v)
                label += " Z={:.3f}m".format(z) if xyz else " no depth"
                cv2.putText(annotated, label, (x, max(18, y - 8)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, draw, 2, cv2.LINE_AA)

        payload = {"coordinate_frame": (
            info.header.frame_id if geometry_ok and info.header.frame_id
            else depth_msg.header.frame_id),
            "units": "m", "objects": objects}
        self.annotated_pub.publish(bgr_to_image(annotated, color_msg.header))
        self.objects_pub.publish(String(data=json.dumps(payload)))
        if objects:
            rospy.loginfo_throttle(1, "RGB-D targets: %s", json.dumps(payload))
        if self.show:
            cv2.imshow("JetArm RGB-D targets", annotated)
            cv2.imshow("JetArm color masks", mask_view)
            cv2.waitKey(1)

    def run(self):
        rate = rospy.Rate(10)
        while not rospy.is_shutdown():
            with self.lock:
                pair, info = self.latest, self.depth_info
                self.latest = None
            if pair is not None:
                self.process(pair[0], pair[1], info)
            rate.sleep()
        if self.show:
            cv2.destroyAllWindows()


if __name__ == "__main__":
    rospy.init_node("jetarm_multi_color_rgbd")
    MultiColorRgbd().run()
