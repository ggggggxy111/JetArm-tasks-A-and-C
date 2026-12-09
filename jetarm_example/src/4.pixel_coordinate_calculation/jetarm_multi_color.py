#!/usr/bin/env python3
# coding: utf-8
"""Detect red, blue and green blocks in one ROS1 camera frame.

Uses the calibrated LAB ranges in Simple_library/color_detection_base.py.
This node only reads images; it never commands the arm.
"""

import json
import os
import sys
import threading

import cv2
import numpy as np
import rospy
from sensor_msgs.msg import Image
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


def image_to_bgr(msg):
    """Decode common ROS color-image encodings without cv_bridge."""
    channels = {"rgb8": 3, "bgr8": 3, "rgba8": 4, "bgra8": 4, "mono8": 1}
    encoding = msg.encoding.lower()
    if encoding not in channels:
        raise ValueError("Unsupported image encoding: {}".format(msg.encoding))
    count = channels[encoding]
    if msg.width <= 0 or msg.height <= 0 or msg.step < msg.width * count:
        raise ValueError("Invalid image dimensions or row stride")
    raw = np.frombuffer(msg.data, dtype=np.uint8)
    required = msg.step * msg.height
    if raw.size < required:
        raise ValueError("Image data shorter than height * step")
    pixels = raw[:required].reshape(msg.height, msg.step)
    pixels = pixels[:, :msg.width * count].reshape(msg.height, msg.width, count)
    if encoding == "rgb8":
        return cv2.cvtColor(pixels, cv2.COLOR_RGB2BGR)
    if encoding == "rgba8":
        return cv2.cvtColor(pixels, cv2.COLOR_RGBA2BGR)
    if encoding == "bgra8":
        return cv2.cvtColor(pixels, cv2.COLOR_BGRA2BGR)
    if encoding == "mono8":
        return cv2.cvtColor(pixels, cv2.COLOR_GRAY2BGR)
    return pixels.copy()


def bgr_to_image(bgr, header):
    result = Image()
    result.header = header
    result.height, result.width = bgr.shape[:2]
    result.encoding = "bgr8"
    result.is_bigendian = 0
    result.step = result.width * 3
    result.data = np.ascontiguousarray(bgr).tobytes()
    return result


class MultiColorDetector:
    def __init__(self):
        self.detector = color_detection_base.color_detection()
        self.min_area = float(rospy.get_param("~min_area", 500))
        self.show = bool(rospy.get_param("~show", True))
        self.topic = rospy.get_param("~source_image_topic", "/usb_cam/image_rect_color")
        self.lock = threading.Lock()
        self.latest = None
        self.image_pub = rospy.Publisher("~annotated", Image, queue_size=1)
        self.objects_pub = rospy.Publisher("~objects_json", String, queue_size=1)
        self.sub = rospy.Subscriber(
            self.topic, Image, self.on_image, queue_size=1, buff_size=2 ** 24
        )
        rospy.loginfo("Multi-color RGB topic: %s", self.topic)
        rospy.loginfo("LAB thresholds from: %s", color_detection_base.__file__)
        rospy.loginfo("LAB thresholds: %s", self.detector.color_threshold)

    def on_image(self, msg):
        with self.lock:
            self.latest = msg

    def process(self, msg):
        try:
            bgr = image_to_bgr(msg)
        except ValueError as exc:
            rospy.logwarn_throttle(5, "Cannot decode camera image: %s", exc)
            return

        annotated = bgr.copy()
        mask_view = bgr * 0
        objects = []
        for color in COLORS:
            if color not in self.detector.color_threshold:
                rospy.logwarn_throttle(5, "No LAB threshold for %s", color)
                continue
            mask = self.detector.color_detection(color, bgr)
            mask_view[mask > 0] = DRAW_BGR[color]
            contours_result = cv2.findContours(
                mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE
            )
            contours = contours_result[-2]
            for contour in contours:
                area = cv2.contourArea(contour)
                if area < self.min_area:
                    continue
                moments = cv2.moments(contour)
                if moments["m00"] == 0:
                    continue
                u = int(round(moments["m10"] / moments["m00"]))
                v = int(round(moments["m01"] / moments["m00"]))
                x, y, w, h = cv2.boundingRect(contour)
                objects.append({"color": color, "center_px": [u, v],
                                "area_px": round(area, 1)})
                draw_color = DRAW_BGR[color]
                cv2.rectangle(annotated, (x, y), (x + w, y + h), draw_color, 2)
                cv2.circle(annotated, (u, v), 5, draw_color, -1)
                cv2.putText(
                    annotated, "{} ({}, {})".format(color, u, v),
                    (x, max(18, y - 8)), cv2.FONT_HERSHEY_SIMPLEX,
                    0.55, draw_color, 2, cv2.LINE_AA
                )

        result = bgr_to_image(annotated, msg.header)
        self.image_pub.publish(result)
        self.objects_pub.publish(String(data=json.dumps({"objects": objects})))
        if objects:
            rospy.loginfo_throttle(1, "Detected: %s", json.dumps(objects))
        if self.show:
            cv2.imshow("RGB multi-color", annotated)
            cv2.imshow("color_detection", mask_view)
            cv2.waitKey(1)

    def run(self):
        rate = rospy.Rate(10)
        while not rospy.is_shutdown():
            with self.lock:
                msg = self.latest
                self.latest = None
            if msg is not None:
                self.process(msg)
            rate.sleep()
        if self.show:
            cv2.destroyAllWindows()


if __name__ == "__main__":
    rospy.init_node("jetarm_multi_color")
    MultiColorDetector().run()
