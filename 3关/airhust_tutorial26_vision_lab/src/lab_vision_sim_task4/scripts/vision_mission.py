#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""MAVROS mission node for the five visual simulation tasks.

The node keeps a local position setpoint stream at 20 Hz, moves the vehicle
to each target, waits for a usable downward-camera frame, runs the selected
recognizer, prints the result, and lands above the final target.
"""

from __future__ import print_function

import math
import os
import re
import threading

import cv2
import numpy as np
import rospy
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import CommandBool, PositionTarget, SetMode, State
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Image


POSITION_YAW_MASK = 8 + 16 + 32 + 64 + 128 + 256 + 512 + 2048


class VisionMission(object):
    def __init__(self):
        self.task = int(rospy.get_param("~task", 1))
        self.takeoff_altitude = float(rospy.get_param("~takeoff_altitude", 1.5))
        self.position_tolerance = float(rospy.get_param("~position_tolerance", 0.18))
        self.recognition_timeout = float(rospy.get_param("~recognition_timeout", 12.0))
        self.camera_topic = str(rospy.get_param("~camera_topic", "/usb_cam/image_raw"))
        self.model_path = str(
            rospy.get_param(
                "~logo_model",
                os.path.join(os.path.dirname(__file__), "..", "models", "airhust_logo.pt"),
            )
        )

        self.bridge = CvBridge()
        self.frame_lock = threading.Lock()
        self.latest_frame = None
        self.latest_frame_time = None
        self.current_state = None
        self.local_position = None
        self.target = (0.0, 0.0, 0.1, 0.0)
        self.target_lock = threading.Lock()
        self.stop_event = threading.Event()

        self.state_sub = rospy.Subscriber("mavros/state", State, self.state_cb, queue_size=10)
        self.position_sub = rospy.Subscriber(
            "/mavros/local_position/odom", Odometry, self.position_cb, queue_size=10
        )
        self.image_sub = rospy.Subscriber(
            self.camera_topic, Image, self.image_cb, queue_size=1, buff_size=2**24
        )
        self.setpoint_pub = rospy.Publisher(
            "/mavros/setpoint_raw/local", PositionTarget, queue_size=20
        )
        self.arming_client = rospy.ServiceProxy("mavros/cmd/arming", CommandBool)
        self.mode_client = rospy.ServiceProxy("mavros/set_mode", SetMode)

        self.stream_thread = threading.Thread(
            target=self.stream_setpoints,
            name="vision_setpoint_stream",
        )
        self.stream_thread.daemon = True

    def state_cb(self, msg):
        self.current_state = msg

    def position_cb(self, msg):
        self.local_position = msg

    def image_cb(self, msg):
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except Exception as exc:
            rospy.logwarn_throttle(2.0, "Image conversion failed: %s", exc)
            return
        with self.frame_lock:
            self.latest_frame = frame
            self.latest_frame_time = rospy.Time.now()

    def build_setpoint(self, x, y, z, yaw):
        raw = PositionTarget()
        raw.header.stamp = rospy.Time.now()
        raw.coordinate_frame = PositionTarget.FRAME_LOCAL_NED
        raw.type_mask = POSITION_YAW_MASK
        raw.position.x = float(x)
        raw.position.y = float(y)
        raw.position.z = float(z)
        raw.yaw = float(yaw)
        return raw

    def stream_setpoints(self):
        rate = rospy.Rate(20)
        while not rospy.is_shutdown() and not self.stop_event.is_set():
            with self.target_lock:
                x, y, z, yaw = self.target
            self.setpoint_pub.publish(self.build_setpoint(x, y, z, yaw))
            rate.sleep()

    def set_target(self, x, y, z, yaw=0.0):
        with self.target_lock:
            self.target = (float(x), float(y), float(z), float(yaw))

    def wait_for_connection(self, timeout=30.0):
        deadline = rospy.Time.now() + rospy.Duration(timeout)
        while not rospy.is_shutdown() and rospy.Time.now() < deadline:
            if self.current_state is not None and self.current_state.connected:
                return True
            rospy.sleep(0.2)
        return False

    def wait_for_position(self, timeout=15.0):
        deadline = rospy.Time.now() + rospy.Duration(timeout)
        while not rospy.is_shutdown() and rospy.Time.now() < deadline:
            if self.local_position is not None:
                return True
            rospy.sleep(0.1)
        return False

    def wait_for_camera(self, timeout=20.0):
        deadline = rospy.Time.now() + rospy.Duration(timeout)
        while not rospy.is_shutdown() and rospy.Time.now() < deadline:
            with self.frame_lock:
                if self.latest_frame is not None:
                    return True
            rospy.sleep(0.1)
        return False

    def enable_offboard(self, timeout=25.0):
        offboard = SetMode()
        offboard.request.custom_mode = "OFFBOARD"
        arm = CommandBool()
        arm.request.value = True
        deadline = rospy.Time.now() + rospy.Duration(timeout)
        last_request = rospy.Time(0)

        while not rospy.is_shutdown() and rospy.Time.now() < deadline:
            if rospy.Time.now() - last_request > rospy.Duration(2.0):
                if self.current_state is None or self.current_state.mode != "OFFBOARD":
                    try:
                        self.mode_client.call(offboard)
                        if offboard.response.mode_sent:
                            rospy.loginfo("OFFBOARD requested")
                    except rospy.ServiceException as exc:
                        rospy.logwarn_throttle(2.0, "Set mode failed: %s", exc)
                elif not self.current_state.armed:
                    try:
                        self.arming_client.call(arm)
                        if arm.response.success:
                            rospy.loginfo("Vehicle armed")
                    except rospy.ServiceException as exc:
                        rospy.logwarn_throttle(2.0, "Arming failed: %s", exc)
                last_request = rospy.Time.now()

            if (
                self.current_state is not None
                and self.current_state.mode == "OFFBOARD"
                and self.current_state.armed
            ):
                return True
            rospy.sleep(0.1)
        return False

    def current_xyz(self):
        if self.local_position is None:
            return None
        pose = self.local_position.pose.pose.position
        return pose.x, pose.y, pose.z

    def goto(self, x, y, z, timeout=30.0, tolerance=None):
        tolerance = self.position_tolerance if tolerance is None else tolerance
        self.set_target(x, y, z)
        deadline = rospy.Time.now() + rospy.Duration(timeout)
        while not rospy.is_shutdown() and rospy.Time.now() < deadline:
            current = self.current_xyz()
            if current is not None:
                error = math.sqrt(
                    (current[0] - x) ** 2
                    + (current[1] - y) ** 2
                    + (current[2] - z) ** 2
                )
                if error < tolerance:
                    rospy.loginfo(
                        "Reached target (%.2f, %.2f, %.2f), error %.3f m",
                        x,
                        y,
                        z,
                        error,
                    )
                    return True
            rospy.sleep(0.1)
        rospy.logwarn("Timed out moving to (%.2f, %.2f, %.2f)", x, y, z)
        return False

    def hold(self, seconds, x=None, y=None, z=None):
        if x is None:
            current = self.current_xyz()
            if current is None:
                return
            x, y, z = current
        self.set_target(x, y, z)
        rospy.sleep(seconds)

    def land(self, x, y):
        rospy.loginfo("Landing over (%.2f, %.2f)", x, y)
        self.goto(x, y, 0.45, timeout=12.0, tolerance=0.25)
        land_mode = SetMode()
        land_mode.request.custom_mode = "AUTO.LAND"
        try:
            self.mode_client.call(land_mode)
        except rospy.ServiceException as exc:
            rospy.logwarn("Landing mode request failed: %s", exc)

        deadline = rospy.Time.now() + rospy.Duration(30.0)
        while not rospy.is_shutdown() and rospy.Time.now() < deadline:
            current = self.current_xyz()
            if current is not None and current[2] < 0.12:
                break
            rospy.sleep(0.2)

        try:
            arm = CommandBool()
            arm.request.value = False
            self.arming_client.call(arm)
        except rospy.ServiceException:
            pass

    def fresh_frame(self):
        with self.frame_lock:
            if self.latest_frame is None:
                return None
            return self.latest_frame.copy()

    def wait_for_result(self, detector, attempts=120):
        for _ in range(attempts):
            if rospy.is_shutdown():
                return None
            frame = self.fresh_frame()
            if frame is not None:
                result = detector(frame)
                if result is not None:
                    return result
            rospy.sleep(0.1)
        return None

    def run_color_mission(self):
        targets = [
            ("red", 1.0, -1.0),
            ("green", 1.0, 0.0),
            ("blue", 1.0, 1.0),
        ]
        for expected, x, y in targets:
            self.goto(x, y, self.takeoff_altitude, timeout=25.0)
            self.hold(0.8, x, y, self.takeoff_altitude)
            result = self.wait_for_result(
                lambda frame, e=expected: self.color_result(frame, e),
                attempts=int(self.recognition_timeout * 10),
            )
            if result is None:
                rospy.logwarn("No reliable color result at %s target", expected)
            else:
                rospy.loginfo("[TASK1] %s target: %s", expected, result)
        self.land(1.0, 1.0)

    def run_single_target_mission(self):
        self.goto(1.0, 0.0, self.takeoff_altitude, timeout=25.0)
        self.hold(0.8, 1.0, 0.0, self.takeoff_altitude)

        if self.task == 2:
            detector = self.task2_qr
        elif self.task == 3:
            detector = self.task3_tag
        elif self.task == 4:
            detector = self.task4_ocr
        elif self.task == 5:
            detector = self.task5_logo
        else:
            raise ValueError("task must be between 1 and 5")

        result = self.wait_for_result(
            detector,
            attempts=int(self.recognition_timeout * 10),
        )
        if result is None:
            rospy.logwarn("[TASK%d] no recognition result before timeout", self.task)
        else:
            rospy.loginfo("[TASK%d] %s", self.task, result)
        self.land(1.0, 0.0)

    def color_result(self, frame, expected):
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        ranges = {
            "red": [
                ((0, 110, 80), (12, 255, 255)),
                ((168, 110, 80), (180, 255, 255)),
            ],
            "green": [((35, 100, 70), (90, 255, 255))],
            "blue": [((90, 100, 70), (140, 255, 255))],
        }
        counts = {}
        for name, bounds in ranges.items():
            mask = np.zeros(hsv.shape[:2], dtype=np.uint8)
            for lower, upper in bounds:
                mask = cv2.bitwise_or(
                    mask,
                    cv2.inRange(hsv, np.array(lower), np.array(upper)),
                )
            counts[name] = int(cv2.countNonZero(mask))

        winner = max(counts, key=counts.get)
        minimum_pixels = max(200, int(frame.shape[0] * frame.shape[1] * 0.01))
        if counts[winner] < minimum_pixels:
            return None
        if expected and winner != expected:
            rospy.logwarn("Expected %s but camera estimates %s: %s", expected, winner, counts)
            return None
        return "%s (pixels: %d)" % (winner, counts[winner])

    def task2_qr(self, frame):
        detector = cv2.QRCodeDetector()
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        ok, texts, points, _ = detector.detectAndDecodeMulti(gray)
        if ok and points is not None:
            decoded = [text for text in texts if text]
            if decoded:
                return "QR text=%s" % decoded[0]
        text, points, _ = detector.detectAndDecode(gray)
        if text:
            return "QR text=%s" % text
        return None

    def task3_tag(self, frame):
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36H11)
        if hasattr(cv2.aruco, "ArucoDetector"):
            detector = cv2.aruco.ArucoDetector(
                dictionary, cv2.aruco.DetectorParameters()
            )
            _, ids, _ = detector.detectMarkers(gray)
        else:
            _, ids, _ = cv2.aruco.detectMarkers(gray, dictionary)
        if ids is None or len(ids) == 0:
            return None
        return "AprilTag 36h11 id=%s" % int(ids.flatten()[0])

    def task4_ocr(self, frame):
        try:
            import pytesseract
        except ImportError:
            rospy.logerr("pytesseract is not installed")
            return None

        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        candidates = []
        for rotation in (None, cv2.ROTATE_90_CLOCKWISE, cv2.ROTATE_180, cv2.ROTATE_90_COUNTERCLOCKWISE):
            image = gray if rotation is None else cv2.rotate(gray, rotation)
            image = cv2.resize(image, None, fx=2.0, fy=2.0, interpolation=cv2.INTER_CUBIC)
            image = cv2.GaussianBlur(image, (3, 3), 0)
            _, image = cv2.threshold(
                image, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU
            )
            for psm in (7, 6, 8):
                try:
                    text = pytesseract.image_to_string(
                        image, lang="eng", config="--psm %d" % psm
                    )
                except Exception as exc:
                    rospy.logwarn_throttle(2.0, "OCR failed: %s", exc)
                    continue
                text = re.sub(r"[^A-Za-z0-9]", "", text).upper()
                if text:
                    candidates.append(text)
        if not candidates:
            return None
        best = max(candidates, key=lambda text: (text.count("AIRHUST"), len(text)))
        return "OCR text=%s" % best

    def task5_logo(self, frame):
        if os.path.exists(self.model_path):
            try:
                from ultralytics import YOLO

                model = getattr(self, "_logo_model", None)
                if model is None:
                    model = YOLO(self.model_path)
                    self._logo_model = model
                results = model.predict(source=frame, conf=0.25, iou=0.45, verbose=False)
                if results and results[0].boxes is not None and len(results[0].boxes) > 0:
                    confidence = float(results[0].boxes.conf[0].item())
                    return "YOLO AirHust logo confidence=%.2f" % confidence
            except Exception as exc:
                rospy.logwarn_throttle(5.0, "YOLO logo inference failed: %s", exc)

        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        orange = cv2.inRange(hsv, np.array((5, 120, 100)), np.array((25, 255, 255)))
        kernel = np.ones((5, 5), np.uint8)
        orange = cv2.morphologyEx(orange, cv2.MORPH_OPEN, kernel)
        contours, _ = cv2.findContours(
            orange, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE
        )
        if not contours:
            return None
        area = max(cv2.contourArea(contour) for contour in contours)
        ratio = area / float(frame.shape[0] * frame.shape[1])
        if ratio < 0.015:
            return None
        return "AirHust logo detected (orange-shape fallback, area=%.3f)" % ratio

    def run(self):
        rospy.loginfo("Starting visual task %d", self.task)
        if not self.wait_for_connection():
            rospy.logerr("MAVROS did not connect")
            return False
        if not self.wait_for_position():
            rospy.logerr("No local-position feedback")
            return False
        if not self.wait_for_camera():
            rospy.logerr("No image received on %s", self.camera_topic)
            return False

        self.stream_thread.start()
        self.set_target(0.0, 0.0, 0.1)
        if not self.enable_offboard():
            rospy.logerr("Could not enter OFFBOARD and arm")
            return False

        self.goto(0.0, 0.0, self.takeoff_altitude, timeout=25.0)
        if self.task == 1:
            self.run_color_mission()
        else:
            self.run_single_target_mission()

        self.stop_event.set()
        self.stream_thread.join(timeout=1.0)
        rospy.loginfo("Visual task %d complete", self.task)
        return True


def main():
    rospy.init_node("vision_mission")
    mission = VisionMission()
    try:
        ok = mission.run()
    finally:
        mission.stop_event.set()
    if not ok:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
