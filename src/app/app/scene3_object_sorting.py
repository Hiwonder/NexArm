#!/usr/bin/env python3
# coding: utf-8

import copy
import math
import os
import queue
import threading
import time

import cv2
import numpy as np
import rclpy
import yaml
from cv_bridge import CvBridge
from dt_apriltags import Detector
from interfaces.srv import SetStringBool
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from ros_robot_controller_msgs.msg import ArmCoords
from sensor_msgs.msg import CameraInfo, Image
from std_srvs.srv import SetBool, Trigger

from app import calibrated_pose, scene_play_registry
from app.common import Heart
from app.play_pose import get_use_scene_pose
from app.utils import (
    calculate_grasp_yaw,
    distortion_inverse_map,
    image_process,
    pick_and_place,
    position_change_detect,
    utils,
)
from sdk import common


SCENE_ID = scene_play_registry.SCENE3_ID
COLOR_TARGET_LABELS = ("yellow", "red", "green", "blue")
TAG_TARGET_LABELS = ("tag1", "tag2", "tag3")
TARGET_LABELS = COLOR_TARGET_LABELS + TAG_TARGET_LABELS
COLOR_CLAW_GRAB_ANGLE = 0.0
COLOR_OBJECT_HEIGHT_M = 0.03
TAG_OBJECT_HEIGHT_M = 0.04
DEFAULT_HOME_POSE = {
    "x": 110.0,
    "y": 0.0,
    "z": 220.0,
    "pitch": -90.0,
    "roll": 0.0,
    "claw": 0.0,
    "time_ms": 2000,
}


class Scene3ObjectSortingNode(Node):
    def __init__(self, name):
        super().__init__(
            name,
            allow_undeclared_parameters=True,
            automatically_declare_parameters_from_overrides=True,
        )

        self.bridge = CvBridge()
        self.image_queue = queue.Queue(maxsize=2)
        self.image_process = image_process.GetObjectSurface()
        self.at_detector = Detector(
            searchpath=["apriltags"],
            families="tag36h11",
            nthreads=4,
            quad_decimate=1.0,
            quad_sigma=0.0,
            refine_edges=1,
            decode_sharpening=0.25,
            debug=0,
        )

        self.scene_config_path = scene_play_registry.scene_config_path_for(
            SCENE_ID
        )
        self.config_path = os.path.dirname(self.scene_config_path) + os.sep
        self.transform_file = "transform.yaml"
        self.calibration_file = "calibration.yaml"
        self.lab_config_file = (
            "/home/ubuntu/ros2_ws/src/app/config/lab_config.yaml"
        )
        self.lab_config_mtime = None
        self.lab_data = {}
        self.play_config_path = self.get_string_param("play_config_path", "")
        self.start_on_init = self.get_bool_param("start", False)
        self.display = self.get_bool_param("display", False)
        self.broadcast = self.get_bool_param("broadcast", False)

        self.camera_type = os.environ.get("CAMERA_TYPE", "").lower()
        self.tag_size = 0.025
        self.min_area = 500
        self.max_area = 7000
        self.target_labels = {label: False for label in TARGET_LABELS}

        self.running = True
        self.enter = False
        self.enable_sorting = False
        self.heart = None
        self.image_sub = None
        self.camera_info_sub = None
        self.intrinsic = None
        self.distortion = None
        self.extristric = None
        self.white_area_center = None
        self.roi = np.array([], dtype=np.int32)
        self.start_get_roi = False
        self.home_pose = self._load_home_pose_from_scene()
        self.known_pose = dict(self.home_pose)
        self._reset_tracking_state()
        self._load_lab_config(force=True)

        self.arm_pub = self.create_publisher(
            ArmCoords,
            "/ros_robot_controller/arm/set_coords",
            5,
        )
        self.result_publisher = self.create_publisher(
            Image,
            "~/image_result",
            1,
        )

        callback_group = ReentrantCallbackGroup()
        self.controller_init_client = self.create_client(
            Trigger,
            "/controller_manager/init_finish",
            callback_group=callback_group,
        )
        self.kinematics_init_client = self.create_client(
            Trigger,
            "/kinematics/init_finish",
            callback_group=callback_group,
        )
        self.scene_runtime_prepare_client = self.create_client(
            Trigger,
            "/ros_robot_controller/scene_runtime/prepare",
            callback_group=callback_group,
        )

        self.create_service(Trigger, "~/enter", self.enter_srv_callback)
        self.create_service(Trigger, "~/exit", self.exit_srv_callback)
        self.create_service(
            SetBool,
            "~/enable_sorting",
            self.enable_sorting_srv_callback,
        )
        self.create_service(
            SetStringBool,
            "~/set_target",
            self.set_target_srv_callback,
        )
        self.init_timer = self.create_timer(
            0.01,
            self.init_process,
            callback_group=callback_group,
        )

    def get_string_param(self, name, default=""):
        try:
            if not self.has_parameter(name):
                self.declare_parameter(name, str(default))
            value = self.get_parameter(name).value
            return str(default if value is None else value)
        except Exception:
            return str(default)

    def get_bool_param(self, name, default=False):
        try:
            if not self.has_parameter(name):
                self.declare_parameter(name, bool(default))
            value = self.get_parameter(name).value
        except Exception:
            return bool(default)
        if isinstance(value, str):
            return value.lower() in ("1", "true", "yes", "on")
        return bool(value)

    def publish_arm(self, x, y, z, pitch, roll, claw, time_ms):
        msg = ArmCoords()
        msg.x = float(x)
        msg.y = float(y)
        msg.z = float(z)
        msg.pitch = float(pitch)
        msg.roll = float(roll)
        msg.claw = float(claw)
        msg.time_ms = int(time_ms)
        self.arm_pub.publish(msg)
        self.known_pose = {
            "x": float(x),
            "y": float(y),
            "z": float(z),
            "pitch": float(pitch),
            "roll": float(roll),
            "claw": float(claw),
        }

    def _reset_tracking_state(self):
        self.target_miss_count = 0
        self.transport_info = None
        self.start_transport = False
        self.count_move = 0
        self.count_still = 0
        self.target = None
        self.last_position = None
        self.last_object_info_list = None

    def _load_lab_config(self, force=False):
        try:
            mtime = os.path.getmtime(self.lab_config_file)
        except OSError as exc:
            self.get_logger().warning(f"Failed to read LAB config: {exc}")
            return False
        if (
            not force
            and self.lab_config_mtime is not None
            and mtime <= self.lab_config_mtime
        ):
            return False

        data = common.get_yaml_data(self.lab_config_file) or {}
        params = data.get("/**", {}).get("ros__parameters", {})
        if "color_range_list" not in params:
            self.get_logger().warning("LAB config has no color_range_list")
            return False

        self.lab_data = params
        self.lab_config_mtime = mtime
        return True

    def _load_scene3_config(self):
        try:
            data = common.get_yaml_data(self.scene_config_path) or {}
        except Exception as exc:
            self.get_logger().warning(f"Failed to read scene config: {exc}")
            data = {}

        scenes = data.get("scenes", {}) if isinstance(data, dict) else {}
        scene_cfg = (
            scenes.get(SCENE_ID, {}) if isinstance(scenes, dict) else {}
        )
        if not isinstance(scene_cfg, dict):
            scene_cfg = {}
        play_cfg = scene_play_registry.load_play_config(
            SCENE_ID,
            self.play_config_path or None,
        )
        return scene_play_registry.merge_play_into_scene(
            SCENE_ID,
            scene_cfg,
            play_cfg,
        )

    def _load_home_pose_from_scene(self):
        pose = dict(DEFAULT_HOME_POSE)
        if not get_use_scene_pose(self):
            return pose
        scene_cfg = self._load_scene3_config()
        home = scene_cfg.get("home_pose", {})
        if not isinstance(home, dict):
            return pose
        for key in ("x", "y", "z", "pitch", "roll", "claw"):
            if key in home:
                pose[key] = float(home[key])
        if "time_ms" in home:
            pose["time_ms"] = int(float(home["time_ms"]))
        return pose

    def get_node_state(self, request, response):
        response.success = True
        response.message = "ready"
        return response

    def init_process(self):
        self.init_timer.cancel()
        self.wait_for_motion_ready()
        threading.Thread(target=self.main_loop, daemon=True).start()
        threading.Thread(target=self.transport_thread, daemon=True).start()

        if self.start_on_init:
            enter_response = self.enter_srv_callback(
                Trigger.Request(),
                Trigger.Response(),
            )
            if enter_response.success:
                request = SetBool.Request()
                request.data = True
                self.enable_sorting_srv_callback(request, SetBool.Response())

        self.create_service(Trigger, "~/init_finish", self.get_node_state)
        self.get_logger().info("scene_3 object sorting init finished")

    def wait_for_motion_ready(self):
        self.get_logger().info(
            "Waiting for controller and kinematics initialization"
        )
        self.controller_init_client.wait_for_service()
        self.kinematics_init_client.wait_for_service()
        while self.running and self.arm_pub.get_subscription_count() == 0:
            time.sleep(0.05)

    def prepare_scene_runtime(self, timeout_sec=40.0):
        service_name = "/ros_robot_controller/scene_runtime/prepare"
        if not self.scene_runtime_prepare_client.wait_for_service(
            timeout_sec=2.0
        ):
            return False, f"{service_name} service unavailable"

        future = self.scene_runtime_prepare_client.call_async(
            Trigger.Request()
        )
        deadline = time.time() + float(timeout_sec)
        while rclpy.ok() and not future.done():
            if time.time() > deadline:
                return False, f"{service_name} timed out"
            time.sleep(0.02)
        try:
            result = future.result()
        except Exception as exc:
            return False, f"{service_name} failed: {exc}"
        if result is None or not bool(getattr(result, "success", False)):
            message = (
                getattr(result, "message", "no response")
                if result
                else "no response"
            )
            return False, f"{service_name} failed: {message}"
        return True, getattr(result, "message", "prepared")

    def enter_srv_callback(self, request, response):
        if self.enter:
            response.success = True
            response.message = "already started"
            return response

        self.get_logger().info("Enter scene_3 object sorting")
        active_scene = scene_play_registry.active_scene_id()
        if active_scene != SCENE_ID:
            response.success = False
            response.message = (
                f"scene_3 is required, current scene is {active_scene}"
            )
            return response
        ok, message = self.prepare_scene_runtime()
        if not ok:
            response.success = False
            response.message = message
            return response

        self._reset_tracking_state()
        while not self.image_queue.empty():
            try:
                self.image_queue.get_nowait()
            except queue.Empty:
                break

        for label in TARGET_LABELS:
            self.target_labels[label] = not self.broadcast

        self.image_sub = self.create_subscription(
            Image,
            "/depth_cam/rgb/image_raw",
            self.image_callback,
            1,
        )
        self.camera_info_sub = self.create_subscription(
            CameraInfo,
            "/depth_cam/rgb/camera_info",
            self.camera_info_callback,
            1,
        )
        self.heart = Heart(
            self,
            "~/heartbeat",
            5,
            lambda _: self.exit_srv_callback(
                Trigger.Request(),
                Trigger.Response(),
            ),
        )

        self.home_pose = self._load_home_pose_from_scene()
        home = self.home_pose
        move_ms = int(home.get("time_ms", 2000))
        self.publish_arm(
            home["x"],
            home["y"],
            home["z"],
            home["pitch"],
            home["roll"],
            home["claw"],
            move_ms,
        )
        self.start_get_roi = True
        self.enter = True

        response.success = True
        response.message = "started"
        return response

    def exit_srv_callback(self, request, response):
        if self.enter:
            self.get_logger().info("Exit scene_3 object sorting")
            if self.image_sub is not None:
                self.destroy_subscription(self.image_sub)
                self.image_sub = None
            if self.camera_info_sub is not None:
                self.destroy_subscription(self.camera_info_sub)
                self.camera_info_sub = None
            if self.heart is not None:
                self.heart.destroy()
                self.heart = None
            self.enter = False
            self.enable_sorting = False
            pick_and_place.interrupt(True)
            self._reset_tracking_state()

        response.success = True
        response.message = "stopped"
        return response

    def enable_sorting_srv_callback(self, request, response):
        self.enable_sorting = bool(request.data)
        pick_and_place.interrupt(not self.enable_sorting)
        if not self.enable_sorting:
            self._reset_tracking_state()
        state = "enabled" if self.enable_sorting else "disabled"
        self.get_logger().info(f"Scene_3 sorting {state}")
        response.success = True
        response.message = "started" if self.enable_sorting else "stopped"
        return response

    def set_target_srv_callback(self, request, response):
        label = str(request.data_str)
        if label not in self.target_labels:
            response.success = False
            response.message = f"unknown target: {label}"
            return response
        self.target_labels[label] = bool(request.data_bool)
        if not self.start_transport:
            self._reset_tracking_state()
        self.get_logger().info(
            f"Target {label} enabled={self.target_labels[label]}"
        )
        response.success = True
        response.message = "updated"
        return response

    def go_home(self, interrupt=True):
        self.home_pose = self._load_home_pose_from_scene()
        home = self.home_pose
        if interrupt:
            self.publish_arm(
                home["x"],
                home["y"],
                home["z"],
                home["pitch"],
                home["roll"],
                home["claw"],
                500,
            )
            time.sleep(0.5)
        self.publish_arm(
            home["x"],
            home["y"],
            home["z"],
            home["pitch"],
            home["roll"],
            home["claw"],
            1000,
        )
        time.sleep(1.0)

    def get_roi(self):
        transform_path = os.path.join(self.config_path, self.transform_file)
        with open(transform_path, "r", encoding="utf-8") as stream:
            config = yaml.safe_load(stream) or {}

        extristric = np.array(config["extristric"])
        corners = np.array(config["corners"]).reshape(-1, 3)
        self.white_area_center = np.array(config["white_area_pose_world"])

        while self.running and (
            self.intrinsic is None or self.distortion is None
        ):
            time.sleep(0.1)
        if not self.running:
            return

        intrinsic = self.intrinsic
        distortion = self.distortion
        tvec = extristric[:1]
        rmat = extristric[1:]
        tvec, rmat = common.extristric_plane_shift(
            np.array(tvec).reshape((3, 1)),
            np.array(rmat),
            0.03,
        )
        self.extristric = (tvec, rmat)

        image_points, _ = cv2.projectPoints(
            corners[:-1],
            np.array(rmat),
            np.array(tvec),
            intrinsic,
            distortion,
        )
        image_points = np.int32(image_points).reshape(-1, 2)
        x_min = min(image_points, key=lambda point: point[0])[0]
        x_max = max(image_points, key=lambda point: point[0])[0]
        y_min = min(image_points, key=lambda point: point[1])[1]
        y_max = max(image_points, key=lambda point: point[1])[1]
        self.roi = np.maximum(
            np.array([y_min, y_max, x_min, x_max], dtype=np.int32),
            0,
        )

    def get_object_pixel_position(self, bgr_image, roi):
        self._load_lab_config()
        target_info = []
        draw_image = bgr_image.copy()
        y_min, y_max, x_min, x_max = [int(value) for value in roi]
        roi_raw = bgr_image[y_min:y_max, x_min:x_max]
        if roi_raw.size == 0:
            return draw_image, target_info

        roi_surface = self.image_process.get_top_surface(roi_raw)
        if roi_surface is None or roi_surface.size == 0:
            roi_surface = roi_raw
        surface_lab = cv2.cvtColor(
            cv2.GaussianBlur(roi_surface, (3, 3), 3),
            cv2.COLOR_BGR2LAB,
        )
        raw_lab = cv2.cvtColor(
            cv2.GaussianBlur(roi_raw, (3, 3), 3),
            cv2.COLOR_BGR2LAB,
        )

        def filtered_contours(mask):
            kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (3, 3))
            mask = cv2.erode(mask, kernel)
            mask = cv2.dilate(mask, kernel)
            contours = cv2.findContours(
                mask,
                cv2.RETR_EXTERNAL,
                cv2.CHAIN_APPROX_NONE,
            )[-2]
            return [
                contour
                for contour in contours
                if self.min_area
                <= abs(cv2.contourArea(contour))
                <= self.max_area
            ]

        color_ranges = self.lab_data.get("color_range_list", {})
        for label in COLOR_TARGET_LABELS:
            color_range = color_ranges.get(label)
            if not isinstance(color_range, dict):
                continue
            mask = cv2.inRange(
                surface_lab,
                tuple(color_range["min"]),
                tuple(color_range["max"]),
            )
            contours = filtered_contours(mask)
            if not contours:
                raw_mask = cv2.inRange(
                    raw_lab,
                    tuple(color_range["min"]),
                    tuple(color_range["max"]),
                )
                contours = filtered_contours(raw_mask)

            for index, contour in enumerate(contours, start=1):
                rect = cv2.minAreaRect(contour)
                (center_x, center_y), _ = cv2.minEnclosingCircle(contour)
                center_x += x_min
                center_y += y_min
                corners = [
                    (x_min + point[0], y_min + point[1])
                    for point in cv2.boxPoints(rect)
                ]
                cv2.drawContours(
                    draw_image,
                    [np.intp(corners)],
                    -1,
                    (0, 255, 255),
                    2,
                    cv2.LINE_AA,
                )
                width, height = rect[1]
                target_info.append(
                    [
                        label,
                        index,
                        (int(center_x), int(center_y)),
                        (int(width), int(height)),
                        int(round(rect[2])),
                    ]
                )
        return draw_image, target_info

    def detect_apriltags(self, bgr_image, draw_image, intrinsic):
        target_info = []
        camera_params = (
            float(intrinsic[0, 0]),
            float(intrinsic[1, 1]),
            float(intrinsic[0, 2]),
            float(intrinsic[1, 2]),
        )
        tags = self.at_detector.detect(
            cv2.cvtColor(bgr_image, cv2.COLOR_BGR2GRAY),
            True,
            camera_params,
            self.tag_size,
        )
        tag_counts = {}
        for tag in tags:
            label = f"tag{tag.tag_id}"
            if label not in self.target_labels:
                continue
            corners = tag.corners.astype(int)
            cv2.drawContours(
                draw_image,
                [corners],
                -1,
                (0, 255, 255),
                2,
                cv2.LINE_AA,
            )
            rect = cv2.minAreaRect(np.array(tag.corners, dtype=np.float32))
            center, (width, height), _ = rect
            tag_counts[label] = tag_counts.get(label, 0) + 1
            target_info.append(
                [
                    label,
                    tag_counts[label],
                    (int(center[0]), int(center[1])),
                    (int(width), int(height)),
                    utils.get_long_edge_angle(rect),
                ]
            )
        return target_info

    def get_object_world_position(
        self,
        position,
        intrinsic,
        extristric,
        white_area_center,
        height=0.02,
    ):
        config_data = calibrated_pose.load_axis_calibration(
            self.config_path,
            self.calibration_file,
        )
        return calibrated_pose.pixel_to_calibrated_world(
            position,
            intrinsic,
            extristric,
            white_area_center,
            config_data,
            height=height,
        )

    def calculate_pick_grasp_yaw(
        self,
        position,
        target,
        target_info,
        intrinsic,
        projection_matrix,
    ):
        yaw = math.degrees(math.atan2(position[1], position[0]))
        if position[0] < 0 and position[1] < 0:
            yaw += 180
        elif position[0] < 0 and position[1] > 0:
            yaw -= 180
        gripper_size = [
            common.calculate_pixel_length(0.09, intrinsic, projection_matrix),
            common.calculate_pixel_length(0.015, intrinsic, projection_matrix),
        ]
        return calculate_grasp_yaw.calculate_gripper_yaw_angle(
            target,
            target_info,
            gripper_size,
            yaw,
        )

    def _scene3_direct_place(self, target_key, claw_hold):
        if getattr(pick_and_place, "stop", False):
            self.get_logger().warning(
                f"Place skipped while stopped: {target_key}"
            )
            return False

        scene_cfg = self._load_scene3_config()
        place_targets = scene_cfg.get("place_targets", {})
        raw = (
            place_targets.get(target_key)
            if isinstance(place_targets, dict)
            else None
        )
        if raw is None:
            self.get_logger().warning(
                f"No scene_3 place target for {target_key}"
            )
            return False
        try:
            if isinstance(raw, dict):
                x_mm = float(raw["x"]) * 1000.0
                y_mm = float(raw["y"]) * 1000.0
                z_mm = float(raw["z"]) * 1000.0
            else:
                x_mm = float(raw[0]) * 1000.0
                y_mm = float(raw[1]) * 1000.0
                z_mm = float(raw[2]) * 1000.0
        except (KeyError, TypeError, ValueError, IndexError) as exc:
            self.get_logger().error(
                f"Invalid place target {target_key}: {raw}, {exc}"
            )
            return False

        pitch = scene_play_registry.resolve_place_pitch(
            scene_cfg,
            target_key,
            -90.0,
        )
        roll = scene_play_registry.resolve_place_roll(
            scene_cfg,
            target_key,
            0.0,
        )
        self.get_logger().info(
            f"Direct place {target_key}: x={x_mm:.1f}, y={y_mm:.1f}, "
            f"z={z_mm:.1f}, pitch={pitch:.1f}, roll={roll:.1f}"
        )
        self.publish_arm(x_mm, y_mm, z_mm, pitch, roll, claw_hold, 1500)
        time.sleep(2.0)
        if getattr(pick_and_place, "stop", False):
            return False

        self.publish_arm(
            x_mm,
            y_mm,
            z_mm,
            pitch,
            roll,
            pick_and_place.CLAW_OPEN,
            400,
        )
        time.sleep(0.5)
        self.publish_arm(
            x_mm,
            y_mm,
            z_mm + 50.0,
            pitch,
            roll,
            pick_and_place.CLAW_OPEN,
            800,
        )
        time.sleep(1.0)
        return True

    def transport_thread(self):
        while self.running:
            if not self.start_transport:
                time.sleep(0.1)
                continue

            try:
                if not self.transport_info:
                    self.get_logger().warning(
                        "Transport requested without target data"
                    )
                    continue
                position, yaw, target = self.transport_info
                position = np.array(position, dtype=np.float64).copy()
                if position[0] > 0.22:
                    position[2] += 0.01

                calibration = common.get_yaml_data(
                    os.path.join(self.config_path, self.calibration_file)
                )
                position = calibrated_pose.apply_axis_calibration(
                    position,
                    calibration,
                    "kinematics",
                ).tolist()
                self.get_logger().info(
                    f"Pick {target[0]} at ({position[0]:.4f}, "
                    f"{position[1]:.4f}, {position[2]:.4f}), yaw={yaw:.1f}"
                )

                pick_kwargs = {}
                if target[0] in COLOR_TARGET_LABELS:
                    pick_kwargs["claw_grab_angle"] = COLOR_CLAW_GRAB_ANGLE
                picked = pick_and_place.pick(
                    position,
                    90,
                    yaw,
                    540,
                    0.04,
                    self.arm_pub,
                    **pick_kwargs,
                )
                if not picked:
                    self.go_home(True)
                    continue

                claw_hold = pick_kwargs.get(
                    "claw_grab_angle",
                    pick_and_place.CLAW_GRAB,
                )
                placed = self._scene3_direct_place(target[0], claw_hold)
                self.go_home(not placed)
            except Exception as exc:
                self.get_logger().error(f"Scene_3 transport failed: {exc}")
                self.go_home(True)
            finally:
                self._reset_tracking_state()

    def main_loop(self):
        while self.running:
            if not self.enter:
                time.sleep(0.1)
                continue
            try:
                bgr_image = self.image_queue.get(block=True, timeout=1.0)
            except queue.Empty:
                continue

            if self.start_get_roi:
                try:
                    self.get_roi()
                except Exception as exc:
                    self.get_logger().error(f"Failed to initialize ROI: {exc}")
                    time.sleep(0.5)
                    continue
                self.start_get_roi = False

            display_image = bgr_image.copy()
            intrinsic = self.intrinsic
            if (
                len(self.roi) > 0
                and intrinsic is not None
                and self.enable_sorting
                and not self.start_transport
            ):
                display_image, target_info = self.get_object_pixel_position(
                    bgr_image,
                    self.roi.copy(),
                )
                target_info.extend(
                    self.detect_apriltags(bgr_image, display_image, intrinsic)
                )
                if target_info and self.last_object_info_list:
                    target_info = position_change_detect.position_reorder(
                        target_info,
                        self.last_object_info_list,
                        20,
                    )
                self.last_object_info_list = copy.deepcopy(target_info)
                self._process_targets(display_image, target_info, intrinsic)

            if self.display:
                cv2.imshow("scene3_object_sorting", display_image)
                cv2.waitKey(1)
            self.result_publisher.publish(
                self.bridge.cv2_to_imgmsg(display_image, "bgr8")
            )

    def _process_targets(self, display_image, target_info, intrinsic):
        for target in target_info:
            cv2.putText(
                display_image,
                target[0],
                (
                    target[2][0] - 4 * len(target[0] + str(target[1])),
                    target[2][1] + 5,
                ),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.6,
                (0, 255, 0),
                2,
            )

        target_miss = True
        for target in target_info:
            if not self.target_labels.get(target[0], False):
                continue
            if self.target is not None:
                if self.target[0] != target[0] or self.target[1] != target[1]:
                    continue
                target_miss = False
                self.target = target

            if self.camera_type == "usb_cam":
                x, y = distortion_inverse_map.undistorted_to_distorted_pixel(
                    target[2][0],
                    target[2][1],
                    self.intrinsic,
                    self.distortion,
                )
                target[2] = (x, y)

            object_height = (
                COLOR_OBJECT_HEIGHT_M
                if target[0] in COLOR_TARGET_LABELS
                else TAG_OBJECT_HEIGHT_M
            )
            position, projection_matrix = self.get_object_world_position(
                target[2],
                intrinsic,
                self.extristric,
                self.white_area_center,
                height=object_height,
            )
            grasp = self.calculate_pick_grasp_yaw(
                position,
                target,
                target_info,
                intrinsic,
                projection_matrix,
            )
            if grasp is not None and self.target is None:
                self.target = target
                break

            if (
                self.last_position is not None
                and self.target is not None
                and grasp is not None
            ):
                movement = round(
                    abs(self.last_position[0] - position[0])
                    + abs(self.last_position[1] - position[1]),
                    5,
                )
                if movement <= 0.005:
                    cv2.line(
                        display_image,
                        grasp[1][0],
                        grasp[1][1],
                        (255, 255, 0),
                        2,
                        cv2.LINE_AA,
                    )
                    self.count_move = 0
                    self.count_still += 1
                else:
                    self.count_move += 1
                    self.count_still = 0

                if self.count_move > 10:
                    self.target = None
                if self.count_still > 10:
                    yaw = utils.normalize_gripper_roll_deg(grasp[0])
                    self.transport_info = [position, yaw, target]
                    self.start_transport = True
                    self.count_move = 0
                    self.count_still = 0
                    target_name = f"{target[0]}#{target[1]}"
                    self.get_logger().info(
                        "Stable target scheduled: "
                        f"{target_name}, yaw={yaw:.1f}"
                    )
            self.last_position = position

        if target_miss:
            self.target_miss_count += 1
        else:
            self.target_miss_count = 0
        if self.target_miss_count > 10:
            self.target_miss_count = 0
            self.target = None
            self.last_position = None

    def camera_info_callback(self, msg):
        self.intrinsic = np.matrix(msg.k).reshape(1, -1, 3)
        self.distortion = np.array(msg.d)

    def image_callback(self, ros_image):
        cv_image = self.bridge.imgmsg_to_cv2(ros_image, "bgr8")
        bgr_image = np.array(cv_image, dtype=np.uint8)
        if self.image_queue.full():
            try:
                self.image_queue.get_nowait()
            except queue.Empty:
                pass
        self.image_queue.put_nowait(bgr_image)


def main():
    rclpy.init()
    node = Scene3ObjectSortingNode("scene3_object_sorting")
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.running = False
        pick_and_place.interrupt(True)
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
