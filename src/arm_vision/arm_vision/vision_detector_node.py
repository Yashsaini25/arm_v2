#!/usr/bin/env python3
"""Camera-agnostic overhead ArUco calibration, parallax-corrected HSV detection, and bin-occupancy verification."""
import json
import math
import os

import cv2
from cv_bridge import CvBridge
import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String
from std_srvs.srv import Trigger


def _detect_aruco(gray: np.ndarray, dict_name: str):
    """Version-safe OpenCV ArUco detector supporting both OpenCV >=4.7 ArucoDetector and legacy API."""
    dict_id = getattr(cv2.aruco, dict_name)
    aruco_dict = cv2.aruco.getPredefinedDictionary(dict_id)
    if hasattr(cv2.aruco, "ArucoDetector"):
        params = cv2.aruco.DetectorParameters()
        if hasattr(cv2.aruco, "CORNER_REFINE_SUBPIX"):
            params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        detector = cv2.aruco.ArucoDetector(aruco_dict, params)
        return detector.detectMarkers(gray)
    params = cv2.aruco.DetectorParameters_create()
    return cv2.aruco.detectMarkers(gray, aruco_dict, parameters=params)


class VisionDetectorNode(Node):
    def __init__(self):
        super().__init__("vision_detector_node")
        pkg_share = get_package_share_directory("arm_vision")
        self.declare_parameter("image_topic", "/overhead_camera/image_raw")
        self.declare_parameter("camera_info_topic", "/overhead_camera/camera_info")
        self.declare_parameter("detected_topic", "/detected_objects")
        self.declare_parameter("verification_topic", "/workcell_verification")
        self.declare_parameter("baseline_service", "/arm_vision/reset_bin_baseline")
        self.declare_parameter("debug_image_topic", "/overhead_camera/debug_image")
        self.declare_parameter("layout_config", os.path.join(pkg_share, "config", "workcell_aruco_layout.yaml"))
        self.declare_parameter("hsv_config", os.path.join(pkg_share, "config", "hsv_thresholds.yaml"))
        self.declare_parameter("z_eff_override", -1.0)
        self.declare_parameter("lock_after_frames", 3)
        self.declare_parameter("publish_debug", True)
        # Empty-bin differencing thresholds (calibrated empirically for 60x26 mm cylinders in 64x64 mm cavities)
        self.declare_parameter("bin_diff_thresh", 16.0)
        self.declare_parameter("bin_occupied_px_thresh", 220)
        self.declare_parameter("bin_slot_px", 1200)
        self.declare_parameter("tipped_aspect_thresh", 2.25)
        self.declare_parameter("tipped_area_thresh", 2050.0)

        self.image_topic = str(self.get_parameter("image_topic").value)
        self.camera_info_topic = str(self.get_parameter("camera_info_topic").value)
        self.detected_topic = str(self.get_parameter("detected_topic").value)
        self.verification_topic = str(self.get_parameter("verification_topic").value)
        self.baseline_service_name = str(self.get_parameter("baseline_service").value)
        self.debug_image_topic = str(self.get_parameter("debug_image_topic").value)
        self.layout_path = str(self.get_parameter("layout_config").value)
        self.hsv_path = str(self.get_parameter("hsv_config").value)
        self.lock_after_frames = int(self.get_parameter("lock_after_frames").value)
        self.publish_debug = bool(self.get_parameter("publish_debug").value)
        self.bin_diff_thresh = float(self.get_parameter("bin_diff_thresh").value)
        self.bin_occupied_px_thresh = int(self.get_parameter("bin_occupied_px_thresh").value)
        self.bin_slot_px = int(self.get_parameter("bin_slot_px").value)
        self.tipped_aspect_thresh = float(self.get_parameter("tipped_aspect_thresh").value)
        self.tipped_area_thresh = float(self.get_parameter("tipped_area_thresh").value)

        with open(self.layout_path, "r") as f:
            self.layout = yaml.safe_load(f)
        with open(self.hsv_path, "r") as f:
            self.hsv_cfg = yaml.safe_load(f)

        self.z_mat = float(self.layout["workcell"]["z_top_m"])
        self.cyl_z_center = float(self.layout["cylinder"]["center_z_m"])
        z_ov = float(self.get_parameter("z_eff_override").value)
        self.z_eff = z_ov if z_ov > 0.0 else float(self.layout["cylinder"]["z_eff_m"])

        pz = self.layout["pickup_zone"]
        self.r_min = float(pz["r_min_m"])
        self.r_max = float(pz["r_max_m"])
        self.th_min_deg = float(pz["theta_min_deg"])
        self.th_max_deg = float(pz["theta_max_deg"])

        bins_cfg = self.layout["bins"]
        self.bin_cavity_m = float(bins_cfg["cavity_m"])
        self.bin_floor_z = self.z_mat + float(bins_cfg.get("floor_height_m", 0.010))
        self.bin_wall_top_z = self.bin_floor_z + float(bins_cfg.get("wall_height_m", 0.045))
        self.bin_centers = {
            str(color): (float(xy[0]), float(xy[1]))
            for color, xy in bins_cfg["centers"].items()
        }

        aruco_cfg = self.layout["aruco"]
        self.aruco_dict_name = str(aruco_cfg["dictionary"])
        self.marker_size_m = float(aruco_cfg["marker_size_m"])
        self.marker_specs = {}
        half_m = self.marker_size_m / 2.0
        for raw_id, info in aruco_cfg["markers"].items():
            mid = int(raw_id)
            cx, cy = float(info["center_xy_m"][0]), float(info["center_xy_m"][1])
            self.marker_specs[mid] = np.array([
                [cx - half_m, cy + half_m, self.z_mat],
                [cx + half_m, cy + half_m, self.z_mat],
                [cx + half_m, cy - half_m, self.z_mat],
                [cx - half_m, cy - half_m, self.z_mat],
            ], dtype=np.float64)

        self.bridge = CvBridge()
        self.K = None
        self.D = None

        # Cached calibration state
        self.H = None
        self.H_inv = None
        self.rvec = None
        self.tvec = None
        self.R = None
        self.C_w = None
        self.reproj_err_px = None
        self.calib_stable_count = 0
        self.calib_locked = False
        self.last_corners = None
        self.last_ids = None

        # Empty-bin baseline differencing state
        self.latest_bgr = None
        self.bin_rois = {}          # color -> {"poly": np.ndarray, "mask": np.ndarray, "bbox": (x0,y0,x1,y1), "area": int}
        self.bin_baselines = {}     # color -> {"lab": np.ndarray, "bgr": np.ndarray} (cropped to bbox)
        self.baseline_ready = False
        self.baseline_epoch = 0

        self.det_pub = self.create_publisher(String, self.detected_topic, 10)
        self.verif_pub = self.create_publisher(String, self.verification_topic, 10)
        self.debug_pub = self.create_publisher(Image, self.debug_image_topic, 10)
        self.reset_srv = self.create_service(Trigger, self.baseline_service_name, self._reset_baseline_cb)

        cam_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(CameraInfo, self.camera_info_topic, self._info_cb, cam_qos)
        self.create_subscription(Image, self.image_topic, self._image_cb, cam_qos)

        self.get_logger().info(
            f"Initialized VisionDetectorNode | image={self.image_topic} info={self.camera_info_topic} "
            f"verif={self.verification_topic} baseline_srv={self.baseline_service_name} "
            f"dict={self.aruco_dict_name} z_mat={self.z_mat:.3f}m z_eff={self.z_eff:.3f}m"
        )

    def _info_cb(self, msg: CameraInfo):
        K_new = np.array(msg.k, dtype=np.float64).reshape(3, 3)
        if K_new[0, 0] > 1.0:
            self.K = K_new
            D_raw = np.array(msg.d, dtype=np.float64).reshape(-1)
            self.D = D_raw if D_raw.size >= 4 else np.zeros(5, dtype=np.float64)

    def _update_calibration(self, gray: np.ndarray):
        corners, ids, _ = _detect_aruco(gray, self.aruco_dict_name)
        if ids is None:
            return False

        flat_ids = ids.flatten().tolist()
        found = {}
        for c, mid in zip(corners, flat_ids):
            if mid in self.marker_specs:
                found[mid] = c[0].astype(np.float64)

        self.last_corners = corners
        self.last_ids = ids

        if len(found) < 4:
            return False

        img_pts = []
        world_pts_3d = []
        for mid in sorted(self.marker_specs.keys()):
            img_pts.append(found[mid])
            world_pts_3d.append(self.marker_specs[mid])
        img_pts = np.vstack(img_pts)
        world_pts_3d = np.vstack(world_pts_3d)
        world_pts_xy = world_pts_3d[:, :2]

        H, _ = cv2.findHomography(img_pts, world_pts_xy, method=0)
        if H is None:
            return False

        H_inv = np.linalg.inv(H)
        should_update = (not self.calib_locked) or (self.calib_stable_count < self.lock_after_frames)

        if should_update:
            self.H = H
            self.H_inv = H_inv
            if self.K is not None:
                pnp_flag = cv2.SOLVEPNP_SQPNP if hasattr(cv2, "SOLVEPNP_SQPNP") else cv2.SOLVEPNP_ITERATIVE
                ok, rvec, tvec = cv2.solvePnP(world_pts_3d, img_pts, self.K, self.D, flags=pnp_flag)
                if ok:
                    ok2, rvec, tvec = cv2.solvePnP(
                        world_pts_3d, img_pts, self.K, self.D,
                        rvec=rvec, tvec=tvec, useExtrinsicGuess=True, flags=cv2.SOLVEPNP_ITERATIVE,
                    )
                    if ok2:
                        rvec, tvec = rvec, tvec
                    R, _ = cv2.Rodrigues(rvec)
                    C_w = (-R.T @ tvec).reshape(3)
                    proj, _ = cv2.projectPoints(world_pts_3d, rvec, tvec, self.K, self.D)
                    err_px = float(np.mean(np.linalg.norm(proj.reshape(-1, 2) - img_pts, axis=1)))
                    self.rvec = rvec
                    self.tvec = tvec
                    self.R = R
                    self.C_w = C_w
                    self.reproj_err_px = err_px
                    self.calib_stable_count += 1
                    if self.calib_stable_count >= self.lock_after_frames and not self.calib_locked:
                        self.calib_locked = True
                        self.get_logger().info(
                            f"ArUco calibration LOCKED (4/4 IDs): "
                            f"C_w=({C_w[0]:.4f}, {C_w[1]:.4f}, {C_w[2]:.4f}) m, "
                            f"mean_reproj={err_px:.3f} px"
                        )
        return True

    def _px_to_world_homography(self, u: float, v: float):
        pt = np.array([[[u, v]]], dtype=np.float64)
        w = cv2.perspectiveTransform(pt, self.H).reshape(2)
        return float(w[0]), float(w[1])

    def _px_to_world_ray(self, u: float, v: float, z_plane: float):
        px = np.array([[[u, v]]], dtype=np.float64)
        und = cv2.undistortPoints(px, self.K, self.D).reshape(2)
        ray_cam = np.array([und[0], und[1], 1.0], dtype=np.float64)
        ray_w = self.R.T @ ray_cam
        if abs(ray_w[2]) < 1e-8:
            return self._px_to_world_homography(u, v)
        s = (z_plane - self.C_w[2]) / ray_w[2]
        pt_w = self.C_w + s * ray_w
        return float(pt_w[0]), float(pt_w[1])

    def _world_to_px(self, x: float, y: float, z: float = None):
        zp = self.z_mat if z is None else z
        if self.rvec is not None and self.K is not None:
            pt3 = np.array([[[x, y, zp]]], dtype=np.float64)
            px, _ = cv2.projectPoints(pt3, self.rvec, self.tvec, self.K, self.D)
            return int(round(px[0, 0, 0])), int(round(px[0, 0, 1]))
        pt = np.array([[[x, y]]], dtype=np.float64)
        px = cv2.perspectiveTransform(pt, self.H_inv).reshape(2)
        return int(round(px[0])), int(round(px[1]))

    def _ensure_bin_rois(self, shape_hw):
        if self.bin_rois and self.calib_locked:
            return
        h, w = shape_hw
        half_in = 0.5 * self.bin_cavity_m - 0.0025  # tight inside 64 mm cavity (avoids top rim)
        z_lo = 0.015
        z_hi = 0.055
        rois = {}
        for color, (cx, cy) in self.bin_centers.items():
            pts = []
            for zp in (z_lo, self.bin_floor_z, z_hi):
                for dx, dy in ((-half_in, -half_in), (half_in, -half_in), (half_in, half_in), (-half_in, half_in)):
                    pts.append(self._world_to_px(cx + dx, cy + dy, zp))
            hull = cv2.convexHull(np.array(pts, dtype=np.int32)).reshape(-1, 2)
            full_mask = np.zeros((h, w), dtype=np.uint8)
            cv2.fillConvexPoly(full_mask, hull, 255)
            x, y, bw, bh = cv2.boundingRect(hull)
            x0, y0 = max(0, x), max(0, y)
            x1, y1 = min(w, x + bw), min(h, y + bh)
            crop_mask = full_mask[y0:y1, x0:x1]
            rois[color] = {
                "poly": hull,
                "bbox": (x0, y0, x1, y1),
                "crop_mask": crop_mask,
                "area": int(np.count_nonzero(crop_mask)),
            }
        self.bin_rois = rois

    def _capture_bin_baseline(self, bgr: np.ndarray) -> bool:
        if self.H is None:
            return False
        self._ensure_bin_rois(bgr.shape[:2])
        lab = cv2.cvtColor(bgr, cv2.COLOR_BGR2LAB)
        baselines = {}
        for color, roi in self.bin_rois.items():
            x0, y0, x1, y1 = roi["bbox"]
            baselines[color] = {
                "bgr": bgr[y0:y1, x0:x1].copy(),
                "lab": lab[y0:y1, x0:x1].copy(),
            }
        self.bin_baselines = baselines
        self.baseline_ready = True
        self.baseline_epoch += 1
        self.get_logger().info(
            "Empty-bin baseline captured: "
            + ", ".join(f"{c}(roi={self.bin_rois[c]['area']}px)" for c in sorted(self.bin_rois.keys()))
        )
        return True

    def _reset_baseline_cb(self, request, response):
        if self.H is None or self.latest_bgr is None:
            response.success = False
            response.message = "Calibration or camera frame not ready yet."
            return response
        ok = self._capture_bin_baseline(self.latest_bgr)
        response.success = bool(ok)
        response.message = f"epoch={self.baseline_epoch}" if ok else "Baseline capture failed."
        return response

    def _evaluate_bins(self, bgr: np.ndarray):
        self._ensure_bin_rois(bgr.shape[:2])
        if not self.baseline_ready:
            return {
                c: {
                    "changed_px": 0,
                    "roi_area_px": self.bin_rois[c]["area"],
                    "change_ratio": 0.0,
                    "occupied": False,
                    "occupied_slots": 0,
                }
                for c in sorted(self.bin_rois.keys())
            }

        lab = cv2.cvtColor(bgr, cv2.COLOR_BGR2LAB)
        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3))
        out = {}
        for color in sorted(self.bin_rois.keys()):
            roi = self.bin_rois[color]
            base = self.bin_baselines[color]
            x0, y0, x1, y1 = roi["bbox"]
            cmask = roi["crop_mask"]

            cur_bgr = bgr[y0:y1, x0:x1]
            cur_lab = lab[y0:y1, x0:x1]
            # Combined BGR max-channel absdiff + Lab Euclidean delta catches same-color cylinders
            # via top-face shading, rim contrast, and cast shadow inside the matching-color cavity.
            diff_bgr = np.max(cv2.absdiff(cur_bgr, base["bgr"]), axis=2).astype(np.float32)
            dlab = cur_lab.astype(np.float32) - base["lab"].astype(np.float32)
            diff_lab = np.sqrt(dlab[:, :, 0] ** 2 + dlab[:, :, 1] ** 2 + dlab[:, :, 2] ** 2)
            score = np.maximum(diff_bgr, diff_lab)

            fg = np.where((score >= self.bin_diff_thresh) & (cmask > 0), 255, 0).astype(np.uint8)
            fg = cv2.morphologyEx(fg, cv2.MORPH_OPEN, kernel)
            fg = cv2.morphologyEx(fg, cv2.MORPH_CLOSE, kernel)

            changed_px = int(np.count_nonzero(fg))
            area = max(1, int(roi["area"]))
            ratio = changed_px / float(area)
            occupied = changed_px >= self.bin_occupied_px_thresh
            if not occupied:
                slots = 0
            elif changed_px >= int(1.50 * self.bin_slot_px):
                slots = 2
            else:
                slots = 1
            out[color] = {
                "changed_px": changed_px,
                "roi_area_px": int(roi["area"]),
                "change_ratio": round(ratio, 4),
                "occupied": bool(occupied),
                "occupied_slots": int(slots),
            }
        return out

    def _in_pickup_zone(self, x: float, y: float, r_pad: float = 0.005, th_pad_deg: float = 2.5) -> bool:
        r = math.hypot(x, y)
        th = math.degrees(math.atan2(y, x))
        return (
            (self.r_min - r_pad) <= r <= (self.r_max + r_pad)
            and (self.th_min_deg - th_pad_deg) <= th <= (self.th_max_deg + th_pad_deg)
        )

    def _build_pickup_mask_px(self, shape_hw):
        h, w = shape_hw
        mask = np.zeros((h, w), dtype=np.uint8)
        for zp in (self.z_mat, self.z_mat + 0.060):
            thetas = np.linspace(math.radians(self.th_min_deg - 4.0), math.radians(self.th_max_deg + 4.0), 90)
            pts = []
            for t in thetas:
                pts.append(self._world_to_px((self.r_max + 0.015) * math.cos(t), (self.r_max + 0.015) * math.sin(t), zp))
            for t in reversed(thetas):
                pts.append(self._world_to_px((self.r_min - 0.015) * math.cos(t), (self.r_min - 0.015) * math.sin(t), zp))
            cv2.fillPoly(mask, [np.array(pts, dtype=np.int32)], 255)
        return mask

    def _detect_cylinders(self, bgr: np.ndarray):
        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
        zone_mask = self._build_pickup_mask_px(bgr.shape[:2])

        fcfg = self.hsv_cfg["filtering"]
        ksize = int(fcfg["morph_kernel_px"])
        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (ksize, ksize))
        min_area = float(fcfg["min_area_px"])
        max_area = float(fcfg["max_area_px"])
        min_fill = float(fcfg["min_circularity_or_fill"])
        max_aspect = float(fcfg["max_aspect_ratio"])

        detections = []
        for color_name, ranges in self.hsv_cfg["hsv_ranges"].items():
            cmask = np.zeros(bgr.shape[:2], dtype=np.uint8)
            for rng in ranges:
                lo = np.array(rng["lower"], dtype=np.uint8)
                hi = np.array(rng["upper"], dtype=np.uint8)
                cmask = cv2.bitwise_or(cmask, cv2.inRange(hsv, lo, hi))
            cmask = cv2.bitwise_and(cmask, zone_mask)
            cmask = cv2.morphologyEx(cmask, cv2.MORPH_OPEN, kernel)
            cmask = cv2.morphologyEx(cmask, cv2.MORPH_CLOSE, kernel)

            contours, _ = cv2.findContours(cmask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            for cnt in contours:
                area = float(cv2.contourArea(cnt))
                if area < min_area or area > max_area:
                    continue
                bx, by, bw, bh = cv2.boundingRect(cnt)
                if bw < 6 or bh < 6:
                    continue
                aspect = max(bw / float(bh), bh / float(bw))
                if aspect > max_aspect:
                    continue
                hull_area = float(cv2.contourArea(cv2.convexHull(cnt)))
                fill_ratio = area / hull_area if hull_area > 0 else 0.0
                if fill_ratio < min_fill:
                    continue

                M = cv2.moments(cnt)
                if M["m00"] <= 1e-6:
                    continue
                u = float(M["m10"] / M["m00"])
                v = float(M["m01"] / M["m00"])

                raw_x, raw_y = self._px_to_world_homography(u, v)
                if self.R is not None and self.K is not None:
                    cor_x, cor_y = self._px_to_world_ray(u, v, self.z_eff)
                else:
                    cor_x, cor_y = raw_x, raw_y

                if not self._in_pickup_zone(cor_x, cor_y):
                    continue

                rect = cv2.minAreaRect(cnt)
                rw, rh = rect[1]
                rot_aspect = (max(rw, rh) / max(1.0, min(rw, rh))) if min(rw, rh) > 0 else aspect
                likely_tipped = bool(rot_aspect > self.tipped_aspect_thresh or area > self.tipped_area_thresh)

                r_val = math.hypot(cor_x, cor_y)
                th_deg = math.degrees(math.atan2(cor_y, cor_x))
                detections.append({
                    "color": color_name,
                    "x": round(cor_x, 5),
                    "y": round(cor_y, 5),
                    "z": round(self.cyl_z_center, 4),
                    "r": round(r_val, 5),
                    "theta_deg": round(th_deg, 2),
                    "u": round(u, 2),
                    "v": round(v, 2),
                    "area_px": round(area, 1),
                    "aspect_ratio": round(rot_aspect, 2),
                    "likely_tipped": likely_tipped,
                    "raw_homography_x": round(raw_x, 5),
                    "raw_homography_y": round(raw_y, 5),
                    "bbox": [int(bx), int(by), int(bw), int(bh)],
                    "calibrated": bool(self.calib_locked),
                    "z_eff_m": round(self.z_eff, 4),
                    "reproj_err_px": round(self.reproj_err_px, 3) if self.reproj_err_px is not None else None,
                })
        detections.sort(key=lambda d: d["r"])
        return detections

    def _draw_debug(self, bgr: np.ndarray, detections, bin_states: dict):
        vis = bgr.copy()
        if self.last_corners is not None and self.last_ids is not None:
            for c, mid in zip(self.last_corners, self.last_ids.flatten()):
                pts = c[0].astype(np.int32)
                cv2.polylines(vis, [pts], True, (0, 220, 0), 2, cv2.LINE_AA)
                cv2.circle(vis, tuple(pts[0]), 3, (0, 0, 255), -1)
                cv2.putText(vis, f"ID {int(mid)}", (int(np.min(pts[:, 0])), max(52, int(np.min(pts[:, 1])) - 8)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 180, 0), 2, cv2.LINE_AA)

        if self.H is not None:
            thetas = np.linspace(math.radians(self.th_min_deg), math.radians(self.th_max_deg), 90)
            pts = [self._world_to_px(self.r_max * math.cos(t), self.r_max * math.sin(t), self.z_mat) for t in thetas]
            pts += [self._world_to_px(self.r_min * math.cos(t), self.r_min * math.sin(t), self.z_mat) for t in reversed(thetas)]
            cv2.polylines(vis, [np.array(pts, dtype=np.int32)], True, (0, 180, 0), 2, cv2.LINE_AA)

        # Draw bin cavity ROIs and occupancy labels
        label_offsets = {
            "red": (-88, -10),
            "green": (8, 4),
            "blue": (-88, 20),
        }
        draw_colors = {
            "red": (40, 40, 255),
            "green": (40, 200, 40),
            "blue": (255, 110, 40),
        }
        for cname, roi in self.bin_rois.items():
            st = bin_states.get(cname, {})
            occ = bool(st.get("occupied", False))
            chg = int(st.get("changed_px", 0))
            slots = int(st.get("occupied_slots", 0))
            poly_col = (0, 255, 120) if occ else (0, 220, 255)
            cv2.polylines(vis, [roi["poly"]], True, poly_col, 2, cv2.LINE_AA)
            x0, y0, x1, y1 = roi["bbox"]
            tag = f"{cname.upper()}: +{slots} ({chg}px)" if occ else f"{cname.upper()}: EMPTY ({chg}px)"
            if cname == "red":
                tx, ty = max(12, x0 - 190), y0 + 34
            elif cname == "blue":
                tx, ty = max(12, x0 - 200), y0 + 36
            else:
                tx, ty = x0 - 20, y1 + 24
            (tw, th_t), _ = cv2.getTextSize(tag, cv2.FONT_HERSHEY_SIMPLEX, 0.47, 1)
            cv2.rectangle(vis, (tx - 5, ty - th_t - 4), (tx + tw + 5, ty + 5), (20, 25, 30), -1)
            cv2.putText(vis, tag, (tx, ty), cv2.FONT_HERSHEY_SIMPLEX, 0.47, poly_col, 1, cv2.LINE_AA)

        # Draw pickup detections
        for d in detections:
            col = draw_colors.get(d["color"], (0, 255, 255))
            bx, by, bw, bh = d["bbox"]
            cv2.rectangle(vis, (bx, by), (bx + bw, by + bh), col, 2)
            ru, rv = self._world_to_px(d["raw_homography_x"], d["raw_homography_y"], self.z_mat)
            cu, cv_ = int(round(d["u"])), int(round(d["v"]))
            cv2.line(vis, (ru, rv), (cu, cv_), (255, 0, 255), 1, cv2.LINE_AA)
            cv2.drawMarker(vis, (ru, rv), (255, 0, 255), cv2.MARKER_TILTED_CROSS, 10, 1)
            cv2.circle(vis, (cu, cv_), 4, (255, 255, 255), -1)
            cv2.circle(vis, (cu, cv_), 2, col, -1)
            tip_str = " TIPPED" if d.get("likely_tipped") else ""
            lbl = f"{d['color']} ({d['x']*1000:.1f},{d['y']*1000:.1f})mm{tip_str}"
            cv2.putText(vis, lbl, (bx - 28, max(20, by - 8)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.48, (0, 0, 0), 3, cv2.LINE_AA)
            cv2.putText(vis, lbl, (bx - 28, max(20, by - 8)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.48, col, 1, cv2.LINE_AA)

        status = (
            f"CALIB: {'LOCKED' if self.calib_locked else 'SEARCHING'} | "
            f"BASE: {'READY' if self.baseline_ready else 'NONE'} | "
            f"C_w=({self.C_w[0]:.3f},{self.C_w[1]:.3f},{self.C_w[2]:.3f})m | "
            f"reproj={self.reproj_err_px:.2f}px | z_eff={self.z_eff*1000:.0f}mm | det={len(detections)}"
            if self.C_w is not None and self.reproj_err_px is not None
            else "CALIB: WAITING FOR 4 ARUCO MARKERS + CameraInfo"
        )
        cv2.rectangle(vis, (8, 8), (975, 34), (20, 25, 30), -1)
        cv2.putText(vis, status, (14, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.50, (220, 255, 220), 1, cv2.LINE_AA)
        return vis

    def _image_cb(self, msg: Image):
        try:
            bgr = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except Exception as exc:
            self.get_logger().warning(f"imgmsg_to_cv2 failed: {exc}")
            return

        self.latest_bgr = bgr
        gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
        self._update_calibration(gray)

        if self.H is None:
            if self.publish_debug:
                dbg = self._draw_debug(bgr, [], {})
                out_msg = self.bridge.cv2_to_imgmsg(dbg, encoding="bgr8")
                out_msg.header = msg.header
                self.debug_pub.publish(out_msg)
            return

        self._ensure_bin_rois(bgr.shape[:2])
        if self.calib_locked and not self.baseline_ready:
            self._capture_bin_baseline(bgr)

        bin_states = self._evaluate_bins(bgr)
        detections = self._detect_cylinders(bgr)
        payload = [{k: v for k, v in d.items() if k != "bbox"} for d in detections]

        smsg = String()
        smsg.data = json.dumps(payload)
        self.det_pub.publish(smsg)

        stamp_ns = int(msg.header.stamp.sec) * 1_000_000_000 + int(msg.header.stamp.nanosec)
        verif_payload = {
            "calibration_locked": bool(self.calib_locked),
            "baseline_ready": bool(self.baseline_ready),
            "baseline_epoch": int(self.baseline_epoch),
            "stamp_ns": stamp_ns,
            "bins": bin_states,
            "pickup_count": len(payload),
            "remaining_objects": payload,
        }
        vmsg = String()
        vmsg.data = json.dumps(verif_payload)
        self.verif_pub.publish(vmsg)

        if self.publish_debug:
            dbg = self._draw_debug(bgr, detections, bin_states)
            out_msg = self.bridge.cv2_to_imgmsg(dbg, encoding="bgr8")
            out_msg.header = msg.header
            self.debug_pub.publish(out_msg)


def main(args=None):
    rclpy.init(args=args)
    node = VisionDetectorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
