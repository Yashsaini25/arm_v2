#!/usr/bin/env python3
"""Camera-agnostic overhead ArUco calibration + 3D parallax-corrected HSV object detector."""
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
        self.declare_parameter("debug_image_topic", "/overhead_camera/debug_image")
        self.declare_parameter("layout_config", os.path.join(pkg_share, "config", "workcell_aruco_layout.yaml"))
        self.declare_parameter("hsv_config", os.path.join(pkg_share, "config", "hsv_thresholds.yaml"))
        self.declare_parameter("z_eff_override", -1.0)
        self.declare_parameter("lock_after_frames", 3)
        self.declare_parameter("publish_debug", True)

        self.image_topic = str(self.get_parameter("image_topic").value)
        self.camera_info_topic = str(self.get_parameter("camera_info_topic").value)
        self.detected_topic = str(self.get_parameter("detected_topic").value)
        self.debug_image_topic = str(self.get_parameter("debug_image_topic").value)
        self.layout_path = str(self.get_parameter("layout_config").value)
        self.hsv_path = str(self.get_parameter("hsv_config").value)
        self.lock_after_frames = int(self.get_parameter("lock_after_frames").value)
        self.publish_debug = bool(self.get_parameter("publish_debug").value)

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

        aruco_cfg = self.layout["aruco"]
        self.aruco_dict_name = str(aruco_cfg["dictionary"])
        self.marker_size_m = float(aruco_cfg["marker_size_m"])
        self.marker_specs = {}
        half_m = self.marker_size_m / 2.0
        for raw_id, info in aruco_cfg["markers"].items():
            mid = int(raw_id)
            cx, cy = float(info["center_xy_m"][0]), float(info["center_xy_m"][1])
            # Upright matplotlib origin="upper" extent=[cx-h, cx+h, cy-h, cy+h] maps OpenCV [TL, TR, BR, BL]:
            #   TL -> (cx-h, cy+h), TR -> (cx+h, cy+h), BR -> (cx+h, cy-h), BL -> (cx-h, cy-h)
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

        self.det_pub = self.create_publisher(String, self.detected_topic, 10)
        self.debug_pub = self.create_publisher(Image, self.debug_image_topic, 10)

        cam_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(CameraInfo, self.camera_info_topic, self._info_cb, cam_qos)
        self.create_subscription(Image, self.image_topic, self._image_cb, cam_qos)

        self.get_logger().info(
            f"Initialized VisionDetectorNode | image={self.image_topic} info={self.camera_info_topic} "
            f"dict={self.aruco_dict_name} z_mat={self.z_mat:.3f}m z_eff={self.z_eff:.3f}m"
        )

    def _info_cb(self, msg: CameraInfo):
        K_new = np.array(msg.k, dtype=np.float64).reshape(3, 3)
        if K_new[0, 0] > 1.0:
            self.K = K_new
            D_raw = np.array(msg.d, dtype=np.float64).reshape(-1)
            self.D = D_raw if D_raw.size >= 4 else np.zeros(5, dtype=np.float64)

    def _update_calibration(self, gray: np.ndarray, force_log: bool = False):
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
        img_pts = np.vstack(img_pts)            # (16, 2)
        world_pts_3d = np.vstack(world_pts_3d)  # (16, 3)
        world_pts_2d = world_pts_3d[:, :2]      # (16, 2)

        H_new, _ = cv2.findHomography(img_pts, world_pts_2d, method=0)
        if H_new is None:
            return False
        H_inv_new = np.linalg.inv(H_new)

        rvec_new, tvec_new, R_new, C_w_new, reproj_px = None, None, None, None, None
        if self.K is not None:
            ok_pnp, rvec_c, tvec_c = cv2.solvePnP(
                world_pts_3d,
                img_pts,
                self.K,
                self.D,
                flags=cv2.SOLVEPNP_SQPNP,
            )
            if ok_pnp:
                # Refine with iterative Levenberg-Marquardt
                ok_pnp, rvec_c, tvec_c = cv2.solvePnP(
                    world_pts_3d,
                    img_pts,
                    self.K,
                    self.D,
                    rvec=rvec_c,
                    tvec=tvec_c,
                    useExtrinsicGuess=True,
                    flags=cv2.SOLVEPNP_ITERATIVE,
                )
            if ok_pnp:
                R_c, _ = cv2.Rodrigues(rvec_c)
                C_w_c = (-R_c.T @ tvec_c).reshape(3)
                proj, _ = cv2.projectPoints(world_pts_3d, rvec_c, tvec_c, self.K, self.D)
                reproj_px = float(np.mean(np.linalg.norm(proj.reshape(-1, 2) - img_pts, axis=1)))
                # Reject degenerate frames (e.g., transient arm edge occlusion)
                if reproj_px < 4.0 and C_w_c[2] > 0.25:
                    rvec_new, tvec_new, R_new, C_w_new = rvec_c, tvec_c, R_c, C_w_c

        if rvec_new is None and self.K is not None:
            return False

        was_locked = self.calib_locked
        # Gently EMA-blend once locked, overwrite directly before lock
        if not self.calib_locked or self.R is None or rvec_new is None:
            self.H = H_new
            self.H_inv = H_inv_new
            if rvec_new is not None:
                self.rvec, self.tvec, self.R, self.C_w = rvec_new, tvec_new, R_new, C_w_new
                self.reproj_err_px = reproj_px
        else:
            # Update only if consistent with locked pose (prevents arm-occlusion corruption)
            if reproj_px < max(1.5, (self.reproj_err_px or 1.0) * 2.5):
                alpha = 0.15
                self.H = (1.0 - alpha) * self.H + alpha * H_new
                self.H_inv = np.linalg.inv(self.H)
                self.rvec = (1.0 - alpha) * self.rvec + alpha * rvec_new
                self.tvec = (1.0 - alpha) * self.tvec + alpha * tvec_new
                self.R, _ = cv2.Rodrigues(self.rvec)
                self.C_w = (-self.R.T @ self.tvec).reshape(3)
                self.reproj_err_px = reproj_px

        if self.rvec is not None:
            self.calib_stable_count += 1
            if self.calib_stable_count >= self.lock_after_frames:
                self.calib_locked = True
            if (not was_locked and self.calib_locked) or force_log:
                self.get_logger().info(
                    f"ArUco calibration {'LOCKED' if self.calib_locked else 'updated'} (4/4 IDs): "
                    f"C_w=({self.C_w[0]:.4f}, {self.C_w[1]:.4f}, {self.C_w[2]:.4f}) m, "
                    f"mean_reproj={self.reproj_err_px:.3f} px"
                )
        return True

    def _px_to_world_homography(self, u: float, v: float):
        pt = np.array([[[u, v]]], dtype=np.float64)
        w = cv2.perspectiveTransform(pt, self.H).reshape(2)
        return float(w[0]), float(w[1])

    def _px_to_world_ray(self, u: float, v: float, z_plane: float):
        pt = np.array([[[u, v]]], dtype=np.float64)
        norm_xy = cv2.undistortPoints(pt, self.K, self.D).reshape(2)
        d_cam = np.array([norm_xy[0], norm_xy[1], 1.0], dtype=np.float64)
        d_w = self.R.T @ d_cam
        if abs(d_w[2]) < 1e-6:
            return self._px_to_world_homography(u, v)
        s = (z_plane - self.C_w[2]) / d_w[2]
        p_w = self.C_w + s * d_w
        return float(p_w[0]), float(p_w[1])

    def _world_to_px(self, x: float, y: float, z: float = None):
        if self.rvec is not None and self.K is not None:
            zp = self.z_mat if z is None else z
            pt3 = np.array([[[x, y, zp]]], dtype=np.float64)
            px, _ = cv2.projectPoints(pt3, self.rvec, self.tvec, self.K, self.D)
            return int(round(px[0, 0, 0])), int(round(px[0, 0, 1]))
        pt = np.array([[[x, y]]], dtype=np.float64)
        px = cv2.perspectiveTransform(pt, self.H_inv).reshape(2)
        return int(round(px[0])), int(round(px[1]))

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
        # Slightly padded union of z_mat and cylinder top plane so edge cylinders are never clipped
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
                    "raw_homography_x": round(raw_x, 5),
                    "raw_homography_y": round(raw_y, 5),
                    "bbox": [int(bx), int(by), int(bw), int(bh)],
                    "calibrated": bool(self.calib_locked),
                    "z_eff_m": round(self.z_eff, 4),
                    "reproj_err_px": round(self.reproj_err_px, 3) if self.reproj_err_px is not None else None,
                })

        detections.sort(key=lambda d: d["r"])
        return detections

    def _draw_debug(self, bgr: np.ndarray, detections: list):
        vis = bgr.copy()

        # Draw ArUco detections
        if self.last_corners is not None and self.last_ids is not None:
            cv2.aruco.drawDetectedMarkers(vis, self.last_corners)
            for c, mid in zip(self.last_corners, self.last_ids.flatten()):
                cx, cy = int(round(c[0][:, 0].mean())), int(round(c[0][:, 1].mean()))
                cv2.putText(vis, f"ID {int(mid)}", (cx - 22, cy - 28),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 200, 0), 2, cv2.LINE_AA)

        # Draw Active Pickup Zone boundary on z = z_mat
        if self.H is not None:
            thetas = np.linspace(math.radians(self.th_min_deg), math.radians(self.th_max_deg), 90)
            pts = [self._world_to_px(self.r_max * math.cos(t), self.r_max * math.sin(t), self.z_mat) for t in thetas]
            pts += [self._world_to_px(self.r_min * math.cos(t), self.r_min * math.sin(t), self.z_mat) for t in reversed(thetas)]
            cv2.polylines(vis, [np.array(pts, dtype=np.int32)], True, (0, 180, 0), 2, cv2.LINE_AA)

        # Draw detections
        draw_colors = {
            "red": (40, 40, 255),
            "green": (40, 200, 40),
            "blue": (255, 110, 40),
        }
        for d in detections:
            col = draw_colors.get(d["color"], (0, 255, 255))
            bx, by, bw, bh = d["bbox"]
            cv2.rectangle(vis, (bx, by), (bx + bw, by + bh), col, 2)
            # Raw homography point (small magenta cross) vs parallax-corrected point (filled dot)
            ru, rv = self._world_to_px(d["raw_homography_x"], d["raw_homography_y"], self.z_mat)
            cu, cv_ = int(round(d["u"])), int(round(d["v"]))
            cv2.line(vis, (ru, rv), (cu, cv_), (255, 0, 255), 1, cv2.LINE_AA)
            cv2.drawMarker(vis, (ru, rv), (255, 0, 255), cv2.MARKER_TILTED_CROSS, 10, 1)
            cv2.circle(vis, (cu, cv_), 4, (255, 255, 255), -1)
            cv2.circle(vis, (cu, cv_), 2, col, -1)
            lbl = f"{d['color']} ({d['x']*1000:.1f},{d['y']*1000:.1f})mm"
            cv2.putText(vis, lbl, (bx - 28, max(20, by - 8)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.50, (0, 0, 0), 3, cv2.LINE_AA)
            cv2.putText(vis, lbl, (bx - 28, max(20, by - 8)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.50, col, 1, cv2.LINE_AA)

        # Status banner
        status = (
            f"CALIB: {'LOCKED' if self.calib_locked else 'SEARCHING'} | "
            f"C_w=({self.C_w[0]:.3f},{self.C_w[1]:.3f},{self.C_w[2]:.3f})m | "
            f"reproj={self.reproj_err_px:.2f}px | z_eff={self.z_eff*1000:.0f}mm | det={len(detections)}"
            if self.C_w is not None and self.reproj_err_px is not None
            else f"CALIB: WAITING FOR 4 ARUCO MARKERS + CameraInfo"
        )
        cv2.rectangle(vis, (8, 8), (820, 34), (20, 25, 30), -1)
        cv2.putText(vis, status, (14, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.52, (220, 255, 220), 1, cv2.LINE_AA)
        return vis

    def _image_cb(self, msg: Image):
        try:
            bgr = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except Exception as exc:
            self.get_logger().warning(f"imgmsg_to_cv2 failed: {exc}")
            return

        gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
        self._update_calibration(gray)

        if self.H is None:
            if self.publish_debug:
                dbg = self._draw_debug(bgr, [])
                out_msg = self.bridge.cv2_to_imgmsg(dbg, encoding="bgr8")
                out_msg.header = msg.header
                self.debug_pub.publish(out_msg)
            return

        detections = self._detect_cylinders(bgr)
        # Emit clean JSON list compatible with pick_and_place_node /detected_objects subscriber
        # Strip internal bbox from JSON payload if compact, keep all requested fields
        payload = [{k: v for k, v in d.items() if k != "bbox"} for d in detections]
        smsg = String()
        smsg.data = json.dumps(payload)
        self.det_pub.publish(smsg)

        if self.publish_debug:
            dbg = self._draw_debug(bgr, detections)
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
