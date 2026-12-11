"""
Intel RealSense D455C + MediaPipe Arm & 21-Finger 3D Tracker (v7.3 - Low-Latency Turbo)
=========================================================================================
Major Upgrades in v7.3:
  1. Low-Latency Turbo Pipeline:
     - Eliminates full-frame CPU rs.align overhead by projecting ONLY the 5 tracked joint
       pixels from Color -> Depth -> Color via exact D455C factory extrinsics/intrinsics.
     - Drains queued RealSense frames (poll_for_frames) and dispatches immediate UDP
       packets directly from the PoseLandmarker async callback paired with its exact frame.
     - Removes redundant Python-side wrist EMA double-filtering in Turbo mode so Unity
       handles all smoothing + velocity lead prediction in one clean stage.
     - Configures short manual RGB exposure (auto_exposure_priority=0 + 6 ms shutter +
       brightness guard) to prevent motion blur during fast arm swings.
  2. Preserves Windows 11 / ROG NUC startup stability (frames_queue_size=4, global_time_enabled=0)
     and dual-arm + 21-finger 664-byte UDP streaming (166 floats including python_latency_ms).
"""

import os
import socket
import struct
import sys
import threading
import time
import urllib.request
import numpy as np
import cv2
import mediapipe as mp
from mediapipe.tasks import python
from mediapipe.tasks.python import vision

try:
    import msvcrt
except ImportError:
    msvcrt = None

try:
    import pyrealsense2 as rs
except ImportError:
    print("[ERROR] pyrealsense2 not installed! Run: pip install pyrealsense2")
    sys.exit(1)

# ================= CONFIGURATION =================
UDP_IP = "127.0.0.1"
UDP_PORT = 5055

# 0 = Right Arm Only (Fast 1-Hand tracker), 1 = Left Arm Only (Fast 1-Hand tracker), 2 = Both Arms
INITIAL_ARM_MODE = 0
SHOW_DEBUG_WINDOW = False

TURBO_LOW_LATENCY = True
ENABLE_SHORT_RGB_EXPOSURE = True
SHORT_RGB_EXPOSURE_100US = 60  # 6.0 ms manual shutter prevents fast-swing motion blur
SHORT_RGB_GAIN = 96

MIN_DEPTH_M = 0.22
MAX_DEPTH_M = 2.50

MAX_SHOULDER_SPEED_MPS = 1.8
MAX_ELBOW_SPEED_MPS = 6.5
MAX_WRIST_SPEED_MPS = 12.0

POSE_MODEL_URL = "https://storage.googleapis.com/mediapipe-models/pose_landmarker/pose_landmarker_lite/float16/latest/pose_landmarker_lite.task"
HAND_MODEL_URL = "https://storage.googleapis.com/mediapipe-models/hand_landmarker/hand_landmarker/float16/latest/hand_landmarker.task"

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
POSE_MODEL_PATH = os.path.join(SCRIPT_DIR, "pose_landmarker_lite.task")
HAND_MODEL_PATH = os.path.join(SCRIPT_DIR, "hand_landmarker.task")


def ensure_models():
    if not os.path.exists(POSE_MODEL_PATH):
        print("[Setup] Downloading PoseLandmarker Lite model...")
        urllib.request.urlretrieve(POSE_MODEL_URL, POSE_MODEL_PATH)
    if not os.path.exists(HAND_MODEL_PATH):
        print("[Setup] Downloading HandLandmarker (21-Finger) model...")
        urllib.request.urlretrieve(HAND_MODEL_URL, HAND_MODEL_PATH)


def _configure_realsense_sensor_options(dev):
    """Apply pre-start sensor options to prevent Windows 11 FrameServer sync stalls."""
    for sensor in dev.query_sensors():
        if sensor.supports(rs.option.frames_queue_size):
            try:
                sensor.set_option(rs.option.frames_queue_size, 4)
            except Exception:
                pass
        if sensor.supports(rs.option.global_time_enabled):
            try:
                sensor.set_option(rs.option.global_time_enabled, 0)
            except Exception:
                pass


def _find_color_sensor(dev):
    for sensor in dev.query_sensors():
        try:
            if hasattr(sensor, "is_color_sensor") and sensor.is_color_sensor():
                return sensor
        except Exception:
            pass
    for sensor in dev.query_sensors():
        try:
            if hasattr(sensor, "is_depth_sensor") and not sensor.is_depth_sensor():
                return sensor
        except Exception:
            pass
    return None


def _clamp_sensor_option(sensor, option, value):
    r = sensor.get_option_range(option)
    return float(max(r.min, min(r.max, value))), r


def _configure_rgb_low_latency(dev, enable_short_exposure: bool, exposure_100us: float = SHORT_RGB_EXPOSURE_100US, gain: float = SHORT_RGB_GAIN):
    """Lock constant frame cadence (auto_exposure_priority=0) and optional fast manual shutter."""
    rgb_sensor = _find_color_sensor(dev)
    if rgb_sensor is None:
        return None

    if rgb_sensor.supports(rs.option.auto_exposure_priority):
        try:
            rgb_sensor.set_option(rs.option.auto_exposure_priority, 0)
        except Exception:
            pass

    if enable_short_exposure:
        if rgb_sensor.supports(rs.option.enable_auto_exposure):
            try:
                rgb_sensor.set_option(rs.option.enable_auto_exposure, 0)
            except Exception:
                pass
        if rgb_sensor.supports(rs.option.exposure):
            try:
                clamped_exp, _ = _clamp_sensor_option(rgb_sensor, rs.option.exposure, exposure_100us)
                rgb_sensor.set_option(rs.option.exposure, clamped_exp)
            except Exception:
                pass
        if rgb_sensor.supports(rs.option.gain):
            try:
                clamped_gain, _ = _clamp_sensor_option(rgb_sensor, rs.option.gain, gain)
                rgb_sensor.set_option(rs.option.gain, clamped_gain)
            except Exception:
                pass
        print(f"[RealSense] Low-Latency Manual RGB Exposure ON ({exposure_100us * 0.1:.1f} ms, gain={gain:.0f})")
    else:
        if rgb_sensor.supports(rs.option.enable_auto_exposure):
            try:
                rgb_sensor.set_option(rs.option.enable_auto_exposure, 1)
            except Exception:
                pass
        print("[RealSense] RGB Auto-Exposure ON (auto_exposure_priority=0)")
    return rgb_sensor


class ColorToDepthProjector:
    """
    Replaces full-frame CPU rs.align(color) (~307k pixels/frame) by projecting ONLY the
    tracked joint pixels from Color coordinates -> Depth pixel coordinates -> back to
    Color-frame metric depth via factory extrinsics & intrinsics.
    """

    def __init__(self, profile):
        self.enabled = False
        self.color_intrinsics = None
        self.depth_intrinsics = None
        self.c2d_extr = None
        self.d2c_extr = None
        try:
            color_stream = profile.get_stream(rs.stream.color).as_video_stream_profile()
            depth_stream = profile.get_stream(rs.stream.depth).as_video_stream_profile()
            self.color_intrinsics = color_stream.get_intrinsics()
            self.depth_intrinsics = depth_stream.get_intrinsics()
            self.c2d_extr = color_stream.get_extrinsics_to(depth_stream)
            self.d2c_extr = depth_stream.get_extrinsics_to(color_stream)
            self.enabled = True
        except Exception as ex:
            print(f"[RealSense] Pixel-only projector fallback (direct aligned sampling): {ex}")

    def _project_color_pixel_to_depth_pixel(self, u_c: float, v_c: float, z_guess: float):
        pt_color = rs.rs2_deproject_pixel_to_point(self.color_intrinsics, [float(u_c), float(v_c)], float(z_guess))
        pt_depth = rs.rs2_transform_point_to_point(self.c2d_extr, pt_color)
        uv_depth = rs.rs2_project_point_to_pixel(self.depth_intrinsics, pt_depth)
        return float(uv_depth[0]), float(uv_depth[1])

    def _depth_pixel_to_color_z(self, u_d: float, v_d: float, d_val: float) -> float:
        pt_depth = rs.rs2_deproject_pixel_to_point(self.depth_intrinsics, [float(u_d), float(v_d)], float(d_val))
        pt_color = rs.rs2_transform_point_to_point(self.d2c_extr, pt_depth)
        return float(pt_color[2])

    @staticmethod
    def _sample_patch_raw(depth_image_raw: np.ndarray, min_raw: int, max_raw: int, u: int, v: int, patch_radius: int):
        h, w = depth_image_raw.shape
        u0, u1 = max(0, u - patch_radius), min(w, u + patch_radius + 1)
        v0, v1 = max(0, v - patch_radius), min(h, v + patch_radius + 1)
        if u0 >= u1 or v0 >= v1:
            return np.empty(0, dtype=depth_image_raw.dtype)
        patch = depth_image_raw[v0:v1, u0:u1]
        return patch[(patch > min_raw) & (patch < max_raw)]

    def sample_color_pixels_depth(
        self,
        depth_image_raw: np.ndarray,
        depth_scale: float,
        pixel_list,
        z_prior: float,
        max_valid_z: float,
        patch_radius: int = 4,
        percentile: float = 30.0,
        min_samples: int = 3,
    ) -> float:
        z_max = min(MAX_DEPTH_M, float(max_valid_z))
        if z_max <= MIN_DEPTH_M + 0.05:
            z_max = MAX_DEPTH_M
        min_raw = int(MIN_DEPTH_M / depth_scale)
        max_raw = int(z_max / depth_scale)
        z_est = float(np.clip(z_prior, MIN_DEPTH_M + 0.05, MAX_DEPTH_M - 0.1))

        if not self.enabled:
            h_raw, w_raw = depth_image_raw.shape
            c_w = self.color_intrinsics.width if self.color_intrinsics is not None else w_raw
            c_h = self.color_intrinsics.height if self.color_intrinsics is not None else h_raw
            sx = w_raw / max(float(c_w), 1.0)
            sy = h_raw / max(float(c_h), 1.0)
            samples = []
            for u_c, v_c in pixel_list:
                valid = self._sample_patch_raw(depth_image_raw, min_raw, max_raw, int(u_c * sx), int(v_c * sy), patch_radius)
                if valid.size > 0:
                    samples.append(valid)
            if not samples:
                return 0.0
            merged = np.concatenate(samples)
            if merged.size < min_samples:
                return 0.0
            return float(np.percentile(merged, percentile)) * depth_scale

        # Pass 1: Project using z_prior, then 1 fixed-point pass if depth diverges > 3 cm
        color_z_samples = []
        for u_c, v_c in pixel_list:
            u_d, v_d = self._project_color_pixel_to_depth_pixel(u_c, v_c, z_est)
            valid = self._sample_patch_raw(depth_image_raw, min_raw, max_raw, int(round(u_d)), int(round(v_d)), patch_radius)
            if valid.size < min_samples:
                continue
            d1 = float(np.percentile(valid, percentile)) * depth_scale
            if abs(d1 - z_est) > 0.03 and MIN_DEPTH_M <= d1 <= z_max:
                u_d2, v_d2 = self._project_color_pixel_to_depth_pixel(u_c, v_c, d1)
                valid2 = self._sample_patch_raw(depth_image_raw, min_raw, max_raw, int(round(u_d2)), int(round(v_d2)), patch_radius)
                if valid2.size >= min_samples:
                    d2 = float(np.percentile(valid2, percentile)) * depth_scale
                    z_col = self._depth_pixel_to_color_z(u_d2, v_d2, d2)
                    if MIN_DEPTH_M <= z_col <= z_max:
                        color_z_samples.append(z_col)
                        continue
            z_col = self._depth_pixel_to_color_z(u_d, v_d, d1)
            if MIN_DEPTH_M <= z_col <= z_max:
                color_z_samples.append(z_col)

        if not color_z_samples:
            return 0.0
        return float(np.min(color_z_samples) if len(color_z_samples) > 1 else color_z_samples[0])


def start_realsense_with_best_profile(pipeline: rs.pipeline, profile_tier: int = 0):
    ctx = rs.context()
    devices = ctx.query_devices()
    if len(devices) == 0:
        raise RuntimeError(
            "No Intel RealSense device detected! Please check:\n"
            "  1. The D455C USB cable is plugged into a USB 3.0 / Thunderbolt port.\n"
            "  2. Windows Settings -> Privacy & security -> Camera -> 'Camera access' & 'Let desktop apps access your camera' are ON."
        )

    dev = devices[0]
    dev_name = dev.get_info(rs.camera_info.name) if dev.supports(rs.camera_info.name) else "Unknown RealSense"
    usb_type = dev.get_info(rs.camera_info.usb_type_descriptor) if dev.supports(rs.camera_info.usb_type_descriptor) else "Unknown"
    serial = dev.get_info(rs.camera_info.serial_number) if dev.supports(rs.camera_info.serial_number) else "Unknown"
    fw_ver = dev.get_info(rs.camera_info.firmware_version) if dev.supports(rs.camera_info.firmware_version) else "Unknown"

    print(f"[RealSense] Found Device: {dev_name} (S/N: {serial}, FW: {fw_ver}) on USB {usb_type}")

    is_usb2 = str(usb_type).startswith("2")
    effective_tier = int(profile_tier)
    if is_usb2:
        print(
            "[RealSense] WARNING: USB 2.1 connection detected! "
            "Flip the USB-C plug 180 deg on the D455 or move to a BLUE/USB-C 3.2 port for USB 3.2 speed."
        )
        effective_tier = max(effective_tier, 1)

    _configure_realsense_sensor_options(dev)

    if effective_tier <= 0:
        # Tier 0: High-bandwidth USB 3.2
        candidates = [
            (640, 480, 640, 480, 60),
            (640, 480, 640, 480, 30),
            (480, 270, 424, 240, 30),
        ]
    elif effective_tier == 1:
        # Tier 1: ROG NUC / Shared USB 3.2 Safe or USB 2.1 attempt 1
        if is_usb2:
            candidates = [
                (480, 270, 424, 240, 30),
                (480, 270, 640, 360, 15),
                (640, 480, 640, 480, 30),
                (424, 240, 424, 240, 30),
            ]
        else:
            candidates = [
                (640, 480, 640, 480, 30),
                (480, 270, 640, 480, 30),
                (424, 240, 424, 240, 30),
            ]
    else:
        # Tier 2: USB 2.1 ultra-low-bandwidth rescue (native D455 480x270 depth + 424x240 color)
        candidates = [
            (480, 270, 424, 240, 15),
            (480, 270, 424, 240, 6),
            (424, 240, 424, 240, 6),
            (480, 270, 640, 480, 6),
            (640, 480, 640, 480, 15),
        ]

    for dw, dh, cw, ch, fps in candidates:
        cfg = rs.config()
        cfg.enable_device(serial)
        cfg.enable_stream(rs.stream.depth, dw, dh, rs.format.z16, fps)
        cfg.enable_stream(rs.stream.color, cw, ch, rs.format.bgr8, fps)
        if cfg.can_resolve(pipeline):
            print(f"[RealSense] Tier {effective_tier} profile: Depth {dw}x{dh} + Color {cw}x{ch} @ {fps} FPS")
            return pipeline.start(cfg), effective_tier

    cfg = rs.config()
    cfg.enable_device(serial)
    cfg.enable_stream(rs.stream.depth)
    cfg.enable_stream(rs.stream.color, rs.format.bgr8)
    return pipeline.start(cfg), effective_tier


def _hardware_reset_first_device():
    print("[RealSense] Performing USB Hardware Reset on D455C sensor (waiting 4.5s to re-enumerate)...")
    try:
        ctx = rs.context()
        if len(ctx.query_devices()) > 0:
            ctx.query_devices()[0].hardware_reset()
            time.sleep(4.5)
    except Exception as reset_err:
        print(f"[RealSense] Hardware reset warning: {reset_err}")


def _diagnose_single_streams():
    """Runs a 2.5s Depth-only vs Color-only probe to isolate USB power vs Windows FrameServer locks."""
    print("[RealSense Diagnostic] Probing single-stream Depth vs Color independently...")
    depth_ok = False
    color_ok = False

    def _probe(is_depth: bool):
        p = rs.pipeline()
        cfg = rs.config()
        try:
            ctx = rs.context()
            devs = ctx.query_devices()
            if len(devs) == 0:
                return False
            serial = devs[0].get_info(rs.camera_info.serial_number)
            cfg.enable_device(serial)
            if is_depth:
                cfg.enable_stream(rs.stream.depth, 480, 270, rs.format.z16, 15)
                if not cfg.can_resolve(p):
                    cfg = rs.config()
                    cfg.enable_device(serial)
                    cfg.enable_stream(rs.stream.depth)
            else:
                cfg.enable_stream(rs.stream.color, 424, 240, rs.format.bgr8, 15)
                if not cfg.can_resolve(p):
                    cfg = rs.config()
                    cfg.enable_device(serial)
                    cfg.enable_stream(rs.stream.color, 640, 480, rs.format.bgr8, 15)
                    if not cfg.can_resolve(p):
                        cfg = rs.config()
                        cfg.enable_device(serial)
                        cfg.enable_stream(rs.stream.color, rs.format.bgr8)
            p.start(cfg)
            f = p.wait_for_frames(timeout_ms=2500)
            ok = bool(f.get_depth_frame() if is_depth else f.get_color_frame())
            p.stop()
            return ok
        except Exception as ex:
            print(f"[RealSense Diagnostic] {'Depth' if is_depth else 'Color'}-only probe failed: {ex}")
            try:
                p.stop()
            except Exception:
                pass
            return False

    depth_ok = _probe(True)
    color_ok = _probe(False)
    if depth_ok and not color_ok:
        verdict = "VERDICT: Depth OK, RGB Color BLOCKED -> Windows Privacy/FrameServer or another app is locking the RGB camera! Run 'Restart-Service FrameServer -Force' as Admin & enable Camera Privacy."
    elif color_ok and not depth_ok:
        verdict = "VERDICT: RGB Color OK, Depth FAILED -> USB 2.1 brownout/IR projector power or Depth driver issue. Use a BLUE USB 3.2 port or flip USB-C plug 180 deg."
    elif depth_ok and color_ok:
        verdict = "VERDICT: Single streams work individually, dual-stream starved -> USB 2.1 bandwidth limit! Flip USB-C plug 180 deg on D455 or use a certified USB 3.2 port/cable."
    else:
        verdict = "VERDICT: BOTH Depth & Color failed -> USB cable/port deadlocked or Windows FrameServer wedged. Unplug camera, run 'Restart-Service FrameServer -Force' (or reboot), and try another cable/port."
    print(f"[RealSense Diagnostic] {verdict}")
    return verdict


def start_and_verify_first_frame(pipeline: rs.pipeline, start_tier: int = 0):
    """
    Starts the RealSense pipeline and verifies 5 consecutive Depth+Color frames
    to catch the Windows 11 / ROG NUC '1-frame then stall' bug immediately during startup.
    Automatically hardware-resets and advances tiers (never repeating the same tier).
    """
    tier = int(start_tier)
    tried_tiers = set()
    while tier <= 2:
        if tier in tried_tiers:
            tier += 1
            continue
        profile, effective_tier = start_realsense_with_best_profile(pipeline, profile_tier=tier)
        tried_tiers.add(effective_tier)
        try:
            print(f"[RealSense] Verifying 5 consecutive frames on Tier {effective_tier}...")
            for f_idx in range(5):
                frames = pipeline.wait_for_frames(timeout_ms=3000)
                if not frames or not frames.get_depth_frame() or not frames.get_color_frame():
                    raise RuntimeError(f"Incomplete frameset at warmup frame {f_idx + 1}/5")
            print(f"[RealSense] Stream verified healthy (5/5 frames) on Tier {effective_tier}!")
            return profile, effective_tier
        except RuntimeError as e:
            print(f"[RealSense] Warmup/stream check failed on Tier {effective_tier}: {e}")
            try:
                pipeline.stop()
            except Exception:
                pass
            _hardware_reset_first_device()
            tier = effective_tier + 1

    verdict = _diagnose_single_streams()
    raise RuntimeError(
        "RealSense D455C could not sustain 5 consecutive frames across all bandwidth tiers!\n"
        f"{verdict}"
    )


class KinematicArmState:
    """
    v7.0 Metric Stereo-Depth Hand/Wrist Fusion + Torso Kalman Sensor Fusion.
    Reconstructs the true metric 3D wrist position from aligned D455C foreground
    stereo depth (Huber-gated against its own Kalman state, avoiding MediaPipe
    monocular Z bias and rigid-link reach clamping), while adapting physical
    limb lengths continuously.
    """
    BASE_UPPER_LEN = 0.28
    BASE_FORE_LEN = 0.25

    def __init__(self, is_right: bool):
        self.is_right = is_right
        self.indices = (12, 14, 16, 20, 18) if is_right else (11, 13, 15, 19, 17)

        # 1D Kalman state for Torso/Shoulder depth (meters)
        self.torso_z_est = 0.70
        self.torso_z_var = 0.05
        self.torso_z_q = 0.0002
        self.torso_z_r = 0.015

        # Dedicated 1D Kalman state for true Stereo Wrist depth (meters)
        self.wrist_z_est = None
        self.wrist_z_var = 0.04
        self.wrist_z_q = 0.0025
        self.wrist_z_r = 0.008

        # Adaptive metric limb lengths (meters)
        self.est_upper_len = self.BASE_UPPER_LEN
        self.est_fore_len = self.BASE_FORE_LEN
        self.est_arm_scale = 1.0

        # Smoothed relative depth delta for Elbow only
        self.rel_elbow_z_smooth = 0.0

        # Low-bandwidth 3D state for Shoulder & responsive metric Wrist in camera space
        self.shoulder_cam_pos = None
        self.wrist_cam_pos = None

        # Unit bone direction vectors & kinematic state
        self.prev_u_upper = None
        self.prev_u_fore = None
        self.prev_pts = None
        self.prev_vel = [np.zeros(3, dtype=np.float32) for _ in range(5)]
        self.prev_time = None

    @staticmethod
    def sample_depth(depth_image_raw: np.ndarray, depth_scale: float, u: int, v: int, patch_radius: int = 3) -> float:
        h, w = depth_image_raw.shape
        u0, u1 = max(0, u - patch_radius), min(w, u + patch_radius + 1)
        v0, v1 = max(0, v - patch_radius), min(h, v + patch_radius + 1)
        patch = depth_image_raw[v0:v1, u0:u1]
        valid = patch[(patch > int(MIN_DEPTH_M / depth_scale)) & (patch < int(MAX_DEPTH_M / depth_scale))]
        if valid.size < 3:
            return 0.0
        return float(np.percentile(valid, 35)) * depth_scale

    @staticmethod
    def sample_foreground_depth(
        depth_image_raw: np.ndarray,
        depth_scale: float,
        pixel_list,
        max_valid_z: float,
        patch_radius: int = 4,
    ) -> float:
        h, w = depth_image_raw.shape
        z_max = min(MAX_DEPTH_M, float(max_valid_z))
        if z_max <= MIN_DEPTH_M + 0.05:
            z_max = MAX_DEPTH_M
        min_raw = int(MIN_DEPTH_M / depth_scale)
        max_raw = int(z_max / depth_scale)

        samples = []
        for u, v in pixel_list:
            u0, u1 = max(0, u - patch_radius), min(w, u + patch_radius + 1)
            v0, v1 = max(0, v - patch_radius), min(h, v + patch_radius + 1)
            patch = depth_image_raw[v0:v1, u0:u1]
            valid = patch[(patch > min_raw) & (patch < max_raw)]
            if valid.size > 0:
                samples.append(valid)

        if not samples:
            return 0.0
        merged = np.concatenate(samples)
        if merged.size < 4:
            return 0.0
        return float(np.percentile(merged, 30)) * depth_scale

    @staticmethod
    def _normalize_vec(v: np.ndarray, fallback: np.ndarray) -> np.ndarray:
        norm = float(np.linalg.norm(v))
        if norm > 1e-5:
            return (v / norm).astype(np.float32)
        return fallback.copy()

    def update(self, norm_lms, world_lms, depth_image_raw: np.ndarray, depth_scale: float, intrinsics, now_sec: float, projector: ColorToDepthProjector = None, turbo_mode: bool = TURBO_LOW_LATENCY):
        w = getattr(intrinsics, "width", depth_image_raw.shape[1])
        h = getattr(intrinsics, "height", depth_image_raw.shape[0])
        dt = 0.016 if self.prev_time is None else max(0.002, min(0.15, now_sec - self.prev_time))
        self.prev_time = now_sec

        px_coords = []
        vis_list = []
        for idx in self.indices:
            lm = norm_lms[idx]
            u = int(np.clip(lm.x * w, 0, w - 1))
            v = int(np.clip(lm.y * h, 0, h - 1))
            px_coords.append((u, v))
            vis_list.append(float(lm.visibility))

        # 1. 1D Kalman Filter on Shoulder/Torso Depth using wider 11x11 patch (patch_radius=5)
        u_s, v_s = px_coords[0]
        if projector is not None:
            d_shoulder = projector.sample_color_pixels_depth(
                depth_image_raw, depth_scale, [(u_s, v_s)],
                z_prior=self.torso_z_est, max_valid_z=MAX_DEPTH_M, patch_radius=5, percentile=35.0, min_samples=3
            )
        else:
            d_shoulder = self.sample_depth(depth_image_raw, depth_scale, u_s, v_s, patch_radius=5)

        self.torso_z_var += self.torso_z_q
        if MIN_DEPTH_M <= d_shoulder <= MAX_DEPTH_M:
            # Huber-bounded innovation so sudden arm/hand pass over shoulder never pulls torso depth
            innov_z = float(np.clip(d_shoulder - self.torso_z_est, -0.05, 0.05))
            r_adapt = self.torso_z_r / max(vis_list[0] ** 2, 0.15)
            k_z = self.torso_z_var / (self.torso_z_var + r_adapt)
            self.torso_z_est += k_z * innov_z
            self.torso_z_var *= (1.0 - k_z)

        # Deproject Shoulder at Kalman-filtered torso_z_est and apply low-bandwidth 3D state filter
        s_deproj = np.array(
            rs.rs2_deproject_pixel_to_point(intrinsics, [float(u_s), float(v_s)], float(self.torso_z_est)),
            dtype=np.float32,
        )
        if self.shoulder_cam_pos is None:
            self.shoulder_cam_pos = s_deproj.copy()
        else:
            s_diff = s_deproj - self.shoulder_cam_pos
            s_dist = float(np.linalg.norm(s_diff))
            max_s_step = MAX_SHOULDER_SPEED_MPS * dt
            if s_dist > max_s_step and s_dist > 1e-5:
                s_diff = s_diff * (max_s_step / s_dist)
            self.shoulder_cam_pos = self.shoulder_cam_pos + 0.25 * s_diff

        s_mp = world_lms[self.indices[0]]
        w_mp = world_lms[self.indices[2]]
        mp_wrist_rel_vec = np.array([w_mp.x - s_mp.x, w_mp.y - s_mp.y, w_mp.z - s_mp.z], dtype=np.float32)
        mp_wrist_rel_z = float(mp_wrist_rel_vec[2])

        # 2. Dedicated 1D Kalman Filter on True Metric Stereo Wrist Depth
        u_w, v_w = px_coords[2]
        u_i, v_i = px_coords[3]
        u_p, v_p = px_coords[4]
        u_palm = int((u_w + u_i + u_p) / 3.0)
        v_palm = int((v_w + v_i + v_p) / 3.0)

        if self.wrist_z_est is None:
            self.wrist_z_est = max(MIN_DEPTH_M, self.torso_z_est + mp_wrist_rel_z)

        if projector is not None:
            d_wrist = projector.sample_color_pixels_depth(
                depth_image_raw, depth_scale, [(u_w, v_w), (u_palm, v_palm)],
                z_prior=self.wrist_z_est, max_valid_z=self.torso_z_est + 0.35, patch_radius=4, percentile=30.0, min_samples=3
            )
        else:
            d_wrist = self.sample_foreground_depth(
                depth_image_raw, depth_scale, [(u_w, v_w), (u_palm, v_palm)],
                max_valid_z=self.torso_z_est + 0.35, patch_radius=4
            )

        wz_q = 0.025 if turbo_mode else self.wrist_z_q
        wz_r = 0.004 if turbo_mode else self.wrist_z_r
        wz_huber = 0.28 if turbo_mode else 0.12

        self.wrist_z_var += wz_q
        wrist_depth_valid = False
        if MIN_DEPTH_M <= d_wrist <= MAX_DEPTH_M:
            cand_wrist = np.array(
                rs.rs2_deproject_pixel_to_point(intrinsics, [float(u_w), float(v_w)], float(d_wrist)),
                dtype=np.float32,
            )
            if float(np.linalg.norm(cand_wrist - self.shoulder_cam_pos)) < 0.85:
                innov_w = float(np.clip(d_wrist - self.wrist_z_est, -wz_huber, wz_huber))
                vis_w_safe = max(vis_list[2], 0.25)
                r_adapt_w = wz_r / (vis_w_safe ** 2)
                k_w = self.wrist_z_var / (self.wrist_z_var + r_adapt_w)
                self.wrist_z_est += k_w * innov_w
                self.wrist_z_var *= (1.0 - k_w)
                wrist_depth_valid = True

        if not wrist_depth_valid:
            mp_abs_z = max(MIN_DEPTH_M, self.torso_z_est + mp_wrist_rel_z)
            blend_mp = 0.25 if turbo_mode else 0.15
            self.wrist_z_est = (1.0 - blend_mp) * self.wrist_z_est + blend_mp * mp_abs_z

        self.wrist_z_est = float(np.clip(self.wrist_z_est, MIN_DEPTH_M, MAX_DEPTH_M))
        stereo_wrist = np.array(
            rs.rs2_deproject_pixel_to_point(intrinsics, [float(u_w), float(v_w)], float(self.wrist_z_est)),
            dtype=np.float32,
        )
        mp_wrist_world = self.shoulder_cam_pos + mp_wrist_rel_vec
        if wrist_depth_valid:
            fused_wrist = 0.85 * stereo_wrist + 0.15 * mp_wrist_world
        else:
            fused_wrist = 0.55 * stereo_wrist + 0.45 * mp_wrist_world

        # Guard reach bounds around shoulder without clamping to arbitrary fixed arm length
        sw_vec = fused_wrist - self.shoulder_cam_pos
        sw_dist = float(np.linalg.norm(sw_vec))
        if sw_dist > 0.78 and sw_dist > 1e-5:
            fused_wrist = self.shoulder_cam_pos + sw_vec * (0.78 / sw_dist)
        elif 1e-5 < sw_dist < 0.10:
            fused_wrist = self.shoulder_cam_pos + sw_vec * (0.10 / sw_dist)

        if self.wrist_cam_pos is None:
            self.wrist_cam_pos = fused_wrist.copy()
        elif turbo_mode:
            # Single-stage smoothing rule: pass metric wrist directly (Unity Kalman + CDSO handles smoothing + lead)
            w_diff = fused_wrist - self.wrist_cam_pos
            w_dist = float(np.linalg.norm(w_diff))
            max_w_step = MAX_WRIST_SPEED_MPS * dt
            if w_dist > max_w_step and w_dist > 1e-5:
                self.wrist_cam_pos = self.wrist_cam_pos + w_diff * (max_w_step / w_dist)
            else:
                self.wrist_cam_pos = fused_wrist.copy()
        else:
            w_diff = fused_wrist - self.wrist_cam_pos
            w_dist = float(np.linalg.norm(w_diff))
            max_w_step = 7.0 * dt
            if w_dist > max_w_step and w_dist > 1e-5:
                w_diff = w_diff * (max_w_step / w_dist)
            alpha_w = float(np.clip(0.78 * max(vis_list[2], 0.35), 0.25, 0.85))
            self.wrist_cam_pos = self.wrist_cam_pos + alpha_w * w_diff

        # 3. Elbow Depth & Direction Estimation + Adaptive Metric Limb Lengths
        e_mp = world_lms[self.indices[1]]
        mp_elbow_rel_vec = np.array([e_mp.x - s_mp.x, e_mp.y - s_mp.y, e_mp.z - s_mp.z], dtype=np.float32)
        mp_elbow_rel_z = float(mp_elbow_rel_vec[2])
        u_e, v_e = px_coords[1]
        if projector is not None:
            elbow_z_prior = max(MIN_DEPTH_M, self.torso_z_est + self.rel_elbow_z_smooth)
            d_elbow = projector.sample_color_pixels_depth(
                depth_image_raw, depth_scale, [(u_e, v_e)],
                z_prior=elbow_z_prior, max_valid_z=self.torso_z_est + 0.35, patch_radius=3, percentile=30.0, min_samples=3
            )
        else:
            d_elbow = self.sample_foreground_depth(
                depth_image_raw, depth_scale, [(u_e, v_e)],
                max_valid_z=self.torso_z_est + 0.35, patch_radius=3
            )

        elbow_depth_valid = False
        el_huber = 0.20 if turbo_mode else 0.10
        el_alpha = 0.70 if turbo_mode else 0.35
        if MIN_DEPTH_M <= d_elbow <= MAX_DEPTH_M and abs(d_elbow - (self.torso_z_est + mp_elbow_rel_z)) < 0.25:
            d_rel_e = d_elbow - self.torso_z_est
            innov_e = float(np.clip(d_rel_e - self.rel_elbow_z_smooth, -el_huber, el_huber))
            self.rel_elbow_z_smooth += el_alpha * innov_e
            elbow_depth_valid = True
        else:
            mp_blend_e = 0.55 if turbo_mode else 0.30
            self.rel_elbow_z_smooth = mp_blend_e * mp_elbow_rel_z + (1.0 - mp_blend_e) * self.rel_elbow_z_smooth

        fused_elbow_z = max(MIN_DEPTH_M, self.torso_z_est + self.rel_elbow_z_smooth)
        cam_elbow_deproj = np.array(
            rs.rs2_deproject_pixel_to_point(intrinsics, [float(u_e), float(v_e)], float(fused_elbow_z)),
            dtype=np.float32,
        )
        raw_elbow_pos = (
            0.70 * cam_elbow_deproj + 0.30 * (self.shoulder_cam_pos + mp_elbow_rel_vec)
            if elbow_depth_valid
            else 0.45 * cam_elbow_deproj + 0.55 * (self.shoulder_cam_pos + mp_elbow_rel_vec)
        )

        raw_upper_vec = raw_elbow_pos - self.shoulder_cam_pos
        raw_fore_vec = self.wrist_cam_pos - raw_elbow_pos
        raw_upper_len = float(np.linalg.norm(raw_upper_vec))
        raw_fore_len = float(np.linalg.norm(raw_fore_vec))

        # Slowly adapt individual physical segment lengths when high-visibility stereo depth is present
        min_vis = min(vis_list[0], vis_list[1], vis_list[2])
        if min_vis > 0.65 and wrist_depth_valid and elbow_depth_valid:
            if 0.18 <= raw_upper_len <= 0.42:
                self.est_upper_len = 0.96 * self.est_upper_len + 0.04 * float(np.clip(raw_upper_len, 0.22, 0.38))
            if 0.16 <= raw_fore_len <= 0.38:
                self.est_fore_len = 0.96 * self.est_fore_len + 0.04 * float(np.clip(raw_fore_len, 0.20, 0.34))
            self.est_arm_scale = (self.est_upper_len + self.est_fore_len) / (self.BASE_UPPER_LEN + self.BASE_FORE_LEN)

        # 4. Reconstruct Shoulder (torso FK), Wrist (true metric 3D!), and consistent Elbow
        default_upper = np.array([0.15 if self.is_right else -0.15, -0.85, 0.40], dtype=np.float32)
        default_upper = self._normalize_vec(default_upper, np.array([0.0, -1.0, 0.0], dtype=np.float32))
        default_fore = np.array([0.0, -0.25, 0.95], dtype=np.float32)
        default_fore = self._normalize_vec(default_fore, np.array([0.0, 0.0, 1.0], dtype=np.float32))

        u_upper = self._normalize_vec(raw_upper_vec, self.prev_u_upper if self.prev_u_upper is not None else default_upper)
        u_fore = self._normalize_vec(raw_fore_vec, self.prev_u_fore if self.prev_u_fore is not None else default_fore)

        if self.prev_u_upper is None:
            self.prev_u_upper = u_upper
            self.prev_u_fore = u_fore
        else:
            vis_u = np.clip(0.5 * (vis_list[0] + vis_list[1]), 0.30, 1.0)
            vis_f = np.clip(0.5 * (vis_list[1] + vis_list[2]), 0.30, 1.0)
            gain_u = (0.90 if turbo_mode else 0.68) * vis_u
            gain_f = (0.92 if turbo_mode else 0.72) * vis_f
            self.prev_u_upper = self._normalize_vec((1.0 - gain_u) * self.prev_u_upper + gain_u * u_upper, u_upper)
            self.prev_u_fore = self._normalize_vec((1.0 - gain_f) * self.prev_u_fore + gain_f * u_fore, u_fore)

        fk_shoulder = self.shoulder_cam_pos
        fk_wrist = self.wrist_cam_pos

        # Keep fk_elbow consistent with shoulder & true metric fk_wrist using law-of-cosines triangle
        sw_final = fk_wrist - fk_shoulder
        d_sw = float(np.linalg.norm(sw_final))
        lu = self.est_upper_len
        lf = self.est_fore_len
        if d_sw > 1e-4:
            d_hat = sw_final / d_sw
            perp = self.prev_u_upper - float(np.dot(self.prev_u_upper, d_hat)) * d_hat
            perp_norm = float(np.linalg.norm(perp))
            if perp_norm > 1e-4:
                perp_hat = perp / perp_norm
            else:
                perp_hat = np.array([0.0, -1.0, 0.0], dtype=np.float32)

            if abs(lu - lf) + 0.02 <= d_sw <= (lu + lf - 0.005):
                cos_a = float(np.clip((lu * lu + d_sw * d_sw - lf * lf) / (2.0 * lu * d_sw), -1.0, 1.0))
                sin_a = float(np.sqrt(max(0.0, 1.0 - cos_a * cos_a)))
                fk_elbow = fk_shoulder + d_hat * (lu * cos_a) + perp_hat * (lu * sin_a)
            elif d_sw >= (lu + lf - 0.005):
                fk_elbow = fk_shoulder + d_hat * (d_sw * (lu / (lu + lf)))
            else:
                fk_elbow = fk_shoulder + self.prev_u_upper * lu
        else:
            fk_elbow = fk_shoulder + self.prev_u_upper * lu

        # Index (k=3) and Pinky (k=4) from MediaPipe relative wrist offsets anchored to true fk_wrist
        i_mp = world_lms[self.indices[3]]
        p_mp = world_lms[self.indices[4]]
        fk_index = fk_wrist + np.array([i_mp.x - w_mp.x, i_mp.y - w_mp.y, i_mp.z - w_mp.z], dtype=np.float32)
        fk_pinky = fk_wrist + np.array([p_mp.x - w_mp.x, p_mp.y - w_mp.y, p_mp.z - w_mp.z], dtype=np.float32)

        fk_pts = [fk_shoulder, fk_elbow, fk_wrist, fk_index, fk_pinky]

        if self.prev_pts is None:
            self.prev_pts = [pt.copy() for pt in fk_pts]
        else:
            for k in range(5):
                self.prev_vel[k] = 0.6 * ((fk_pts[k] - self.prev_pts[k]) / dt) + 0.4 * self.prev_vel[k]
                self.prev_pts[k] = fk_pts[k]

        depth_valid_flags = [MIN_DEPTH_M <= d_shoulder <= MAX_DEPTH_M, elbow_depth_valid, wrist_depth_valid]
        conf = (vis_list[0] + vis_list[1] + vis_list[2]) / 3.0
        valid_ratio = sum(1.0 for flag in depth_valid_flags if flag) / 3.0
        return [pt.tolist() for pt in self.prev_pts], conf, valid_ratio, px_coords


class FastArmAndHandTracker:
    def __init__(self):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._lock = threading.Lock()
        # arm_mode: 0 = Right Arm Only, 1 = Left Arm Only, 2 = Both Arms
        self.arm_mode = INITIAL_ARM_MODE
        self.turbo_mode = TURBO_LOW_LATENCY

        self.right_arm = KinematicArmState(is_right=True)
        self.left_arm = KinematicArmState(is_right=False)

        self.pose_norm_lms = None
        self.pose_world_lms = None
        self.has_new_pose = False
        self.pose_busy = False
        self.hand_busy = False

        # Exact paired depth/intrinsics context keyed by MediaPipe LIVE_STREAM dispatch
        self.pending_pose_ctx = None
        self.last_r_px = None
        self.last_l_px = None
        self.py_latency_ms = 0.0
        self.pose_fps_counter = 0

        # Dual 21-finger hand states: True = Right Hand, False = Left Hand
        self.hand_world = {True: None, False: None}
        self.hand_norm = {True: None, False: None}
        self.hand_last_time = {True: 0.0, False: 0.0}

    def on_pose_result(self, result: vision.PoseLandmarkerResult, output_image: mp.Image, timestamp_ms: int):
        try:
            if not result.pose_landmarks or not result.pose_world_landmarks:
                return
            pose_norm = result.pose_landmarks[0]
            pose_world = result.pose_world_landmarks[0]

            with self._lock:
                self.pose_norm_lms = pose_norm
                self.pose_world_lms = pose_world
                ctx = self.pending_pose_ctx

            if ctx is None:
                with self._lock:
                    self.has_new_pose = True
                return

            depth_img, d_scale, projector, intrinsics, now_sec, _ctx_ts, capture_perf_sec = ctx
            perf_now = time.perf_counter()

            r_pts, r_conf, r_dratio, r_px = self.right_arm.update(
                pose_norm, pose_world, depth_img, d_scale, intrinsics, now_sec,
                projector=projector, turbo_mode=self.turbo_mode
            )
            l_pts, l_conf, l_dratio, l_px = self.left_arm.update(
                pose_norm, pose_world, depth_img, d_scale, intrinsics, now_sec,
                projector=projector, turbo_mode=self.turbo_mode
            )

            with self._lock:
                r_hand_ok, r_hand_flat = self.get_hand_flat(True, perf_now)
                l_hand_ok, l_hand_flat = self.get_hand_flat(False, perf_now)
                self.last_r_px = r_px
                self.last_l_px = l_px

            inst_lat_ms = max(0.0, (time.perf_counter() - capture_perf_sec) * 1000.0)
            self.py_latency_ms = inst_lat_ms if self.py_latency_ms <= 0.01 else (0.8 * self.py_latency_ms + 0.2 * inst_lat_ms)

            self.send_dual_udp_packet(
                r_pts, r_conf, r_dratio, r_hand_ok, r_hand_flat,
                l_pts, l_conf, l_dratio, l_hand_ok, l_hand_flat,
                py_latency_ms=self.py_latency_ms,
            )

            with self._lock:
                self.pose_fps_counter += 1
                self.has_new_pose = True
        finally:
            self.pose_busy = False

    def on_single_hand_result(self, result: vision.HandLandmarkerResult, output_image: mp.Image, timestamp_ms: int):
        """Callback for ultra-fast 1-Hand Landmarker (zero palm-detector lag!)."""
        try:
            if not result.hand_world_landmarks or not result.hand_landmarks:
                return
            hand_lms = result.hand_landmarks[0]
            hw = hand_lms[0]
            with self._lock:
                is_right_target = (self.arm_mode == 0)
                if self.arm_mode == 2 and self.pose_norm_lms is not None:
                    rw = self.pose_norm_lms[16]
                    lw = self.pose_norm_lms[15]
                    dist_r = (hw.x - rw.x) ** 2 + (hw.y - rw.y) ** 2
                    dist_l = (hw.x - lw.x) ** 2 + (hw.y - lw.y) ** 2
                    is_right_target = (dist_r <= dist_l)

                self.hand_world[is_right_target] = result.hand_world_landmarks[0]
                self.hand_norm[is_right_target] = hand_lms
                self.hand_last_time[is_right_target] = time.perf_counter()
        finally:
            self.hand_busy = False

    def on_dual_hand_result(self, result: vision.HandLandmarkerResult, output_image: mp.Image, timestamp_ms: int):
        """Callback for 2-Hand Landmarker (used only when user toggles 'r' to BOTH ARMS mode)."""
        try:
            if not result.hand_world_landmarks or not result.hand_landmarks:
                return

            now = time.perf_counter()
            with self._lock:
                for idx, hand_lms in enumerate(result.hand_landmarks):
                    hw = hand_lms[0]
                    is_right_hand = True
                    if self.pose_norm_lms is not None:
                        rw = self.pose_norm_lms[16]
                        lw = self.pose_norm_lms[15]
                        dist_r = (hw.x - rw.x) ** 2 + (hw.y - rw.y) ** 2
                        dist_l = (hw.x - lw.x) ** 2 + (hw.y - lw.y) ** 2
                        is_right_hand = (dist_r <= dist_l)
                    self.hand_world[is_right_hand] = result.hand_world_landmarks[idx]
                    self.hand_norm[is_right_hand] = hand_lms
                    self.hand_last_time[is_right_hand] = now
        finally:
            self.hand_busy = False

    def get_hand_flat(self, is_right: bool, now: float):
        active = (self.hand_world[is_right] is not None) and ((now - self.hand_last_time[is_right]) < 0.25)
        if not active:
            return False, [0.0] * 63
        hw_list = self.hand_world[is_right]
        hw0 = hw_list[0]
        flat = []
        for lm in hw_list:
            flat.extend([float(lm.x - hw0.x), float(lm.y - hw0.y), float(lm.z - hw0.z)])
        return True, flat

    def send_dual_udp_packet(
        self,
        r_pts, r_conf, r_dratio, r_hand_ok, r_hand_flat,
        l_pts, l_conf, l_dratio, l_hand_ok, l_hand_flat,
        py_latency_ms: float = 0.0,
    ):
        """
        166-Float (664-byte) Binary UDP Packet:
          [0..83]    Right Arm + Opposite(Left) Shoulder + Right 21 Fingers
          [84..99]   Left Arm (Shoulder, Elbow, Wrist, Index, Pinky, LeftPoseConf)
          [100]      Left Hand Active Flag (1.0 or 0.0)
          [101..163] Left 21 Hand Landmarks relative to Left Wrist
          [164]      Python Active Arm Mode (0.0 = Right, 1.0 = Left, 2.0 = Both)
          [165]      Measured Python Pipeline Latency (ms, capture -> UDP send)
        """
        rs_pt, re_pt, rw_pt, ri_pt, rp_pt = r_pts
        ls_pt, le_pt, lw_pt, li_pt, lp_pt = l_pts

        right_header = [
            rs_pt[0], rs_pt[1], rs_pt[2],
            re_pt[0], re_pt[1], re_pt[2],
            rw_pt[0], rw_pt[1], rw_pt[2],
            ri_pt[0], ri_pt[1], ri_pt[2],
            rp_pt[0], rp_pt[1], rp_pt[2],
            float(r_conf),
            float(r_dratio),
            ls_pt[0], ls_pt[1], ls_pt[2],
            1.0 if r_hand_ok else 0.0,
        ]

        left_header = [
            ls_pt[0], ls_pt[1], ls_pt[2],
            le_pt[0], le_pt[1], le_pt[2],
            lw_pt[0], lw_pt[1], lw_pt[2],
            li_pt[0], li_pt[1], li_pt[2],
            lp_pt[0], lp_pt[1], lp_pt[2],
            float(l_conf),
            1.0 if l_hand_ok else 0.0,
        ]

        all_floats = right_header + r_hand_flat + left_header + l_hand_flat + [float(self.arm_mode), float(py_latency_ms)]
        packet = struct.pack("<166f", *all_floats)
        self.sock.sendto(packet, (UDP_IP, UDP_PORT))


def _poll_hotkey(draw_overlay: bool):
    if draw_overlay:
        k = cv2.waitKey(1) & 0xFF
        if k != 255:
            return chr(k).lower()
    if msvcrt is not None and msvcrt.kbhit():
        try:
            ch = msvcrt.getwch()
            if ch:
                return ch.lower()
        except Exception:
            pass
    return None


def run_realsense_pipeline():
    ensure_models()
    tracker = FastArmAndHandTracker()

    pose_options = vision.PoseLandmarkerOptions(
        base_options=python.BaseOptions(model_asset_path=POSE_MODEL_PATH),
        running_mode=vision.RunningMode.LIVE_STREAM,
        num_poses=1,
        min_pose_detection_confidence=0.5,
        min_pose_presence_confidence=0.5,
        min_tracking_confidence=0.5,
        result_callback=tracker.on_pose_result,
    )

    # Ultra-fast 1-Hand Landmarker (used for Right-Only and Left-Only modes — zero palm-detector lag!)
    single_hand_options = vision.HandLandmarkerOptions(
        base_options=python.BaseOptions(model_asset_path=HAND_MODEL_PATH),
        running_mode=vision.RunningMode.LIVE_STREAM,
        num_hands=1,
        min_hand_detection_confidence=0.45,
        min_hand_presence_confidence=0.45,
        min_tracking_confidence=0.45,
        result_callback=tracker.on_single_hand_result,
    )

    # 2-Hand Landmarker (used only when toggled to BOTH ARMS mode)
    dual_hand_options = vision.HandLandmarkerOptions(
        base_options=python.BaseOptions(model_asset_path=HAND_MODEL_PATH),
        running_mode=vision.RunningMode.LIVE_STREAM,
        num_hands=2,
        min_hand_detection_confidence=0.45,
        min_hand_presence_confidence=0.45,
        min_tracking_confidence=0.45,
        result_callback=tracker.on_dual_hand_result,
    )

    pipeline = rs.pipeline()
    profile, current_tier = start_and_verify_first_frame(pipeline, start_tier=0)

    active_dev = profile.get_device()
    depth_sensor = active_dev.first_depth_sensor()
    depth_scale = depth_sensor.get_depth_scale()

    short_exposure_enabled = ENABLE_SHORT_RGB_EXPOSURE
    cur_exposure_100us = float(SHORT_RGB_EXPOSURE_100US)
    cur_gain = float(SHORT_RGB_GAIN)
    rgb_sensor = _configure_rgb_low_latency(active_dev, short_exposure_enabled, cur_exposure_100us, cur_gain)

    projector = ColorToDepthProjector(profile)
    align_fallback = None if projector.enabled else rs.align(rs.stream.color)

    print(f"[UDP] Streaming v7.3 Low-Latency Turbo 3D Arm + 21-Finger Data to {UDP_IP}:{UDP_PORT}")
    print("Controls (console or video): 't' = Turbo ON/OFF | 'e' = Short Shutter ON/OFF | 'r' = Arm Mode | 'v' = Video Window | 'q' = Quit")

    start_time = time.perf_counter()
    fps_counter = 0
    luma_guard_counter = 0
    fps_timer = time.perf_counter()
    telemetry_timer = time.perf_counter()
    measured_fps = 0.0
    measured_pose_hz = 0.0
    last_ts = -1
    consecutive_timeouts = 0
    draw_overlay = SHOW_DEBUG_WINDOW
    mode_names = ["RIGHT ARM ONLY", "LEFT ARM ONLY", "BOTH ARMS"]

    try:
        with vision.PoseLandmarker.create_from_options(pose_options) as pose_landmarker, \
             vision.HandLandmarker.create_from_options(single_hand_options) as single_hand_landmarker, \
             vision.HandLandmarker.create_from_options(dual_hand_options) as dual_hand_landmarker:

            while True:
                try:
                    frames = pipeline.wait_for_frames(timeout_ms=3000)
                except RuntimeError as wait_err:
                    consecutive_timeouts += 1
                    print(f"[RealSense] Frame sync hiccup #{consecutive_timeouts} ({wait_err})")
                    if consecutive_timeouts >= 2:
                        print("[RealSense] Stream stalled! Performing self-healing hardware reset & tier step-down...")
                        try:
                            pipeline.stop()
                        except Exception:
                            pass
                        _hardware_reset_first_device()
                        current_tier = min(current_tier + 1, 2)
                        profile, current_tier = start_and_verify_first_frame(pipeline, start_tier=current_tier)
                        active_dev = profile.get_device()
                        depth_scale = active_dev.first_depth_sensor().get_depth_scale()
                        rgb_sensor = _configure_rgb_low_latency(active_dev, short_exposure_enabled, cur_exposure_100us, cur_gain)
                        projector = ColorToDepthProjector(profile)
                        align_fallback = None if projector.enabled else rs.align(rs.stream.color)
                        consecutive_timeouts = 0
                    continue
                consecutive_timeouts = 0

                # Drain any already-buffered frames so we always process the freshest image
                while True:
                    newer = pipeline.poll_for_frames()
                    if not newer:
                        break
                    if newer.get_depth_frame() and newer.get_color_frame():
                        frames = newer

                capture_perf_sec = time.perf_counter()

                if align_fallback is not None:
                    frames = align_fallback.process(frames)

                depth_frame = frames.get_depth_frame()
                color_frame = frames.get_color_frame()
                if not depth_frame or not color_frame:
                    continue

                intrinsics = color_frame.profile.as_video_stream_profile().intrinsics
                color_image = np.asanyarray(color_frame.get_data())
                if color_image.ndim == 2:
                    color_image = cv2.cvtColor(color_image, cv2.COLOR_GRAY2BGR)
                depth_image_raw = np.asanyarray(depth_frame.get_data())

                # Adaptive low-light brightness guard when manual short shutter is active
                luma_guard_counter += 1
                if short_exposure_enabled and rgb_sensor is not None and (luma_guard_counter % 30 == 0):
                    mean_luma = float(np.mean(color_image[::8, ::8]))
                    if mean_luma < 42.0:
                        if cur_gain < 128.0 and rgb_sensor.supports(rs.option.gain):
                            cur_gain, _ = _clamp_sensor_option(rgb_sensor, rs.option.gain, cur_gain + 16.0)
                            try:
                                rgb_sensor.set_option(rs.option.gain, cur_gain)
                            except Exception:
                                pass
                        elif cur_exposure_100us < 100.0 and rgb_sensor.supports(rs.option.exposure):
                            cur_exposure_100us, _ = _clamp_sensor_option(rgb_sensor, rs.option.exposure, cur_exposure_100us + 20.0)
                            try:
                                rgb_sensor.set_option(rs.option.exposure, cur_exposure_100us)
                            except Exception:
                                pass
                        elif mean_luma < 32.0:
                            short_exposure_enabled = False
                            _configure_rgb_low_latency(active_dev, False)
                            print(f"[RealSense] Scene too dark (luma={mean_luma:.1f}) -> auto-reverted to Auto-Exposure")

                rgb_image = cv2.cvtColor(color_image, cv2.COLOR_BGR2RGB)
                mp_image = mp.Image(image_format=mp.ImageFormat.SRGB, data=rgb_image)

                now_sec = time.perf_counter() - start_time
                ts_ms = int(now_sec * 1000)
                if ts_ms <= last_ts:
                    ts_ms = last_ts + 1
                last_ts = ts_ms

                # Non-queueing dispatch: pair exact depth snapshot with pose timestamp & dispatch UDP immediately in callback
                if not tracker.pose_busy:
                    tracker.pose_busy = True
                    with tracker._lock:
                        tracker.pending_pose_ctx = (
                            depth_image_raw.copy(),
                            depth_scale,
                            projector if projector.enabled else None,
                            intrinsics,
                            now_sec,
                            ts_ms,
                            capture_perf_sec,
                        )
                    pose_landmarker.detect_async(mp_image, ts_ms)

                if not tracker.hand_busy:
                    tracker.hand_busy = True
                    use_dual = False
                    with tracker._lock:
                        pose_lms = tracker.pose_norm_lms
                    if tracker.arm_mode == 2 and pose_lms is not None:
                        rw = pose_lms[16]
                        lw = pose_lms[15]
                        r_in = (0.02 < rw.x < 0.98) and (0.02 < rw.y < 0.98) and (rw.visibility > 0.45)
                        l_in = (0.02 < lw.x < 0.98) and (0.02 < lw.y < 0.98) and (lw.visibility > 0.45)
                        use_dual = (r_in and l_in)

                    if use_dual:
                        dual_hand_landmarker.detect_async(mp_image, ts_ms)
                    else:
                        single_hand_landmarker.detect_async(mp_image, ts_ms)

                if draw_overlay:
                    perf_now = time.perf_counter()
                    with tracker._lock:
                        r_px = tracker.last_r_px
                        l_px = tracker.last_l_px
                        h_norm_r = tracker.hand_norm[True]
                        h_norm_l = tracker.hand_norm[False]
                        h_time_r = tracker.hand_last_time[True]
                        h_time_l = tracker.hand_last_time[False]

                    if r_px is not None and l_px is not None:
                        if tracker.arm_mode in (0, 2):
                            for i in range(3):
                                cv2.circle(color_image, r_px[i], 6, (0, 255, 0), -1)
                            cv2.line(color_image, r_px[0], r_px[1], (0, 255, 0), 3)
                            cv2.line(color_image, r_px[1], r_px[2], (0, 255, 0), 3)
                        if tracker.arm_mode in (1, 2):
                            for i in range(3):
                                cv2.circle(color_image, l_px[i], 6, (255, 200, 0), -1)
                            cv2.line(color_image, l_px[0], l_px[1], (255, 200, 0), 3)
                            cv2.line(color_image, l_px[1], l_px[2], (255, 200, 0), 3)
                        cv2.line(color_image, r_px[0], l_px[0], (255, 128, 0), 2)

                    h_img, w_img, _ = color_image.shape
                    for is_r, h_lms, h_t, h_col in (
                        (True, h_norm_r, h_time_r, (0, 255, 255)),
                        (False, h_norm_l, h_time_l, (255, 255, 0)),
                    ):
                        if (tracker.arm_mode == 2 or (tracker.arm_mode == 0 and is_r) or (tracker.arm_mode == 1 and not is_r)):
                            if (perf_now - h_t) < 0.25 and h_lms is not None:
                                for h_lm in h_lms:
                                    cv2.circle(color_image, (int(h_lm.x * w_img), int(h_lm.y * h_img)), 3, h_col, -1)

                    m_str = mode_names[tracker.arm_mode]
                    t_str = "TURBO" if tracker.turbo_mode else "SMOOTH"
                    cv2.putText(
                        color_image,
                        f"Cam:{measured_fps:.0f} Pose:{measured_pose_hz:.0f}Hz | {tracker.py_latency_ms:.1f}ms | {t_str} | {m_str}",
                        (10, 24),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.48,
                        (0, 255, 128),
                        2,
                        cv2.LINE_AA,
                    )
                    cv2.imshow("D455C v7.3 Low-Latency Tracker", color_image)

                fps_counter += 1
                now_perf = time.perf_counter()
                if now_perf - fps_timer >= 1.0:
                    elapsed_fps = now_perf - fps_timer
                    measured_fps = fps_counter / elapsed_fps
                    with tracker._lock:
                        p_cnt = tracker.pose_fps_counter
                        tracker.pose_fps_counter = 0
                    measured_pose_hz = p_cnt / elapsed_fps
                    fps_counter = 0
                    fps_timer = now_perf

                if now_perf - telemetry_timer >= 2.0:
                    telemetry_timer = now_perf
                    print(
                        f"[Telemetry] Cam={measured_fps:.1f} FPS | Pose={measured_pose_hz:.1f} Hz | "
                        f"PyLat={tracker.py_latency_ms:.1f} ms | Turbo={'ON' if tracker.turbo_mode else 'OFF'} | "
                        f"Shutter={'Short(' + str(int(cur_exposure_100us * 0.1)) + 'ms)' if short_exposure_enabled else 'Auto'} | "
                        f"Mode={mode_names[tracker.arm_mode]}"
                    )

                key_ch = _poll_hotkey(draw_overlay)
                if key_ch == "q":
                    break
                elif key_ch == "r":
                    tracker.arm_mode = (tracker.arm_mode + 1) % 3
                    tracker.hand_busy = False
                    print(f"[Tracker] Switched Mode to: {mode_names[tracker.arm_mode]}")
                elif key_ch == "t":
                    tracker.turbo_mode = not tracker.turbo_mode
                    print(f"[Tracker] Python Turbo Mode: {'ON (Single-Stage Minimal Lag)' if tracker.turbo_mode else 'OFF (Standard Pre-Filter)'}")
                elif key_ch == "e":
                    short_exposure_enabled = not short_exposure_enabled
                    if short_exposure_enabled:
                        cur_exposure_100us = float(SHORT_RGB_EXPOSURE_100US)
                        cur_gain = float(SHORT_RGB_GAIN)
                    rgb_sensor = _configure_rgb_low_latency(active_dev, short_exposure_enabled, cur_exposure_100us, cur_gain)
                elif key_ch == "v":
                    draw_overlay = not draw_overlay
                    if not draw_overlay:
                        cv2.destroyAllWindows()
                    print(f"[Tracker] Video window: {'ON' if draw_overlay else 'OFF (Zero-Overhead Headless)'}")

    finally:
        pipeline.stop()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    run_realsense_pipeline()
