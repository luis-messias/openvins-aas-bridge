#!/usr/bin/env python3
"""Live plot: OpenVINS vs ArduPilot EKF (MAVROS) vs Ground Truth.

Each trajectory is zero-referenced to its own first pose (position AND
orientation) before plotting or computing errors. Concretely, every sample
is transformed as

    p_body = R0^T @ (p_world - p0)

where (p0, R0) is the first stored pose of that source, so all three
trajectories start at the origin with identity orientation.

Subscribes to:
  - /ov_msckf/odomimu                 (nav_msgs/Odometry)  -- OpenVINS VIO
  - /mavros/local_position/odom       (nav_msgs/Odometry)  -- ArduPilot EKF via MAVROS (ENU)
  - /gz_raw/ground_truth/odometry     (nav_msgs/Odometry)  -- Gazebo GT

Output:
  - <output_path>                     -- rolling PNG with trajectories + errors

Metrics reported when ground truth is available:
  - ATE-RMSE                          -- RMSE of instantaneous position error
                                         against GT
  - RPE-RMSE over `rpe_delta` seconds -- relative translation error
"""

import logging
import signal
import sys
import threading
import time
import warnings
from collections import deque
from typing import Optional

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

warnings.filterwarnings("ignore", message=".*No artists with labels.*")
logging.getLogger("matplotlib").setLevel(logging.WARNING)

from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, PointCloud2

DEFAULT_OUTPUT_PATH = "plot_ov_gt.png"

def _pos_from_odom(msg: Odometry) -> np.ndarray:
    p = msg.pose.pose.position
    return np.array([p.x, p.y, p.z])


def _quat_from_odom(msg: Odometry) -> np.ndarray:
    """Return (x, y, z, w) quaternion from a nav_msgs/Odometry message."""
    q = msg.pose.pose.orientation
    return np.array([q.x, q.y, q.z, q.w])


def _quat_to_rot(q: np.ndarray) -> np.ndarray:
    """Convert a (x, y, z, w) quaternion to a 3x3 rotation matrix."""
    x, y, z, w = q
    n = x * x + y * y + z * z + w * w
    if n < 1e-12:
        return np.eye(3)
    x, y, z, w = x / np.sqrt(n), y / np.sqrt(n), z / np.sqrt(n), w / np.sqrt(n)
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w),     2 * (x * z + y * w)],
        [2 * (x * y + z * w),     1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w),     2 * (y * z + x * w),     1 - 2 * (x * x + y * y)],
    ])


def _stamp_sec(msg: Odometry) -> float:
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


def _rmse(errs: np.ndarray) -> float:
    return float(np.sqrt(np.mean(errs ** 2))) if errs.size else float("nan")


def _rpe_rmse(traj: np.ndarray, gt: np.ndarray, times: np.ndarray, delta: float) -> float:
    """Relative position error RMSE over a fixed time delta."""
    if traj.shape[0] < 2:
        return float("nan")
    errs = []
    j = 0
    for i in range(traj.shape[0]):
        t_target = times[i] + delta
        while j < times.size and times[j] < t_target:
            j += 1
        if j >= times.size:
            break
        d_traj = traj[j] - traj[i]
        d_gt = gt[j] - gt[i]
        errs.append(np.linalg.norm(d_traj - d_gt))
    return _rmse(np.asarray(errs)) if errs else float("nan")


class PlotNode(Node):
    def __init__(self) -> None:
        super().__init__("plot_ov_gt")
        self.declare_parameter("ov_topic", "/drone_1/ov_msckf/odomimu")
        self.declare_parameter("gt_topic", "/gz_raw/ground_truth/odometry")
        self.declare_parameter("ap_topic", "/mavros/local_position/odom")
        self.declare_parameter("rate_hz", 100.0)
        self.declare_parameter("output_path", DEFAULT_OUTPUT_PATH)
        self.declare_parameter("history_seconds", 120.0)
        self.declare_parameter("rpe_delta", 1.0)
        self.declare_parameter("render_period_s", 2.0)

        ov = self.get_parameter("ov_topic").value
        gt = self.get_parameter("gt_topic").value
        ap = self.get_parameter("ap_topic").value
 
        self._msckf_last_n: int = 0
        self._msckf_log_last_wall: float = 0.0
        rate = float(self.get_parameter("rate_hz").value)
        self.output_path = self.get_parameter("output_path").value
        history_seconds = float(self.get_parameter("history_seconds").value)
        self.rpe_delta = float(self.get_parameter("rpe_delta").value)
        self.render_period_s = float(self.get_parameter("render_period_s").value)

        max_len = max(100, int(history_seconds * rate))

        self._last_ov: Optional[Odometry] = None
        self._last_gt: Optional[Odometry] = None
        self._last_ap: Optional[Odometry] = None

        # First-sample pose per source (position + rotation-matrix).
        self._ov0_p: Optional[np.ndarray] = None
        self._gt0_p: Optional[np.ndarray] = None
        self._ap0_p: Optional[np.ndarray] = None
        self._ov0_Rinv: Optional[np.ndarray] = None
        self._gt0_Rinv: Optional[np.ndarray] = None
        self._ap0_Rinv: Optional[np.ndarray] = None

        self._ov_pos: deque = deque(maxlen=max_len)
        self._gt_pos: deque = deque(maxlen=max_len)
        self._ap_pos: deque = deque(maxlen=max_len)
        self._times: deque = deque(maxlen=max_len)
        self._t0: Optional[float] = None
        self._lock = threading.Lock()
        self._wait_count = 0

        self.create_subscription(Odometry, ov, self._cb_ov, qos_profile_sensor_data)
        self.create_subscription(Odometry, gt, self._cb_gt, qos_profile_sensor_data)
        self.create_subscription(Odometry, ap, self._cb_ap, qos_profile_sensor_data)

        self.create_timer(1.0 / rate, self._sample)

        self.get_logger().info(
            f"plotting OV={ov}  AP={ap}  GT={gt} @ {rate} Hz -> {self.output_path} "
            f"(history={history_seconds:.0f}s, rpe_delta={self.rpe_delta:.2f}s)"
        )


    def _cb_ov(self, msg: Odometry) -> None:
        self._last_ov = msg

    def _cb_gt(self, msg: Odometry) -> None:
        self._last_gt = msg

    def _cb_ap(self, msg: Odometry) -> None:
        self._last_ap = msg

    def _cb_msckf_dbg(self, msg: PointCloud2) -> None:
        with self._lock:
            self._msckf_last_n = msg.width * msg.height

    def _sample(self) -> None:
        have_ov = self._last_ov is not None
        have_gt = self._last_gt is not None
        have_ap = self._last_ap is not None

        if not have_ov or not have_ap or not have_gt:
            self._wait_count += 1
            if self._wait_count % 10 == 1:
                self.get_logger().warn(
                    f"waiting for data: OV={'ok' if have_ov else 'NONE'}  "
                    f"AP={'ok' if have_ap else 'NONE'}  "
                    f"GT={'ok' if have_gt else 'NONE'}"
                )
            return

        stamp = _stamp_sec(self._last_gt)
        ov_pt = _pos_from_odom(self._last_ov)
        gt_pt = _pos_from_odom(self._last_gt)
        ap_pt = _pos_from_odom(self._last_ap)
        ov_R = _quat_to_rot(_quat_from_odom(self._last_ov))
        gt_R = _quat_to_rot(_quat_from_odom(self._last_gt))
        ap_R = _quat_to_rot(_quat_from_odom(self._last_ap))

        with self._lock:
            if self._t0 is None:
                self._t0 = stamp
            if self._ov0_p is None:
                self._ov0_p, self._ov0_Rinv = ov_pt.copy(), ov_R.T.copy()
            if self._gt0_p is None:
                self._gt0_p, self._gt0_Rinv = gt_pt.copy(), gt_R.T.copy()
            if self._ap0_p is None:
                self._ap0_p, self._ap0_Rinv = ap_pt.copy(), ap_R.T.copy()

            # Rotate displacement into each source's initial body frame:
            #   p_body = R0^T @ (p_world - p0)
            self._ov_pos.append(self._ov0_Rinv @ (ov_pt - self._ov0_p))
            self._gt_pos.append(self._gt0_Rinv @ (gt_pt - self._gt0_p))
            self._ap_pos.append(self._ap0_Rinv @ (ap_pt - self._ap0_p))
            self._times.append(stamp - self._t0)

    def snapshot(self):
        with self._lock:
            return (
                np.array(self._ov_pos) if self._ov_pos else np.empty((0, 3)),
                np.array(self._gt_pos) if self._gt_pos else np.empty((0, 3)),
                np.array(self._ap_pos) if self._ap_pos else np.empty((0, 3)),
                np.array(self._times) if self._times else np.empty((0,)),
            )


def _compute_metrics(
    traj: np.ndarray, gt: np.ndarray, times: np.ndarray, rpe_delta: float
) -> dict:
    """ATE-RMSE (direct) and RPE-RMSE on already zero-referenced trajectories."""
    if traj.shape[0] < 2:
        return {"n": int(traj.shape[0]), "ate": float("nan"), "rpe": float("nan")}

    ate = _rmse(np.linalg.norm(traj - gt, axis=1))
    rpe = _rpe_rmse(traj, gt, times, rpe_delta)
    return {"n": int(traj.shape[0]), "ate": ate, "rpe": rpe}


def _render(node: PlotNode) -> None:
    fig = plt.figure(figsize=(16, 10))
    ax_xy = fig.add_subplot(2, 2, 1)
    ax_xyz = fig.add_subplot(2, 2, 2)
    ax_err = fig.add_subplot(2, 2, 3)
    ax_z = fig.add_subplot(2, 2, 4)
    waited = 0

    while rclpy.ok():
        ov_array, gt_array, ap_array, t = node.snapshot()
        n = t.size
        if n < 4:
            waited += 1
            if waited % 5 == 1:
                node.get_logger().info(f"render waiting for samples ({n} so far)...")
            time.sleep(1.0)
            continue
        waited = 0

        has_gt = ~np.isnan(gt_array[:, 0]) if gt_array.size else np.zeros(n, dtype=bool)
        ov_valid = ~np.isnan(ov_array[:, 0]) if ov_array.size else np.zeros(n, dtype=bool)
        ap_valid = ~np.isnan(ap_array[:, 0]) if ap_array.size else np.zeros(n, dtype=bool)

        ov_array[:, 1] = -ov_array[:, 1]
        ov_array[:, 2] = -ov_array[:, 2]
        
        for ax in (ax_xy, ax_xyz, ax_err, ax_z):
            ax.cla()

        # --- XY trajectory (zero-referenced per source) ---
        if has_gt.any():
            ax_xy.plot(gt_array[has_gt, 0], gt_array[has_gt, 1], "b-", lw=1.8, label="Ground Truth")
        if ov_valid.any():
            ax_xy.plot(ov_array[ov_valid, 0], ov_array[ov_valid, 1], "r--", lw=1.2, label="OpenVINS")
        if ap_valid.any():
            ax_xy.plot(ap_array[ap_valid, 0], ap_array[ap_valid, 1], "g-.", lw=1.2, label="ArduPilot EKF")
        ax_xy.set_title("XY Trajectory (each source zeroed to its first pose)")
        ax_xy.set_xlabel("X (m)")
        ax_xy.set_ylabel("Y (m)")
        ax_xy.set_aspect("equal", adjustable="datalim")
        ax_xy.legend(loc="upper left", fontsize=7)
        ax_xy.grid(True, alpha=0.3)

        # --- XY time series ---
        colors = {"X": "r", "Y": "g"}
        for i, (axis, c) in enumerate(colors.items()):
            if has_gt.any():
                ax_xyz.plot(t[has_gt], gt_array[has_gt, i], "b-", f"{c}-", lw=1.2, label=f"GT {axis}")
            if ov_valid.any():
                ax_xyz.plot(t[ov_valid], ov_array[ov_valid, i], "r--", f"{c}--", lw=1.0, label=f"OV {axis}")
            if ap_valid.any():
                ax_xyz.plot(t[ap_valid], ap_array[ap_valid, i], "g-.", f"{c}-.", lw=1.0, label=f"AP {axis}")
        ax_xyz.set_title("X / Y vs Time")
        ax_xyz.set_xlabel("Time (s)")
        ax_xyz.set_ylabel("Position (m)")
        ax_xyz.legend(loc="upper left", fontsize=6, ncol=3)
        ax_xyz.grid(True, alpha=0.3)

        # --- Z time series ---
        if has_gt.any():
            ax_z.plot(t[has_gt], gt_array[has_gt, 2], "b-", lw=1.2, label="GT Z")
        if ov_valid.any():
            ax_z.plot(t[ov_valid], ov_array[ov_valid, 2], "r--", lw=1.0, label="OV Z")
        if ap_valid.any():
            ax_z.plot(t[ap_valid], ap_array[ap_valid, 2], "g-.", lw=1.0, label="AP Z")
        ax_z.set_title("Z (altitude) vs Time")
        ax_z.set_xlabel("Time (s)")
        ax_z.set_ylabel("Z (m)")
        ax_z.legend(loc="upper left", fontsize=7)
        ax_z.grid(True, alpha=0.3)

        # --- Error plot + metrics ---
        ov_m = {"n": 0, "ate": float("nan"), "rpe": float("nan")}
        ap_m = {"n": 0, "ate": float("nan"), "rpe": float("nan")}
        title_parts = ["Position Error"]

        if has_gt.any():
            if ov_valid.any():
                both_ov = ov_valid & has_gt
                if both_ov.any():
                    ov_errs = np.linalg.norm(ov_array[both_ov] - gt_array[both_ov], axis=1)
                    ax_err.plot(t[both_ov], ov_errs, "r-", lw=1.0, label="OpenVINS err")
                    ov_m = _compute_metrics(
                        ov_array[both_ov], gt_array[both_ov], t[both_ov], node.rpe_delta
                    )
                    title_parts.append(
                        f"OV ATE={ov_m['ate']:.2f}m "
                        f"RPE@{node.rpe_delta:.1f}s={ov_m['rpe']:.2f}m"
                    )
            if ap_valid.any():
                both_ap = ap_valid & has_gt
                if both_ap.any():
                    ap_errs = np.linalg.norm(ap_array[both_ap] - gt_array[both_ap], axis=1)
                    ax_err.plot(t[both_ap], ap_errs, "g-", lw=1.0, label="ArduPilot err")
                    ap_m = _compute_metrics(
                        ap_array[both_ap], gt_array[both_ap], t[both_ap], node.rpe_delta
                    )
                    title_parts.append(
                        f"AP ATE={ap_m['ate']:.2f}m "
                        f"RPE@{node.rpe_delta:.1f}s={ap_m['rpe']:.2f}m"
                    )
        else:
            ax_err.text(0.5, 0.5, "No ground truth available\n(error plot requires GT)",
                        ha="center", va="center", transform=ax_err.transAxes,
                        fontsize=12, color="gray")

        ax_err.set_title("  |  ".join(title_parts), fontsize=9)
        ax_err.set_xlabel("Time (s)")
        ax_err.set_ylabel("Error (m)")
        ax_err.legend(loc="upper left", fontsize=7)
        ax_err.grid(True, alpha=0.3)

        fig.tight_layout()
        fig.savefig(node.output_path, dpi=120)

        log_parts = [f"[{n} pts]"]
        if ov_m["n"] > 0:
            log_parts.append(f"OV ATE={ov_m['ate']:.2f}m  RPE={ov_m['rpe']:.2f}m")
        if ap_m["n"] > 0:
            log_parts.append(f"AP ATE={ap_m['ate']:.2f}m  RPE={ap_m['rpe']:.2f}m")
        if not has_gt.any():
            log_parts.append("GT: not available")
        node.get_logger().info("  ".join(log_parts))
        time.sleep(node.render_period_s)

    plt.close(fig)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = PlotNode()

    spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin_thread.start()

    def _shutdown(_sig=None, _frame=None):
        rclpy.try_shutdown()

    signal.signal(signal.SIGINT, _shutdown)

    try:
        _render(node)
    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.try_shutdown()
    sys.exit(0)


if __name__ == "__main__":
    main()
