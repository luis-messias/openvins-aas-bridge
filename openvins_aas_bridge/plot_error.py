#!/usr/bin/env python3
"""Live plot: OpenVINS vs optional comparator odom vs Ground Truth.

Each trajectory is zero-referenced to its own first pose (position AND
orientation) before plotting or computing errors. Concretely, every sample
is transformed as

    p_body = R0^T @ (p_world - p0)

where (p0, R0) is the first stored pose of that source, so all three
trajectories start at the origin with identity orientation.

Subscribes to:
  - /ov_msckf/odomimu                 (nav_msgs/Odometry)  -- OpenVINS VIO
  - optional comparator odom topic    (nav_msgs/Odometry)  -- e.g. MAVROS EKF
  - GT topic can be either:
      * nav_msgs/Odometry
      * geometry_msgs/TransformStamped (e.g. Vicon)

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

from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry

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


def _pos_from_tf(msg: TransformStamped) -> np.ndarray:
    t = msg.transform.translation
    return np.array([t.x, t.y, t.z])


def _quat_from_tf(msg: TransformStamped) -> np.ndarray:
    q = msg.transform.rotation
    return np.array([q.x, q.y, q.z, q.w])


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
        self.declare_parameter("gt_type", "odometry")
        self.declare_parameter("compare_topic", "")
        self.declare_parameter("compare_label", "Comparator")
        self.declare_parameter("rate_hz", 100.0)
        self.declare_parameter("output_path", DEFAULT_OUTPUT_PATH)
        self.declare_parameter("history_seconds", 120.0)
        self.declare_parameter("rpe_delta", 1.0)
        self.declare_parameter("render_period_s", 2.0)

        ov = self.get_parameter("ov_topic").value
        gt = self.get_parameter("gt_topic").value
        gt_type = str(self.get_parameter("gt_type").value).strip().lower()
        self.compare_topic  = self.get_parameter("compare_topic").value
        self.compare_label = self.get_parameter("compare_label").value
        self.use_compare = bool(self.compare_topic)
 
        self._msckf_last_n: int = 0
        self._msckf_log_last_wall: float = 0.0
        rate = float(self.get_parameter("rate_hz").value)
        self.output_path = self.get_parameter("output_path").value
        history_seconds = float(self.get_parameter("history_seconds").value)
        self.rpe_delta = float(self.get_parameter("rpe_delta").value)
        self.render_period_s = float(self.get_parameter("render_period_s").value)

        max_len = max(100, int(history_seconds * rate))

        self._last_ov: Optional[Odometry] = None
        self._last_gt_msg: Optional[Odometry] = None
        self._last_gt_tf: Optional[TransformStamped] = None
        self._last_compare: Optional[Odometry] = None

        # First-sample pose per source (position + rotation-matrix).
        self._ov0_p: Optional[np.ndarray] = None
        self._gt0_p: Optional[np.ndarray] = None
        self._compare0_p: Optional[np.ndarray] = None
        self._ov0_Rinv: Optional[np.ndarray] = None
        self._gt0_Rinv: Optional[np.ndarray] = None
        self._compare0_Rinv: Optional[np.ndarray] = None

        self._ov_pos: deque = deque(maxlen=max_len)
        self._gt_pos: deque = deque(maxlen=max_len)
        self._compare_pos: deque = deque(maxlen=max_len)
        self._times: deque = deque(maxlen=max_len)
        self._t0: Optional[float] = None
        self._lock = threading.Lock()
        self._wait_count = 0

        self.create_subscription(Odometry, ov, self._cb_ov, qos_profile_sensor_data)
        if gt_type == "transform_stamped":
            self.create_subscription(TransformStamped, gt, self._cb_gt_tf, qos_profile_sensor_data)
        else:
            self.create_subscription(Odometry, gt, self._cb_gt_msg, qos_profile_sensor_data)

        if self.use_compare:
            self.create_subscription(Odometry, self.compare_topic, self._cb_compare, qos_profile_sensor_data)

        self.create_timer(1.0 / rate, self._sample)

        self.get_logger().info(
            f"plotting OV={ov}  COMP={self.compare_topic if self.use_compare else 'disabled'}  GT={gt}({gt_type}) @ {rate} Hz -> {self.output_path} "
            f"(history={history_seconds:.0f}s, rpe_delta={self.rpe_delta:.2f}s)"
        )


    def _cb_ov(self, msg: Odometry) -> None:
        self._last_ov = msg

    def _cb_gt_msg(self, msg: Odometry) -> None:
        self._last_gt_msg = msg

    def _cb_gt_tf(self, msg: TransformStamped) -> None:
        self._last_gt_tf = msg

    def _cb_compare(self, msg: Odometry) -> None:
        self._last_compare = msg

    def _sample(self) -> None:
        have_ov = self._last_ov is not None
        have_gt = (self._last_gt_msg is not None) or (self._last_gt_tf is not None)
        have_compare = (self._last_compare is not None) if self.use_compare else True

        if not have_ov or not have_compare or not have_gt:
            self._wait_count += 1
            if self._wait_count % 10 == 1:
                self.get_logger().warn(
                    f"waiting for data: OV={'ok' if have_ov else 'NONE'}  "
                    f"COMP={'ok' if have_compare else 'NONE'}  "
                    f"GT={'ok' if have_gt else 'NONE'}"
                )
            return

        if self._last_gt_tf is not None:
            stamp = _stamp_sec(self._last_gt_tf)
            gt_pt = _pos_from_tf(self._last_gt_tf)
            gt_R = _quat_to_rot(_quat_from_tf(self._last_gt_tf))
        else:
            stamp = _stamp_sec(self._last_gt_msg)
            gt_pt = _pos_from_odom(self._last_gt_msg)
            gt_R = _quat_to_rot(_quat_from_odom(self._last_gt_msg))

        ov_pt = _pos_from_odom(self._last_ov)
        ov_R = _quat_to_rot(_quat_from_odom(self._last_ov))
        compare_pt = _pos_from_odom(self._last_compare) if self.use_compare else np.full(3, np.nan)
        compare_R = _quat_to_rot(_quat_from_odom(self._last_compare)) if self.use_compare else np.eye(3)

        with self._lock:
            if self._t0 is None:
                self._t0 = stamp
            if self._ov0_p is None:
                self._ov0_p, self._ov0_Rinv = ov_pt.copy(), ov_R.T.copy()
            if self._gt0_p is None:
                self._gt0_p, self._gt0_Rinv = gt_pt.copy(), gt_R.T.copy()
            if self.use_compare and self._compare0_p is None:
                self._compare0_p, self._compare0_Rinv = compare_pt.copy(), compare_R.T.copy()

            # Rotate displacement into each source's initial body frame:
            #   p_body = R0^T @ (p_world - p0)
            self._ov_pos.append(self._ov0_Rinv @ (ov_pt - self._ov0_p))
            self._gt_pos.append(self._gt0_Rinv @ (gt_pt - self._gt0_p))
            if self.use_compare:
                self._compare_pos.append(self._compare0_Rinv @ (compare_pt - self._compare0_p))
            else:
                self._compare_pos.append(np.full(3, np.nan))
            self._times.append(stamp - self._t0)

    def snapshot(self):
        with self._lock:
            return (
                np.array(self._ov_pos) if self._ov_pos else np.empty((0, 3)),
                np.array(self._gt_pos) if self._gt_pos else np.empty((0, 3)),
                np.array(self._compare_pos) if self._compare_pos else np.empty((0, 3)),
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
        ov_array, gt_array, compare_array, t = node.snapshot()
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
        compare_valid = ~np.isnan(compare_array[:, 0]) if compare_array.size else np.zeros(n, dtype=bool)

        ov_array[:, 1] = -ov_array[:, 1]
        ov_array[:, 2] = -ov_array[:, 2]
        
        for ax in (ax_xy, ax_xyz, ax_err, ax_z):
            ax.cla()

        # --- XY trajectory (zero-referenced per source) ---
        if has_gt.any():
            ax_xy.plot(gt_array[has_gt, 0], gt_array[has_gt, 1], "b-", lw=1.8, label="Ground Truth")
        if ov_valid.any():
            ax_xy.plot(ov_array[ov_valid, 0], ov_array[ov_valid, 1], "r--", lw=1.2, label="OpenVINS")
        if compare_valid.any():
            ax_xy.plot(compare_array[compare_valid, 0], compare_array[compare_valid, 1], "g-.", lw=1.2, label=node.compare_label)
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
            if compare_valid.any():
                ax_xyz.plot(t[compare_valid], compare_array[compare_valid, i], "g-.", f"{c}-.", lw=1.0, label=f"{node.compare_label} {axis}")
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
        if compare_valid.any():
            ax_z.plot(t[compare_valid], compare_array[compare_valid, 2], "g-.", lw=1.0, label=f"{node.compare_label} Z")
        ax_z.set_title("Z (altitude) vs Time")
        ax_z.set_xlabel("Time (s)")
        ax_z.set_ylabel("Z (m)")
        ax_z.legend(loc="upper left", fontsize=7)
        ax_z.grid(True, alpha=0.3)

        # --- Error plot + metrics ---
        ov_m = {"n": 0, "ate": float("nan"), "rpe": float("nan")}
        compare_m = {"n": 0, "ate": float("nan"), "rpe": float("nan")}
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
            if compare_valid.any():
                both_compare = compare_valid & has_gt
                if both_compare.any():
                    compare_errs = np.linalg.norm(compare_array[both_compare] - gt_array[both_compare], axis=1)
                    ax_err.plot(t[both_compare], compare_errs, "g-", lw=1.0, label=f"{node.compare_label} err")
                    compare_m = _compute_metrics(
                        compare_array[both_compare], gt_array[both_compare], t[both_compare], node.rpe_delta
                    )
                    title_parts.append(
                        f"{node.compare_label} ATE={compare_m['ate']:.2f}m "
                        f"RPE@{node.rpe_delta:.1f}s={compare_m['rpe']:.2f}m"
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
        if compare_m["n"] > 0:
            log_parts.append(f"{node.compare_label} ATE={compare_m['ate']:.2f}m  RPE={compare_m['rpe']:.2f}m")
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
