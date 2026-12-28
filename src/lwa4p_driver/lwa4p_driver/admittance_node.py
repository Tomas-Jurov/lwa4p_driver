#!/usr/bin/env python3
"""Hand-guiding (admittance control) of the LWA 4P with the FTM 75 wrist force sensor.

Push or twist the gripper and the arm follows:   v = (F - deadband) / D   at the gripper TCP,
turned into joint velocities with a damped Jacobian pseudo-inverse and streamed to the arm driver
(/lwa4p_driver/stream_cmd, velocity streaming mode of the driver).

Input   /ftm/wrench_external   gravity-compensated wrench = what the user applies to the tool
Safety  * starts in DRY RUN: it only computes and prints what it WOULD do. Set dry_run false BEFORE /admittance/start
          to go live (the mode is fixed when the arming sequence starts).
        * arming order (live): driver streaming on -> settle -> tare the FTM -> the force must stay quiet for 1 s.
          (Streaming shifts the sensor baseline by ~+460 counts = a phantom ~-19 N force; the tare absorbs it.)
        * DEAD-MAN + MODE: the arm moves only while a gamepad button is held. LB (button_position) = position only, the tool
          translates with its orientation locked; RB (button_orient) = orientation only, the tool pivots about the wrist
          centre; both = full 6-DOF. Release = stop.
        * FENCE: no outward motion beyond max_travel_m from the arming position (slide along it or retreat); hard stop 10 cm beyond.
        * every cycle the predicted joint state is collision-checked against the MoveIt scene
          (table, T-profile frame, dispenser, racks ... and a bottle if attached): "virtual walls".
        * speed, acceleration and joint-limit slow-down; stale FTM/joint data, overload or a failed
          collision check stop the arm; the driver holds still when the stream stops.
        * a slow auto-zero removes the residual of the gravity compensation while the arm stands still.

    ros2 run lwa4p_driver admittance --ros-args --params-file <share>/config/admittance.yaml
    ros2 service call /admittance/start std_srvs/srv/Trigger     # tares the FTM (hands OFF the gripper!)
    ros2 service call /admittance/stop std_srvs/srv/Trigger
  (live: ros2 param set /admittance dry_run false  BEFORE the start call; joy_node must run)
"""
import math
import time

import numpy as np
import rclpy
import tf2_ros
from geometry_msgs.msg import TwistStamped, WrenchStamped
from moveit_msgs.msg import RobotState
from moveit_msgs.srv import GetStateValidity
from rclpy.node import Node
from rclpy.time import Time
from scipy.spatial.transform import Rotation as R
from sensor_msgs.msg import JointState, Joy
from std_srvs.srv import Trigger

from lwa4p_driver import lwa4p_kin as K

JOINTS = [f"arm_{i}_joint" for i in range(1, 7)]
IDLE, STREAMING, SETTLE, TARING, QUIET, RUN = "IDLE", "STREAMING", "SETTLE", "TARING", "QUIET", "RUN"
DEG = math.pi / 180.0


def deadzone(x, db):
    """Radial soft dead band: 0 inside, continuous outside."""
    n = float(np.linalg.norm(x))
    return np.zeros(3) if n <= db else x * ((n - db) / n)


def limit_norm(x, m):
    n = float(np.linalg.norm(x))
    return x if n <= m else x * (m / n)


class Admittance(Node):
    def __init__(self):
        super().__init__("admittance")
        P = self.declare_parameter
        P("dry_run", True)                  # True: compute and print only
        P("mode", "full")                   # full | translation | rotation | wrist (pivot about the wrist centre: joints 1-3 stay still)
        P("lock_world_axes", "")            # e.g. "z" or "z,rx,ry": no motion along / about these world axes
        P("force_deadband_n", 3.0)
        P("torque_deadband_nm", 0.5)                 # tilting (a push at the fingertips)
        P("torque_deadband_twist_nm", 0.25)         # twisting about the tool axis
        P("damping_twist_nm_s_rad", 1.5)
        P("damping_n_s_m", 150.0)           # 15 N above the dead band -> 0.1 m/s (stable even with a firm grip)
        P("damping_nm_s_rad", 6.0)                   # tilting
        P("max_lin_m_s", 0.10)
        P("max_ang_rad_s", 0.40)
        P("max_joint_deg_s", 15.0)
        P("accel_lin_m_s2", 0.4)
        P("accel_ang_rad_s2", 1.0)
        P("smoothing_s", 0.03)
        P("overload_force_n", 100.0)
        P("overload_torque_nm", 9.0)
        P("rate_hz", 40.0)
        P("osc_guard", True)                # boost the damping when the push direction keeps reversing (stiff grip + delay = oscillation)
        P("osc_boost_max", 4.0)
        P("tare_s", 1.4)                      # must exceed the ftm node's tare time (bias_samples / 46 Hz = 1.1 s)
        P("quiet_s", 0.6)
        P("arm_settle_s", 0.8)              # wait after streaming starts, before the tare (the baseline step settles within ~0.5 s)
        P("force_filter_s", 0.05)           # low-pass on the wrench before the dead band
        P("min_sv_arm", 0.10)               # refuse to arm in a pose with a smaller smallest Jacobian singular value
        P("singularity_floor", 0.06)        # below this smallest singular value, motion that makes it smaller is blocked
        P("quiet_force_n", 3.0)             # |F| must stay below this for 1 s after the tare (streaming noise is up to ~3 N, the phantom step ~19 N)
        P("require_deadman", True)
        P("button_modes", True)             # True: LB/RB select position / orientation mode (and are the dead-man); False: one dead-man button + "mode"
        P("button_position", 6)             # /joy index of LB on the GameSir pad: hold = move the TCP, orientation locked
        P("button_orient", 7)               # /joy index of RB: hold = pivot the tool about the wrist centre, wrist centre fixed
        P("deadman_button", 6)              # used only when button_modes is false
        P("max_travel_m", 0.50)             # soft fence: no outward motion beyond this TCP distance from where the button was pressed (per stroke)
        P("fence_hard_margin_m", 0.10)      # hard stop this far beyond the soft fence
        P("auto_zero", True)
        P("torque_about_tcp", False)        # True: a push at the fingertips is a pure translation; False: it also tilts the gripper
        P("test_twist", [0.0] * 6)          # synthetic input in the world frame, run by ~/test
        P("test_duration_s", 2.0)
        self.dt = 1.0 / self.get_parameter("rate_hz").value
        self.state = IDLE
        self.tf = tf2_ros.Buffer()
        tf2_ros.TransformListener(self.tf, self)
        self.q = None
        self.q_t = 0.0
        self.w = None
        self.w_t = 0.0
        self.T_t_s = self.T_t_tcp = self.r_tcp_s = None
        self.valid, self.valid_t, self.valid_why, self.pending = None, 0.0, "", False
        self.depth_pred, self.depth_now, self.now_pending, self.now_t = 0.0, 0.0, False, 0.0
        self.stream_on, self.stream_pending = False, False
        self.tw = np.zeros(6)               # filtered world twist (v, w) at the TCP
        self.still_t = 0.0
        self.bias = np.zeros(6)
        self.t_tare = 0.0
        self.test_left = 0.0                # seconds of synthetic test still to run (counts down while the dead-man is held)
        self.last_log = 0.0
        self.last_wall = 0.0
        self.stale_since = 0.0
        self.fw = np.zeros(6)
        self.osc_boost = 1.0
        self.osc_flips = []
        self.osc_prev = np.zeros(3)
        self.osc_t = 0.0
        self.osc_decay_t = 0.0
        self.live = False
        self.t_state = 0.0
        self.quiet_max = 0.0
        self.quiet_sum, self.quiet_n = 0.0, 0
        self.origin = None
        self.btn, self.dm_t = [], 0.0
        self.dm_prev = False
        self.last_mode = ""
        self.origin_mode = ""

        self.create_subscription(JointState, "/joint_states", self.on_js, 10)
        self.create_subscription(WrenchStamped, "/ftm/wrench_external", self.on_w, 10)
        self.create_subscription(Joy, "/joy", self.on_joy, 10)
        self.pub_cmd = self.create_publisher(JointState, "/lwa4p_driver/stream_cmd", 10)
        self.pub_tw = self.create_publisher(TwistStamped, "~/twist", 10)
        self.c_val = self.create_client(GetStateValidity, "/check_state_validity")
        self.c_bias = self.create_client(Trigger, "/ftm/bias")
        self.c_on = self.create_client(Trigger, "/lwa4p_driver/stream_start")
        self.c_off = self.create_client(Trigger, "/lwa4p_driver/stream_stop")
        self.create_service(Trigger, "~/start", self.srv_start)
        self.create_service(Trigger, "~/stop", self.srv_stop)
        self.create_service(Trigger, "~/test", self.srv_test)
        self.create_timer(self.dt, self.tick)
        self.get_logger().info("admittance ready (dry run). Hands off the gripper, then: "
                               "ros2 service call /admittance/start std_srvs/srv/Trigger")

    # ---------------- params ----------------
    def p(self, name):
        return self.get_parameter(name).value

    # ---------------- inputs ----------------
    def on_js(self, m):
        try:
            self.q = np.array([m.position[m.name.index(n)] for n in JOINTS])
            self.q_t = time.time()
        except ValueError:
            pass

    def on_joy(self, m):
        self.btn = list(m.buttons)
        self.dm_t = time.time()

    def held(self, name):
        i = int(self.p(name))
        return 0 <= i < len(self.btn) and self.btn[i] == 1

    def on_w(self, m):
        if m.header.frame_id != "ftm_sensor_frame":
            return
        w = m.wrench
        self.w = np.array([w.force.x, w.force.y, w.force.z, w.torque.x, w.torque.y, w.torque.z])
        self.w_t = time.time()

    # ---------------- services ----------------
    def tf_mat(self, a, b):
        t = self.tf.lookup_transform(a, b, Time()).transform
        T = np.eye(4)
        T[:3, :3] = R.from_quat([t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w]).as_matrix()
        T[:3, 3] = [t.translation.x, t.translation.y, t.translation.z]
        return T

    def srv_start(self, req, res):
        if self.state != IDLE:
            res.success, res.message = False, f"already running (state {self.state}): call /admittance/stop first"
            return res
        if self.q is None or time.time() - self.q_t > 0.5:
            res.success, res.message = False, "no fresh /joint_states"
            return res
        if self.w is None or time.time() - self.w_t > 0.5:
            res.success, res.message = False, "no fresh /ftm/wrench_external (is the ftm node running with a calibration?)"
            return res
        try:
            self.T_t_s = self.tf_mat("arm_tool0", "ftm_sensor_frame")
            self.T_t_tcp = self.tf_mat("arm_tool0", "gripper_tcp")
            T_w_t = self.tf_mat("world", "arm_tool0")
        except Exception as e:
            res.success, res.message = False, f"TF not available: {e}"
            return res
        T = K.tool0(self.q)                                    # the kinematics must agree with the real URDF
        err_mm = np.linalg.norm(T[:3, 3] - T_w_t[:3, 3]) * 1000
        err_deg = math.degrees(math.acos(max(-1.0, min(1.0, (np.trace(T[:3, :3].T @ T_w_t[:3, :3]) - 1) / 2))))
        if err_mm > 3.0 or err_deg > 0.3:
            res.success, res.message = False, (f"kinematics mismatch with the URDF ({err_mm:.1f} mm, {err_deg:.2f} deg): "
                                               "lwa4p_kin.py is out of date")
            return res
        p_tcp = (T @ self.T_t_tcp)[:3, 3]
        sv0 = float(np.linalg.svd(K.jacobian(self.q, p_tcp), compute_uv=False)[-1])
        if sv0 < self.p("min_sv_arm"):
            res.success, res.message = False, (f"the arm is close to a singularity here (smallest singular value {sv0:.2f} < "
                                               f"{self.p('min_sv_arm'):.2f}): twisting and pushing would feel stiff. Move it to a better pose first "
                                               f"(wrist joint 5 should be well away from 0 deg)")
            return res
        self.r_tcp_s = (np.linalg.inv(self.T_t_s) @ self.T_t_tcp)[:3, 3]
        self.valid, self.valid_t, self.pending = None, 0.0, False
        self.tw[:] = 0.0
        self.bias[:] = 0.0
        self.still_t = 0.0
        self.live = not self.p("dry_run")
        if self.live and self.p("require_deadman") and not (time.time() - self.dm_t < 0.5):
            res.success, res.message = False, "live mode needs the gamepad: no fresh /joy (is joy_node running?)"
            return res
        if self.live and not (self.c_on.service_is_ready() and self.c_off.service_is_ready()):
            res.success, res.message = False, "the arm driver's stream services are not available (driver running with stream mode?)"
            return res
        self.t_state = time.time()
        if self.live:
            self.stream_on, self.stream_pending = False, True
            self.c_on.call_async(Trigger.Request()).add_done_callback(self.on_stream_started)
            self.state = STREAMING
            res.message = ("LIVE arming: streaming -> settle -> tare -> quiet check (keep your hands OFF the gripper for ~5 s); "
                           + ("then hold LB (move) or RB (rotate) to allow motion" if self.p("button_modes")
                              else f"then hold button {int(self.p('deadman_button'))} to allow motion"))
        else:
            self.state = SETTLE
            res.message = "DRY RUN arming (nothing will move): settle -> tare -> quiet check, hands OFF the gripper for ~4 s"
        res.success = True
        return res

    def srv_stop(self, req, res):
        self.halt("stopped by service")
        res.success, res.message = True, "stopped"
        return res

    def srv_test(self, req, res):
        if self.state != RUN:
            res.success, res.message = False, "start first (state is " + self.state + ")"
            return res
        self.test_left = float(self.p("test_duration_s"))
        res.success, res.message = True, (f"synthetic world twist {list(self.p('test_twist'))} for "
                                          f"{self.p('test_duration_s')} s ({'DRY RUN' if self.p('dry_run') else 'LIVE'})")
        return res

    # ---------------- stop / trip ----------------
    def send_vel(self, qd):
        m = JointState()
        m.header.stamp = self.get_clock().now().to_msg()
        m.name = list(JOINTS)
        m.velocity = [float(x) for x in qd]
        self.pub_cmd.publish(m)

    def halt(self, why, error=False):
        (self.get_logger().error if error else self.get_logger().info)(f"STOP: {why}")
        self.state = IDLE
        self.test_left = 0.0
        self.tw[:] = 0.0
        self.send_vel(np.zeros(6))
        if self.c_off.service_is_ready():
            self.c_off.call_async(Trigger.Request())
        self.stream_on = False

    # ---------------- collision guard ----------------
    def request_check(self, q_pred):
        if self.pending or not self.c_val.service_is_ready():
            return
        rs = RobotState(is_diff=True, joint_state=JointState(name=list(JOINTS), position=[float(x) for x in q_pred]))
        self.pending = True
        f = self.c_val.call_async(GetStateValidity.Request(robot_state=rs, group_name="arm"))
        f.add_done_callback(self.on_check)

    def on_check(self, f):
        self.pending = False
        try:
            r = f.result()
        except Exception:
            return
        self.valid, self.valid_t = bool(r.valid), time.time()
        self.depth_pred = 0.0 if r.valid else max((c.depth for c in r.contacts), default=0.0)
        self.valid_why = ", ".join(sorted({c.contact_body_1 + "<->" + c.contact_body_2 for c in r.contacts})[:3])

    def request_now(self):
        """Penetration depth of the CURRENT state (0 when collision free), refreshed every 0.3 s."""
        if self.now_pending or not self.c_val.service_is_ready():
            return
        rs = RobotState(is_diff=True, joint_state=JointState(name=list(JOINTS), position=[float(x) for x in self.q]))
        self.now_pending = True
        self.c_val.call_async(GetStateValidity.Request(robot_state=rs, group_name="arm")).add_done_callback(self.on_now)

    def on_now(self, f):
        self.now_pending = False
        try:
            r = f.result()
        except Exception:
            return
        self.depth_now = 0.0 if r.valid else max((c.depth for c in r.contacts), default=0.0)
        self.now_t = time.time()

    # ---------------- control cycle ----------------
    def tick(self):
        now = time.time()
        if self.state == IDLE:
            return
        stale = ""
        if self.q is None or now - self.q_t > 0.4:
            stale = "joint states"
        elif self.state != TARING and (self.w is None or now - self.w_t > 0.3):   # the ftm node is silent while it tares
            stale = "FTM wrench"
        if stale:
            if self.state != RUN:
                return self.halt(f"{stale} stale while arming", True)
            # while running: hold still, resume when the feed returns, give up after 2 s
            self.stale_since = self.stale_since or now
            self.tw[:] = 0.0
            if self.live and self.stream_on:
                self.send_vel(np.zeros(6))
            if now - self.stale_since > 2.0:
                return self.halt(f"{stale} stale for 2 s", True)
            if now - self.last_wall > 1.0:
                self.last_wall = now
                self.get_logger().warn(f"{stale} stalled for {now - self.stale_since:.1f} s - holding still")
            return
        self.stale_since = 0.0
        if self.live and self.stream_on and self.state != RUN:
            self.send_vel(np.zeros(6))                         # keep the driver stream alive (holding still)
        if self.state == STREAMING:
            if self.stream_on:
                self.state, self.t_state = SETTLE, now
            elif now - self.t_state > 5.0:
                return self.halt("the driver did not start streaming", True)
            return
        if self.state == SETTLE:
            if now - self.t_state >= self.p("arm_settle_s"):
                if self.c_bias.service_is_ready():
                    self.c_bias.call_async(Trigger.Request())  # tare AFTER streaming started: absorbs its baseline step
                self.state, self.t_state = TARING, now
            return
        if self.state == TARING:
            if now - self.t_state >= self.p("tare_s"):
                self.state, self.t_state, self.quiet_max = QUIET, now, 0.0
                self.quiet_sum, self.quiet_n = 0.0, 0
            return
        if self.state == QUIET:
            nrm = float(np.linalg.norm(self.w[:3]))
            self.quiet_max = max(self.quiet_max, nrm)
            self.quiet_sum += nrm
            self.quiet_n += 1
            if now - self.t_state >= self.p("quiet_s"):
                mean = self.quiet_sum / max(1, self.quiet_n)
                # the phantom force is ~19 N and sustained; a noise spike is short: judge on the mean, with a high cap on the peak
                if mean > self.p("quiet_force_n") or self.quiet_max > 3.0 * self.p("quiet_force_n"):
                    return self.halt(f"sensor not quiet after the tare (mean |F| {mean:.1f} N, peak {self.quiet_max:.1f} N): hands on the gripper, "
                                     "or the sensor is disturbed", True)
                self.origin = K.tool0(self.q) @ self.T_t_tcp
                self.origin = self.origin[:3, 3].copy()
                self.fw = self.w.copy()
                self.state = RUN
                self.get_logger().info(f"armed ({'LIVE' if self.live else 'DRY RUN'}): quiet (mean {mean:.1f} N, peak {self.quiet_max:.1f} N), "
                                       f"soft fence {self.p('max_travel_m') * 100:.0f} cm from here. "
                                       + ("Hold LB (move) or RB (rotate) while guiding." if self.live and self.p("button_modes") else f"Hold button {int(self.p('deadman_button'))} while guiding." if self.live else
                                          "Push the gripper and watch the numbers."))
            return
        # ---- RUN ----
        live = self.live
        if live and self.p("dry_run"):
            return self.halt("dry_run was switched on")
        if (not live) and (not self.p("dry_run")):
            if now - self.last_wall > 5.0:
                self.last_wall = now
                self.get_logger().warn("dry_run is now false, but the mode is fixed when arming: run /admittance/stop, then /admittance/start")
        fresh = now - self.dm_t < 0.35
        if self.p("button_modes"):
            hp, ho = fresh and self.held("button_position"), fresh and self.held("button_orient")
            deadman = (not self.p("require_deadman")) or hp or ho
            mode_now = "full" if (hp and ho) else "translation" if hp else "wrist" if ho else self.p("mode")
            tag = "BOTH" if (hp and ho) else "POS" if hp else "ORI" if ho else "none"
        else:
            deadman = (not self.p("require_deadman")) or (fresh and self.held("deadman_button"))
            mode_now = self.p("mode")
            tag = "held" if deadman else "none"
        w = self.w.copy()
        testing = self.test_left > 0.0
        if testing and (deadman or not live):
            self.test_left -= self.dt
        if np.linalg.norm(w[:3]) > self.p("overload_force_n") or np.linalg.norm(w[3:]) > self.p("overload_torque_nm"):
            return self.halt(f"overload: |F| {np.linalg.norm(w[:3]):.0f} N, |T| {np.linalg.norm(w[3:]):.1f} Nm", True)

        T_w_t = K.tool0(self.q)
        T_w_s = T_w_t @ self.T_t_s
        T_w_tcp = T_w_t @ self.T_t_tcp
        Rws = T_w_s[:3, :3]
        # the fence is measured at the CONTROL point: the tool tip in position mode, the wrist centre in orientation mode
        p_fence = K.wrist_center(self.q) if mode_now == "wrist" else T_w_tcp[:3, 3]
        if (deadman and not self.dm_prev) or mode_now != self.origin_mode:
            self.origin = p_fence.copy()                  # every press (and every mode change) starts a new stroke: measured from here
            self.origin_mode = mode_now
        self.dm_prev = deadman
        off = p_fence - self.origin
        travel = float(np.linalg.norm(off))
        stroke_over = travel > self.p("max_travel_m") + self.p("fence_hard_margin_m")
        fence = travel > self.p("max_travel_m")
        out_dir = off / travel if (fence and travel > 1e-6) else None      # outward direction of the soft fence
        if stroke_over and deadman:
            # past the hard margin: pause (no node stop). Release the button and press again to start a new stroke.
            self.tw[:] = 0.0
            if live and self.stream_on:
                self.send_vel(np.zeros(6))
            if now - self.last_wall > 1.0:
                self.last_wall = now
                self.get_logger().warn(f"stroke limit: {travel * 100:.0f} cm from where you pressed - release the button and press again to continue")
            return

        # ---- wrench -> desired twist (world frame, at the TCP) ----
        if testing:
            v_w, w_w = np.array(self.p("test_twist")[:3], float), np.array(self.p("test_twist")[3:], float)
            f_eff = np.zeros(3)
        else:
            self.fw += min(1.0, self.dt / max(1e-3, self.p("force_filter_s"))) * (w - self.fw)
            f_eff, t_eff = self.fw[:3] - self.bias[:3], self.fw[3:] - self.bias[3:]
            if self.p("torque_about_tcp"):
                t_eff = t_eff - np.cross(self.r_tcp_s, f_eff)
            f_dz = deadzone(f_eff, self.p("force_deadband_n"))
            if self.p("osc_guard"):
                if now - self.osc_t >= 0.25:                                   # compare the push direction every 0.25 s
                    self.osc_t = now
                    n1, n0 = float(np.linalg.norm(f_dz)), float(np.linalg.norm(self.osc_prev))
                    if n1 > 4.0 and n0 > 4.0 and float(f_dz @ self.osc_prev) < -0.5 * n1 * n0:
                        self.osc_flips.append(now)
                    self.osc_prev = f_dz.copy()
                    self.osc_flips = [t for t in self.osc_flips if now - t < 3.0]
                    if len(self.osc_flips) >= 3:                               # 3 reversals within 3 s: oscillating
                        self.osc_boost = min(self.p("osc_boost_max"), self.osc_boost * 2.0)
                        self.osc_flips = []
                        self.osc_decay_t = now
                        self.get_logger().warn(f"oscillation detected - damping x{self.osc_boost:.0f} (relax your grip to get it back)")
                if self.osc_boost > 1.0 and now - self.osc_decay_t > 4.0:       # relax back when it is calm
                    self.osc_boost = max(1.0, self.osc_boost * 0.5)
                    self.osc_decay_t = now
            tilt = deadzone(np.array([t_eff[0], t_eff[1], 0.0]), self.p("torque_deadband_nm"))               # tilting the tool
            twist = float(deadzone(np.array([t_eff[2], 0.0, 0.0]), self.p("torque_deadband_twist_nm"))[0])    # twisting about the tool axis
            mode = mode_now
            if mode == "wrist":
                # torque of the push about the WRIST CENTRE: a push at the fingertips turns the tool about the wrist, joints 1-3 stay still
                r_sw = Rws.T @ (T_w_s[:3, 3] - K.wrist_center(self.q))             # sensor origin relative to the wrist centre, in sensor axes
                t_w = t_eff + np.cross(r_sw, f_eff)
                tilt = deadzone(np.array([t_w[0], t_w[1], 0.0]), self.p("torque_deadband_nm"))
                twist = float(deadzone(np.array([t_w[2], 0.0, 0.0]), self.p("torque_deadband_twist_nm"))[0])
            v_s = f_dz / (self.p("damping_n_s_m") * self.osc_boost) if mode in ("full", "translation") else np.zeros(3)
            w_s = (np.array([tilt[0] / self.p("damping_nm_s_rad"), tilt[1] / self.p("damping_nm_s_rad"),
                             twist / self.p("damping_twist_nm_s_rad")]) / self.osc_boost
                   if mode in ("full", "rotation", "wrist") else np.zeros(3))
            v_w, w_w = Rws @ v_s, Rws @ w_s
        for tok in [x.strip() for x in self.p("lock_world_axes").split(",") if x.strip()]:
            if tok in ("x", "y", "z"):
                v_w["xyz".index(tok)] = 0.0
            elif tok in ("rx", "ry", "rz"):
                w_w["xyz".index(tok[1])] = 0.0
        v_w, w_w = limit_norm(v_w, self.p("max_lin_m_s")), limit_norm(w_w, self.p("max_ang_rad_s"))
        if out_dir is not None and float(v_w @ out_dir) > 0:
            v_w = v_w - float(v_w @ out_dir) * out_dir                # soft fence: slide along it or move back, not outward

        if live and not deadman:
            v_w, w_w = np.zeros(3), np.zeros(3)                  # button released: stop at once
            self.tw[:] = 0.0

        # ---- smoothing + acceleration limit ----
        a = min(1.0, self.dt / max(1e-3, self.p("smoothing_s")))
        tgt = np.concatenate([v_w, w_w])
        new = self.tw + a * (tgt - self.tw)
        dv = limit_norm(new[:3] - self.tw[:3], self.p("accel_lin_m_s2") * self.dt)
        dw = limit_norm(new[3:] - self.tw[3:], self.p("accel_ang_rad_s2") * self.dt)
        self.tw = self.tw + np.concatenate([dv, dw])
        if out_dir is not None and float(self.tw[:3] @ out_dir) > 0:
            self.tw[:3] -= float(self.tw[:3] @ out_dir) * out_dir      # no outward speed left in the filter either
        if np.linalg.norm(self.tw[:3]) < 1e-4 and np.linalg.norm(self.tw[3:]) < 1e-3:
            self.tw[:] = 0.0

        # ---- auto-zero of the compensation residual while the arm stands still ----
        if not testing:
            if np.linalg.norm(self.tw) == 0.0:
                self.still_t = self.still_t or now
                small = np.linalg.norm(w[:3] - self.bias[:3]) < 6.0 and np.linalg.norm(w[3:] - self.bias[3:]) < 0.5
                if self.p("auto_zero") and small and now - self.still_t > 0.6:
                    self.bias += 0.03 * (w - self.bias)
            else:
                self.still_t = 0.0

        # ---- joint velocities: damped Jacobian, translation has priority over rotation in the joint-speed budget ----
        if mode_now != self.last_mode:
            self.tw[:] = 0.0                                              # the twist is defined at a different point in the new mode
            self.last_mode = mode_now
        p_ctrl = K.wrist_center(self.q) if mode_now == "wrist" else T_w_tcp[:3, 3]
        J = K.jacobian(self.q, p_ctrl)
        A, smin = K.dls_matrix(J)
        qd_v, qd_w = A[:, :3] @ self.tw[:3], A[:, 3:] @ self.tw[3:]
        cap = self.p("max_joint_deg_s") * DEG
        if float(np.max(np.abs(qd_v))) > cap:
            qd = qd_v * (cap / float(np.max(np.abs(qd_v))))          # translation alone does not fit: scale it
        else:
            alpha = 1.0                                              # as much rotation as still fits next to the translation
            for i in range(6):
                if abs(qd_w[i]) > 1e-9:
                    alpha = min(alpha, max((cap - qd_v[i] * np.sign(qd_w[i])) / abs(qd_w[i]), 0.0))
            qd = qd_v + alpha * qd_w

        # ---- per-joint soft limits: only the joint that is close to a limit or a singular value slows down ----
        for i in range(6):
            lo, hi = K.LIMITS[i]
            head = (hi - 0.05 - self.q[i]) if qd[i] > 0 else (self.q[i] - lo - 0.05)
            qd[i] *= max(0.0, min(1.0, head / 0.20))
        for j, d0, d1 in ((4, 15 * DEG, 35 * DEG), (2, 12 * DEG, 30 * DEG)):     # wrist (joint 5) and elbow (joint 3) near 0 deg = singular
            if qd[j] * self.q[j] < 0:                                              # moving towards 0
                qd[j] *= max(0.0, min(1.0, (abs(self.q[j]) - d0) / (d1 - d0)))
        if live and smin < self.p("singularity_floor") and np.any(qd):
            # last resort, direction-aware: only motion that makes the arm MORE singular is blocked, so you can always push back out
            qp = self.q + qd * 0.25
            s_pred = float(np.linalg.svd(K.jacobian(qp, (K.tool0(qp) @ self.T_t_tcp)[:3, 3]), compute_uv=False)[-1])
            if s_pred < smin - 1e-4:
                qd[:] = 0.0
                self.tw[:] = 0.0
                if now - self.last_wall > 1.0:
                    self.last_wall = now
                    self.get_logger().warn(f"reach limit / singularity (smallest singular value {smin:.3f}): that direction is blocked, "
                                           "push the other way (towards the base) to get out")

        # ---- collision guard (virtual walls): check the state the REQUESTED motion leads to, so pushing out of a contact is always allowed ----
        if not np.all(np.isfinite(qd)):
            return self.halt("non-finite joint velocity", True)
        guard = ""
        if now - self.now_t > 0.3:
            self.request_now()
        if np.any(qd):
            self.request_check(self.q + qd * 0.4)                  # result arrives within ~50 ms and refers to this very direction
            if self.valid is None or now - self.valid_t > 0.8:
                guard = "waiting for the collision check" if self.valid is None else "collision check stale"
            elif not self.valid and self.depth_pred > self.depth_now + 0.001:
                # blocked only if the requested motion makes the penetration deeper than it is now; sliding or backing out is fine
                guard = f"virtual wall: {self.valid_why} ({self.depth_pred * 1000:.0f} mm deep vs {self.depth_now * 1000:.0f} mm now)"
            if guard:
                qd[:] = 0.0
                self.tw *= 0.0
                if now - self.last_wall > 1.0:
                    self.last_wall = now
                    self.get_logger().warn(guard + " - push the other way to get out")

        # ---- output ----
        tw = TwistStamped()
        tw.header.stamp = self.get_clock().now().to_msg()
        tw.header.frame_id = "world"
        tw.twist.linear.x, tw.twist.linear.y, tw.twist.linear.z = [float(x) for x in self.tw[:3]]
        tw.twist.angular.x, tw.twist.angular.y, tw.twist.angular.z = [float(x) for x in self.tw[3:]]
        self.pub_tw.publish(tw)
        if live and self.stream_on:
            self.send_vel(qd if deadman else np.zeros(6))
        active = np.linalg.norm(self.tw) > 0 or np.linalg.norm(f_eff) > 2.0 or testing
        if now - self.last_log > (1.0 if active else 5.0):
            self.last_log = now
            self.get_logger().info(
                f"{'LIVE' if live and self.stream_on else 'DRY'}  F {np.round(f_eff, 1)} N  "
                f"v {np.round(self.tw[:3] * 1000, 0)} mm/s  w {np.round(np.degrees(self.tw[3:]), 1)} deg/s  "
                f"qd_max {np.degrees(np.max(np.abs(qd))):.1f} deg/s  sv_min {smin:.2f}  travel {travel * 100:.0f} cm{' (FENCE)' if fence else ''}  "
                f"{'damping x%.0f  ' % self.osc_boost if self.osc_boost > 1.0 else ''}"
                f"[{tag}]  "
                f"{guard or ('walls OK' if self.valid else ('in contact %.0f mm' % (self.depth_now * 1000) if self.depth_now > 0 else ''))}")

    def on_stream_started(self, f):
        self.stream_pending = False
        try:
            r = f.result()
        except Exception as e:
            return self.halt(f"stream_start failed: {e}", True)
        if not r.success:
            return self.halt(f"driver refused streaming: {r.message}", True)
        self.stream_on = True
        self.get_logger().info("driver streaming: " + r.message)


def main():
    rclpy.init()
    node = Admittance()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.halt("shutting down")
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
