#!/usr/bin/env python3
import math
import threading
import time
import tkinter as tk
from tkinter import ttk

from action_msgs.msg import GoalStatus
from action_msgs.srv import CancelGoal
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from moveit_msgs.srv import GetStateValidity
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

SIM_JOINTS = [
    "joint2_to_joint1",
    "joint3_to_joint2",
    "joint4_to_joint3",
    "joint5_to_joint4",
    "joint6_to_joint5",
    "joint6output_to_joint6",
]
REAL_JOINTS = ["joint1", "joint2", "joint3", "joint4", "joint5"]

DEFAULT_ACTION = "/arm_group_controller/follow_joint_trajectory"
DEFAULT_VALIDITY_SRV = "/check_state_validity"
DEFAULT_PREVIEW_TOPIC = "/gui_preview/joint_states"


class ArmBridge(Node):
    def __init__(self):
        super().__init__("arm_slider_gui")

        self.declare_parameter("real_robot", False)
        self.realRobot = bool(self.get_parameter("real_robot").value)

        self.declare_parameter("action_name", DEFAULT_ACTION)
        self.declare_parameter("joint_states_topic", "/joint_states")
        self.declare_parameter("preview_joint_states_topic", DEFAULT_PREVIEW_TOPIC)
        self.declare_parameter("validity_service", DEFAULT_VALIDITY_SRV)
        self.declare_parameter("group_name", "arm_group")
        self.declare_parameter("joints", REAL_JOINTS if self.realRobot else SIM_JOINTS)
        self.declare_parameter("limits_min_deg", Parameter.Type.DOUBLE_ARRAY)
        self.declare_parameter("limits_max_deg", Parameter.Type.DOUBLE_ARRAY)
        self.declare_parameter("home_deg", Parameter.Type.DOUBLE_ARRAY)
        self.declare_parameter("default_duration_sec", 6.0)
        self.declare_parameter("max_velocity_rad_s", 1.5)
        self.declare_parameter("joint_state_timeout_sec", 2.0)
        self.declare_parameter("trajectory_steps", 40 if self.realRobot else 20)
        self.declare_parameter("max_delta_rad", 0.08 if self.realRobot else 0.0)

        self.actionName = self._param("action_name")
        self.topic = self._param("joint_states_topic")
        self.previewTopic = self._param("preview_joint_states_topic")
        self.validityServiceName = self._param("validity_service")
        self.groupName = self._param("group_name")
        self.joints = list(self._param("joints") or [])
        self.limMin = list(self._param("limits_min_deg") or [])
        self.limMax = list(self._param("limits_max_deg") or [])
        self.homeDeg = list(self._param("home_deg") or [])
        self.defaultDuration = float(self._param("default_duration_sec"))
        self.maxVel = float(self._param("max_velocity_rad_s"))
        self.jsTimeout = float(self._param("joint_state_timeout_sec"))
        self.steps = max(2, int(self._param("trajectory_steps")))
        self.maxDeltaRad = float(self._param("max_delta_rad"))

        self.lock = threading.Lock()
        self.positions = {}
        self.lastJsMono = None
        self.lastJsText = "-"
        self.moving = False
        self.goalHandle = None
        self.motionText = "Beklemede"
        self.lastError = ""
        self.collisionWarning = ""

        self.create_subscription(JointState, self.topic, self._onJs, 10)
        self.previewPub = self.create_publisher(JointState, self.previewTopic, 10)
        self.client = ActionClient(self, FollowJointTrajectory, self.actionName)
        self.validityClient = self.create_client(GetStateValidity, self.validityServiceName)

        mode = "GERCEK ROBOT" if self.realRobot else "SIMULASYON"
        self.get_logger().info(
            f"Mod: {mode} | action: {self.actionName} | joints: {self.joints}"
        )

    def _param(self, name):
        try:
            return self.get_parameter(name).value
        except Exception:
            return None

    def limitsProblem(self):
        n = len(self.joints)
        if n == 0:
            return "Joint listesi bos. Hareket devre disi."
        if len(self.limMin) != n or len(self.limMax) != n:
            return (
                f"Limit tanimsiz: limits_min_deg / limits_max_deg parametreleri "
                f"{n} deger icermeli (derece). Hareket devre disi."
            )
        for j, lo, hi in zip(self.joints, self.limMin, self.limMax):
            if not lo < hi:
                return f"Gecersiz limit ({j}): min >= max. Hareket devre disi."
        return None

    def _onJs(self, msg):
        if not msg.name or len(msg.name) != len(msg.position):
            return
        with self.lock:
            for n, p in zip(msg.name, msg.position):
                self.positions[n] = p
            self.lastJsMono = time.monotonic()
            self.lastJsText = time.strftime("%H:%M:%S")

    def snapshot(self):
        with self.lock:
            age = None if self.lastJsMono is None else time.monotonic() - self.lastJsMono
            missing = [j for j in self.joints if j not in self.positions]
            return {
                "positions": {j: self.positions.get(j) for j in self.joints},
                "all_positions": dict(self.positions),
                "missing": missing,
                "js_age": age,
                "js_ok": age is not None and age <= self.jsTimeout,
                "js_text": self.lastJsText,
                "moving": self.moving,
                "motion_text": self.motionText,
                "error": self.lastError,
                "collision": self.collisionWarning,
                "server_ready": self.client.server_is_ready(),
                "validity_ready": self.validityClient.service_is_ready(),
            }

    def _setError(self, text):
        with self.lock:
            self.lastError = text

    def publishPreview(self, targetsRad):
        snap = self.snapshot()
        merged = dict(snap["all_positions"])
        for j, val in zip(self.joints, targetsRad):
            merged[j] = val

        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = list(merged.keys())
        msg.position = [float(merged[k]) for k in msg.name]
        self.previewPub.publish(msg)

    def checkCollision(self, targetsRad):
        if not self.validityClient.service_is_ready():
            warnText = f"Collision servisi yok: {self.validityServiceName}"
            with self.lock:
                self.collisionWarning = warnText
            return None, warnText

        snap = self.snapshot()
        merged = dict(snap["all_positions"])
        for j, val in zip(self.joints, targetsRad):
            merged[j] = val

        req = GetStateValidity.Request()
        req.group_name = self.groupName
        req.robot_state.joint_state.header.stamp = self.get_clock().now().to_msg()
        req.robot_state.joint_state.name = list(merged.keys())
        req.robot_state.joint_state.position = [
            float(merged[k]) for k in req.robot_state.joint_state.name
        ]

        future = self.validityClient.call_async(req)
        deadline = time.monotonic() + 1.0
        while not future.done() and time.monotonic() < deadline:
            time.sleep(0.01)

        if not future.done():
            warnText = "Collision kontrolu zaman asimina ugradi."
            with self.lock:
                self.collisionWarning = warnText
            return None, warnText

        try:
            resp = future.result()
        except Exception as exc:
            warnText = f"Collision kontrol hatasi: {exc}"
            with self.lock:
                self.collisionWarning = warnText
            return None, warnText

        if resp.valid:
            with self.lock:
                self.collisionWarning = ""
            return False, None

        pairs = []
        for c in resp.contacts:
            b1 = c.contact_body_1 or "bilinmeyen"
            b2 = c.contact_body_2 or "bilinmeyen"
            pair = f"{b1} <-> {b2}"
            if pair not in pairs:
                pairs.append(pair)

        detail = ", ".join(pairs) if pairs else "contact listesi bos (ACM/group kontrol edin)"
        warnText = f"COLLISION TESPIT EDILDI: {detail}"
        with self.lock:
            self.collisionWarning = warnText
        return True, warnText

    def sendMove(self, targetsRad, duration):
        snap = self.snapshot()
        if snap["moving"]:
            return "Hareket suruyor."
        if not snap["server_ready"]:
            return f"Action sunucusu yok: {self.actionName}"
        if not snap["js_ok"] or snap["missing"]:
            return "Guncel /joint_states yok veya eksik joint var."
        if duration <= 0.0:
            return "Sure 0'dan buyuk olmali."

        hasCollision, colMsg = self.checkCollision(targetsRad)
        if hasCollision:
            return f"Hareket engellendi ({colMsg})"

        current = [snap["positions"][j] for j in self.joints]
        maxDelta = max(abs(t - c) for t, c in zip(targetsRad, current))
        if self.maxDeltaRad > 0.0 and maxDelta > self.maxDeltaRad:
            return (
                f"Hedef mevcut pozisyondan en fazla {self.maxDeltaRad:.3f} rad "
                f"({math.degrees(self.maxDeltaRad):.1f} derece) uzakta olabilir "
                f"(gercek robot guvenlik siniri). Su an: {math.degrees(maxDelta):.1f} derece."
            )
        if maxDelta / duration > self.maxVel:
            need = maxDelta / self.maxVel
            return (
                f"Istenen hiz {self.maxVel:.2f} rad/s sinirini asiyor. "
                f"Sureyi en az {need:.1f} sn yapin."
            )

        traj = JointTrajectory()
        traj.joint_names = list(self.joints)
        for i in range(1, self.steps + 1):
            r = i / self.steps
            s = r * r * (3.0 - 2.0 * r)
            pt = JointTrajectoryPoint()
            pt.positions = [c + (t - c) * s for c, t in zip(current, targetsRad)]
            total = duration * r
            sec = int(total)
            pt.time_from_start = Duration(sec=sec, nanosec=int((total - sec) * 1e9))
            traj.points.append(pt)
        goal = FollowJointTrajectory.Goal()
        goal.trajectory = traj
        goal.trajectory.header.stamp = self.get_clock().now().to_msg()

        with self.lock:
            self.moving = True
            self.goalHandle = None
            self.lastError = ""
            self.motionText = "Goal gonderildi, kabul bekleniyor"
        self.client.send_goal_async(goal).add_done_callback(self._onGoalResponse)
        return None

    def _onGoalResponse(self, future):
        try:
            handle = future.result()
        except Exception as exc:
            with self.lock:
                self.moving = False
                self.motionText = "Hata"
                self.lastError = f"Goal gonderilemedi: {exc}"
            return
        if not handle.accepted:
            with self.lock:
                self.moving = False
                self.motionText = "Reddedildi"
                self.lastError = "Controller goal'u reddetti."
            return
        with self.lock:
            self.goalHandle = handle
            self.motionText = "Hareket ediyor"
        handle.get_result_async().add_done_callback(self._onResult)

    def _onResult(self, future):
        try:
            resp = future.result()
        except Exception as exc:
            with self.lock:
                self.moving = False
                self.motionText = "Hata"
                self.lastError = f"Sonuc alinamadi: {exc}"
            return
        status = resp.status
        code = resp.result.error_code
        with self.lock:
            self.moving = False
            self.goalHandle = None
            if (
                status == GoalStatus.STATUS_SUCCEEDED
                and code == FollowJointTrajectory.Result.SUCCESSFUL
            ):
                self.motionText = "Tamamlandi"
            elif status == GoalStatus.STATUS_CANCELED:
                self.motionText = "Iptal edildi"
            else:
                self.motionText = "Basarisiz"
                self.lastError = (
                    f"status={status}, error_code={code}, "
                    f"{resp.result.error_string}"
                )

    def cancel(self):
        with self.lock:
            handle = self.goalHandle
            moving = self.moving
        if not moving:
            return "Aktif hareket yok."
        if handle is None:
            return "Goal henuz kabul edilmedi; iptal gonderilemedi, tekrar deneyin."
        handle.cancel_goal_async().add_done_callback(self._onCancel)
        return None

    def _onCancel(self, future):
        try:
            resp = future.result()
            ok = resp.return_code == CancelGoal.Response.ERROR_NONE
        except Exception as exc:
            self._setError(f"Iptal istegi basarisiz: {exc}")
            return
        if not ok:
            self._setError(f"Iptal reddedildi (return_code={resp.return_code}).")


class App:
    def __init__(self, root, node):
        self.root = root
        self.node = node
        self.synced = False
        self.guiError = ""
        self.lastCheckMono = 0.0
        self.limitProblem = node.limitsProblem()
        self.mode = "GERCEK ROBOT" if node.realRobot else "SIMULASYON"
        root.title(f"myCobot 280 - Slider Kontrol ({self.mode})")
        root.protocol("WM_DELETE_WINDOW", self.close)

        frame = ttk.Frame(root, padding=10)
        frame.grid(sticky="nsew")
        self.targets = []
        self.curLabels = []
        n = len(node.joints)
        for i, name in enumerate(node.joints):
            ttk.Label(frame, text=name, width=24).grid(row=i, column=0, sticky="w")
            if self.limitProblem is None:
                lo, hi = node.limMin[i], node.limMax[i]
            else:
                lo, hi = -180.0, 180.0
            var = tk.DoubleVar(value=0.0)
            sc = tk.Scale(
                frame,
                from_=lo,
                to=hi,
                resolution=0.1,
                orient="horizontal",
                length=380,
                variable=var,
                command=self.onSliderChange,
                state="normal" if self.limitProblem is None else "disabled",
            )
            sc.grid(row=i, column=1, padx=6)
            cur = ttk.Label(frame, text="mevcut: -", width=18)
            cur.grid(row=i, column=2, sticky="w")
            self.targets.append((var, sc))
            self.curLabels.append(cur)

        r = n
        ttk.Label(frame, text="Sure (sn):").grid(row=r, column=0, sticky="e")
        self.durVar = tk.StringVar(value=str(node.defaultDuration))
        ttk.Entry(frame, textvariable=self.durVar, width=8).grid(
            row=r, column=1, sticky="w", padx=6
        )

        btns = ttk.Frame(frame)
        btns.grid(row=r + 1, column=0, columnspan=3, pady=8)
        self.moveBtn = ttk.Button(btns, text="Hareket Et", command=self.onMove)
        self.moveBtn.pack(side="left", padx=4)
        self.homeBtn = ttk.Button(btns, text="Home", command=self.onHome)
        self.homeBtn.pack(side="left", padx=4)
        self.stopBtn = ttk.Button(btns, text="Durdur / Iptal Et", command=self.onCancel)
        self.stopBtn.pack(side="left", padx=4)
        self.syncBtn = ttk.Button(
            btns, text="Slider'lari Mevcut Pozisyona Esitle", command=self.syncSliders
        )
        self.syncBtn.pack(side="left", padx=4)

        self.connLbl = ttk.Label(frame, text="")
        self.jsLbl = ttk.Label(frame, text="")
        self.motionLbl = ttk.Label(frame, text="")
        self.colLbl = ttk.Label(
            frame, text="", foreground="red", wraplength=600, justify="left"
        )
        self.errLbl = ttk.Label(
            frame, text="", foreground="red", wraplength=600, justify="left"
        )
        for k, w in enumerate(
            (self.connLbl, self.jsLbl, self.motionLbl, self.colLbl, self.errLbl)
        ):
            w.grid(row=r + 2 + k, column=0, columnspan=3, sticky="w")
        ttk.Label(
            frame,
            text="UYARI: Iptal, guvenli durdurmayi garanti etmez. "
            "Fiziksel acil durdurma erisilebilir olmali.",
            foreground="darkorange",
        ).grid(row=r + 7, column=0, columnspan=3, sticky="w")

        self.poll()

    def _currentTargetsRad(self):
        return [math.radians(var.get()) for var, _ in self.targets]

    def _homeTargetsDeg(self):
        n = len(self.node.joints)
        if len(self.node.homeDeg) == n and n > 0:
            return [float(x) for x in self.node.homeDeg]
        return [0.0] * n

    def onSliderChange(self, _val):
        if self.limitProblem is not None:
            return
        targets = self._currentTargetsRad()
        self.node.publishPreview(targets)
        now = time.monotonic()
        if now - self.lastCheckMono >= 0.15:
            self.lastCheckMono = now
            self.node.checkCollision(targets)

    def onHome(self):
        if self.limitProblem is not None:
            self.guiError = self.limitProblem
            return
        homeDegs = self._homeTargetsDeg()
        for (var, sc), deg in zip(self.targets, homeDegs):
            lo, hi = float(sc.cget("from")), float(sc.cget("to"))
            var.set(min(max(deg, lo), hi))
        self.synced = True
        self.guiError = ""
        targets = self._currentTargetsRad()
        self.node.publishPreview(targets)
        self.node.checkCollision(targets)
        try:
            duration = float(self.durVar.get().replace(",", "."))
        except ValueError:
            self.guiError = "Sure gecerli bir sayi degil."
            return
        err = self.node.sendMove(targets, duration)
        self.guiError = err or ""

    def syncSliders(self):
        snap = self.node.snapshot()
        if snap["missing"] or not snap["js_ok"]:
            self.guiError = "Esitleme icin guncel ve eksiksiz /joint_states gerekli."
            return
        self.guiError = ""
        for (var, sc), j in zip(self.targets, self.node.joints):
            deg = math.degrees(snap["positions"][j])
            lo, hi = float(sc.cget("from")), float(sc.cget("to"))
            var.set(min(max(deg, lo), hi))
            if self.limitProblem is None and not lo <= deg <= hi:
                self.guiError = f"{j} mevcut pozisyonu limit disinda ({deg:.1f} derece)."
        self.synced = True
        targets = self._currentTargetsRad()
        self.node.publishPreview(targets)
        self.node.checkCollision(targets)

    def onMove(self):
        if self.limitProblem:
            self.guiError = self.limitProblem
            return
        if not self.synced:
            self.guiError = "Once /joint_states ile esitleme tamamlanmali."
            return
        try:
            duration = float(self.durVar.get().replace(",", "."))
        except ValueError:
            self.guiError = "Sure gecerli bir sayi degil."
            return
        targets = self._currentTargetsRad()
        self.node.publishPreview(targets)
        err = self.node.sendMove(targets, duration)
        self.guiError = err or ""

    def onCancel(self):
        err = self.node.cancel()
        if err:
            self.guiError = err

    def poll(self):
        s = self.node.snapshot()
        for lbl, j in zip(self.curLabels, self.node.joints):
            p = s["positions"][j]
            lbl.config(
                text="mevcut: -" if p is None else f"mevcut: {math.degrees(p):7.2f} deg"
            )

        if s["js_ok"] and s["server_ready"]:
            conn = "BAGLI (joint_states + action sunucusu)"
        else:
            parts = []
            if not s["js_ok"]:
                parts.append(f"/joint_states yok ({self.node.topic})")
            if not s["server_ready"]:
                parts.append(f"action sunucusu yok ({self.node.actionName})")
            conn = "BAGLANTI SORUNU: " + "; ".join(parts)
        self.connLbl.config(text=f"Mod: {self.mode} | Baglanti: {conn}")
        age = "-" if s["js_age"] is None else f"{s['js_age']:.1f} sn once"
        self.jsLbl.config(text=f"Son joint-state: {s['js_text']} ({age})")
        self.motionLbl.config(text=f"Hareket: {s['motion_text']}")
        self.colLbl.config(text=s["collision"])

        errs = [
            e
            for e in (
                self.limitProblem,
                f"Eksik joint: {s['missing']}" if s["missing"] and s["js_ok"] else "",
                s["error"],
                self.guiError,
            )
            if e
        ]
        self.errLbl.config(text="Son hata: " + " | ".join(errs) if errs else "")

        if not self.synced and s["js_ok"] and not s["missing"]:
            self.syncSliders()

        canMove = (not s["moving"]) and self.limitProblem is None
        self.moveBtn.config(state="normal" if canMove else "disabled")
        self.homeBtn.config(state="normal" if canMove else "disabled")
        self.stopBtn.config(state="normal" if s["moving"] else "disabled")
        self.root.after(100, self.poll)

    def close(self):
        self.root.destroy()


def main():
    rclpy.init()
    node = ArmBridge()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    spinThread = threading.Thread(target=executor.spin, daemon=True)
    spinThread.start()
    try:
        root = tk.Tk()
        App(root, node)
        root.mainloop()
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
"""


cd ~/myc280_ws
source /opt/ros/humble/setup.bash
source ~/myc280_ws/install/setup.bash
ros2 launch myc280_moveit_config demo.launch.py




cd ~/myc280_ws
colcon build --symlink-install --packages-select myc_real_robot
source install/setup.bash
ros2 run myc_real_robot myc_arm_gui --ros-args \
  -p real_robot:=false \
  -p limits_min_deg:="[-165.0, -165.0, -165.0, -165.0, -165.0, -180.0]" \
  -p limits_max_deg:="[165.0, 165.0, 165.0, 165.0, 165.0, 180.0]"

  

"""