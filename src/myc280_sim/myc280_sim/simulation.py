#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import json
import math
import os
import queue
import threading
import time
import xml.etree.ElementTree as ET
import tkinter as tk

import rclpy
from action_msgs.msg import GoalStatus
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint, MoveItErrorCodes
from rcl_interfaces.msg import ParameterType
from rcl_interfaces.srv import GetParameters
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import JointState
from std_msgs.msg import String

MOVEIT_ERROR_NAMES = {
    getattr(MoveItErrorCodes, n): n
    for n in dir(MoveItErrorCodes)
    if n.isupper() and isinstance(getattr(MoveItErrorCodes, n), int)
}


def waitFuture(fut, timeout, abort=None):
    done = threading.Event()
    fut.add_done_callback(lambda _f: done.set())
    end = time.monotonic() + timeout
    while not done.is_set():
        if abort is not None and abort():
            return False
        if time.monotonic() >= end:
            return False
        done.wait(0.1)
    return True


def _extractUrdfXml(rawText):
    start = rawText.find("<robot")
    if start == -1:
        return rawText
    end = rawText.rfind("</robot>")
    if end == -1:
        return rawText[start:]
    return rawText[start : end + len("</robot>")]


def _getJointType(elem):
    for k, v in elem.attrib.items():
        if k == "type" or k.endswith("}type") or k.endswith(":type") or k.endswith("type"):
            return v.strip()
    return None


def parseModel(urdfXml, srdfXml, groupName, homeName, log):
    cleanUrdf = _extractUrdfXml(urdfXml)
    urdf = ET.fromstring(cleanUrdf.encode("utf-8"))
    joints = {}
    adj = {}
    for j in urdf.iter():
        tag = j.tag.split("}")[-1]
        if tag != "joint":
            continue
        name = j.get("name")
        parent = child = lim = mimic = None
        for sub in j:
            stag = sub.tag.split("}")[-1]
            if stag == "parent":
                parent = sub
            elif stag == "child":
                child = sub
            elif stag == "limit":
                lim = sub
            elif stag == "mimic":
                mimic = sub
        lower = upper = None
        if lim is not None:
            if lim.get("lower") is not None:
                lower = float(lim.get("lower"))
            if lim.get("upper") is not None:
                upper = float(lim.get("upper"))
        parentLink = parent.get("link") if parent is not None else None
        childLink = child.get("link") if child is not None else None
        jtype = _getJointType(j)
        joints[name] = {
            "type": jtype,
            "parent": parentLink,
            "child": childLink,
            "lower": lower,
            "upper": upper,
            "mimic": mimic is not None,
        }
        if parentLink is not None and childLink is not None:
            adj.setdefault(parentLink, []).append((childLink, name))

    cleanSrdf = _extractUrdfXml(srdfXml)
    srdf = ET.fromstring(cleanSrdf.encode("utf-8"))
    groups = {}
    for g in srdf.iter():
        if g.tag.split("}")[-1] != "group":
            continue
        if g.get("name") is None or g.find("parent") is not None:
            continue
        gJoints = []
        gChains = []
        gSubgroups = []
        for sub in g:
            stag = sub.tag.split("}")[-1]
            if stag == "joint":
                gJoints.append(sub.get("name"))
            elif stag == "chain":
                gChains.append((sub.get("base_link"), sub.get("tip_link")))
            elif stag == "group":
                gSubgroups.append(sub.get("name"))
        groups[g.get("name")] = {
            "joints": gJoints,
            "chains": gChains,
            "subgroups": gSubgroups,
        }
    states = []
    for gs in srdf.iter():
        if gs.tag.split("}")[-1] != "group_state":
            continue
        vals = {}
        for jj in gs:
            if jj.tag.split("}")[-1] == "joint":
                vals[jj.get("name")] = float(jj.get("value").split()[0])
        states.append((gs.get("name"), gs.get("group"), vals))

    if not groups:
        raise RuntimeError("SRDF'de hic <group> yok.")
    if not groupName:
        if len(groups) == 1:
            groupName = next(iter(groups))
            log.info(f"planning_group bos, SRDF'de tek group var: '{groupName}'")
        else:
            raise RuntimeError(
                "planning_group verilmedi ve SRDF'de birden fazla group var: "
                f"{sorted(groups)}. -p planning_group:=<ad> ver."
            )
    if groupName not in groups:
        raise RuntimeError(f"planning_group '{groupName}' SRDF'de yok: {sorted(groups)}")

    def walkChain(currLink, tipLink, visited):
        if currLink == tipLink:
            return []
        for nxtLink, jname in adj.get(currLink, []):
            if nxtLink not in visited:
                res = walkChain(nxtLink, tipLink, visited | {nxtLink})
                if res is not None:
                    return [jname] + res
        return None

    def chainJoints(base, tip):
        path = walkChain(base, tip, {base})
        if path is None:
            raise RuntimeError(f"URDF'te '{base}'->'{tip}' zinciri cozulmedi.")
        return path

    def groupJoints(gname, depth=0):
        if depth > 10:
            raise RuntimeError("SRDF alt-group dongusu.")
        g = groups[gname]
        out = list(g["joints"])
        for base, tip in g["chains"]:
            out += chainJoints(base, tip)
        for sg in g["subgroups"]:
            out += groupJoints(sg, depth + 1)
        seen, uniq = set(), []
        for n in out:
            if n not in seen:
                seen.add(n)
                uniq.append(n)
        return uniq

    names = []
    for n in groupJoints(groupName):
        info = joints.get(n)
        if info is None:
            raise RuntimeError(f"SRDF joint '{n}' URDF'te yok.")
        if info["type"] == "fixed" or info["mimic"]:
            continue
        if info["type"] not in ("revolute", "continuous"):
            raise RuntimeError(
                f"Joint '{n}' tipi '{info['type']}': GUI yalnizca doner jointleri (derece) destekler."
            )
        names.append(n)
    if not names:
        raise RuntimeError(f"Group '{groupName}' icin aktif joint bulunamadi.")

    limits = {}
    for n in names:
        lo, hi = joints[n]["lower"], joints[n]["upper"]
        if joints[n]["type"] == "continuous" or lo is None or hi is None:
            log.warn(f"Joint '{n}' icin URDF limiti yok; FALLBACK +-pi kullaniliyor.")
            lo, hi = -math.pi, math.pi
        limits[n] = (lo, hi)
        log.info(f"limit {n}: [{math.degrees(lo):.2f}, {math.degrees(hi):.2f}] derece (URDF)")

    homeVals, homeUsed = None, None
    cands = [s for s in states if s[1] == groupName]
    if homeName:
        for s in cands:
            if s[0] == homeName:
                homeVals, homeUsed = s[2], s[0]
        if homeVals is None:
            log.warn(
                f"home_state_name '{homeName}' SRDF'de yok (group '{groupName}'); "
                "home = tum jointler 0."
            )
    else:
        for s in cands:
            if s[0].lower() == "home":
                homeVals, homeUsed = s[2], s[0]
        if homeVals is None:
            log.info(
                "SRDF'de 'home' group_state yok; home = tum jointler 0. "
                f"(mevcut group_state'ler: {[s[0] for s in cands]})"
            )
    return groupName, names, limits, homeVals, homeUsed


class ArmController(Node):
    def __init__(self):
        super().__init__("myc280_slider_gui")
        cb = ReentrantCallbackGroup()
        self.declare_parameter("move_group_node", "move_group")
        self.declare_parameter("planning_group", "")
        self.declare_parameter("home_state_name", "")
        self.declare_parameter("action_name", "move_action")
        self.declare_parameter("joint_states_topic", "/joint_states")
        self.declare_parameter("stop_topic", "/trajectory_execution_event")
        self.declare_parameter("pose_file", "~/.ros/myc280_saved_pose.json")
        self.declare_parameter("velocity_scaling", 0.3)
        self.declare_parameter("acceleration_scaling", 0.3)
        self.declare_parameter("planning_time", 5.0)
        self.declare_parameter("planner_id", "")
        self.declare_parameter("debounce_ms", 300)
        self.declare_parameter("goal_timeout_s", 60.0)
        self.declare_parameter("live_mode_default", True)

        self._cb = cb
        self._lock = threading.Lock()
        self._busy = False
        self._goalHandle = None
        self._closing = False
        self._stopRequested = False
        self._positions = {}
        self.uiQueue = queue.Queue()
        self.statusSink = None

        self.group = None
        self.jointNames = []
        self.limits = {}
        self.homeValues = None
        self.homeName = None

        self.create_subscription(
            JointState,
            self.get_parameter("joint_states_topic").value,
            self._onJointState,
            qos_profile_sensor_data,
            callback_group=cb,
        )
        self._client = ActionClient(
            self, MoveGroup, self.get_parameter("action_name").value, callback_group=cb
        )
        self._stopPub = self.create_publisher(
            String, self.get_parameter("stop_topic").value, 10
        )

    def loadModel(self, timeoutS=30.0):
        mg = self.get_parameter("move_group_node").value.strip("/")
        srv = f"/{mg}/get_parameters"
        cli = self.create_client(GetParameters, srv, callback_group=self._cb)
        end = time.monotonic() + timeoutS
        while not cli.wait_for_service(timeout_sec=1.0):
            if time.monotonic() > end:
                raise RuntimeError(f"{srv} bulunamadi. move_group calisiyor mu?")
        req = GetParameters.Request()
        req.names = ["robot_description", "robot_description_semantic"]
        fut = cli.call_async(req)
        if not waitFuture(fut, 15.0):
            raise RuntimeError(f"{srv} yanit vermedi.")
        vals = fut.result().values
        if (
            len(vals) != 2
            or any(v.type != ParameterType.PARAMETER_STRING or not v.string_value for v in vals)
        ):
            raise RuntimeError(
                "move_group'ta robot_description/robot_description_semantic okunamadi."
            )
        (
            self.group,
            self.jointNames,
            self.limits,
            self.homeValues,
            self.homeName,
        ) = parseModel(
            vals[0].string_value,
            vals[1].string_value,
            self.get_parameter("planning_group").value,
            self.get_parameter("home_state_name").value,
            self.get_logger(),
        )
        self.get_logger().info(f"group='{self.group}' joint'ler={self.jointNames}")

        self.get_logger().info("move_group action server bekleniyor...")
        if not self._client.wait_for_server(timeout_sec=15.0):
            raise RuntimeError("Action server yok.")
        tEnd = time.monotonic() + 10.0
        while time.monotonic() < tEnd:
            pos = self.positions()
            if all(n in pos for n in self.jointNames):
                break
            time.sleep(0.1)
        else:
            self.get_logger().warn(
                "Tum joint'ler icin /joint_states gelmedi; sliderlar 0'dan baslayip "
                "state gelince senkronlanacak."
            )

    def _onJointState(self, msg):
        with self._lock:
            for n, p in zip(msg.name, msg.position):
                self._positions[n] = p

    def positions(self):
        with self._lock:
            return dict(self._positions)

    @property
    def busy(self):
        with self._lock:
            return self._busy

    def postStatus(self, text, warn=False):
        (self.get_logger().warn if warn else self.get_logger().info)(text)
        self.uiQueue.put(lambda: self.statusSink(text) if self.statusSink else None)

    def shutdownFlag(self):
        self._closing = True

    def clamp(self, name, v, log=True):
        lo, hi = self.limits[name]
        c = min(max(v, lo), hi)
        if log and abs(c - v) > 1e-9:
            self.get_logger().warn(
                f"{name}: {math.degrees(v):.2f} deg limit disi, {math.degrees(c):.2f} deg'ye kirpildi."
            )
        return c

    def _readScales(self):
        v = float(self.get_parameter("velocity_scaling").value)
        a = float(self.get_parameter("acceleration_scaling").value)
        if not (0.0 < v <= 1.0) or not (0.0 < a <= 1.0):
            raise ValueError(f"velocity/acceleration_scaling (0,1] olmali: {v}, {a}")
        return v, a

    def _buildGoal(self, targets):
        v, a = self._readScales()
        goal = MoveGroup.Goal()
        r = goal.request
        r.group_name = self.group
        r.num_planning_attempts = 1
        r.allowed_planning_time = float(self.get_parameter("planning_time").value)
        r.max_velocity_scaling_factor = v
        r.max_acceleration_scaling_factor = a
        pid = self.get_parameter("planner_id").value
        if pid:
            r.planner_id = pid
        r.start_state.is_diff = True
        c = Constraints()
        for n in self.jointNames:
            jc = JointConstraint()
            jc.joint_name = n
            jc.position = float(targets[n])
            jc.tolerance_above = 1e-3
            jc.tolerance_below = 1e-3
            jc.weight = 1.0
            c.joint_constraints.append(jc)
        r.goal_constraints = [c]
        goal.planning_options.plan_only = False
        goal.planning_options.planning_scene_diff.is_diff = True
        goal.planning_options.planning_scene_diff.robot_state.is_diff = True
        return goal

    def sendJointGoal(self, targets, label, onFinish=None):
        with self._lock:
            if self._busy:
                return False
            self._busy = True
            self._stopRequested = False
        try:
            goal = self._buildGoal(targets)
        except Exception as exc:
            with self._lock:
                self._busy = False
            self.postStatus(f"HATA: {exc}", warn=True)
            return True
        threading.Thread(
            target=self._worker, args=(goal, label, onFinish), daemon=True
        ).start()
        return True

    def _worker(self, goal, label, onFinish):
        abort = lambda: self._closing
        try:
            self.postStatus(f"{label}: plan + yurutme istegi gonderildi...")
            sendFut = self._client.send_goal_async(goal)
            if not waitFuture(sendFut, 10.0, abort):
                self.postStatus(f"{label}: goal kabul edilmedi (zaman asimi).", warn=True)
                return
            gh = sendFut.result()
            if not gh.accepted:
                self.postStatus(f"{label}: goal REDDEDILDI.", warn=True)
                return
            with self._lock:
                self._goalHandle = gh
            resFut = gh.get_result_async()
            timeout = float(self.get_parameter("goal_timeout_s").value)
            if not waitFuture(resFut, timeout, abort):
                gh.cancel_goal_async()
                self.postStatus(f"{label}: sonuc zaman asimi, iptal istendi.", warn=True)
                return
            wrap = resFut.result()
            code = wrap.result.error_code.val
            if code == MoveItErrorCodes.SUCCESS:
                self.postStatus(f"{label}: tamamlandi.")
            elif self._stopRequested or wrap.status == GoalStatus.STATUS_CANCELED:
                self.postStatus(f"{label}: durduruldu.", warn=True)
            else:
                nm = MOVEIT_ERROR_NAMES.get(code, "?")
                self.postStatus(
                    f"{label}: BASARISIZ {nm} ({code}). Plan basarisizsa yurutme yapilmadi.",
                    warn=True,
                )
        except Exception as exc:
            self.postStatus(f"{label}: istisna: {exc!r}", warn=True)
        finally:
            with self._lock:
                self._goalHandle = None
                self._busy = False
            if onFinish is not None and not self._closing:
                self.uiQueue.put(onFinish)

    def stop(self):
        self._stopRequested = True
        try:
            self._stopPub.publish(String(data="stop"))
        except Exception as exc:
            self.get_logger().warn(f"stop publish hatasi: {exc!r}")
        with self._lock:
            gh = self._goalHandle
        if gh is not None:
            try:
                gh.cancel_goal_async()
            except Exception as exc:
                self.get_logger().warn(f"goal iptal hatasi: {exc!r}")

    def homeTargets(self):
        if self.homeValues is not None:
            cur = self.positions()
            t = {}
            for n in self.jointNames:
                if n in self.homeValues:
                    t[n] = self.clamp(n, self.homeValues[n])
                elif n in cur:
                    self.get_logger().warn(
                        f"home state '{self.homeName}' '{n}' icermiyor; mevcut deger korunuyor."
                    )
                    t[n] = cur[n]
                else:
                    return None, f"Home: '{n}' icin ne SRDF degeri ne joint_state var."
            return t, f"Home (SRDF group_state '{self.homeName}')"
        return (
            {n: self.clamp(n, 0.0) for n in self.jointNames},
            "Home (SRDF'de home yok: tum jointler 0)",
        )

    def _posePath(self):
        return os.path.expanduser(self.get_parameter("pose_file").value)

    def savePose(self):
        cur = self.positions()
        missing = [n for n in self.jointNames if n not in cur]
        if missing:
            return False, f"Kaydedilemedi: joint_state yok: {missing}"
        path = self._posePath()
        try:
            os.makedirs(os.path.dirname(path), exist_ok=True)
            data = {
                "group": self.group,
                "saved_at": time.strftime("%Y-%m-%dT%H:%M:%S"),
                "units": "radian",
                "joints": {n: cur[n] for n in self.jointNames},
            }
            tmp = path + ".tmp"
            with open(tmp, "w", encoding="utf-8") as f:
                json.dump(data, f, indent=2)
            os.replace(tmp, path)
        except OSError as exc:
            return False, f"Kaydedilemedi: {exc}"
        return True, f"Poz kaydedildi: {path}"

    def loadPose(self):
        path = self._posePath()
        if not os.path.isfile(path):
            return None, f"UYARI: poz dosyasi yok: {path}"
        try:
            with open(path, "r", encoding="utf-8") as f:
                data = json.load(f)
            joints = {str(k): float(v) for k, v in data["joints"].items()}
        except (OSError, ValueError, KeyError, TypeError, AttributeError) as exc:
            return None, f"UYARI: poz dosyasi okunamadi: {exc}"
        if set(joints) != set(self.jointNames):
            return None, (
                f"UYARI: joint isimleri uyusmuyor. Dosya: {sorted(joints)} "
                f"Beklenen: {sorted(self.jointNames)}. Hareket yok."
            )
        for n, v in joints.items():
            lo, hi = self.limits[n]
            if not (lo - 1e-6 <= v <= hi + 1e-6):
                return None, f"UYARI: kayitli '{n}' degeri limit disi. Hareket yok."
        return {n: self.clamp(n, v) for n, v in joints.items()}, "Kayitli poz"


class SliderGui:
    POLL_MS = 30
    SYNC_PERIOD_S = 0.1
    ARROW_KEYS = {"Left", "Right", "Up", "Down", "Prior", "Next", "Home", "End"}

    def __init__(self, ctrl):
        self.ctrl = ctrl
        self.root = tk.Tk()
        self.root.title(f"myCobot 280 - Slider GUI ({ctrl.group})")
        self.root.protocol("WM_DELETE_WINDOW", self._close)
        self.status = tk.StringVar(value="Hazir")
        ctrl.statusSink = self.status.set
        self.live = tk.BooleanVar(
            value=bool(ctrl.get_parameter("live_mode_default").value)
        )
        self.debounceMs = int(ctrl.get_parameter("debounce_ms").value)

        self.dragging = set()
        self.dirty = False
        self.pending = False
        self._deb = None
        self._programmatic = False
        self._closing = False
        self._lastSync = 0.0
        self.vars, self.scales, self.valLabels, self.actLabels = [], [], [], []

        body = tk.Frame(self.root, padx=10, pady=10)
        body.pack(fill="both", expand=True)
        body.columnconfigure(1, weight=1)
        tk.Label(body, text="Joint", anchor="w").grid(row=0, column=0, sticky="w")
        tk.Label(body, text="Hedef (slider)").grid(row=0, column=2)
        tk.Label(body, text="Gercek").grid(row=0, column=3)

        pos = ctrl.positions()
        for i, n in enumerate(ctrl.jointNames):
            lo, hi = ctrl.limits[n]
            loD = math.ceil(math.degrees(lo) * 10.0) / 10.0
            hiD = math.floor(math.degrees(hi) * 10.0) / 10.0
            init = min(max(round(math.degrees(pos.get(n, 0.0)), 1), loD), hiD)
            var = tk.DoubleVar(value=init)
            sc = tk.Scale(
                body,
                from_=loD,
                to=hiD,
                resolution=0.1,
                orient="horizontal",
                length=460,
                showvalue=False,
                variable=var,
            )
            vl = tk.Label(body, text=f"{init:7.1f} deg", width=11, font=("TkFixedFont", 10))
            al = tk.Label(body, text="   -   ", width=11, font=("TkFixedFont", 10))
            tk.Label(body, text=n, anchor="w").grid(row=i + 1, column=0, sticky="w", padx=(0, 8))
            sc.grid(row=i + 1, column=1, sticky="ew")
            vl.grid(row=i + 1, column=2)
            al.grid(row=i + 1, column=3)
            var.trace_add("write", lambda *_a, idx=i: self._onVar(idx))
            sc.bind("<ButtonPress-1>", lambda _e, idx=i: self.dragging.add(idx))
            sc.bind("<ButtonRelease-1>", lambda _e, idx=i: self._release(idx))
            sc.bind("<KeyRelease>", lambda e, idx=i: self._keyRelease(e, idx))
            self.vars.append(var)
            self.scales.append(sc)
            self.valLabels.append(vl)
            self.actLabels.append(al)

        bar = tk.Frame(body)
        bar.grid(
            row=len(ctrl.jointNames) + 1, column=0, columnspan=4, pady=(10, 4), sticky="w"
        )
        tk.Checkbutton(bar, text="Canli mod", variable=self.live, takefocus=0).pack(
            side="left", padx=4
        )
        for text, fn in (
            ("Hedefe git", self._gotoSliders),
            ("Senkronla", self._resync),
            ("Kaydet (s)", self._save),
            ("Home (h)", self._home),
            ("Kayitli poz (d)", self._load),
            ("DURDUR (space)", self._stop),
        ):
            tk.Button(bar, text=text, command=fn, takefocus=0).pack(side="left", padx=4)
        tk.Label(
            self.root, textvariable=self.status, anchor="w", relief="sunken", padx=6
        ).pack(fill="x", side="bottom")

        for key, fn in (
            ("<KeyPress-s>", self._save),
            ("<KeyPress-h>", self._home),
            ("<KeyPress-d>", self._load),
            ("<space>", self._stop),
        ):
            self.root.bind(key, lambda _e, f=fn: f())

    def _onVar(self, i):
        if self._programmatic:
            return
        try:
            deg = self.vars[i].get()
        except tk.TclError:
            return
        self.valLabels[i].config(text=f"{deg:7.1f} deg")
        self.dirty = True

    def _cancelDeb(self):
        if self._deb is not None:
            try:
                self.root.after_cancel(self._deb)
            except Exception:
                pass
            self._deb = None

    def _release(self, i):
        self.dragging.discard(i)
        if not self.dragging and self.live.get() and self.dirty:
            self._cancelDeb()
            self._deb = self.root.after(self.debounceMs, self._fireLive)

    def _keyRelease(self, event, i):
        if event.keysym in self.ARROW_KEYS:
            self._release(i)

    def _fireLive(self):
        self._deb = None
        if not self.live.get() or not self.dirty or self.dragging:
            return
        if not self._sendTargets("Canli hedef"):
            self.pending = True
            self.status.set("Hareket suruyor; bitince son hedef gonderilecek.")

    def _onFinished(self):
        if self.pending and self.live.get() and self.dirty and not self.dragging:
            self.pending = False
            self._fireLive()

    def _sendTargets(self, label):
        t = {}
        for i, n in enumerate(self.ctrl.jointNames):
            lo, hi = self.ctrl.limits[n]
            t[n] = min(max(math.radians(self.vars[i].get()), lo), hi)
        if self.ctrl.sendJointGoal(t, label, self._onFinished):
            self.dirty = False
            self.pending = False
            return True
        return False

    def _gotoSliders(self):
        self._cancelDeb()
        if not self._sendTargets("Slider hedefi"):
            self.status.set("Mesgul: onceki hareket bitmedi.")

    def _resync(self):
        self._cancelDeb()
        self.dirty = False
        self.pending = False
        self._syncSliders(force=True)

    def _save(self):
        ok, msg = self.ctrl.savePose()
        self.ctrl.get_logger().info(msg) if ok else self.ctrl.get_logger().warn(msg)
        self.status.set(msg)

    def _beginNamed(self, targets, label):
        self._cancelDeb()
        if self.ctrl.sendJointGoal(targets, label, self._onFinished):
            self.dirty = False
            self.pending = False
        else:
            self.status.set("Mesgul: onceki hareket bitmedi.")

    def _home(self):
        t, label = self.ctrl.homeTargets()
        if t is None:
            self.ctrl.get_logger().warn(label)
            self.status.set(label)
            return
        self._beginNamed(t, label)

    def _load(self):
        t, label = self.ctrl.loadPose()
        if t is None:
            self.ctrl.get_logger().warn(label)
            self.status.set(label)
            return
        self._beginNamed(t, label)

    def _stop(self):
        self._cancelDeb()
        self.pending = False
        self.ctrl.stop()
        self.status.set("Durdurma komutu gonderildi.")

    def _syncSliders(self, force=False):
        if not force and (
            self.dragging
            or self.ctrl.busy
            or self.dirty
            or self._deb is not None
            or self.pending
        ):
            return
        pos = self.ctrl.positions()
        self._programmatic = True
        try:
            for i, n in enumerate(self.ctrl.jointNames):
                if n not in pos:
                    continue
                sc = self.scales[i]
                deg = min(
                    max(round(math.degrees(pos[n]), 1), float(sc.cget("from"))),
                    float(sc.cget("to")),
                )
                self.vars[i].set(deg)
                self.valLabels[i].config(text=f"{deg:7.1f} deg")
        finally:
            self._programmatic = False

    def _poll(self):
        if self._closing:
            return
        while True:
            try:
                fn = self.ctrl.uiQueue.get_nowait()
            except queue.Empty:
                break
            try:
                fn()
            except Exception as exc:
                self.ctrl.get_logger().error(f"UI gorevi hatasi: {exc!r}")
        if not rclpy.ok():
            self._close()
            return
        pos = self.ctrl.positions()
        for i, n in enumerate(self.ctrl.jointNames):
            if n in pos:
                self.actLabels[i].config(text=f"{math.degrees(pos[n]):7.1f} deg")
        now = time.monotonic()
        if now - self._lastSync >= self.SYNC_PERIOD_S:
            self._lastSync = now
            self._syncSliders()
        self.root.after(self.POLL_MS, self._poll)

    def _close(self):
        if self._closing:
            return
        self._closing = True
        self._cancelDeb()
        try:
            self.ctrl.shutdownFlag()
            self.ctrl.stop()
        except Exception:
            pass
        try:
            self.root.destroy()
        except Exception:
            pass

    def run(self):
        self.root.after(self.POLL_MS, self._poll)
        self.root.mainloop()


def _spin(executor):
    try:
        executor.spin()
    except Exception:
        pass


def main(args=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = executor = thread = None
    rc = 0
    try:
        node = ArmController()
        executor = MultiThreadedExecutor(num_threads=4)
        executor.add_node(node)
        thread = threading.Thread(target=_spin, args=(executor,), daemon=True)
        thread.start()
        node.loadModel()
        SliderGui(node).run()
    except KeyboardInterrupt:
        pass
    except Exception as exc:
        rc = 1
        if node is not None:
            node.get_logger().error(f"Baslatma/calisma hatasi: {exc}")
        else:
            print(f"Baslatma hatasi: {exc}")
    finally:
        try:
            if node is not None:
                node.shutdownFlag()
        except Exception:
            pass
        try:
            if executor is not None:
                executor.shutdown()
        except Exception:
            pass
        try:
            if thread is not None:
                thread.join(timeout=2.0)
        except Exception:
            pass
        try:
            if node is not None:
                node.destroy_node()
        except Exception:
            pass
        try:
            if rclpy.ok():
                rclpy.shutdown()
        except Exception:
            pass
    return rc


if __name__ == "__main__":
    raise SystemExit(main())