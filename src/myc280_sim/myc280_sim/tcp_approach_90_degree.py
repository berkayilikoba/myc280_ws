#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
Robot kolunu Tkinter sliderlarıyla kontrol eder; TCP pozunu kaydedip yükler ve hedefe
üstten veya yandan uygun bir tutuş açısı arayarak çarpışma kontrollü biçimde gider.
"""

import json
import math
import os
import queue
import shutil
import threading
import time
import tkinter as tk
import xml.etree.ElementTree as ET

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Pose, PoseStamped
from moveit_msgs.action import ExecuteTrajectory, MoveGroup
from moveit_msgs.msg import (
    AllowedCollisionEntry,
    AllowedCollisionMatrix,
    CollisionObject,
    Constraints,
    JointConstraint,
    MoveItErrorCodes,
    ObjectColor,
    PlanningScene,
    PlanningSceneComponents,
)
from moveit_msgs.srv import (
    ApplyPlanningScene,
    GetCartesianPath,
    GetPlanningScene,
    GetPositionFK,
    GetPositionIK,
    GetStateValidity,
)
from rcl_interfaces.msg import ParameterType
from rcl_interfaces.srv import GetParameters
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import ColorRGBA, String
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

MOVEIT_ERROR_NAMES = {
    getattr(MoveItErrorCodes, n): n
    for n in dir(MoveItErrorCodes)
    if n.isupper() and isinstance(getattr(MoveItErrorCodes, n), int)
}

SCHEMA_VERSION = 2
SAVE_MODES = ("both", "pose", "joints")
SERVICE_TIMEOUT_S = 5.0
LIMIT_TOL_RAD = 5e-3
QUAT_NORM_TOL = 1e-3
CUBE_ID = "grasp_cube"
JUMP_LIMIT_RAD = 0.35
SINGULAR_PREFIXES = ("joint3", "joint4", "joint5")
SINGULAR_TOL_RAD = 0.05
CONTINUOUS_JOINTS = {"joint6output_to_joint6"}
STEP_TOTAL = 9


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


def wrapNear(value, ref):
    delta = (float(value) - float(ref) + math.pi) % (2.0 * math.pi) - math.pi
    return float(ref) + delta


def quatToRpyDeg(x, y, z, w):
    roll = math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
    sinp = 2.0 * (w * y - z * x)
    if abs(sinp) >= 1.0:
        pitch = math.copysign(math.pi / 2.0, sinp)
    else:
        pitch = math.asin(sinp)
    yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
    return math.degrees(roll), math.degrees(pitch), math.degrees(yaw)


def fmtXyz(tcp):
    p = tcp["position"]
    return f"xyz = ({p['x']:.4f}, {p['y']:.4f}, {p['z']:.4f}) m [{tcp['frame']}]"


def posDist(a, b):
    pa, pb = a["position"], b["position"]
    return math.sqrt(sum((pa[k] - pb[k]) ** 2 for k in ("x", "y", "z")))


def fmtPairs(pairs):
    return ", ".join(pairs) if pairs else "(temas cifti bildirilmedi)"


def quatTuple(o):
    return (o["x"], o["y"], o["z"], o["w"])


def crossV(a, b):
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )


def multiplyQuat(q1, q2):
    x1, y1, z1, w1 = q1
    x2, y2, z2, w2 = q2
    return (
        w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
        w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
        w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
        w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
    )


def quatAxisY(deg):
    half = math.radians(deg) * 0.5
    return (0.0, math.sin(half), 0.0, math.cos(half))


def det3(m):
    return (
        m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
        - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
        + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0])
    )


def matToQuat(m):
    trace = m[0][0] + m[1][1] + m[2][2]
    if trace > 0.0:
        s = math.sqrt(trace + 1.0) * 2.0
        return (
            (m[2][1] - m[1][2]) / s,
            (m[0][2] - m[2][0]) / s,
            (m[1][0] - m[0][1]) / s,
            0.25 * s,
        )
    if m[0][0] > m[1][1] and m[0][0] > m[2][2]:
        s = math.sqrt(1.0 + m[0][0] - m[1][1] - m[2][2]) * 2.0
        return (
            0.25 * s,
            (m[0][1] + m[1][0]) / s,
            (m[0][2] + m[2][0]) / s,
            (m[2][1] - m[1][2]) / s,
        )
    if m[1][1] > m[2][2]:
        s = math.sqrt(1.0 + m[1][1] - m[0][0] - m[2][2]) * 2.0
        return (
            (m[0][1] + m[1][0]) / s,
            0.25 * s,
            (m[1][2] + m[2][1]) / s,
            (m[0][2] - m[2][0]) / s,
        )
    s = math.sqrt(1.0 + m[2][2] - m[0][0] - m[1][1]) * 2.0
    return (
        (m[0][2] + m[2][0]) / s,
        (m[1][2] + m[2][1]) / s,
        0.25 * s,
        (m[1][0] - m[0][1]) / s,
    )


def makeCandidates():
    """Eksen hizalı ve +/-30 deg eğimli aday yönelim kuaterniyonlarını üretir."""
    base = []
    perms = [
        (0, 1, 2),
        (0, 2, 1),
        (1, 0, 2),
        (1, 2, 0),
        (2, 0, 1),
        (2, 1, 0),
    ]
    signs_list = [
        (1.0, 1.0, 1.0),
        (1.0, 1.0, -1.0),
        (1.0, -1.0, 1.0),
        (1.0, -1.0, -1.0),
        (-1.0, 1.0, 1.0),
        (-1.0, 1.0, -1.0),
        (-1.0, -1.0, 1.0),
        (-1.0, -1.0, -1.0),
    ]
    for perm in perms:
        for sx, sy, sz in signs_list:
            m = [[0.0, 0.0, 0.0] for _ in range(3)]
            m[0][perm[0]] = sx
            m[1][perm[1]] = sy
            m[2][perm[2]] = sz
            if abs(det3(m) - 1.0) < 1e-6:
                base.append(matToQuat(m))
    candidates = []
    for tilt in (0.0, 30.0, -30.0):
        q_tilt = quatAxisY(tilt)
        for q_base in base:
            candidates.append(multiplyQuat(q_tilt, q_base))
    return candidates


def lerpPath(start, end, steps=12):
    n = max(1, int(steps))
    return [
        [a + (i / n) * (b - a) for a, b in zip(start, end)]
        for i in range(0, n + 1)
    ]


def axisVector(axisStr):
    mapping = {
        "+x": (1.0, 0.0, 0.0),
        "-x": (-1.0, 0.0, 0.0),
        "+y": (0.0, 1.0, 0.0),
        "-y": (0.0, -1.0, 0.0),
        "+z": (0.0, 0.0, 1.0),
        "-z": (0.0, 0.0, -1.0),
    }
    key = axisStr.strip().lower()
    if key not in mapping:
        raise ValueError(f"Gecersiz tool_axis '{axisStr}' (+x,-x,+y,-y,+z,-z olmali).")
    return mapping[key]


def axisIndex(vec):
    for i, c in enumerate(vec):
        if c != 0.0:
            return i
    return 0


def rotateVec(v, q):
    x, y, z, w = q
    n = math.sqrt(x * x + y * y + z * z + w * w)
    if n > 0.0:
        x, y, z, w = x / n, y / n, z / n, w / n
    u = (x, y, z)
    t = tuple(2.0 * c for c in crossV(u, v))
    ut = crossV(u, t)
    return tuple(v[i] + w * t[i] + ut[i] for i in range(3))


def smootherInv(u):
    u = min(1.0, max(0.0, u))
    lo, hi = 0.0, 1.0
    for _ in range(50):
        mid = 0.5 * (lo + hi)
        if mid ** 3 * (mid * (mid * 6.0 - 15.0) + 10.0) < u:
            lo = mid
        else:
            hi = mid
    return 0.5 * (lo + hi)


def buildTimedTrajectory(jointNames, pts, duration):
    kept = [list(pts[0])]
    for q in pts[1:-1]:
        if max(abs(a - b) for a, b in zip(q, kept[-1])) > 1e-9:
            kept.append(list(q))
    if len(pts) > 1:
        kept.append(list(pts[-1]))
    cum = [0.0]
    for a, b in zip(kept, kept[1:]):
        cum.append(cum[-1] + math.sqrt(sum((x - y) ** 2 for x, y in zip(a, b))))
    total = cum[-1]
    traj = JointTrajectory()
    traj.joint_names = list(jointNames)
    tPrev = -1.0
    for i, q in enumerate(kept):
        u = cum[i] / total if total > 1e-9 else float(i) / max(1, len(kept) - 1)
        t = smootherInv(u) * duration
        if i > 0:
            t = max(t, tPrev + 1e-3)
        tPrev = t
        pt = JointTrajectoryPoint()
        pt.positions = [float(x) for x in q]
        pt.time_from_start = Duration(seconds=t).to_msg()
        traj.points.append(pt)
    return traj


def gotoFail(text):
    return False, True, f"Koordinata gidilemedi: {text} Hareket yok.", None


def readJson(path):
    try:
        with open(path, "r", encoding="utf-8") as f:
            data = json.load(f)
    except (OSError, ValueError) as exc:
        return None, str(exc)
    if not isinstance(data, dict):
        return None, "kok nesne JSON sozlugu degil"
    return data, None


def writeAtomic(path, data):
    os.makedirs(os.path.dirname(path) or ".", exist_ok=True)
    tmp = path + ".tmp"
    try:
        with open(tmp, "w", encoding="utf-8") as f:
            json.dump(data, f, indent=2, allow_nan=False)
            f.flush()
            os.fsync(f.fileno())
        os.replace(tmp, path)
    except (OSError, ValueError):
        try:
            os.remove(tmp)
        except OSError:
            pass
        raise


def hasV2Fields(data):
    return "schema_version" in data and "tcp_pose" in data


def parseTcpPose(data, defaultFrame="base_footprint"):
    tp = data["tcp_pose"]
    frame_val = str(tp.get("frame") or defaultFrame)
    out = {
        "frame": frame_val,
        "position": {k: float(tp["position"][k]) for k in ("x", "y", "z")},
        "orientation": {k: float(tp["orientation"][k]) for k in ("x", "y", "z", "w")},
        "rpy_deg": {k: float(tp["rpy_deg"][k]) for k in ("roll", "pitch", "yaw")},
    }
    for grp in ("position", "orientation", "rpy_deg"):
        for k, v in out[grp].items():
            if not math.isfinite(v):
                raise ValueError(f"{grp}.{k} sonlu degil")
    return out


def parseJoints(data):
    return {str(k): float(v) for k, v in data["joints"].items()}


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
    for j in urdf:
        if j.tag.split("}")[-1] != "joint":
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

    allLinks = []
    for el in urdf.iter():
        if el.tag.split("}")[-1] == "link" and el.get("name") and el.get("name") not in allLinks:
            allLinks.append(el.get("name"))
    for info in joints.values():
        for ln in (info["parent"], info["child"]):
            if ln is not None and ln not in allLinks:
                allLinks.append(ln)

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
    types = {n: joints[n]["type"] for n in names}
    eeLinks = []
    stack = [joints[names[-1]]["child"]]
    while stack:
        link = stack.pop()
        if link is None or link in eeLinks:
            continue
        eeLinks.append(link)
        stack.extend(child for child, _j in adj.get(link, []))
    return groupName, names, limits, homeVals, homeUsed, types, eeLinks, allLinks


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
        self.declare_parameter("base_frame", "base_footprint")
        self.declare_parameter("ee_link", "tool")
        self.declare_parameter("fk_service", "/compute_fk")
        self.declare_parameter("ik_service", "/compute_ik")
        self.declare_parameter("validity_service", "/check_state_validity")
        self.declare_parameter("ik_timeout", 0.3)
        self.declare_parameter("scene_service", "/apply_planning_scene")
        self.declare_parameter("get_scene_service", "/get_planning_scene")
        self.declare_parameter("cartesian_service", "/compute_cartesian_path")
        self.declare_parameter("execute_action", "/execute_trajectory")
        self.declare_parameter("cube_size", 0.04)
        self.declare_parameter("object_dims", [0.0, 0.0, 0.0])
        self.declare_parameter("tool_axis", "+z")
        self.declare_parameter("approach_len", 0.08)
        self.declare_parameter("approach_duration_s", 4.0)
        self.declare_parameter("z_min", 0.0)
        self.declare_parameter("check_points", 0)
        self.declare_parameter("verify_vertical", True)
        self.declare_parameter("tilt_tolerance_deg", 3.0)
        self.declare_parameter("grasp_links", "")
        self.declare_parameter("save_mode", "both")
        self.declare_parameter("ik_verify", False)
        self.declare_parameter("ik_pos_tolerance", 0.005)
        self.declare_parameter("tcp_offset", [0.0, 0.0, 0.0])
        self.declare_parameter("debug", False)

        self._cb = cb
        self._lock = threading.Lock()
        self._busy = False
        self._fileBusy = False
        self._goalHandle = None
        self._closing = False
        self._stopRequested = False
        self._positions = {}
        self.successful_solutions = []
        self.candidates = makeCandidates()
        self.uiQueue = queue.Queue()
        self.statusSink = None
        self.logSink = None

        self.group = None
        self.jointNames = []
        self.limits = {}
        self.jointTypes = {}
        self.eeLinks = []
        self.allLinks = []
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
        self._fkName = self.get_parameter("fk_service").value
        self._ikName = self.get_parameter("ik_service").value
        self._fkCli = self.create_client(GetPositionFK, self._fkName, callback_group=cb)
        self._ikCli = self.create_client(GetPositionIK, self._ikName, callback_group=cb)
        self._valName = self.get_parameter("validity_service").value
        self._valCli = self.create_client(
            GetStateValidity, self._valName, callback_group=cb
        )
        self._sceneName = self.get_parameter("scene_service").value
        self._sceneCli = self.create_client(
            ApplyPlanningScene, self._sceneName, callback_group=cb
        )
        self._getSceneName = self.get_parameter("get_scene_service").value
        self._getSceneCli = self.create_client(
            GetPlanningScene, self._getSceneName, callback_group=cb
        )
        self._cartName = self.get_parameter("cartesian_service").value
        self._cartCli = self.create_client(
            GetCartesianPath, self._cartName, callback_group=cb
        )
        self._execName = self.get_parameter("execute_action").value
        self._execClient = ActionClient(
            self, ExecuteTrajectory, self._execName, callback_group=cb
        )

    def _dbg(self, text):
        if self.get_parameter("debug").value:
            self.get_logger().info(f"[debug] {text}")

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
            self.jointTypes,
            self.eeLinks,
            self.allLinks,
        ) = parseModel(
            vals[0].string_value,
            vals[1].string_value,
            self.get_parameter("planning_group").value,
            self.get_parameter("home_state_name").value,
            self.get_logger(),
        )
        self.get_logger().info(f"group='{self.group}' joint'ler={self.jointNames}")
        self.get_logger().info(f"uc link'ler: {self.eeLinks}")
        self.get_logger().info(
            f"kup temasi tum link'lerle izinli ({len(self.allLinks)} link; grasp_links ile daraltilabilir)"
        )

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

    def getJointList(self, joints=None):
        src = self.positions() if joints is None else joints
        return [float(src.get(n, 0.0)) for n in self.jointNames]

    def alignToReference(self, q, ref):
        return [
            wrapNear(v, r) if n in CONTINUOUS_JOINTS else float(v)
            for n, v, r in zip(self.jointNames, q, ref)
        ]

    @property
    def busy(self):
        with self._lock:
            return self._busy

    def postStatus(self, text, warn=False):
        if warn:
            self.get_logger().warn(text)
        else:
            self.get_logger().info(text)

        def push():
            if self.statusSink:
                self.statusSink(text)
            if self.logSink:
                self.logSink(text)

        self.uiQueue.put(push)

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

    def _runAction(self, client, goal, label, resultTimeout):
        abort = lambda: self._closing
        sendFut = client.send_goal_async(goal)
        if not waitFuture(sendFut, 10.0, abort):
            self.postStatus(f"{label}: goal kabul edilmedi (zaman asimi).", warn=True)
            return None
        gh = sendFut.result()
        if not gh.accepted:
            self.postStatus(f"{label}: goal REDDEDILDI.", warn=True)
            return None
        with self._lock:
            self._goalHandle = gh
        try:
            resFut = gh.get_result_async()
            if not waitFuture(resFut, resultTimeout, abort):
                gh.cancel_goal_async()
                self.postStatus(f"{label}: sonuc zaman asimi, iptal istendi.", warn=True)
                return None
            return resFut.result()
        finally:
            with self._lock:
                self._goalHandle = None

    def _reportResult(self, wrap, label, failNote=""):
        code = wrap.result.error_code.val
        if code == MoveItErrorCodes.SUCCESS:
            self.postStatus(f"{label}: tamamlandi.")
            return True
        if self._stopRequested or wrap.status == GoalStatus.STATUS_CANCELED:
            self.postStatus(f"{label}: durduruldu.", warn=True)
        else:
            nm = MOVEIT_ERROR_NAMES.get(code, "?")
            self.postStatus(f"{label}: BASARISIZ {nm} ({code}). {failNote}", warn=True)
        return False

    def _runMoveGroup(self, goal, label):
        self.postStatus(f"{label}: plan + yurutme istegi gonderildi...")
        timeout = float(self.get_parameter("goal_timeout_s").value)
        wrap = self._runAction(self._client, goal, label, timeout)
        if wrap is None:
            return False
        return self._reportResult(
            wrap, label, "Plan basarisizsa yurutme yapilmadi."
        )

    def _runExecute(self, pts, duration, label):
        if not self._execClient.wait_for_server(timeout_sec=2.0):
            self.postStatus(
                f"{label}: ExecuteTrajectory action sunucusu yok ({self._execName}).",
                warn=True,
            )
            return False
        goal = ExecuteTrajectory.Goal()
        goal.trajectory.joint_trajectory = buildTimedTrajectory(
            self.jointNames, pts, duration
        )
        self.postStatus(f"{label}: {len(pts)} noktali Cartesian yol yurutuluyor...")
        wrap = self._runAction(self._execClient, goal, label, duration + 15.0)
        if wrap is None:
            return False
        return self._reportResult(wrap, label)

    def _worker(self, goal, label, onFinish):
        try:
            self._runMoveGroup(goal, label)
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

    def _tcpOffset(self):
        raw = self.get_parameter("tcp_offset").value
        try:
            off = tuple(float(v) for v in raw)
        except (TypeError, ValueError):
            raise ValueError("tcp_offset sayi listesi olmali (x, y, z).")
        if len(off) != 3 or not all(math.isfinite(v) for v in off):
            raise ValueError("tcp_offset 3 sonlu sayi olmali (x, y, z).")
        return off

    def _eePosition(self, pose):
        off = self._tcpOffset()
        p, o = pose["position"], pose["orientation"]
        if not any(c != 0.0 for c in off):
            return {"x": p["x"], "y": p["y"], "z": p["z"]}
        d = rotateVec(off, quatTuple(o))
        return {"x": p["x"] - d[0], "y": p["y"] - d[1], "z": p["z"] - d[2]}

    def _objectDims(self):
        raw = self.get_parameter("object_dims").value
        try:
            dims = [float(v) for v in raw]
        except (TypeError, ValueError):
            raise ValueError("object_dims sayi listesi olmali (x, y, z).")
        if len(dims) == 3 and all(math.isfinite(v) and v > 0.0 for v in dims):
            return tuple(max(0.005, v) for v in dims)
        size = max(0.005, float(self.get_parameter("cube_size").value))
        return (size, size, size)

    def _callService(self, cli, srvName, req, label, timeout=None):
        if not cli.service_is_ready() and not cli.wait_for_service(timeout_sec=1.5):
            return None, f"{label} bulunamadi ({srvName}). move_group calisiyor mu?"
        fut = cli.call_async(req)
        wait_t = SERVICE_TIMEOUT_S if timeout is None else float(timeout)
        if not waitFuture(fut, wait_t, lambda: self._closing):
            try:
                cli.remove_pending_request(fut)
            except Exception:
                pass
            return None, f"{label} zaman asimi ({wait_t:.1f} s)."
        if fut.exception() is not None:
            return None, f"{label} istisna: {fut.exception()!r}"
        res = fut.result()
        if res is None:
            return None, f"{label} bos yanit dondu."
        return res, None

    def _checkJoints(self, joints, ref):
        missing = [n for n in self.jointNames if n not in joints]
        if missing:
            return None, None, f"joint_state eksik: {missing}."
        names, vals = [], []
        for n in self.jointNames:
            v = float(joints[n])
            if not math.isfinite(v):
                return None, None, f"'{n}' degeri sonlu degil ({v})."
            if self.jointTypes.get(n) == "continuous":
                v = wrapNear(v, float(ref.get(n, 0.0)))
            else:
                lo, hi = self.limits[n]
                if not (lo - LIMIT_TOL_RAD <= v <= hi + LIMIT_TOL_RAD):
                    return None, None, (
                        f"'{n}' limit disi: {math.degrees(v):.2f} deg "
                        f"(izin: [{math.degrees(lo):.2f}, {math.degrees(hi):.2f}] deg)."
                    )
            names.append(n)
            vals.append(v)
        return names, vals, None

    def computeFk(self, joints, ref=None):
        base = str(self.get_parameter("base_frame").value)
        ee = str(self.get_parameter("ee_link").value)
        if ref is None:
            ref = self.positions()
        try:
            off = self._tcpOffset()
        except ValueError as exc:
            return None, f"FK icin {exc}"
        names, vals, err = self._checkJoints(joints, ref)
        if err:
            return None, f"FK icin {err}"
        req = GetPositionFK.Request()
        req.header.frame_id = base
        req.fk_link_names = [ee]
        req.robot_state.joint_state.name = names
        req.robot_state.joint_state.position = vals
        self._dbg(f"FK istegi: frame={base} link={ee} joint={dict(zip(names, vals))}")
        res, err = self._callService(self._fkCli, self._fkName, req, "FK servisi")
        if err:
            return None, err
        code = res.error_code.val
        if code != MoveItErrorCodes.SUCCESS:
            return None, f"FK basarisiz: {MOVEIT_ERROR_NAMES.get(code, '?')} ({code})."
        if not res.pose_stamped:
            return None, f"FK yaniti bos: '{ee}' icin poz donmedi."
        if res.fk_link_names and res.fk_link_names[0] != ee:
            return None, f"FK yanitindaki link '{res.fk_link_names[0]}', beklenen '{ee}'."
        p = res.pose_stamped[0].pose
        pos = {"x": p.position.x, "y": p.position.y, "z": p.position.z}
        ori = {
            "x": p.orientation.x,
            "y": p.orientation.y,
            "z": p.orientation.z,
            "w": p.orientation.w,
        }
        self._dbg(f"FK yaniti: pos={pos} quat={ori}")
        vals4 = list(pos.values()) + list(ori.values())
        if not all(math.isfinite(v) for v in vals4):
            return None, "FK sonucu sonlu degil (NaN/inf)."
        norm = math.sqrt(sum(v * v for v in ori.values()))
        if abs(norm - 1.0) > QUAT_NORM_TOL:
            return None, f"FK quaternion normu 1'e yakin degil ({norm:.6f})."
        if any(c != 0.0 for c in off):
            d = rotateVec(off, quatTuple(ori))
            pos = {"x": pos["x"] + d[0], "y": pos["y"] + d[1], "z": pos["z"] + d[2]}
            self._dbg(f"TCP ofseti uygulandi: offset={off} pos={pos}")
        roll, pitch, yaw = quatToRpyDeg(ori["x"], ori["y"], ori["z"], ori["w"])
        return {
            "position": pos,
            "orientation": ori,
            "rpy_deg": {"roll": roll, "pitch": pitch, "yaw": yaw},
        }, None

    def checkVertical(self, pose_dict):
        """Takım ekseninin dünya -z yönüne sapmasını tilt_tolerance_deg ile kontrol eder."""
        if not bool(self.get_parameter("verify_vertical").value):
            return True, 0.0
        if pose_dict is None:
            return False, 180.0
        ori = pose_dict["orientation"]
        quat = (ori["x"], ori["y"], ori["z"], ori["w"])
        local_axis = axisVector(str(self.get_parameter("tool_axis").value))
        world_axis = rotateVec(local_axis, quat)
        target_dir = (0.0, 0.0, -1.0)
        norm_w = math.sqrt(sum(c * c for c in world_axis))
        if norm_w < 1e-9:
            return False, 180.0
        dot = sum(a * b for a, b in zip(world_axis, target_dir)) / norm_w
        dot = min(1.0, max(-1.0, dot))
        angle_deg = math.degrees(math.acos(dot))
        tol_deg = float(self.get_parameter("tilt_tolerance_deg").value)
        return angle_deg <= tol_deg, angle_deg

    def _solveIk(self, pose, seed, avoidCollisions=True, timeout=None):
        try:
            pe = self._eePosition(pose)
        except ValueError as exc:
            return None, str(exc), True
        if timeout is None:
            timeout = float(self.get_parameter("ik_timeout").value)
        req = GetPositionIK.Request()
        r = req.ik_request
        r.group_name = self.group
        r.robot_state.joint_state.name = list(self.jointNames)
        r.robot_state.joint_state.position = [float(seed.get(n, 0.0)) for n in self.jointNames]
        r.avoid_collisions = bool(avoidCollisions)
        r.ik_link_name = str(self.get_parameter("ee_link").value)
        r.pose_stamped.header.frame_id = pose["frame"]
        o = pose["orientation"]
        r.pose_stamped.pose.position.x = pe["x"]
        r.pose_stamped.pose.position.y = pe["y"]
        r.pose_stamped.pose.position.z = pe["z"]
        r.pose_stamped.pose.orientation.x = o["x"]
        r.pose_stamped.pose.orientation.y = o["y"]
        r.pose_stamped.pose.orientation.z = o["z"]
        r.pose_stamped.pose.orientation.w = o["w"]
        r.timeout = Duration(seconds=float(timeout)).to_msg()
        res, err = self._callService(
            self._ikCli, self._ikName, req, "IK servisi", timeout=max(5.0, float(timeout) + 1.0)
        )
        if err:
            return None, err, True
        code = res.error_code.val
        if code != MoveItErrorCodes.SUCCESS:
            return None, f"{MOVEIT_ERROR_NAMES.get(code, '?')} ({code})", False
        sol = dict(zip(res.solution.joint_state.name, res.solution.joint_state.position))
        if any(n not in sol for n in self.jointNames):
            return None, "cozum tum group joint'lerini icermiyor", False
        return {n: sol[n] for n in self.jointNames}, None, False

    def checkValidity(self, joints):
        """Tüm robot (group_name='') için /check_state_validity çağırır."""
        req = GetStateValidity.Request()
        req.group_name = ""
        req.robot_state.joint_state.name = list(self.jointNames)
        req.robot_state.joint_state.position = [float(joints.get(n, 0.0)) for n in self.jointNames]
        res, err = self._callService(self._valCli, self._valName, req, "Gecerlilik servisi")
        if err:
            return None, [], err
        pairs = sorted(
            {f"{c.contact_body_1} <-> {c.contact_body_2}" for c in res.contacts}
        )
        return bool(res.valid), pairs, None

    def checkPath(self, pts):
        """Yol noktalarını check_points ayarına göre çarpışma için kontrol eder."""
        n = len(pts)
        if n == 0:
            return True, 1.0, [], None
        cp = max(0, int(self.get_parameter("check_points").value))
        if cp <= 0 or cp >= n:
            indices = list(range(n))
        elif cp == 1:
            indices = [0]
        else:
            indices = sorted(
                {round(i * (n - 1) / (cp - 1)) for i in range(cp)}
            )
        denom = max(1, n - 1)
        for idx in indices:
            q_dict = dict(zip(self.jointNames, pts[idx]))
            valid, pairs, err = self.checkValidity(q_dict)
            if err:
                return None, idx / denom, [], err
            if not valid:
                return False, idx / denom, pairs, None
        return True, 1.0, [], None

    def _verifyIk(self, pose, seed):
        tol = float(self.get_parameter("ik_pos_tolerance").value)
        sol, msg, _svcFail = self._solveIk(pose, seed, False)
        if sol is None:
            return False, f"IK dogrulama: {msg}."
        pose2, err = self.computeFk(sol, seed)
        if err:
            return False, f"IK dogrulama: cozumun FK'si alinamadi: {err}"
        d = posDist(pose, pose2)
        if d > tol:
            return False, (
                f"IK dogrulama: cozumun FK'si kayitli poza {d * 1000:.2f} mm uzak "
                f"(tolerans {tol * 1000:.2f} mm)."
            )
        return True, f"IK dogrulama: tamam (sapma {d * 1000:.3f} mm)."

    def _applyScene(self, scene):
        req = ApplyPlanningScene.Request()
        req.scene = scene
        res, err = self._callService(
            self._sceneCli, self._sceneName, req, "Sahne servisi"
        )
        if err:
            return False, err
        if not res.success:
            return False, "planlama sahnesi degisikligi reddedildi."
        return True, None

    def _graspLinks(self):
        raw = str(self.get_parameter("grasp_links").value)
        links = [s.strip() for s in raw.split(",") if s.strip()]
        if links:
            return links
        auto = list(self.allLinks) if self.allLinks else list(self.eeLinks)
        ee = str(self.get_parameter("ee_link").value)
        if ee not in auto:
            auto.append(ee)
        return auto

    def _allowCubeContact(self, links):
        req = GetPlanningScene.Request()
        req.components.components = PlanningSceneComponents.ALLOWED_COLLISION_MATRIX
        res, err = self._callService(
            self._getSceneCli, self._getSceneName, req, "Sahne okuma servisi"
        )
        if err:
            return False, err
        acm = res.scene.allowed_collision_matrix
        names = list(acm.entry_names)
        rows = [list(e.enabled) for e in acm.entry_values]

        def index(name):
            if name in names:
                return names.index(name)
            for r in rows:
                r.append(False)
            names.append(name)
            rows.append([False] * len(names))
            return len(names) - 1

        ci = index(CUBE_ID)
        for link in links:
            li = index(link)
            rows[ci][li] = True
            rows[li][ci] = True
        newAcm = AllowedCollisionMatrix()
        newAcm.entry_names = names
        newAcm.entry_values = [AllowedCollisionEntry(enabled=r) for r in rows]
        newAcm.default_entry_names = list(acm.default_entry_names)
        newAcm.default_entry_values = list(acm.default_entry_values)
        scene = PlanningScene()
        scene.is_diff = True
        scene.allowed_collision_matrix = newAcm
        return self._applyScene(scene)

    def spawnCube(self, tcp):
        try:
            aLocal = axisVector(str(self.get_parameter("tool_axis").value))
            dims = self._objectDims()
        except ValueError as exc:
            return False, f"UYARI: kup eklenemedi: {exc}"
        axis = rotateVec(aLocal, quatTuple(tcp["orientation"]))
        half = dims[axisIndex(aLocal)] / 2.0
        p, o = tcp["position"], tcp["orientation"]
        obj = CollisionObject()
        obj.header.frame_id = tcp["frame"]
        obj.header.stamp = self.get_clock().now().to_msg()
        obj.id = CUBE_ID
        obj.operation = CollisionObject.ADD
        prim = SolidPrimitive()
        prim.type = SolidPrimitive.BOX
        prim.dimensions = [float(d) for d in dims]
        pose = Pose()
        pose.position.x = p["x"] + axis[0] * half
        pose.position.y = p["y"] + axis[1] * half
        pose.position.z = p["z"] + axis[2] * half
        pose.orientation.x = o["x"]
        pose.orientation.y = o["y"]
        pose.orientation.z = o["z"]
        pose.orientation.w = o["w"]
        obj.primitives = [prim]
        obj.primitive_poses = [pose]
        scene = PlanningScene()
        scene.is_diff = True
        scene.world.collision_objects = [obj]
        scene.object_colors = [
            ObjectColor(id=CUBE_ID, color=ColorRGBA(r=1.0, g=0.1, b=0.1, a=1.0))
        ]
        ok, err = self._applyScene(scene)
        if not ok:
            return False, f"UYARI: kup eklenemedi: {err}"
        links = self._graspLinks()
        ok, err = self._allowCubeContact(links)
        if not ok:
            return False, f"UYARI: kup eklendi ama temas izni verilemedi: {err}"
        return True, (
            f"Kup eklendi (frame={tcp['frame']}, boyut {dims[0]:.3f}x{dims[1]:.3f}x{dims[2]:.3f} m, "
            f"temas izinli link sayisi: {len(links)})"
        )

    def computeCartesian(self, startQ, tcp):
        try:
            pe = self._eePosition(tcp)
        except ValueError as exc:
            return None, str(exc)
        req = GetCartesianPath.Request()
        req.header.frame_id = tcp["frame"]
        req.start_state.joint_state.name = list(self.jointNames)
        req.start_state.joint_state.position = [float(startQ.get(n, 0.0)) for n in self.jointNames]
        req.group_name = self.group
        req.link_name = str(self.get_parameter("ee_link").value)
        o = tcp["orientation"]
        wp = Pose()
        wp.position.x, wp.position.y, wp.position.z = pe["x"], pe["y"], pe["z"]
        wp.orientation.x, wp.orientation.y = o["x"], o["y"]
        wp.orientation.z, wp.orientation.w = o["z"], o["w"]
        req.waypoints = [wp]
        req.max_step = 0.005
        req.jump_threshold = 0.0
        req.avoid_collisions = True
        res, err = self._callService(
            self._cartCli, self._cartName, req, "Cartesian yol servisi", timeout=10.0
        )
        if err:
            return None, err
        code = res.error_code.val
        if code != MoveItErrorCodes.SUCCESS:
            return None, f"{MOVEIT_ERROR_NAMES.get(code, '?')} ({code})."
        if abs(res.fraction - 1.0) > 1e-6:
            return None, (
                f"yolun yalnizca %{res.fraction * 100:.0f}'i tamamlanabildi "
                "(engel veya erisilemez)."
            )
        jt = res.solution.joint_trajectory
        if not jt.points:
            return None, "yol bos dondu."
        try:
            idx = [list(jt.joint_names).index(n) for n in self.jointNames]
        except ValueError:
            return None, "yol group joint'lerini icermiyor."
        pts = []
        for pt in jt.points:
            q = [float(pt.positions[i]) for i in idx]
            if pts:
                q = self.alignToReference(q, pts[-1])
            pts.append(q)
        jump = max(
            (max(abs(a - b) for a, b in zip(x, y)) for x, y in zip(pts, pts[1:])),
            default=0.0,
        )
        if jump > JUMP_LIMIT_RAD:
            return None, f"yolda eklem sicramasi var ({jump:.2f} rad, farkli IK dali)."
        return pts, None

    def _planApproachAndCartesian(self, tcp, curJoints, fileJoints, approachLen, zMin):
        """İkinci kodun IK + dikeylik + pre_target + Cartesian + tam robot çarpışma mantığı."""
        step = self.postStatus
        n = STEP_TOTAL
        homeDict = {nm: 0.0 for nm in self.jointNames}
        homeValid, homePairs, err = self.checkValidity(homeDict)
        if err:
            return None, err
        if not homeValid:
            return None, f"home pozisyonu carpisma iceriyor: {fmtPairs(homePairs)}."

        seeds = [curJoints, homeDict]
        if fileJoints is not None:
            seeds.append(fileJoints)
        for sol in reversed(self.successful_solutions[-5:]):
            seeds.append(sol)

        downQuat = (1.0, 0.0, 0.0, 0.0)
        quatList = [downQuat] + [q for q in self.candidates if q != downQuat]

        p = tcp["position"]
        approachZ = max(zMin, p["z"] + approachLen)
        prePose = {
            "frame": tcp["frame"],
            "position": {"x": p["x"], "y": p["y"], "z": approachZ},
            "orientation": {"x": downQuat[0], "y": downQuat[1], "z": downQuat[2], "w": downQuat[3]},
        }

        firstCollision = None
        tiltRejected = False
        ikFound = False
        cartFailed = False

        for qi, quat in enumerate(quatList, 1):
            if self._stopRequested or self._closing:
                return None, "Durduruldu."
            goalPose = {
                "frame": tcp["frame"],
                "position": {"x": p["x"], "y": p["y"], "z": p["z"]},
                "orientation": {"x": quat[0], "y": quat[1], "z": quat[2], "w": quat[3]},
            }
            prePose["orientation"] = goalPose["orientation"]

            for si, seedQ in enumerate(seeds):
                if self._stopRequested or self._closing:
                    return None, "Durduruldu."
                solGoal, msg, svcFail = self._solveIk(goalPose, seedQ, True)
                if svcFail:
                    return None, msg
                if solGoal is None:
                    self._dbg(f"IK reddedildi (aday #{qi}, seed #{si}, msg={msg})")
                    continue
                ikFound = True
                alignedGoal = dict(
                    zip(self.jointNames, self.alignToReference(self.getJointList(solGoal), self.getJointList(seedQ)))
                )

                fkPose, fkErr = self.computeFk(alignedGoal, seedQ)
                if fkErr:
                    self._dbg(f"FK alinmadi (aday #{qi}, seed #{si}): {fkErr}")
                    continue
                vertOk, errDeg = self.checkVertical(fkPose)
                if not vertOk:
                    tiltRejected = True
                    self._dbg(
                        f"Dikeylik reddedildi (aday #{qi}, seed #{si}): sapma={errDeg:.2f} deg"
                    )
                    continue

                goalValid, goalPairs, vErr = self.checkValidity(alignedGoal)
                if vErr:
                    return None, vErr
                if not goalValid:
                    if firstCollision is None:
                        firstCollision = ("hedef poz", goalPairs)
                    continue

                solPre, _pMsg, pSvcFail = self._solveIk(prePose, alignedGoal, True)
                if pSvcFail:
                    return None, _pMsg
                if solPre is not None:
                    qPre = dict(
                        zip(
                            self.jointNames,
                            self.alignToReference(
                                self.getJointList(solPre), self.getJointList(alignedGoal)
                            ),
                        )
                    )
                else:
                    qPre = dict(alignedGoal)

                preValid, prePairs, pvErr = self.checkValidity(qPre)
                if pvErr:
                    return None, pvErr
                if not preValid:
                    if firstCollision is None:
                        firstCollision = ("hazir poz", prePairs)
                    continue

                toPrePath = lerpPath(self.getJointList(curJoints), self.getJointList(qPre), steps=12)
                okPre, fracPre, pairsPre, cpErr = self.checkPath(toPrePath)
                if cpErr:
                    return None, cpErr
                if not okPre:
                    if firstCollision is None:
                        firstCollision = (f"hazir poza giderken (%{fracPre * 100:.0f})", pairsPre)
                    continue

                cartPath, cartErr = self.computeCartesian(qPre, goalPose)
                if cartPath is None:
                    cartFailed = True
                    self._dbg(f"Cartesian yol tamamlanmadi (aday #{qi}, seed #{si}): {cartErr}")
                    continue
                if not cartPath:
                    cartPath = [self.getJointList(alignedGoal)]

                okCart, fracCart, pairsCart, ccErr = self.checkPath(cartPath)
                if ccErr:
                    return None, ccErr
                if not okCart:
                    if firstCollision is None:
                        firstCollision = (f"Cartesian yolda (%{fracCart * 100:.0f})", pairsCart)
                    continue

                returnPath = list(reversed(cartPath))
                okRet, fracRet, pairsRet, crErr = self.checkPath(returnPath)
                if crErr:
                    return None, crErr
                if not okRet:
                    if firstCollision is None:
                        firstCollision = (f"geri donus yolunda (%{fracRet * 100:.0f})", pairsRet)
                    continue

                step(
                    f"Git 6/{n}: aday #{qi} (seed #{si}) secildi; dikey sapma {errDeg:.2f} deg, "
                    f"hazir z={approachZ:.4f} m ({approachLen * 100:g} cm)."
                )
                return {
                    "q_pre": qPre,
                    "q_goal": alignedGoal,
                    "goal_pose": goalPose,
                    "to_pre_path": toPrePath,
                    "cart_path": cartPath,
                    "return_path": returnPath,
                    "dev_deg": errDeg,
                }, None

        if firstCollision is not None:
            return None, f"CARPISMA ({firstCollision[0]}): {fmtPairs(firstCollision[1])}."
        if tiltRejected and not ikFound:
            return None, "IK ve dikeylik kosulu saglanamadi."
        if tiltRejected:
            return None, "dikeylik toleransi asildi veya Cartesian yol tamamlanmadi."
        if ikFound or cartFailed:
            return None, "Cartesian yol tamamlanamadi (engel veya erisilemez)."
        return None, "IK cozumu bulunamadi."

    def _backupExisting(self, path, newIsLegacy):
        if not os.path.isfile(path):
            return None, None
        data, _err = readJson(path)
        if data is None:
            state = "bozuk"
        elif hasV2Fields(data):
            state = "v2"
        else:
            state = "v1"
        if state == "v2" and not newIsLegacy:
            return None, None
        bak = f"{path}.{state}.{time.strftime('%Y%m%d-%H%M%S')}.bak"
        try:
            shutil.copy2(path, bak)
        except OSError as exc:
            return None, f"Mevcut dosya yedeklenemedi ({exc}); uzerine yazilmadi."
        return bak, None

    def savePose(self):
        mode = str(self.get_parameter("save_mode").value).strip().lower()
        if mode not in SAVE_MODES:
            return False, True, f"Kaydedilemedi: gecersiz save_mode '{mode}' {SAVE_MODES}.", None
        cur = self.positions()
        missing = [n for n in self.jointNames if n not in cur]
        if missing:
            return False, True, f"Kaydedilemedi: joint_state yok: {missing}", None
        joints = {n: cur[n] for n in self.jointNames}
        badVals = [n for n, v in joints.items() if not math.isfinite(v)]
        if badVals:
            return False, True, f"Kaydedilemedi: joint degeri sonlu degil: {badVals}", None

        nearSingular = [
            f"{n}={v:.3f} rad"
            for n, v in joints.items()
            if n.startswith(SINGULAR_PREFIXES) and abs(v) < SINGULAR_TOL_RAD
        ]
        if nearSingular:
            self.postStatus(
                "Kaydet: UYARI: durus tekillige yakin, yaklasma manevrasi kisitli "
                f"({', '.join(nearSingular)}).",
                warn=True,
            )

        base = str(self.get_parameter("base_frame").value)
        path = self._posePath()
        data = {}
        tcp = None
        if mode != "joints":
            self.postStatus("Kaydet: FK hesaplaniyor...")
            pose, err = self.computeFk(joints, cur)
            if err:
                return False, True, f"Kaydedilmedi: {err} Dosya degismedi.", None
            tcp = {"frame": base, **pose}
            data["schema_version"] = SCHEMA_VERSION
        data["group"] = self.group
        data["saved_at"] = time.strftime("%Y-%m-%dT%H:%M:%S")
        data["units"] = "radian"
        if tcp is not None:
            data["tcp_pose"] = tcp
        if mode != "pose":
            data["joints"] = joints

        bak, err = self._backupExisting(path, newIsLegacy=(mode == "joints"))
        if err:
            return False, True, f"Kaydedilmedi: {err}", None
        try:
            writeAtomic(path, data)
        except (OSError, ValueError) as exc:
            return False, True, f"Kaydedilemedi: {exc}", None

        warn = False
        if tcp is None:
            msg = f"Poz (yalnizca joint) kaydedildi: {path}"
        else:
            msg = f"Koordinat kaydedildi: {path} | {fmtXyz(tcp)}"
        if bak:
            msg += f" | eski dosya yedeklendi: {bak}"
        if tcp is not None:
            okCube, textCube = self.spawnCube(tcp)
            msg += f" | {textCube}"
            warn = warn or not okCube
        if mode == "pose":
            msg += " | UYARI: save_mode=pose, joint yok; 'Kayitli durus' calismaz."
            warn = True
        if tcp is not None and bool(self.get_parameter("ik_verify").value):
            self.postStatus(f"{msg} | IK dogrulamasi yapiliyor...")
            ok, text = self._verifyIk(tcp, cur)
            msg += f" | {text}"
            warn = warn or not ok
        return True, warn, msg, tcp

    def _readTarget(self):
        baseFrame = str(self.get_parameter("base_frame").value)
        path = self._posePath()
        if not os.path.isfile(path):
            return None, None, None, f"UYARI: poz dosyasi yok: {path}"
        data, err = readJson(path)
        if data is None:
            return None, None, None, f"UYARI: poz dosyasi okunamadi: {err}"
        try:
            fileJoints = parseJoints(data)
        except (KeyError, AttributeError, TypeError, ValueError):
            fileJoints = None
        if fileJoints is not None and set(fileJoints) != set(self.jointNames):
            fileJoints = None
        if hasV2Fields(data):
            try:
                tcp = parseTcpPose(data, defaultFrame=baseFrame)
            except (KeyError, TypeError, ValueError, AttributeError) as exc:
                return None, None, None, f"UYARI: dosyadaki tcp_pose bozuk: {exc!r}"
            if tcp["frame"] != baseFrame:
                self.postStatus(
                    f"Bilgi: dosyadaki frame '{tcp['frame']}', aktif base_frame '{baseFrame}' ile isleniyor.",
                    warn=False,
                )
                tcp = {**tcp, "frame": baseFrame}
            return tcp, fileJoints, "Koordinatlar dosyadan okundu (robot hareket etmedi)", None
        if fileJoints is None:
            return None, None, None, (
                "UYARI: eski format dosyada joint verisi yok veya joint isimleri "
                "uyusmuyor; koordinat turetilemedi."
            )
        pose, err = self.computeFk(fileJoints, self.positions())
        if err:
            return None, None, None, f"Eski format dosya: FK ile koordinat turetilemedi: {err}"
        tcp = {"frame": baseFrame, **pose}
        return tcp, fileJoints, (
            "Eski format, FK ile koordinat turetildi (dosya degistirilmedi; "
            "ilk kayitta yeni semaya yukseltilir)"
        ), None

    def showCoords(self):
        tcp, _joints, note, err = self._readTarget()
        if err:
            return False, True, err, None
        return True, False, f"{note}: {fmtXyz(tcp)}", tcp

    def gotoCoords(self):
        with self._lock:
            if self._busy:
                return False, True, "Mesgul: onceki hareket bitmedi.", None
            self._busy = True
            self._stopRequested = False
        try:
            return self._gotoImpl()
        finally:
            with self._lock:
                self._goalHandle = None
                self._busy = False

    def _returnHomeAfterGoto(self, returnPath, duration):
        """Ters yolla geri çekilip home pozisyonuna döner."""
        if returnPath:
            if not self._runExecute(returnPath, duration * 0.5, "Geri cekilme"):
                return False
        if self._stopRequested or self._closing:
            return False
        homeTargets, _label = self.homeTargets()
        if homeTargets is None:
            return False
        curList = self.getJointList()
        homeAligned = self.alignToReference(self.getJointList(homeTargets), curList)
        toHomePath = lerpPath(curList, homeAligned, steps=15)
        okHome, _frac, _pairs, err = self.checkPath(toHomePath)
        if err or not okHome:
            return False
        return self._runExecute(toHomePath, duration * 0.5, "Home donusu")

    def _gotoImpl(self):
        step = self.postStatus
        n = STEP_TOTAL
        step(f"Git 1/{n}: hedef dosyadan okunuyor...")
        tcp, fileJoints, note, err = self._readTarget()
        if err:
            return gotoFail(err)
        step(f"Git 1/{n}: {note}: {fmtXyz(tcp)}")

        try:
            axisVector(str(self.get_parameter("tool_axis").value))
            self._objectDims()
        except ValueError as exc:
            return gotoFail(str(exc))
        approachLen = float(self.get_parameter("approach_len").value)
        duration = float(self.get_parameter("approach_duration_s").value)
        zMin = float(self.get_parameter("z_min").value)
        if approachLen <= 0.0 or duration <= 0.0:
            return gotoFail("approach_len ve approach_duration_s pozitif olmali.")

        step(f"Git 2/{n}: kup sahneye ekleniyor/yenileniyor (tum linklerle temas izinli)...")
        ok, text = self.spawnCube(tcp)
        step(f"Git 2/{n}: {text}")
        if not ok:
            return gotoFail(text)

        cur = self.positions()
        missing = [nm for nm in self.jointNames if nm not in cur]
        if missing:
            return gotoFail(f"joint_state yok: {missing}.")
        curJoints = {nm: cur[nm] for nm in self.jointNames}
        step(f"Git 3/{n}: mevcut durus icin carpisma kontrolu...")
        valid, pairs, err = self.checkValidity(curJoints)
        if err:
            return gotoFail(err)
        if not valid:
            return gotoFail(f"mevcut durus carpisma iceriyor: {fmtPairs(pairs)}.")

        step(f"Git 4/{n}: IK adaylari, dikeylik (-z) ve hazir poz/Cartesian yol planlaniyor...")
        plan, perr = self._planApproachAndCartesian(
            tcp, curJoints, fileJoints, approachLen, zMin
        )
        if plan is None:
            return gotoFail(perr)

        goalPose = plan["goal_pose"]
        qPre = plan["q_pre"]
        qGoal = plan["q_goal"]
        pts = plan["cart_path"]
        retPts = plan["return_path"]

        pose2, err = self.computeFk(qGoal, cur)
        if err:
            return gotoFail(f"FK dogrulamasi yapilamadi: {err}")
        dev = posDist(goalPose, pose2)
        tol = float(self.get_parameter("ik_pos_tolerance").value)
        qa, qb = goalPose["orientation"], pose2["orientation"]
        dot = abs(sum(qa[k] * qb[k] for k in ("x", "y", "z", "w")))
        angDeg = math.degrees(2.0 * math.acos(min(1.0, dot)))
        step(
            f"Git 7/{n}: FK dogrulama: konum sapmasi {dev * 1000:.2f} mm, "
            f"aci sapmasi {angDeg:.2f} derece."
        )
        if dev > tol:
            return gotoFail(
                f"IK cozumunun FK'si hedeften {dev * 1000:.2f} mm uzak "
                f"(tolerans {tol * 1000:.2f} mm)."
            )

        step(f"Git 8/{n}: Cartesian yol hazir ({len(pts)} nokta, carpisma kontrollu).")
        step(f"Git 9/{n}: hazir pozisyona gidiliyor...")
        try:
            goal = self._buildGoal(qPre)
        except ValueError as exc:
            return gotoFail(str(exc))
        if not self._runMoveGroup(goal, "Yaklasma"):
            return False, True, (
                "Yaklasma noktasina gidilemedi (plan/yurutme basarisiz); "
                "hedefe inilmedi. Ayrintilar gunlukte."
            ), None
        if self._stopRequested:
            return False, True, "Durduruldu; hedefe inilmedi.", None

        step(f"Git 9/{n}: Cartesian yolla hedef koordinata iniliyor...")
        if not self._runExecute(pts, duration * 0.6, "Cartesian inis"):
            return False, True, (
                "Yaklasma noktasina gidildi ama Cartesian inis tamamlanamadi. "
                "Ayrintilar gunlukte."
            ), None

        self.successful_solutions.append(self.getJointList(qGoal))
        if self._stopRequested or self._closing:
            return False, True, "Durduruldu; home donusu yapilmadi.", goalPose

        step(f"Git 9/{n}: geri cekiliyor ve home pozisyonuna donuluyor...")
        if not self._returnHomeAfterGoto(retPts, duration):
            return True, True, (
                f"Hedefe inildi ama home donusu tamamlanamadi: {fmtXyz(goalPose)}"
            ), goalPose

        return True, False, (
            f"Koordinata git: {approachLen * 100:g} cm yaklasmadan inildi ve home'a donuldu: "
            f"{fmtXyz(goalPose)}"
        ), goalPose

    def _fileWorker(self, fn, onPose):
        try:
            ok, warn, msg, tcp = fn()
            self.postStatus(msg, warn=warn)
            if tcp is not None and onPose is not None and not self._closing:
                self.uiQueue.put(lambda p=tcp: onPose(p))
        except Exception as exc:
            self.postStatus(f"HATA: dosya islemi istisnasi: {exc!r}", warn=True)
        finally:
            with self._lock:
                self._fileBusy = False

    def _runFileTask(self, fn, onPose):
        with self._lock:
            if self._fileBusy:
                return False
            self._fileBusy = True
        threading.Thread(target=self._fileWorker, args=(fn, onPose), daemon=True).start()
        return True

    def savePoseAsync(self, onPose=None):
        return self._runFileTask(self.savePose, onPose)

    def showCoordsAsync(self, onPose=None):
        return self._runFileTask(self.showCoords, onPose)

    def gotoCoordsAsync(self, onPose=None):
        return self._runFileTask(self.gotoCoords, onPose)

    def loadPose(self):
        path = self._posePath()
        if not os.path.isfile(path):
            return None, f"UYARI: poz dosyasi yok: {path}"
        data, err = readJson(path)
        if data is None:
            return None, f"UYARI: poz dosyasi okunamadi: {err}"
        try:
            joints = parseJoints(data)
        except KeyError:
            return None, (
                "UYARI: dosyada 'joints' (durus) bilgisi yok "
                "(save_mode=pose ile kaydedilmis olabilir). Hareket yok."
            )
        except (AttributeError, TypeError, ValueError) as exc:
            return None, f"UYARI: poz dosyasi okunamadi: {exc}"
        if set(joints) != set(self.jointNames):
            return None, (
                f"UYARI: joint isimleri uyusmuyor. Dosya: {sorted(joints)} "
                f"Beklenen: {sorted(self.jointNames)}. Hareket yok."
            )
        for nm, v in joints.items():
            lo, hi = self.limits[nm]
            if not (lo - 1e-6 <= v <= hi + 1e-6):
                return None, f"UYARI: kayitli '{nm}' degeri limit disi. Hareket yok."
        return {nm: self.clamp(nm, v) for nm, v in joints.items()}, "Kayitli durus"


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
        ctrl.logSink = self._appendLog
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
        self.poseVars = {}

        body = tk.Frame(self.root, padx=10, pady=10)
        body.pack(fill="both", expand=True)
        body.columnconfigure(1, weight=1)
        tk.Label(body, text="Joint", anchor="w").grid(row=0, column=0, sticky="w")
        tk.Label(body, text="Hedef (slider)").grid(row=0, column=2)
        tk.Label(body, text="Gercek").grid(row=0, column=3)

        pos = ctrl.positions()
        for i, nm in enumerate(ctrl.jointNames):
            lo, hi = ctrl.limits[nm]
            loD = math.ceil(math.degrees(lo) * 10.0) / 10.0
            hiD = math.floor(math.degrees(hi) * 10.0) / 10.0
            init = min(max(round(math.degrees(pos.get(nm, 0.0)), 1), loD), hiD)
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
            tk.Label(body, text=nm, anchor="w").grid(row=i + 1, column=0, sticky="w", padx=(0, 8))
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
            ("Slider hedefine git", self._gotoSliders),
            ("Senkronla", self._resync),
            ("Kaydet (s)", self._save),
            ("Koordinatlari goster", self._showCoords),
            ("Hedefe git (g)", self._gotoCoords),
            ("Home (h)", self._home),
            ("Kayitli durus (d)", self._load),
            ("DURDUR (space)", self._stop),
        ):
            tk.Button(bar, text=text, command=fn, takefocus=0).pack(side="left", padx=4)

        panel = tk.LabelFrame(
            body, text="Kayitli TCP koordinati (salt-okunur)", padx=8, pady=4
        )
        panel.grid(
            row=len(ctrl.jointNames) + 2, column=0, columnspan=4, sticky="ew", pady=(6, 0)
        )
        for r, (key, title) in enumerate(
            (
                ("frame", "Frame"),
                ("pos", "Konum (m)"),
                ("quat", "Quaternion"),
                ("rpy", "RPY (derece)"),
            )
        ):
            tk.Label(panel, text=title, anchor="w", width=14).grid(row=r, column=0, sticky="w")
            v = tk.StringVar(value="-")
            tk.Label(
                panel, textvariable=v, anchor="w", font=("TkFixedFont", 10)
            ).grid(row=r, column=1, sticky="w")
            self.poseVars[key] = v

        logFrame = tk.LabelFrame(body, text="Islem gunlugu (IK adimlari)", padx=4, pady=4)
        logFrame.grid(
            row=len(ctrl.jointNames) + 3, column=0, columnspan=4, sticky="ew", pady=(6, 0)
        )
        self.logText = tk.Text(
            logFrame,
            height=9,
            width=100,
            wrap="word",
            state="disabled",
            takefocus=0,
            font=("TkFixedFont", 9),
        )
        logScroll = tk.Scrollbar(logFrame, command=self.logText.yview, takefocus=0)
        self.logText.config(yscrollcommand=logScroll.set)
        self.logText.pack(side="left", fill="both", expand=True)
        logScroll.pack(side="right", fill="y")

        tk.Label(
            self.root, textvariable=self.status, anchor="w", relief="sunken", padx=6
        ).pack(fill="x", side="bottom")

        for key, fn in (
            ("<KeyPress-s>", self._save),
            ("<KeyPress-h>", self._home),
            ("<KeyPress-d>", self._load),
            ("<KeyPress-g>", self._gotoCoords),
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
        for i, nm in enumerate(self.ctrl.jointNames):
            lo, hi = self.ctrl.limits[nm]
            t[nm] = min(max(math.radians(self.vars[i].get()), lo), hi)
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

    def _showPose(self, tcp):
        p, q, e = tcp["position"], tcp["orientation"], tcp["rpy_deg"]
        self.poseVars["frame"].set(tcp["frame"])
        self.poseVars["pos"].set(f"x={p['x']:.4f}  y={p['y']:.4f}  z={p['z']:.4f}")
        self.poseVars["quat"].set(
            f"x={q['x']:.4f}  y={q['y']:.4f}  z={q['z']:.4f}  w={q['w']:.4f}"
        )
        self.poseVars["rpy"].set(
            f"roll={e['roll']:.2f}  pitch={e['pitch']:.2f}  yaw={e['yaw']:.2f}"
        )

    def _save(self):
        if self.ctrl.savePoseAsync(self._showPose):
            self.status.set("Kaydediliyor (FK hesaplaniyor, robot hareket etmez)...")
        else:
            self.status.set("Mesgul: onceki kaydetme/okuma islemi bitmedi.")

    def _showCoords(self):
        if self.ctrl.showCoordsAsync(self._showPose):
            self.status.set("Koordinatlar okunuyor (robot hareket etmez)...")
        else:
            self.status.set("Mesgul: onceki kaydetme/okuma islemi bitmedi.")

    def _appendLog(self, text):
        self.logText.config(state="normal")
        self.logText.insert("end", f"{time.strftime('%H:%M:%S')}  {text}\n")
        lines = int(self.logText.index("end-1c").split(".")[0])
        if lines > 300:
            self.logText.delete("1.0", f"{lines - 300}.0")
        self.logText.see("end")
        self.logText.config(state="disabled")

    def _gotoCoords(self):
        self._cancelDeb()
        if self.ctrl.busy:
            self.status.set("Mesgul: onceki hareket bitmedi.")
            return
        if self.ctrl.gotoCoordsAsync(self._showPose):
            self.dirty = False
            self.pending = False
            self.status.set("Koordinata git: dosya okunuyor, IK adimlari gunlukte...")
        else:
            self.status.set("Mesgul: onceki kaydetme/okuma/IK islemi bitmedi.")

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
            for i, nm in enumerate(self.ctrl.jointNames):
                if nm not in pos:
                    continue
                sc = self.scales[i]
                deg = min(
                    max(round(math.degrees(pos[nm]), 1), float(sc.cget("from"))),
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
        for i, nm in enumerate(self.ctrl.jointNames):
            if nm in pos:
                self.actLabels[i].config(text=f"{math.degrees(pos[nm]):7.1f} deg")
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


"""

cd ~/myc280_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch myc280_moveit_config demo.launch.py

cd ~/myc280_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch myc280_moveit_config demo.launch.py


"""