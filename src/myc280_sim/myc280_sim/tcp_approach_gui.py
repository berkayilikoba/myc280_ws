#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import json
import math
import os
import queue
import shutil
import threading
import time
import xml.etree.ElementTree as ET
import tkinter as tk

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Pose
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
GRASP_MODES = ("auto", "top", "side")
SERVICE_TIMEOUT_S = 5.0
LIMIT_TOL_RAD = 5e-3
QUAT_NORM_TOL = 1e-3
CUBE_ID = "grasp_cube"
JUMP_LIMIT_RAD = 0.35
APPROACH_FALLBACKS = (0.08, 0.05, 0.03, 0.015)
SEED_PERTURB_RAD = 0.1
SINGULAR_PREFIXES = ("joint3", "joint4", "joint5")
SINGULAR_TOL_RAD = 0.05
SINGULAR_SOFT_RAD = 0.15
LIMIT_SOFT_RAD = 0.10
TILTS_DEG = (20.0, 40.0)
TILT_AZIMUTHS_DEG = (0.0, 90.0, 180.0, 270.0)
ROLLS_DEG = (0.0, 180.0, 90.0, -90.0)
TOP_DZ = -0.7
BOTTOM_DZ = 0.7
FACES_LOCAL = (
    ((1.0, 0.0, 0.0), "+x"),
    ((-1.0, 0.0, 0.0), "-x"),
    ((0.0, 1.0, 0.0), "+y"),
    ((0.0, -1.0, 0.0), "-y"),
    ((0.0, 0.0, 1.0), "+z"),
    ((0.0, 0.0, -1.0), "-z"),
)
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
    """value'yu 2*pi'nin katlariyla ref'e en yakin esdeger aciya tasir."""
    return value + 2.0 * math.pi * round((ref - value) / (2.0 * math.pi))


def quatToRpyDeg(x, y, z, w):
    """Quaternion -> (roll, pitch, yaw) derece, ZYX (sabit eksen XYZ) konvansiyonu."""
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


def quatDict(q):
    return {"x": q[0], "y": q[1], "z": q[2], "w": q[3]}


def crossV(a, b):
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )


def dotV(a, b):
    return sum(x * y for x, y in zip(a, b))


def normV(v):
    n = math.sqrt(dotV(v, v))
    if n < 1e-12:
        return (0.0, 0.0, 0.0)
    return tuple(c / n for c in v)


def perpBasis(d):
    """d'ye dik iki birim vektor (deterministik)."""
    ref = (1.0, 0.0, 0.0) if abs(d[0]) < 0.9 else (0.0, 1.0, 0.0)
    u1 = normV(crossV(d, ref))
    u2 = crossV(d, u1)
    return u1, u2


def tiltDir(d, tiltDeg, azDeg):
    """d yonunu tiltDeg kadar, azDeg yonunde saptirir."""
    u1, u2 = perpBasis(d)
    t = math.radians(tiltDeg)
    a = math.radians(azDeg)
    side = tuple(math.cos(a) * u1[i] + math.sin(a) * u2[i] for i in range(3))
    return normV(tuple(math.cos(t) * d[i] + math.sin(t) * side[i] for i in range(3)))


def quatMul(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    )


def quatNormalize(q):
    n = math.sqrt(sum(c * c for c in q))
    if n <= 0.0:
        return (0.0, 0.0, 0.0, 1.0)
    return tuple(c / n for c in q)


def quatFromAxisAngle(axis, angle):
    s = math.sin(angle / 2.0)
    return (axis[0] * s, axis[1] * s, axis[2] * s, math.cos(angle / 2.0))


def quatAlign(a, d):
    """Birim a vektorunu birim d vektorune ceviren en kisa yay quaternion'u."""
    dot = dotV(a, d)
    if dot > 1.0 - 1e-9:
        return (0.0, 0.0, 0.0, 1.0)
    if dot < -1.0 + 1e-9:
        perp, _u2 = perpBasis(a)
        return quatFromAxisAngle(perp, math.pi)
    cr = crossV(a, d)
    return quatNormalize((cr[0], cr[1], cr[2], 1.0 + dot))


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
    """v vektorunu (x, y, z, w) quaternion'u ile dondurur."""
    x, y, z, w = q
    n = math.sqrt(x * x + y * y + z * z + w * w)
    if n > 0.0:
        x, y, z, w = x / n, y / n, z / n, w / n
    u = (x, y, z)
    t = tuple(2.0 * c for c in crossV(u, v))
    ut = crossV(u, t)
    return tuple(v[i] + w * t[i] + ut[i] for i in range(3))


def smootherInv(u):
    """6t^5-15t^4+10t^3 = u denklemini t icin cozer (zaman ayari)."""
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
    """Joint noktalarindan, yumusak baslayip biten zamanli JointTrajectory uretir."""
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


def parseTcpPose(data):
    """Yeni format dosyadan tcp_pose okur. Bozuksa KeyError/TypeError/ValueError firlatir."""
    tp = data["tcp_pose"]
    out = {
        "frame": str(tp["frame"]),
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
        self.declare_parameter("base_frame", "joint1")
        self.declare_parameter("ee_link", "tool")
        self.declare_parameter("fk_service", "/compute_fk")
        self.declare_parameter("ik_service", "/compute_ik")
        self.declare_parameter("validity_service", "/check_state_validity")
        self.declare_parameter("ik_timeout", 1.5)
        self.declare_parameter("scene_service", "/apply_planning_scene")
        self.declare_parameter("get_scene_service", "/get_planning_scene")
        self.declare_parameter("cartesian_service", "/compute_cartesian_path")
        self.declare_parameter("execute_action", "/execute_trajectory")
        self.declare_parameter("cube_size", 0.04)
        self.declare_parameter("object_dims", [0.0, 0.0, 0.0])
        self.declare_parameter("tool_axis", "+z")
        self.declare_parameter("approach_len", 0.08)
        self.declare_parameter("approach_duration_s", 4.0)
        self.declare_parameter("grasp_mode", "auto")
        self.declare_parameter("approach_search", True)
        self.declare_parameter("approach_search_max", 120)
        self.declare_parameter("approach_search_timeout", 0.1)
        self.declare_parameter("approach_collect", 3)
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
        """Action goal'unu gonderip sonucu bekler (worker thread). Sonuc | None."""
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
        """ee_link frame'indeki TCP ofseti (x, y, z). Gecersizse ValueError."""
        raw = self.get_parameter("tcp_offset").value
        try:
            off = tuple(float(v) for v in raw)
        except (TypeError, ValueError):
            raise ValueError("tcp_offset sayi listesi olmali (x, y, z).")
        if len(off) != 3 or not all(math.isfinite(v) for v in off):
            raise ValueError("tcp_offset 3 sonlu sayi olmali (x, y, z).")
        return off

    def _eePosition(self, pose):
        """TCP pozundan ee_link konumunu (p_ee = p_tcp - R*o) dondurur."""
        off = self._tcpOffset()
        p, o = pose["position"], pose["orientation"]
        if not any(c != 0.0 for c in off):
            return {"x": p["x"], "y": p["y"], "z": p["z"]}
        d = rotateVec(off, quatTuple(o))
        return {"x": p["x"] - d[0], "y": p["y"] - d[1], "z": p["z"] - d[2]}

    def _objectDims(self):
        """Nesne boyutlari (tool frame eksenlerinde x, y, z). Verilmediyse kup."""
        raw = self.get_parameter("object_dims").value
        try:
            dims = [float(v) for v in raw]
        except (TypeError, ValueError):
            raise ValueError("object_dims sayi listesi olmali (x, y, z).")
        if len(dims) == 3 and all(math.isfinite(v) and v > 0.0 for v in dims):
            return tuple(max(0.005, v) for v in dims)
        size = max(0.005, float(self.get_parameter("cube_size").value))
        return (size, size, size)

    def _callService(self, cli, srvName, req, label):
        """Worker thread'inde calisir; GUI thread'inde veya spin icinde CAGRILMAZ."""
        if not cli.service_is_ready() and not cli.wait_for_service(timeout_sec=1.5):
            return None, f"{label} bulunamadi ({srvName}). move_group calisiyor mu?"
        fut = cli.call_async(req)
        if not waitFuture(fut, SERVICE_TIMEOUT_S, lambda: self._closing):
            try:
                cli.remove_pending_request(fut)
            except Exception:
                pass
            return None, f"{label} zaman asimi ({SERVICE_TIMEOUT_S:.0f} s)."
        if fut.exception() is not None:
            return None, f"{label} istisna: {fut.exception()!r}"
        res = fut.result()
        if res is None:
            return None, f"{label} bos yanit dondu."
        return res, None

    def _checkJoints(self, joints, ref):
        """Eksik/sonlu/limit kontrolu + continuous sarmalama. (isimler, degerler, hata)."""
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
        """Joint vektorunu /compute_fk'dan gecirir. (pose, hata) dondurur.
        pose = {"position", "orientation", "rpy_deg"} (yuvarlanmamis), TCP ofsetli."""
        base = self.get_parameter("base_frame").value
        ee = self.get_parameter("ee_link").value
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

    def _solveIk(self, pose, seed, avoidCollisions, timeout=None):
        """/compute_ik cagrisi. (cozum dict | None, mesaj, servis_hatasi_mi)."""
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
        r.robot_state.joint_state.position = [float(seed[n]) for n in self.jointNames]
        r.avoid_collisions = bool(avoidCollisions)
        r.ik_link_name = self.get_parameter("ee_link").value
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
        res, err = self._callService(self._ikCli, self._ikName, req, "IK servisi")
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
        """/check_state_validity: (gecerli_mi, temas_ciftleri, hata). Robotu hareket ettirmez."""
        req = GetStateValidity.Request()
        req.group_name = ""
        req.robot_state.joint_state.name = list(self.jointNames)
        req.robot_state.joint_state.position = [float(joints[n]) for n in self.jointNames]
        res, err = self._callService(self._valCli, self._valName, req, "Gecerlilik servisi")
        if err:
            return None, [], err
        pairs = sorted(
            {f"{c.contact_body_1} <-> {c.contact_body_2}" for c in res.contacts}
        )
        return bool(res.valid), pairs, None

    def _verifyIk(self, pose, seed):
        """Kaydedilen pozu /compute_ik ile cozer, FK'sini karsilastirir. (ok, metin)."""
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
        ee = self.get_parameter("ee_link").value
        if ee not in auto:
            auto.append(ee)
        return auto

    def _allowCubeContact(self, links):
        """Kup ile verilen linkler arasindaki carpismayi ACM'de izinli yapar."""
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
        """TCP'nin onune, uca paralel nesne ekler ve temas izni verir. (ok, metin)."""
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
            f"Kup eklendi (boyut {dims[0]:.3f}x{dims[1]:.3f}x{dims[2]:.3f} m, "
            f"temas izinli link sayisi: {len(links)})"
        )

    def computeCartesian(self, startQ, tcp):
        """startQ'dan tcp pozuna dogrusal (Cartesian) yol. (nokta listesi | None, hata)."""
        try:
            pe = self._eePosition(tcp)
        except ValueError as exc:
            return None, str(exc)
        req = GetCartesianPath.Request()
        req.header.frame_id = tcp["frame"]
        req.start_state.joint_state.name = list(self.jointNames)
        req.start_state.joint_state.position = [float(startQ[n]) for n in self.jointNames]
        req.group_name = self.group
        req.link_name = self.get_parameter("ee_link").value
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
            self._cartCli, self._cartName, req, "Cartesian yol servisi"
        )
        if err:
            return None, err
        code = res.error_code.val
        if code != MoveItErrorCodes.SUCCESS:
            return None, f"{MOVEIT_ERROR_NAMES.get(code, '?')} ({code})."
        if res.fraction < 0.999:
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
                q = [
                    wrapNear(v, r) if self.jointTypes.get(n) == "continuous" else v
                    for n, v, r in zip(self.jointNames, q, pts[-1])
                ]
            pts.append(q)
        jump = max(
            (max(abs(a - b) for a, b in zip(x, y)) for x, y in zip(pts, pts[1:])),
            default=0.0,
        )
        if jump > JUMP_LIMIT_RAD:
            return None, f"yolda eklem sicramasi var ({jump:.2f} rad, farkli IK dali)."
        return pts, None

    def _quickIk(self, pose, seeds, timeout):
        """Carpismasiz IK taramasi (tohum listesi). (cozum | None, seed_etiketi, hata)."""
        for label, seed in seeds:
            if self._stopRequested or self._closing:
                return None, None, "Durduruldu."
            cand, msg, svcFail = self._solveIk(pose, seed, False, timeout)
            if svcFail:
                return None, None, msg
            if cand is not None:
                return cand, label, None
        return None, None, None

    def _approachSeeds(self, target, curJoints, fileJoints):
        """Yaklasma IK'si icin deterministik tohum listesi (rastgelelik yok)."""
        seeds = [("hedef cozumu", target), ("mevcut durus", curJoints)]
        if fileJoints is not None:
            seeds.append(("dosyadaki joint'ler", fileJoints))
        seeds.append(("home (tum jointler 0)", {n: 0.0 for n in self.jointNames}))
        for n in self.jointNames:
            for sign in (1.0, -1.0):
                s = dict(target)
                s[n] = self.clamp(n, target[n] + sign * SEED_PERTURB_RAD, log=False)
                seeds.append((f"hedef {n} {sign * SEED_PERTURB_RAD:+.1f} rad", s))
        return seeds

    def _approachDistances(self, back):
        out = [back]
        for d in APPROACH_FALLBACKS:
            if d < back - 1e-9:
                out.append(d)
        return out

    def _validTarget(self, sol, cur, tag, quiet=False):
        """IK cozumunu limit + carpisma acisindan dogrular. (hedef dict | None, hata)."""
        say = self._dbg if quiet else self.postStatus
        names, vals, err = self._checkJoints(sol, cur)
        if err:
            return None, f"IK cozumu gecersiz: {err}"
        target = dict(zip(names, vals))
        say(f"{tag}: carpisma kontrolu...")
        valid, pairs, err = self.checkValidity(target)
        if err:
            return None, err
        if not valid:
            hint = (
                " (kup ile temas eden link grasp_links parametresine eklenebilir)"
                if any(CUBE_ID in pr for pr in pairs)
                else ""
            )
            return None, f"CARPISMA VAR: {fmtPairs(pairs)}{hint}."
        say(f"{tag}: carpisma yok.")
        return target, None

    def _graspCandidates(self, tcp, dims, mode):
        """Nesnenin yuzlerinden (ust/yan) ve egimlerinden aday yaklasma acilari uretir.
        Her aday: tool ekseni d (base'de, tool'dan nesneye dogru), yuz merkezinde TCP pozu, on skor."""
        aLocal = axisVector(str(self.get_parameter("tool_axis").value))
        idx = axisIndex(aLocal)
        qT = quatTuple(tcp["orientation"])
        dT = rotateVec(aLocal, qT)
        p = tcp["position"]
        pos0 = (p["x"], p["y"], p["z"])
        half = [x / 2.0 for x in dims]
        center = tuple(pos0[i] + dT[i] * half[idx] for i in range(3))
        units = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))
        vertExt = sum(abs(rotateVec(u, qT)[2]) * dims[i] for i, u in enumerate(units))
        minDim, maxDim = min(dims), max(dims)
        radial = normV((center[0], center[1], 0.0))
        tiltSet = [(0.0, 0.0)] + [(t, a) for t in TILTS_DEG for a in TILT_AZIMUTHS_DEG]
        out = []
        order = 0
        for fvec, fname in FACES_LOCAL:
            fi = axisIndex(fvec)
            nBase = rotateVec(fvec, qT)
            faceC = tuple(center[i] + nBase[i] * half[fi] for i in range(3))
            d0 = tuple(-c for c in nBase)
            for tilt, az in tiltSet:
                dv = d0 if tilt == 0.0 else tiltDir(d0, tilt, az)
                dz = dv[2]
                if dz > BOTTOM_DZ:
                    continue
                kind = "ust" if dz < TOP_DZ else "yan"
                if mode == "top" and kind != "ust":
                    continue
                if mode == "side" and kind != "yan":
                    continue
                qBase = quatNormalize(quatMul(quatAlign(dT, dv), qT))
                ang = math.acos(max(-1.0, min(1.0, dotV(dv, dT))))
                for roll in ROLLS_DEG:
                    if roll == 0.0:
                        q = qBase
                    else:
                        qr = quatFromAxisAngle(dv, math.radians(roll))
                        q = quatNormalize(quatMul(qr, qBase))
                    taught = tilt == 0.0 and roll == 0.0 and ang < 1e-6
                    score = -ang / math.pi - tilt / 45.0 - abs(roll) / 360.0
                    if kind == "ust":
                        score += 2.0 * (-dz)
                        if vertExt * 1.5 < maxDim:
                            score += 0.5
                    else:
                        dxy = normV((dv[0], dv[1], 0.0))
                        score += 0.6 * max(0.0, dotV(dxy, radial))
                        if vertExt > 1.5 * minDim:
                            score += 1.0
                    if dz > 0.0:
                        score -= 0.5
                    if taught:
                        score += 3.0
                    label = (
                        f"{kind} yuz={fname} egim={tilt:.0f}/{az:.0f} roll={roll:+.0f}"
                    )
                    out.append(
                        {
                            "label": label,
                            "kind": kind,
                            "d": dv,
                            "tilt": tilt,
                            "taught": taught,
                            "score": score,
                            "order": order,
                            "tcp": {
                                "frame": tcp["frame"],
                                "position": {
                                    "x": faceC[0],
                                    "y": faceC[1],
                                    "z": faceC[2],
                                },
                                "orientation": quatDict(q),
                            },
                        }
                    )
                    order += 1
        out.sort(key=lambda c: (-c["score"], c["order"]))
        return out

    def _postScore(self, target, curJoints):
        """Cozulen adaylar icin eklem uzayi puani: mevcut duruse yakinlik, tekillik ve limit uzakligi."""
        score = -0.5 * max(abs(target[n] - curJoints[n]) for n in self.jointNames) / math.pi
        for n, v in target.items():
            if n.startswith(SINGULAR_PREFIXES) and abs(v) < SINGULAR_SOFT_RAD:
                score -= 0.4
            if self.jointTypes.get(n) != "continuous":
                lo, hi = self.limits[n]
                if min(v - lo, hi - v) < LIMIT_SOFT_RAD:
                    score -= 0.3
        return score

    def _evalCandidate(
        self, cand, seeds, cur, curJoints, fileJoints, distances,
        ikTimeout, preTimeout, tag, verbose,
    ):
        """Bir aday acinin hedef IK'si + kademeli yaklasma + Cartesian yolunu dener. (sonuc, hata)."""
        log = self.postStatus if verbose else self._dbg
        tcpC = cand["tcp"]
        res = {
            "cand": cand,
            "target": None,
            "pre": None,
            "pts": None,
            "back": None,
            "why": "",
            "score": cand["score"],
        }
        sol, label, err = self._quickIk(tcpC, seeds, ikTimeout)
        if err:
            return None, err
        if sol is None:
            res["why"] = "hedef IK COZUMU YOK"
            return res, None
        target, terr = self._validTarget(sol, cur, tag, quiet=not verbose)
        if terr:
            res["why"] = f"hedef cozumu gecersiz: {terr}"
            return res, None
        res["target"] = target
        log(f"{tag}: hedef IK COZUMU BULUNDU (seed={label}).")
        dv = cand["d"]
        p = tcpC["position"]
        for k, dist in enumerate(distances, 1):
            pre = {
                "frame": tcpC["frame"],
                "position": {
                    key: p[key] - dv[i] * dist for i, key in enumerate(("x", "y", "z"))
                },
                "orientation": tcpC["orientation"],
            }
            log(
                f"{tag}: tool ekseni (base'de) = ({dv[0]:+.3f}, {dv[1]:+.3f}, "
                f"{dv[2]:+.3f}), geri cekilme {dist * 100:g} cm"
            )
            log(f"{tag}: yaklasma denemesi {k}/{len(distances)} ({dist * 100:g} cm) icin IK...")
            if verbose:
                seedsPre = self._approachSeeds(target, curJoints, fileJoints)
            else:
                seedsPre = [("hedef cozumu", target), ("mevcut durus", curJoints)]
            solPre, lbl, err = self._quickIk(pre, seedsPre, preTimeout)
            if err:
                return None, err
            if solPre is None:
                res["why"] = f"{dist * 100:g} cm yaklasma IK COZUMU YOK"
                log(f"{tag}: {res['why']}.")
                continue
            preT, terr = self._validTarget(
                solPre, cur, f"{tag} ({dist * 100:g} cm)", quiet=not verbose
            )
            if terr:
                res["why"] = f"{dist * 100:g} cm yaklasma noktasi: {terr}"
                log(f"{tag}: {res['why']}")
                continue
            pts, cerr = self.computeCartesian(preT, tcpC)
            if cerr:
                res["why"] = f"{dist * 100:g} cm Cartesian yol: {cerr}"
                log(f"{tag}: {res['why']}")
                continue
            res["pre"], res["pts"], res["back"] = preT, pts, dist
            res["why"] = ""
            return res, None
        return res, None

    def _backupExisting(self, path, newIsLegacy):
        """Eski/bozuk dosyayi (veya yeni dosyanin uzerine eski format yazilirken) yedekler."""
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
        """(ok, warn, mesaj, tcp_pose|None). Worker thread'inde calisir."""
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

        base = self.get_parameter("base_frame").value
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
        """Dosyadan hedef TCP pozu. (tcp, dosya_jointleri|None, not, hata). Robot hareket etmez."""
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
                tcp = parseTcpPose(data)
            except (KeyError, TypeError, ValueError, AttributeError) as exc:
                return None, None, None, f"UYARI: dosyadaki tcp_pose bozuk: {exc!r}"
            return tcp, fileJoints, "Koordinatlar dosyadan okundu (robot hareket etmedi)", None
        if fileJoints is None:
            return None, None, None, (
                "UYARI: eski format dosyada joint verisi yok veya joint isimleri "
                "uyusmuyor; koordinat turetilemedi."
            )
        pose, err = self.computeFk(fileJoints, self.positions())
        if err:
            return None, None, None, f"Eski format dosya: FK ile koordinat turetilemedi: {err}"
        tcp = {"frame": self.get_parameter("base_frame").value, **pose}
        return tcp, fileJoints, (
            "Eski format, FK ile koordinat turetildi (dosya degistirilmedi; "
            "ilk kayitta yeni semaya yukseltilir)"
        ), None

    def showCoords(self):
        """Dosyadan koordinat okur; robotu hareket ettirmez. (ok, warn, mesaj, tcp|None)."""
        tcp, _joints, note, err = self._readTarget()
        if err:
            return False, True, err, None
        return True, False, f"{note}: {fmtXyz(tcp)}", tcp

    def gotoCoords(self):
        """Dosyadaki koordinata uygun ust/yan yaklasma acisiyla gider. (ok, warn, mesaj, tcp|None)."""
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
            dims = self._objectDims()
        except ValueError as exc:
            return gotoFail(str(exc))
        back = float(self.get_parameter("approach_len").value)
        duration = float(self.get_parameter("approach_duration_s").value)
        if back <= 0.0 or duration <= 0.0:
            return gotoFail("approach_len ve approach_duration_s pozitif olmali.")
        mode = str(self.get_parameter("grasp_mode").value).strip().lower()
        if mode not in GRASP_MODES:
            return gotoFail(f"gecersiz grasp_mode '{mode}' {GRASP_MODES}.")
        searchOn = bool(self.get_parameter("approach_search").value)
        searchMax = max(1, int(self.get_parameter("approach_search_max").value))
        searchTimeout = float(self.get_parameter("approach_search_timeout").value)
        collect = max(1, int(self.get_parameter("approach_collect").value))
        distances = self._approachDistances(back)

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

        seeds = [("mevcut durus", curJoints)]
        if fileJoints is not None:
            seeds.append(("dosyadaki joint'ler", fileJoints))
        seeds.append(("home (tum jointler 0)", {nm: 0.0 for nm in self.jointNames}))

        cands = self._graspCandidates(tcp, dims, mode)
        if not searchOn:
            cands = [c for c in cands if c["taught"]] or cands[:1]
        cands = cands[:searchMax]
        if not cands:
            return gotoFail(f"grasp_mode='{mode}' icin aday yaklasma acisi uretilemedi.")
        nTop = sum(1 for c in cands if c["kind"] == "ust")
        step(
            f"Git 4/{n}: {len(cands)} aday yaklasma acisi uretildi "
            f"(ust={nTop}, yan={len(cands) - nTop}, mod={mode}, "
            f"nesne={dims[0]:.3f}x{dims[1]:.3f}x{dims[2]:.3f} m)."
        )
        if not cands[0]["taught"]:
            step(f"Git 4/{n}: ogretilen aci aday listesinde yok (grasp_mode veya arama kapali).")

        tag = f"Git 5/{n}"
        goodList = []
        directs = []
        lastTarget = None
        for ci, cand in enumerate(cands, 1):
            if self._stopRequested or self._closing:
                return gotoFail("Durduruldu.")
            isFirst = cand["taught"]
            if not isFirst and ci % 10 == 0:
                step(f"{tag}: aday {ci}/{len(cands)} deneniyor (tam cozulen: {len(goodList)})...")
            seedsT = list(seeds)
            if lastTarget is not None:
                seedsT.append(("onceki cozum", lastTarget))
            res, err = self._evalCandidate(
                cand,
                seedsT,
                cur,
                curJoints,
                fileJoints,
                distances,
                None if isFirst else searchTimeout,
                searchTimeout,
                f"{tag} aday {ci}",
                isFirst,
            )
            if err:
                return gotoFail(err)
            if res["target"] is None:
                if isFirst:
                    step(f"{tag}: ogretilen aci [{cand['label']}]: {res['why']}.")
                continue
            lastTarget = res["target"]
            res["score"] = cand["score"] + self._postScore(res["target"], curJoints)
            if res["pre"] is not None:
                goodList.append(res)
                step(
                    f"{tag}: aday {ci}/{len(cands)} [{cand['label']}] COZULDU: "
                    f"{res['back'] * 100:g} cm yaklasma + Cartesian yol (skor {res['score']:.2f})."
                )
                if len(goodList) >= collect:
                    break
            else:
                directs.append(res)
                if isFirst:
                    step(
                        f"{tag}: ogretilen aci: hedef cozuldu ama yaklasma yok ({res['why']})."
                    )

        if goodList:
            best = max(goodList, key=lambda r: r["score"])
        elif directs:
            best = max(directs, key=lambda r: r["score"])
        else:
            p = tcp["position"]
            rad = math.hypot(p["x"], p["y"])
            return gotoFail(
                f"IK COZUMU YOK: {len(cands)} aday aciyla hedefe ulasilamiyor "
                f"(yaricap {rad * 100:.1f} cm, z {p['z'] * 100:.1f} cm; hedef kolun erisim alani disinda olabilir)."
            )

        candS = best["cand"]
        tcpS = candS["tcp"]
        targetS = best["target"]
        preS = best["pre"]
        backS = best["back"]
        dS = candS["d"]
        labelS = candS["label"]
        if preS is not None:
            step(
                f"Git 6/{n}: secilen aci: {labelS}; tool ekseni (base'de) = "
                f"({dS[0]:+.3f}, {dS[1]:+.3f}, {dS[2]:+.3f}), geri cekilme {backS * 100:g} cm."
            )
        else:
            step(
                f"Git 6/{n}: HICBIR aday yaklasma + Cartesian yol cozmedi; en iyi hedef acisi: "
                f"{labelS}; tool ekseni (base'de) = ({dS[0]:+.3f}, {dS[1]:+.3f}, {dS[2]:+.3f}). "
                "Hedefe DOGRUDAN gidilecek (Cartesian inis yok)."
            )

        pose2, err = self.computeFk(targetS, cur)
        if err:
            return gotoFail(f"FK dogrulamasi yapilamadi: {err}")
        dev = posDist(tcpS, pose2)
        tol = float(self.get_parameter("ik_pos_tolerance").value)
        qa, qb = tcpS["orientation"], pose2["orientation"]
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

        pts = best["pts"]
        if preS is not None:
            step(f"Git 8/{n}: Cartesian yol hazir ({len(pts)} nokta, carpisma kontrollu).")
        else:
            step(f"Git 8/{n}: yaklasma noktasi yok; Cartesian yol atlandi.")

        if preS is None:
            step(f"Git 9/{n}: hedefe DOGRUDAN gidiliyor (yaklasmasiz plan)...")
            try:
                goal = self._buildGoal(targetS)
            except ValueError as exc:
                return gotoFail(str(exc))
            if not self._runMoveGroup(goal, "Dogrudan hedef"):
                return False, True, (
                    "Hedefe dogrudan gidilemedi (plan/yurutme basarisiz). "
                    "Ayrintilar gunlukte."
                ), None
            return True, True, (
                "Koordinata git: yaklasma COZULEMEDI, hedefe DOGRUDAN gidildi "
                f"({labelS}, Cartesian inis yok): {fmtXyz(tcpS)}"
            ), tcp

        step(f"Git 9/{n}: yaklasma noktasina gidiliyor (carpismasiz plan)...")
        try:
            goal = self._buildGoal(preS)
        except ValueError as exc:
            return gotoFail(str(exc))
        if not self._runMoveGroup(goal, "Yaklasma"):
            return False, True, (
                "Yaklasma noktasina gidilemedi (plan/yurutme basarisiz); "
                "kupe inilmedi. Ayrintilar gunlukte."
            ), None
        if self._stopRequested:
            return False, True, "Durduruldu; kupe inilmedi.", None
        step(f"Git 9/{n}: Cartesian yolla hedef koordinata iniliyor...")
        if not self._runExecute(pts, duration, "Cartesian inis"):
            return False, True, (
                "Yaklasma noktasina gidildi ama Cartesian inis tamamlanamadi. "
                "Ayrintilar gunlukte."
            ), None
        return True, False, (
            f"Koordinata git: {labelS}, {backS * 100:g} cm yaklasmadan hedefe "
            f"Cartesian yolla inildi, hedefte bekliyor: {fmtXyz(tcpS)}"
        ), tcp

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
source ~/myc280_ws/install/setup.bash
ros2 launch myc280_moveit_config demo.launch.py


cd ~/myc280_ws
source /opt/ros/humble/setup.bash
source ~/myc280_ws/install/setup.bash
ros2 run myc280_sim tcp_approach_gui --ros-args \
  -p base_frame:=joint1 \
  -p ee_link:=tool \
  -p grasp_mode:=auto \
  -p approach_len:=0.08 \
  -p save_mode:=both


"""