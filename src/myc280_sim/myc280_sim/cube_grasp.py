import json
import math
import random
import shlex
import subprocess
import threading
import time
from collections import Counter
from concurrent.futures import ThreadPoolExecutor
from typing import Dict, List, Optional, Sequence, Tuple

import rclpy
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import PointStamped, Pose, PoseStamped
from moveit_msgs.msg import CollisionObject, ObjectColor, PlanningScene, RobotState
from moveit_msgs.srv import (
    ApplyPlanningScene,
    GetCartesianPath,
    GetPositionFK,
    GetPositionIK,
    GetStateValidity,
)
from rclpy.duration import Duration as RclpyDuration
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import ColorRGBA
from tf2_ros import Buffer, TransformException, TransformListener

JOINTS = [
    'joint2_to_joint1',
    'joint3_to_joint2',
    'joint4_to_joint3',
    'joint5_to_joint4',
    'joint6_to_joint5',
    'joint6output_to_joint6',
]
WHEELS = [
    'front_left_wheel',
    'front_right_wheel',
    'rear_left_wheel',
    'rear_right_wheel',
]
J2_INDEX = 1
J4_INDEX = 3
J6_INDEX = 5
J6_FIXED_DEG = -45.0
J6_FIXED_RAD = math.radians(J6_FIXED_DEG)
HOME_Q = [0.0, 0.0, 0.0, 0.0, 0.0, J6_FIXED_RAD]
CONTINUOUS_JOINTS = {'joint6output_to_joint6'}
CUBE_ID = 'workspace_cube_3cm'
JOINT_REFRESH_INTERVAL_S = 5.0


def wrapNear(value: float, reference: float) -> float:
    delta = (float(value) - float(reference) + math.pi) % (2.0 * math.pi) - math.pi
    return float(reference) + delta


def alignToReference(
    q: Sequence[float], reference: Sequence[float]
) -> List[float]:
    return [
        wrapNear(val, ref_val) if name in CONTINUOUS_JOINTS else float(val)
        for name, val, ref_val in zip(JOINTS, q, reference)
    ]


def applyJointOffsets(
    q: Sequence[float],
    j2_offset_rad: float,
    j2_sag_gain: float = 0.0,
    j4_offset_rad: float = 0.0,
) -> List[float]:
    out = [float(v) for v in q]
    if len(out) > J2_INDEX:
        sag_component = max(0.0, -out[J2_INDEX]) * float(j2_sag_gain)
        out[J2_INDEX] += float(j2_offset_rad) + sag_component
    if len(out) > J4_INDEX:
        out[J4_INDEX] += float(j4_offset_rad)
    if len(out) > J6_INDEX:
        out[J6_INDEX] = J6_FIXED_RAD
    return out


def stripJointOffsets(q_real: Sequence[float]) -> List[float]:
    out = [float(v) for v in q_real]
    if len(out) > J6_INDEX:
        out[J6_INDEX] = J6_FIXED_RAD
    return out


def lerpPath(
    start: Sequence[float], end: Sequence[float], steps: int = 12
) -> List[List[float]]:
    n = max(1, int(steps))
    return [
        [a + (i / n) * (b - a) for a, b in zip(start, end)]
        for i in range(0, n + 1)
    ]


def subsample(path: Sequence[Sequence[float]], n: int) -> List[List[float]]:
    m = len(path)
    if m <= n or n < 2:
        return [list(p) for p in path]
    idx = sorted({round(i * (m - 1) / (n - 1)) for i in range(n)})
    return [list(path[i]) for i in idx]


def multiplyQuat(
    q1: Sequence[float], q2: Sequence[float]
) -> Tuple[float, float, float, float]:
    x1, y1, z1, w1 = q1
    x2, y2, z2, w2 = q2
    return (
        w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
        w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
        w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
        w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
    )


def quatAxisY(deg: float) -> Tuple[float, float, float, float]:
    half = math.radians(deg) * 0.5
    return (0.0, math.sin(half), 0.0, math.cos(half))


def quatAxisZ(deg: float) -> Tuple[float, float, float, float]:
    half = math.radians(deg) * 0.5
    return (0.0, 0.0, math.sin(half), math.cos(half))


def rotateAroundZ(
    xyz: Sequence[float], deg: float
) -> Tuple[float, float, float]:
    rad = math.radians(deg)
    c = math.cos(rad)
    s = math.sin(rad)
    x, y, z = float(xyz[0]), float(xyz[1]), float(xyz[2])
    return (c * x - s * y, s * x + c * y, z)


def det3(m: Sequence[Sequence[float]]) -> float:
    return (
        m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
        - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
        + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0])
    )


def matToQuat(m: Sequence[Sequence[float]]) -> Tuple[float, float, float, float]:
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


def makeCandidates() -> List[Tuple[float, float, float, float]]:
    base: List[Tuple[float, float, float, float]] = []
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

    candidates: List[Tuple[float, float, float, float]] = []
    for tilt in (0.0, 30.0, -30.0):
        q_tilt = quatAxisY(tilt)
        for q_base in base:
            candidates.append(multiplyQuat(q_tilt, q_base))
    return candidates


def cross(
    u: Sequence[float], v: Sequence[float]
) -> Tuple[float, float, float]:
    return (
        u[1] * v[2] - u[2] * v[1],
        u[2] * v[0] - u[0] * v[2],
        u[0] * v[1] - u[1] * v[0],
    )


def dot(u: Sequence[float], v: Sequence[float]) -> float:
    return u[0] * v[0] + u[1] * v[1] + u[2] * v[2]


def normalize(v: Sequence[float]) -> Tuple[float, float, float]:
    n = math.sqrt(dot(v, v))
    if n < 1e-12:
        return (0.0, 0.0, 1.0)
    return (v[0] / n, v[1] / n, v[2] / n)


def rotateVecByQuat(
    vec: Sequence[float], quat: Sequence[float]
) -> Tuple[float, float, float]:
    vx, vy, vz = float(vec[0]), float(vec[1]), float(vec[2])
    qx, qy, qz, qw = quat
    norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if norm > 0.0:
        qx, qy, qz, qw = qx / norm, qy / norm, qz / norm, qw / norm
    u = (qx, qy, qz)
    v = (vx, vy, vz)
    uv = cross(u, v)
    uuv = cross(u, uv)
    return (
        vx + 2.0 * (qw * uv[0] + uuv[0]),
        vy + 2.0 * (qw * uv[1] + uuv[1]),
        vz + 2.0 * (qw * uv[2] + uuv[2]),
    )


def axisVector(axis_str: str) -> Tuple[float, float, float]:
    key = axis_str.strip().lower()
    mapping = {
        '+x': (1.0, 0.0, 0.0),
        '-x': (-1.0, 0.0, 0.0),
        '+y': (0.0, 1.0, 0.0),
        '-y': (0.0, -1.0, 0.0),
        '+z': (0.0, 0.0, 1.0),
        '-z': (0.0, 0.0, -1.0),
    }
    if key not in mapping:
        raise ValueError(f'Geçersiz eksen tanımı: {axis_str}')
    return mapping[key]


def buildToolQuat(
    tool_axis: str, direction: Sequence[float], roll_deg: float
) -> Tuple[float, float, float, float]:
    a = axisVector(tool_axis)
    b = (1.0, 0.0, 0.0)
    for cand in ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0)):
        if abs(dot(cand, a)) < 0.5:
            b = cand
            break
    c = cross(a, b)

    d = normalize(direction)
    up = (0.0, 0.0, 1.0) if abs(d[2]) < 0.99 else (1.0, 0.0, 0.0)
    u = normalize(cross(d, up))
    v = cross(d, u)
    r = math.radians(roll_deg)
    wb = tuple(math.cos(r) * u[i] + math.sin(r) * v[i] for i in range(3))
    wc = cross(d, wb)

    rot = [
        [d[i] * a[j] + wb[i] * b[j] + wc[i] * c[j] for j in range(3)]
        for i in range(3)
    ]
    return matToQuat(rot)


class CubeGraspDescendNode(Node):
    def __init__(self) -> None:
        super().__init__('cube_grasp_descend')
        param_defs = [
            ('group', 'arm_group'),
            ('ee_link', 'joint6_flange'),
            ('spawn_frame', 'base_footprint'),
            ('plan_frame', 'joint1'),
            ('nesne_algi_topic', '/kavrama/nesne_algi'),
            ('nesne_robotta_topic', '/kavrama/nesne_robotta'),
            ('algi_timeout_s', 15.0),
            ('random', False),
            ('cycles', 0),
            ('manual_coords', False),
            ('cube_x', 0.16),
            ('cube_y', 0.0),
            ('cube_z', 0.05),
            ('ground_z_in_base_link', 0.10),
            ('cube_frame', 'base_link'),
            ('cube_size', 0.03),
            ('gripper_len', 0.095),
            ('grasp_descend', 0.02),
            ('r_min', 0.10),
            ('r_max', 0.20),
            ('z_min', 0.0),
            ('z_max', 0.25),
            ('ik_timeout', 0.30),
            ('spawn_max_attempts', 40),
            ('check_points', 0),
            ('hold_time', 1.5),
            ('pause_time', 1.5),
            ('move_duration', 5.0),
            ('approach_len', 0.02),
            ('tool_axis', '+z'),
            ('strict_vertical', True),
            ('verify_vertical', True),
            ('tilt_tolerance_deg', 5.0),
            ('relax_tilt', False),
            ('max_tilt_deg', 25.0),
            ('tilt_step_deg', 5.0),
            ('diagnose', True),
            ('log_ik_target', True),
            ('ignore_collision_links', ['laser_link', 'base_link', 'base_footprint']),
            ('log_link', 'laser_link'),
            ('arm_base_x', -0.01),
            ('keepout_center_deg', 6.0),
            ('keepout_half_deg', 40.0),
            ('allow_cube_contact_on_grasp', True),
            ('publish_joint_states', True),
            ('debug', False),
            ('use_ui', True),
            ('ssh_host', '192.168.0.200'),
            ('ssh_user', 'agilex'),
            ('ssh_port', 22),
            ('ssh_key', ''),
            ('remote_dir', '/tmp'),
            ('remote_format', 'json'),
            ('remote_cmd', 'python3 /tmp/run_joints.py {file} --speed 12; rm -f {file}'),
            ('remote_timeout', 180.0),
            ('send_descend_points', 6),
            ('send_return', False),
            ('joint_limits_deg', [168.0, 135.0, 150.0, 145.0, 165.0, 180.0]),
            ('limit_margin_deg', 2.0),
            ('j2_offset_deg', 10.0),
            ('j2_sag_gain', 0.0),
            ('j4_offset_deg', 3.0),
            ('robot_port', '/dev/ttyACM0'),
            ('robot_baud', 115200),
            ('gripper_close_angle', 0),
            ('gripper_open_angle', 100),
            ('gripper_speed', 50),
            ('grasp_close_delay_s', 2.0),
        ]
        for name, default_val in param_defs:
            self.declare_parameter(name, default_val)

        self.group: str = str(self.get_parameter('group').value)
        self.ee_link: str = str(self.get_parameter('ee_link').value)
        self.spawn_frame: str = 'base_footprint'
        self.plan_frame: str = str(self.get_parameter('plan_frame').value)
        self.nesne_algi_topic: str = str(self.get_parameter('nesne_algi_topic').value)
        self.nesne_robotta_topic: str = str(self.get_parameter('nesne_robotta_topic').value)
        self.algi_timeout_s: float = max(0.5, float(self.get_parameter('algi_timeout_s').value))
        self.random_mode: bool = bool(self.get_parameter('random').value)
        self.cycles: int = int(self.get_parameter('cycles').value)
        self.ground_z_in_base_link: float = float(
            self.get_parameter('ground_z_in_base_link').value
        )
        raw_cube_z = float(self.get_parameter('cube_z').value)
        self.fixed_cube: Tuple[float, float, float] = (
            float(self.get_parameter('cube_x').value),
            float(self.get_parameter('cube_y').value),
            raw_cube_z,
        )
        self.manual_coords: bool = bool(self.get_parameter('manual_coords').value)
        if not self.manual_coords:
            p_x = self.get_parameter('cube_x').get_parameter_value().type
            p_y = self.get_parameter('cube_y').get_parameter_value().type
            p_z = self.get_parameter('cube_z').get_parameter_value().type
            if any(t != 0 for t in (p_x, p_y, p_z)):
                self.manual_coords = True
        self.cube_size: float = max(0.005, float(self.get_parameter('cube_size').value))
        self.gripper_len: float = max(0.0, float(self.get_parameter('gripper_len').value))
        self.grasp_descend: float = max(
            0.0, float(self.get_parameter('grasp_descend').value)
        )
        self.r_min: float = float(self.get_parameter('r_min').value)
        self.r_max: float = float(self.get_parameter('r_max').value)
        self.z_min: float = float(self.get_parameter('z_min').value)
        self.z_max: float = float(self.get_parameter('z_max').value)
        self.ik_timeout: float = float(self.get_parameter('ik_timeout').value)
        self.spawn_max_attempts: int = max(
            1, int(self.get_parameter('spawn_max_attempts').value)
        )
        self.check_points: int = max(0, int(self.get_parameter('check_points').value))
        self.hold_time: float = float(self.get_parameter('hold_time').value)
        self.pause_time: float = float(self.get_parameter('pause_time').value)
        self.move_duration: float = max(
            0.05, float(self.get_parameter('move_duration').value)
        )
        self.approach_len: float = max(0.01, float(self.get_parameter('approach_len').value))
        self.tool_axis: str = str(self.get_parameter('tool_axis').value)
        self.strict_vertical: bool = bool(self.get_parameter('strict_vertical').value)
        self.verify_vertical: bool = bool(
            self.get_parameter('verify_vertical').value
        )
        self.tilt_tolerance_deg: float = float(
            self.get_parameter('tilt_tolerance_deg').value
        )
        self.relax_tilt: bool = bool(self.get_parameter('relax_tilt').value)
        self.max_tilt_deg: float = float(self.get_parameter('max_tilt_deg').value)
        self.tilt_step_deg: float = max(2.0, float(self.get_parameter('tilt_step_deg').value))
        self.diagnose: bool = bool(self.get_parameter('diagnose').value)
        self.log_ik_target: bool = bool(self.get_parameter('log_ik_target').value)
        self.ignore_links = {
            str(s) for s in self.get_parameter('ignore_collision_links').value if str(s)
        }
        self.log_link: str = str(self.get_parameter('log_link').value)
        self.arm_base_x: float = float(self.get_parameter('arm_base_x').value)
        self.keepout_center_deg: float = float(
            self.get_parameter('keepout_center_deg').value
        )
        self.keepout_half_deg: float = float(
            self.get_parameter('keepout_half_deg').value
        )
        self.allow_cube_contact_on_grasp: bool = bool(
            self.get_parameter('allow_cube_contact_on_grasp').value
        )
        self.publish_joint_states: bool = bool(
            self.get_parameter('publish_joint_states').value
        )
        self.debug: bool = bool(self.get_parameter('debug').value)

        self.use_ui: bool = bool(self.get_parameter('use_ui').value)
        self.ssh_host: str = str(self.get_parameter('ssh_host').value).strip()
        self.ssh_user: str = str(self.get_parameter('ssh_user').value).strip()
        self.ssh_port: int = int(self.get_parameter('ssh_port').value)
        self.ssh_key: str = str(self.get_parameter('ssh_key').value).strip()
        self.remote_dir: str = str(self.get_parameter('remote_dir').value).strip() or '/tmp'
        self.remote_format: str = str(self.get_parameter('remote_format').value).strip().lower()
        if self.remote_format not in ('json', 'py'):
            self.remote_format = 'json'
        self.remote_cmd: str = str(self.get_parameter('remote_cmd').value).strip()
        self.remote_timeout: float = float(self.get_parameter('remote_timeout').value)
        self.send_descend_points: int = max(
            2, int(self.get_parameter('send_descend_points').value)
        )
        self.send_return: bool = bool(self.get_parameter('send_return').value)
        self.joint_limits_deg: List[float] = [
            float(v) for v in self.get_parameter('joint_limits_deg').value
        ]
        self.limit_margin_deg: float = float(self.get_parameter('limit_margin_deg').value)
        self.j2_offset_deg: float = float(self.get_parameter('j2_offset_deg').value)
        self.j2_offset_rad: float = math.radians(self.j2_offset_deg)
        self.j2_sag_gain: float = max(0.0, min(0.5, float(self.get_parameter('j2_sag_gain').value)))
        self.j4_offset_deg: float = float(self.get_parameter('j4_offset_deg').value)
        self.j4_offset_rad: float = math.radians(self.j4_offset_deg)
        self.robot_port: str = str(self.get_parameter('robot_port').value).strip() or '/dev/ttyACM0'
        self.robot_baud: int = int(self.get_parameter('robot_baud').value)
        self.gripper_close_angle: int = int(self.get_parameter('gripper_close_angle').value)
        self.gripper_open_angle: int = int(self.get_parameter('gripper_open_angle').value)
        self.gripper_speed: int = int(self.get_parameter('gripper_speed').value)
        self.grasp_close_delay_s: float = max(
            0.0, float(self.get_parameter('grasp_close_delay_s').value)
        )

        axisVector(self.tool_axis)

        self.current: Dict[str, float] = {j: val for j, val in zip(JOINTS, HOME_Q)}
        self.successful_solutions: List[List[float]] = []
        self.candidates = makeCandidates()
        self.state_synced: bool = False
        self.diag_done: bool = False
        self.ik_target_logged: bool = False
        self.ik_errors: Counter = Counter()
        self.stats: Counter = Counter()
        self.first_collision: Optional[Tuple[str, List[str]]] = None
        self.sent_count: int = 0
        self.last_cube_base_xyz: Optional[Tuple[float, float, float]] = None
        self.last_cube_joint1_xyz: Optional[Tuple[float, float, float]] = None
        self.last_grasp_xyz: Optional[Tuple[float, float, float]] = None
        self.last_grasp_quat: Optional[Tuple[float, float, float, float]] = None
        self.last_q_grasp: Optional[List[float]] = None
        self.saved_j2_captures: List[Dict[str, object]] = []
        self.gripper_is_closed: bool = False

        self._algi_lock = threading.Lock()
        self._algi_event = threading.Event()
        self._pending_algi_xyz: Optional[Tuple[float, float, float]] = None
        self._pending_algi_source: str = ''

        self.tk = None
        self.root = None
        self.ui_closed: bool = False
        self.decision: Optional[str] = None
        self.last_joints_refresh: float = 0.0
        self.pending_ui_logs: List[Tuple[str, str]] = []
        self._slider_job: Optional[str] = None
        self.ssh_executor = ThreadPoolExecutor(max_workers=1)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.create_subscription(
            PointStamped, self.nesne_algi_topic, self._onNesneAlgi, 10
        )
        self.create_subscription(
            PointStamped, self.nesne_robotta_topic, self._onNesneRobotta, 10
        )

        self.js_pub = None
        self.js_timer = None
        self.js_sub = None
        if self.publish_joint_states:
            self.js_pub = self.create_publisher(JointState, '/joint_states', 10)
            self.js_timer = self.create_timer(1.0 / 30.0, self.publishJointStates)
        else:
            self.js_sub = self.create_subscription(
                JointState, '/joint_states', self._onJointStates, 10
            )

        self.ik_cli = self.create_client(GetPositionIK, '/compute_ik')
        self.fk_cli = self.create_client(GetPositionFK, '/compute_fk')
        self.cart_cli = self.create_client(
            GetCartesianPath, '/compute_cartesian_path'
        )
        self.scene_cli = self.create_client(
            ApplyPlanningScene, '/apply_planning_scene'
        )
        self.valid_cli = self.create_client(
            GetStateValidity, '/check_state_validity'
        )

        if self.use_ui:
            self.buildUi()

    def _transformPointStampedToBaseFootprint(
        self, msg: PointStamped, default_frame: str
    ) -> Optional[Tuple[float, float, float]]:
        src_frame = (msg.header.frame_id or '').strip() or default_frame
        pt = (float(msg.point.x), float(msg.point.y), float(msg.point.z))
        if src_frame == 'base_footprint':
            return pt
        try:
            if msg.header.stamp.sec == 0 and msg.header.stamp.nanosec == 0:
                tf_stamped = self.tf_buffer.lookup_transform(
                    'base_footprint',
                    src_frame,
                    Time(),
                    timeout=RclpyDuration(seconds=0.5),
                )
            else:
                try:
                    tf_stamped = self.tf_buffer.lookup_transform(
                        'base_footprint',
                        src_frame,
                        Time.from_msg(msg.header.stamp),
                        timeout=RclpyDuration(seconds=0.2),
                    )
                except TransformException:
                    tf_stamped = self.tf_buffer.lookup_transform(
                        'base_footprint',
                        src_frame,
                        Time(),
                        timeout=RclpyDuration(seconds=0.5),
                    )
        except TransformException as exc:
            self.logWarn(
                f'base_footprint dönüşümü alınamadı ({src_frame} -> base_footprint): {exc}'
            )
            return None

        t = tf_stamped.transform.translation
        r = tf_stamped.transform.rotation
        rot = rotateVecByQuat(pt, (r.x, r.y, r.z, r.w))
        return (
            float(rot[0] + t.x),
            float(rot[1] + t.y),
            float(rot[2] + t.z),
        )

    def _onNesneAlgi(self, msg: PointStamped) -> None:
        xyz = self._transformPointStampedToBaseFootprint(msg, 'camera_color_optical_frame')
        if xyz is None:
            return
        with self._algi_lock:
            self._pending_algi_xyz = xyz
            self._pending_algi_source = self.nesne_algi_topic
            self._algi_event.set()

    def _onNesneRobotta(self, msg: PointStamped) -> None:
        xyz = self._transformPointStampedToBaseFootprint(msg, 'base_footprint')
        if xyz is None:
            return
        with self._algi_lock:
            if self._pending_algi_xyz is None:
                self._pending_algi_xyz = xyz
                self._pending_algi_source = self.nesne_robotta_topic
                self._algi_event.set()

    def waitForNextObjectInBaseFootprint(
        self, timeout_s: float
    ) -> Optional[Tuple[Tuple[float, float, float], str]]:
        deadline = time.monotonic() + timeout_s
        while rclpy.ok() and not self.ui_closed and time.monotonic() < deadline:
            with self._algi_lock:
                if self._pending_algi_xyz is not None:
                    xyz = self._pending_algi_xyz
                    src = self._pending_algi_source
                    self._pending_algi_xyz = None
                    self._pending_algi_source = ''
                    self._algi_event.clear()
                    return xyz, src
            rclpy.spin_once(self, timeout_sec=0.02)
            self.uiPump()
        return None

    def _applyOffsets(self, q: Sequence[float]) -> List[float]:
        return applyJointOffsets(
            q, self.j2_offset_rad, self.j2_sag_gain, self.j4_offset_rad
        )

    def logInfo(self, msg: str) -> None:
        self.get_logger().info(msg)
        self.queueUiLog('INFO', msg)

    def logWarn(self, msg: str) -> None:
        self.get_logger().warn(msg)
        self.queueUiLog('WARN', msg)

    def logError(self, msg: str) -> None:
        self.get_logger().error(msg)
        self.queueUiLog('ERR', msg)

    def queueUiLog(self, level: str, msg: str) -> None:
        stamp = time.strftime('%H:%M:%S')
        self.pending_ui_logs.append((level, f'[{stamp}] [{level}] {msg}'))
        if len(self.pending_ui_logs) > 400:
            self.pending_ui_logs = self.pending_ui_logs[-400:]

    def flushUiLogs(self) -> None:
        if self.root is None or self.ui_closed or not hasattr(self, 'txt_logs'):
            return
        if not self.pending_ui_logs:
            return
        items = list(self.pending_ui_logs)
        self.pending_ui_logs.clear()
        try:
            self.txt_logs.config(state='normal')
            for level, line in items:
                tag = level.lower()
                self.txt_logs.insert('end', line + '\n', tag)
            self.txt_logs.see('end')
            self.txt_logs.config(state='disabled')
        except Exception:
            pass

    def releaseRemoteJ2(self) -> None:
        if not self.ssh_host:
            self.logWarn('ssh_host boş, J2 serbest bırakılamadı.')
            return
        remote_py = (
            f"import json, time; from pymycobot import MyCobot280; "
            f"mc = MyCobot280({self.robot_port!r}, {int(self.robot_baud)}); "
            f"time.sleep(0.5); mc.release_servo(2); time.sleep(0.4); "
            f"print(json.dumps({{'angles': mc.get_angles()}}))"
        )
        cmd = f'python3 -c {shlex.quote(remote_py)}'
        self.setStatus('Robotta Joint2 serbest bırakılıyor...', '#b26a00')
        rc, out, err = self.runSsh(cmd, timeout=20.0)
        if rc != 0:
            self.logError(f'J2 serbest bırakma hatası (rc={rc}): {(err or out).strip()}')
            return
        raw_line = out.strip().splitlines()[-1] if out.strip() else ''
        try:
            data = json.loads(raw_line)
            angles = data.get('angles')
        except Exception:
            angles = None
        if isinstance(angles, list) and len(angles) == 6:
            j_str = '  '.join(f'J{i + 1}: {float(v):7.2f}' for i, v in enumerate(angles))
            self.logWarn(f'J2_SERBEST_BIRAKILDI | {j_str} | J2: {float(angles[1]):7.2f}')
        else:
            self.logWarn(f'J2_SERBEST_BIRAKILDI | ham cikti: {raw_line}')

    def lockRemoteJ2(self) -> None:
        if not self.ssh_host:
            self.logWarn('ssh_host boş, J2 kilitlenemedi.')
            return
        remote_py = (
            f"import json, time; from pymycobot import MyCobot280; "
            f"mc = MyCobot280({self.robot_port!r}, {int(self.robot_baud)}); "
            f"time.sleep(0.5); mc.focus_servo(2); time.sleep(0.4); "
            f"print(json.dumps({{'angles': mc.get_angles()}}))"
        )
        cmd = f'python3 -c {shlex.quote(remote_py)}'
        self.setStatus('Robotta Joint2 kilitleniyor...', '#2e7d32')
        rc, out, err = self.runSsh(cmd, timeout=20.0)
        if rc != 0:
            self.logError(f'J2 kilitleme hatası (rc={rc}): {(err or out).strip()}')
            return
        raw_line = out.strip().splitlines()[-1] if out.strip() else ''
        try:
            data = json.loads(raw_line)
            angles = data.get('angles')
        except Exception:
            angles = None
        if isinstance(angles, list) and len(angles) == 6:
            j_str = '  '.join(f'J{i + 1}: {float(v):7.2f}' for i, v in enumerate(angles))
            self.logInfo(f'J2_KILITLENDI | {j_str} | J2: {float(angles[1]):7.2f}')
        else:
            self.logInfo(f'J2_KILITLENDI | ham cikti: {raw_line}')

    def saveRemoteJ2(self) -> None:
        if not self.ssh_host:
            self.logWarn('ssh_host boş, J2 okunamadı.')
            return
        remote_py = (
            f"import json, time; from pymycobot import MyCobot280; "
            f"mc = MyCobot280({self.robot_port!r}, {int(self.robot_baud)}); "
            f"time.sleep(0.4); print(json.dumps({{'angles': mc.get_angles()}}))"
        )
        cmd = f'python3 -c {shlex.quote(remote_py)}'
        self.setStatus('Robottan Joint2 açısı okunuyor ve kaydediliyor...', '#1565c0')
        rc, out, err = self.runSsh(cmd, timeout=20.0)
        if rc != 0:
            self.logError(f'J2 okuma hatası (rc={rc}): {(err or out).strip()}')
            return
        raw_line = out.strip().splitlines()[-1] if out.strip() else ''
        try:
            data = json.loads(raw_line)
            angles = data.get('angles')
        except Exception:
            angles = None
        if isinstance(angles, list) and len(angles) == 6:
            vals = [round(float(v), 4) for v in angles]
            record = {
                'time': time.strftime('%H:%M:%S'),
                'j2_deg': vals[1],
                'j2_rad': round(math.radians(vals[1]), 6),
                'angles_deg': vals,
            }
            self.saved_j2_captures.append(record)
            j_str = '  '.join(f'J{i + 1}: {v:7.2f}' for i, v in enumerate(vals))
            self.logWarn(
                f'J2_KAYIT #{len(self.saved_j2_captures)} | {j_str} | '
                f'J2_deg: {vals[1]:+7.2f} | J2_rad: {math.radians(vals[1]):+7.4f}'
            )
            self.logWarn(f'J2_KAYIT_JSON: {json.dumps(record)}')
        else:
            self.logError(f'J2 açı okunamadı: {raw_line}')

    def onGripperSliderChange(self, value_str: str) -> None:
        deg = float(value_str)
        if self.root is not None and not self.ui_closed and hasattr(self, 'lbl_gripper_deg'):
            self.lbl_gripper_deg.config(text=f'{deg:+6.1f}°')
        j6_name = JOINTS[J6_INDEX]
        self.current[j6_name] = J6_FIXED_RAD
        self.refreshJointsPanel(force=True)
        if self.root is not None and not self.ui_closed:
            if self._slider_job is not None:
                try:
                    self.root.after_cancel(self._slider_job)
                except Exception:
                    pass
            self._slider_job = self.root.after(
                180, lambda: self._sendFixedGripperRotation()
            )

    def _sendFixedGripperRotation(self) -> None:
        self._slider_job = None
        self.logInfo(f'Gripper dönüş açısı (J6) sabit: {J6_FIXED_DEG:+.1f}° ({J6_FIXED_RAD:+.4f} rad)')
        if not self.ssh_host:
            return
        remote_py = (
            f"import time; from pymycobot import MyCobot280; "
            f"mc = MyCobot280({self.robot_port!r}, {int(self.robot_baud)}); "
            f"time.sleep(0.3); mc.send_angle(6, {J6_FIXED_DEG:.2f}, {int(self.gripper_speed)})"
        )
        cmd = f'python3 -c {shlex.quote(remote_py)}'
        rc, out, err = self.runSsh(cmd, timeout=15.0)
        if rc != 0:
            self.logError(f'Gripper döndürme hatası (rc={rc}): {(err or out).strip()}')

    def _setRemoteGripperAngle(self, angle: int, label: str) -> None:
        if not self.ssh_host:
            self.logWarn(f'ssh_host boş, {label} komutu gönderilmedi.')
            return
        spd = max(60, int(self.gripper_speed))
        val = max(0, min(100, int(angle)))
        remote_py = (
            f"import time; from pymycobot import MyCobot280; "
            f"mc = MyCobot280({self.robot_port!r}, {int(self.robot_baud)}); "
            f"time.sleep(0.25); mc.set_gripper_value({val}, {spd}); "
            f"time.sleep(1.0); mc.set_gripper_value({val}, {spd})"
        )
        cmd = f'python3 -c {shlex.quote(remote_py)}'
        rc, out, err = self.runSsh(cmd, timeout=20.0)
        if rc != 0:
            self.logError(f'{label} hatası (rc={rc}): {(err or out).strip()}')

    def openGripper(self) -> None:
        self.logInfo(f'Gripper açılıyor (içten tutma / açı={self.gripper_close_angle}, hız={self.gripper_speed})...')
        self._setRemoteGripperAngle(self.gripper_close_angle, 'Gripper açma')
        self.gripper_is_closed = False
        self.logInfo('GRIPPER_ACILDI')

    def closeGripper(self, force: bool = False) -> None:
        if self.gripper_is_closed and not force:
            return
        self.logWarn(f'Gripper kapatılıyor (bırakma / açı={self.gripper_open_angle}, hız={self.gripper_speed})...')
        self._setRemoteGripperAngle(self.gripper_open_angle, 'Gripper kapatma')
        self.gripper_is_closed = True
        self.logInfo('GRIPPER_KAPATILDI')

    def buildUi(self) -> None:
        try:
            import tkinter as tk
        except ImportError:
            self.get_logger().warn(
                'tkinter yok: "sudo apt install python3-tk" ile kurun. UI olmadan devam ediliyor.'
            )
            return
        try:
            root = tk.Tk()
        except Exception as exc:
            self.get_logger().warn(f'tkinter penceresi açılamadı ({exc}). UI olmadan devam ediliyor.')
            return

        self.tk = tk
        self.root = root
        root.title('Küp Tutma - Robota Gönderme Onayı')
        root.geometry('1080x800')
        try:
            root.attributes('-topmost', True)
        except Exception:
            pass
        root.protocol('WM_DELETE_WINDOW', self.onUiClose)

        main_pane = tk.Frame(root)
        main_pane.pack(fill='both', expand=True, padx=10, pady=10)

        left = tk.Frame(main_pane)
        left.pack(side='left', fill='both', expand=True, padx=(0, 8))

        right = tk.Frame(main_pane, bd=1, relief='groove', padx=8, pady=6)
        right.pack(side='right', fill='y')

        self.lbl_info = tk.Label(
            left, text='Algı topic bekleniyor...', justify='left', anchor='w', wraplength=680
        )
        self.lbl_info.pack(fill='x', pady=(0, 4))

        self.txt = tk.Text(left, height=11, width=78, font=('Courier', 9), state='disabled')
        self.txt.pack(fill='both', expand=True, pady=4)

        self.lbl_status = tk.Label(
            left, text='', justify='left', anchor='w', wraplength=680, fg='#1a5fb4'
        )
        self.lbl_status.pack(fill='x', pady=2)

        frame = tk.Frame(left)
        frame.pack(fill='x', pady=(4, 4))
        self.btn_send = tk.Button(
            frame, text='Onayla ve Robota Gönder', bg='#2e7d32', fg='white',
            command=lambda: self.setDecision('send'),
        )
        self.btn_send.pack(side='left', expand=True, fill='x', padx=2)
        self.btn_carry = tk.Button(
            frame, text='Taşı', bg='#6a1b9a', fg='white',
            command=lambda: self.setDecision('carry'),
        )
        self.btn_carry.pack(side='left', expand=True, fill='x', padx=2)
        self.btn_replay = tk.Button(
            frame, text="RViz'de Tekrar Oynat", command=lambda: self.setDecision('replay')
        )
        self.btn_replay.pack(side='left', expand=True, fill='x', padx=2)
        self.btn_home = tk.Button(
            frame, text="Home'a Dön (Onaylı)", bg='#1565c0', fg='white',
            command=lambda: self.setDecision('home'),
        )
        self.btn_home.pack(side='left', expand=True, fill='x', padx=2)
        self.btn_skip = tk.Button(
            frame, text='Gönderme / Atla', bg='#b71c1c', fg='white',
            command=lambda: self.setDecision('skip'),
        )
        self.btn_skip.pack(side='left', expand=True, fill='x', padx=2)

        ctrl_frame = tk.Frame(left)
        ctrl_frame.pack(fill='x', pady=(2, 4))
        j2_btn_font = ('TkDefaultFont', 8)
        self.btn_j2_free = tk.Button(
            ctrl_frame, text='J2 Serbest', bg='#ef6c00', fg='white',
            font=j2_btn_font, padx=6, pady=1,
            command=self.releaseRemoteJ2,
        )
        self.btn_j2_free.pack(side='left', padx=(0, 4))
        self.btn_j2_lock = tk.Button(
            ctrl_frame, text='J2 Kilitle', bg='#2e7d32', fg='white',
            font=j2_btn_font, padx=6, pady=1,
            command=self.lockRemoteJ2,
        )
        self.btn_j2_lock.pack(side='left', padx=(0, 4))
        self.btn_j2_save = tk.Button(
            ctrl_frame, text='J2 Kaydet', bg='#4527a0', fg='white',
            font=j2_btn_font, padx=6, pady=1,
            command=self.saveRemoteJ2,
        )
        self.btn_j2_save.pack(side='left', padx=(0, 12))

        self.btn_open_gripper = tk.Button(
            ctrl_frame, text='Gripper Aç', bg='#2e7d32', fg='white',
            font=j2_btn_font, padx=8, pady=1,
            command=self.openGripper,
        )
        self.btn_open_gripper.pack(side='left', padx=(0, 4))

        self.btn_close_gripper = tk.Button(
            ctrl_frame, text='Gripper Kapat', bg='#c62828', fg='white',
            font=j2_btn_font, padx=8, pady=1,
            command=self.closeGripper,
        )
        self.btn_close_gripper.pack(side='left')

        gripper_rot_frame = tk.Frame(left)
        gripper_rot_frame.pack(fill='x', pady=(0, 4))
        tk.Label(
            gripper_rot_frame,
            text='Gripper Döndür (J6):',
            font=('TkDefaultFont', 8, 'bold'),
        ).pack(side='left', padx=(0, 6))
        self.scale_gripper = tk.Scale(
            gripper_rot_frame,
            from_=-180.0,
            to=180.0,
            resolution=1.0,
            orient='horizontal',
            showvalue=False,
            command=self.onGripperSliderChange,
        )
        self.scale_gripper.set(J6_FIXED_DEG)
        self.scale_gripper.pack(side='left', fill='x', expand=True)
        self.lbl_gripper_deg = tk.Label(
            gripper_rot_frame,
            text=f'{J6_FIXED_DEG:+6.1f}°',
            width=7,
            font=('Courier', 9, 'bold'),
        )
        self.lbl_gripper_deg.pack(side='left', padx=(6, 0))

        log_header = tk.Frame(left)
        log_header.pack(fill='x', pady=(2, 2))
        tk.Label(
            log_header,
            text='Terminal Bilgi Logları',
            justify='left',
            anchor='w',
            font=('TkDefaultFont', 10, 'bold'),
        ).pack(side='left')
        tk.Button(
            log_header,
            text='Temizle',
            command=self.clearUiLogs,
        ).pack(side='right')

        log_frame = tk.Frame(left)
        log_frame.pack(fill='both', expand=True)
        scrollbar = tk.Scrollbar(log_frame)
        scrollbar.pack(side='right', fill='y')
        self.txt_logs = tk.Text(
            log_frame,
            height=10,
            width=78,
            font=('Courier', 9),
            state='disabled',
            yscrollcommand=scrollbar.set,
        )
        self.txt_logs.pack(side='left', fill='both', expand=True)
        scrollbar.config(command=self.txt_logs.yview)
        self.txt_logs.tag_config('info', foreground='#111111')
        self.txt_logs.tag_config('warn', foreground='#b26a00')
        self.txt_logs.tag_config('err', foreground='#b71c1c')

        lbl_joints_title = tk.Label(
            right,
            text='Mevcut Joint Değerleri (5 sn)',
            justify='left',
            anchor='w',
            font=('TkDefaultFont', 10, 'bold'),
        )
        lbl_joints_title.pack(fill='x', pady=(0, 4))

        self.txt_joints = tk.Text(
            right, height=9, width=34, font=('Courier', 9), state='disabled'
        )
        self.txt_joints.pack(fill='both', expand=True, pady=2)

        self.lbl_coords_title = tk.Label(
            right,
            text='Cisim Koordinatları (5 sn)',
            justify='left',
            anchor='w',
            font=('TkDefaultFont', 10, 'bold'),
        )
        self.lbl_coords_title.pack(fill='x', pady=(8, 4))

        self.txt_coords = tk.Text(
            right, height=6, width=34, font=('Courier', 9), state='disabled'
        )
        self.txt_coords.pack(fill='x', pady=2)

        self.lbl_joints_time = tk.Label(
            right, text='', justify='left', anchor='w', fg='#444444'
        )
        self.lbl_joints_time.pack(fill='x', pady=(4, 0))

        self.setButtons(False)
        self.refreshJointsPanel(force=True)
        self.flushUiLogs()
        self.uiPump()

    def clearUiLogs(self) -> None:
        self.pending_ui_logs.clear()
        if self.root is None or self.ui_closed or not hasattr(self, 'txt_logs'):
            return
        try:
            self.txt_logs.config(state='normal')
            self.txt_logs.delete('1.0', 'end')
            self.txt_logs.config(state='disabled')
        except Exception:
            pass

    def refreshJointsPanel(self, force: bool = False) -> None:
        if self.root is None or self.ui_closed:
            return
        now = time.monotonic()
        if not force and (now - self.last_joints_refresh) < JOINT_REFRESH_INTERVAL_S:
            return
        self.last_joints_refresh = now
        q = self.getJointList()
        lines = ['Eklem     Radyan      Derece', '-' * 31]
        for idx, val in enumerate(q, 1):
            lines.append(f'j{idx:<2}    {val:+8.4f}   {math.degrees(val):+7.2f}°')

        b_xyz = self.last_cube_base_xyz
        j_xyz = self.last_cube_joint1_xyz
        b_str = f'({b_xyz[0]:+7.3f}, {b_xyz[1]:+7.3f}, {b_xyz[2]:+7.3f})' if b_xyz is not None else '(yok)'
        j_str = f'({j_xyz[0]:+7.3f}, {j_xyz[1]:+7.3f}, {j_xyz[2]:+7.3f})' if j_xyz is not None else '(yok)'
        coord_lines = [
            f'base_fp : {b_str}',
            f'joint1  : {j_str}',
        ]

        try:
            self.txt_joints.config(state='normal')
            self.txt_joints.delete('1.0', 'end')
            self.txt_joints.insert('1.0', '\n'.join(lines))
            self.txt_joints.config(state='disabled')

            self.txt_coords.config(state='normal')
            self.txt_coords.delete('1.0', 'end')
            self.txt_coords.insert('1.0', '\n'.join(coord_lines))
            self.txt_coords.config(state='disabled')

            self.lbl_joints_time.config(
                text=f'Son güncelleme: {time.strftime("%H:%M:%S")} (her 5 sn)'
            )
        except Exception:
            pass

    def onUiClose(self) -> None:
        self.ui_closed = True
        self.decision = 'skip'
        try:
            if self.root is not None:
                self.root.destroy()
        except Exception:
            pass
        self.root = None

    def closeUi(self) -> None:
        if self.root is not None:
            try:
                self.root.destroy()
            except Exception:
                pass
        self.root = None
        self.ui_closed = True

    def uiPump(self) -> None:
        if self.root is None or self.ui_closed:
            return
        try:
            self.refreshJointsPanel(force=False)
            self.flushUiLogs()
            self.root.update()
        except Exception:
            self.ui_closed = True
            self.decision = 'skip'
            self.root = None

    def setDecision(self, value: str) -> None:
        self.decision = value

    def setButtons(self, enabled: bool) -> None:
        if self.root is None:
            return
        state = 'normal' if enabled else 'disabled'
        for btn in (self.btn_send, self.btn_carry, self.btn_replay, self.btn_home, self.btn_skip):
            btn.config(state=state)

    def setStatus(self, text: str, color: str = '#1a5fb4') -> None:
        self.logInfo(text)
        if self.root is not None:
            self.lbl_status.config(text=text, fg=color)
            self.uiPump()

    def showPlan(
        self,
        cycle_num: int,
        cube_xyz: Tuple[float, float, float],
        waypoints: Sequence[Sequence[float]],
        label_prefix: str = 'Plan',
    ) -> None:
        if self.root is None:
            return
        x, y, z = cube_xyz
        target = (
            f'{self.ssh_user + "@" if self.ssh_user else ""}{self.ssh_host}'
            if self.ssh_host
            else '(ssh_host boş: sadece önizleme)'
        )
        self.lbl_info.config(
            text=(
                f'#{cycle_num} [{label_prefix}]  Küp [{self.spawn_frame}]: ({x:.3f}, {y:.3f}, {z:.3f})  '
                f'J2_off: {self.j2_offset_deg:+.2f}°  J4_off: {self.j4_offset_deg:+.2f}°  J6: {J6_FIXED_DEG:+.1f}°\n'
                f'Hedef robot: {target}   Nokta sayısı: {len(waypoints)}   Biçim: {self.remote_format}'
            )
        )
        lines = ['Sıra: ' + ', '.join(['j1', 'j2', 'j3', 'j4', 'j5', 'j6']) + '  (radyan)', '']
        for i, wp in enumerate(waypoints):
            lines.append(f'{i:02d}: ' + '  '.join(f'{v:+8.4f}' for v in wp))
        self.txt.config(state='normal')
        self.txt.delete('1.0', 'end')
        self.txt.insert('1.0', '\n'.join(lines))
        self.txt.config(state='disabled')
        self.uiPump()

    def buildRobotWaypoints(self, plan: dict) -> List[List[float]]:
        down = subsample(plan['descend_path'], self.send_descend_points)
        wps: List[List[float]] = [list(HOME_Q), list(plan['q_pre'])]
        wps += [list(p) for p in down[1:]]
        if self.send_return:
            wps += [list(p) for p in list(reversed(down))[1:]]
            wps.append(alignToReference(HOME_Q, wps[-1]))
        cleaned: List[List[float]] = []
        for wp in wps:
            row = [round(float(v), 5) for v in wp]
            if len(row) > J6_INDEX:
                row[J6_INDEX] = round(J6_FIXED_RAD, 5)
            cleaned.append(row)
        return cleaned

    def computeRotatedCarryPose(
        self, yaw_deg: float = 90.0
    ) -> Optional[Tuple[Tuple[float, float, float], Tuple[float, float, float, float]]]:
        if self.last_grasp_xyz is None or self.last_grasp_quat is None:
            return None
        q_rot = quatAxisZ(yaw_deg)
        if self.plan_frame == 'joint1':
            rot_xyz = rotateAroundZ(self.last_grasp_xyz, yaw_deg)
            rot_quat = multiplyQuat(q_rot, self.last_grasp_quat)
            return rot_xyz, rot_quat
        try:
            tf_to_j1 = self.tf_buffer.lookup_transform(
                'joint1',
                self.plan_frame,
                Time(),
                timeout=RclpyDuration(seconds=1.0),
            )
            tf_from_j1 = self.tf_buffer.lookup_transform(
                self.plan_frame,
                'joint1',
                Time(),
                timeout=RclpyDuration(seconds=1.0),
            )
        except TransformException:
            return None
        t1 = tf_to_j1.transform.translation
        r1 = tf_to_j1.transform.rotation
        q1 = (r1.x, r1.y, r1.z, r1.w)
        rot_v1 = rotateVecByQuat(self.last_grasp_xyz, q1)
        p_j1 = (rot_v1[0] + t1.x, rot_v1[1] + t1.y, rot_v1[2] + t1.z)
        p_j1_rot = rotateAroundZ(p_j1, yaw_deg)
        quat_j1 = multiplyQuat(q1, self.last_grasp_quat)
        quat_j1_rot = multiplyQuat(q_rot, quat_j1)

        t2 = tf_from_j1.transform.translation
        r2 = tf_from_j1.transform.rotation
        q2 = (r2.x, r2.y, r2.z, r2.w)
        rot_v2 = rotateVecByQuat(p_j1_rot, q2)
        final_xyz = (rot_v2[0] + t2.x, rot_v2[1] + t2.y, rot_v2[2] + t2.z)
        final_quat = multiplyQuat(q2, quat_j1_rot)
        return final_xyz, final_quat

    def solveCarryJoints(self, yaw_deg: float = 90.0) -> Optional[List[float]]:
        pose_pair = self.computeRotatedCarryPose(yaw_deg)
        if pose_pair is None:
            return None
        target_xyz, target_quat = pose_pair
        home_target = list(HOME_Q)
        home_target[J6_INDEX] = J6_FIXED_RAD
        seeds = [home_target] + self._seedVariants(home_target)
        q_sol = self.solveWithSeeds(
            target_xyz,
            target_quat,
            seeds,
            avoid_collisions=True,
            ignore_cube=False,
            validate=True,
            label='taşı 90° IK',
        )
        if q_sol is None:
            q_sol = self.solveWithSeeds(
                target_xyz,
                target_quat,
                seeds,
                avoid_collisions=False,
                ignore_cube=False,
                validate=True,
                label='taşı 90° IK (serbest)',
            )
        if q_sol is None:
            return None
        sent_q = self._applyOffsets(q_sol)
        sent_q[J6_INDEX] = J6_FIXED_RAD
        return sent_q

    def buildCarryWaypoints(
        self, q_carry: Optional[Sequence[float]] = None
    ) -> List[List[float]]:
        home_target = list(HOME_Q)
        home_target[J6_INDEX] = J6_FIXED_RAD
        target_q = list(q_carry) if q_carry is not None else list(home_target)
        target_q[J6_INDEX] = J6_FIXED_RAD
        out: List[List[float]] = []
        for pt in (home_target, target_q):
            row = [round(float(v), 5) for v in pt]
            if len(row) > J6_INDEX:
                row[J6_INDEX] = round(J6_FIXED_RAD, 5)
            out.append(row)
        return out

    def checkLimits(self, waypoints: Sequence[Sequence[float]]) -> List[str]:
        problems: List[str] = []
        for i, wp in enumerate(waypoints):
            for j, val in enumerate(wp):
                if j >= len(self.joint_limits_deg):
                    continue
                lim = self.joint_limits_deg[j] - self.limit_margin_deg
                if abs(math.degrees(val)) > lim:
                    problems.append(
                        f'nokta {i}: j{j + 1} = {math.degrees(val):+.1f}° (sınır ±{self.joint_limits_deg[j]:.0f}°)'
                    )
        return problems

    def sshBase(self) -> List[str]:
        cmd = [
            'ssh',
            '-p', str(self.ssh_port),
            '-o', 'BatchMode=yes',
            '-o', 'ConnectTimeout=8',
            '-o', 'StrictHostKeyChecking=accept-new',
        ]
        if self.ssh_key:
            cmd += ['-i', self.ssh_key]
        cmd.append(f'{self.ssh_user}@{self.ssh_host}' if self.ssh_user else self.ssh_host)
        return cmd

    def runSsh(
        self, remote_command: str, input_text: Optional[str] = None, timeout: float = 30.0
    ) -> Tuple[int, str, str]:
        cmd = self.sshBase() + [remote_command]

        def work() -> Tuple[int, str, str]:
            proc = subprocess.run(
                cmd, input=input_text, capture_output=True, text=True, timeout=timeout
            )
            return proc.returncode, proc.stdout, proc.stderr

        fut = self.ssh_executor.submit(work)
        while not fut.done() and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.02)
            self.uiPump()
        try:
            return fut.result()
        except subprocess.TimeoutExpired:
            return -1, '', f'ssh zaman aşımı ({timeout:.0f} sn)'
        except Exception as exc:
            return -1, '', str(exc)

    def formatPayload(self, waypoints: Sequence[Sequence[float]]) -> str:
        if self.remote_format == 'py':
            return (
                '# Eklem açıları, radyan. Sıra: j1..j6\n'
                f'JOINT_WAYPOINTS = {[list(map(float, wp)) for wp in waypoints]!r}\n'
            )
        return json.dumps([list(map(float, wp)) for wp in waypoints])

    def sendToRobot(self, waypoints: Sequence[Sequence[float]]) -> Tuple[bool, str]:
        payload = self.formatPayload(waypoints)
        if not self.ssh_host:
            self.logWarn(
                'ssh_host boş, gönderim yapılmadı. Dosya içeriği:\n' + payload
            )
            return False, 'ssh_host boş: gönderim yapılmadı (içerik log\'a yazıldı).'

        suffix = '.py' if self.remote_format == 'py' else '.json'
        mk_cmd = f'mktemp --suffix={suffix} {shlex.quote(self.remote_dir)}/joint_cmd_XXXXXX'
        self.setStatus('Robotta geçici dosya oluşturuluyor...')
        rc, out, err = self.runSsh(mk_cmd, timeout=20.0)
        remote_file = out.strip().splitlines()[-1] if out.strip() else ''
        if rc != 0 or not remote_file:
            return False, f'mktemp başarısız (rc={rc}): {err.strip() or out.strip()}'

        self.setStatus(f'Değerler yazılıyor: {remote_file}')
        rc, out, err = self.runSsh(
            f'cat > {shlex.quote(remote_file)}', input_text=payload, timeout=20.0
        )
        if rc != 0:
            return False, f'Dosyaya yazma başarısız (rc={rc}): {err.strip()}'

        if not self.remote_cmd:
            return True, f'Değerler yazıldı: {remote_file} (remote_cmd boş, komut çalıştırılmadı).'

        try:
            command = self.remote_cmd.format(file=shlex.quote(remote_file))
        except (KeyError, IndexError) as exc:
            return False, f'remote_cmd biçimi hatalı ({exc}); sadece {{file}} kullanılabilir.'
        self.setStatus(f'Robotta çalıştırılıyor: {command}')
        rc, out, err = self.runSsh(command, timeout=self.remote_timeout)
        tail = (out.strip() or err.strip())[-300:]
        if rc != 0:
            return False, f'Robot komutu hata verdi (rc={rc}): {tail}'
        return True, f'Robota gönderildi ve çalıştırıldı ({remote_file}). {tail}'.strip()

    def moveSlowlyToHome(self, keep_closed: bool = False) -> None:
        anchor = self.getJointList()
        target_home = list(HOME_Q)
        target_home[J6_INDEX] = J6_FIXED_RAD
        to_home = lerpPath(anchor, target_home, steps=20)
        self.playDuration(to_home, max(1.2, self.move_duration * 0.45))
        self.current = dict(zip(JOINTS, target_home))
        self.refreshJointsPanel(force=True)
        if keep_closed:
            self.closeGripper()
        else:
            self.openGripper()

    def askApproval(
        self,
        cycle_num: int,
        cube_xyz: Tuple[float, float, float],
        plan: dict,
        waypoints: List[List[float]],
    ) -> bool:
        active_waypoints = list(waypoints)
        mode_label = 'Grasp Planı'
        self.showPlan(cycle_num, cube_xyz, active_waypoints, mode_label)
        problems = self.checkLimits(active_waypoints)

        sent = False
        while rclpy.ok() and self.root is not None and not self.ui_closed:
            self.decision = None
            self.setButtons(True)
            if problems:
                self.btn_send.config(state='disabled')
                self.setStatus(
                    'EKLEM SINIRI AŞILDI, gönderim engellendi:\n' + '\n'.join(problems[:4]), '#b71c1c'
                )
            else:
                self.setStatus(
                    f'RViz hareketi tamamlandı ({mode_label}). Onaylıyorsan robota gönder.'
                )
            while self.decision is None and rclpy.ok() and not self.ui_closed:
                rclpy.spin_once(self, timeout_sec=0.02)
                self.uiPump()
            decision = self.decision
            if decision in (None, 'skip'):
                break
            self.setButtons(False)
            if decision == 'replay':
                self.setStatus("RViz'de tekrar oynatılıyor...")
                self.playPreview(plan)
                active_waypoints = list(waypoints)
                mode_label = 'Grasp Planı'
                self.showPlan(cycle_num, cube_xyz, active_waypoints, mode_label)
                problems = self.checkLimits(active_waypoints)
                continue
            if decision == 'carry':
                self.setStatus("Taşı: Gripper kapalı halde Home pozisyonuna dönülüyor...", '#6a1b9a')
                self.closeGripper()
                self.moveSlowlyToHome(keep_closed=True)
                self.setStatus("Taşı: J1 üzerinden 90° dönmüş konum için IK hesaplanıyor...", '#6a1b9a')
                q_carry = self.solveCarryJoints(90.0)
                if q_carry is None:
                    self.setStatus("Taşı: 90° dönmüş konum için IK çözümü bulunamadı.", '#b71c1c')
                    continue
                active_waypoints = self.buildCarryWaypoints(q_carry)
                mode_label = 'Taşı (Home -> J1 +90° IK, Gripper Açılacak)'
                self.showPlan(cycle_num, cube_xyz, active_waypoints, mode_label)
                self.setStatus("RViz'de 90° taşıma planı oynatılıyor...", '#6a1b9a')
                self.playDuration(active_waypoints, max(0.8, self.move_duration * 0.35), direct=True)
                self.current = dict(zip(JOINTS, q_carry))
                self.current[JOINTS[J6_INDEX]] = J6_FIXED_RAD
                self.refreshJointsPanel(force=True)
                problems = self.checkLimits(active_waypoints)
                continue
            if decision == 'home':
                self.setStatus("Home konumuna dönülüyor ve gripper açılıyor...", '#1565c0')
                self.moveSlowlyToHome(keep_closed=False)
                home_waypoints = [
                    [round(float(v), 5) for v in HOME_Q[:J6_INDEX] + [J6_FIXED_RAD]]
                ]
                mode_label = 'Home (J6=-45°, Gripper Açık)'
                self.showPlan(cycle_num, cube_xyz, home_waypoints, mode_label)
                problems = self.checkLimits(home_waypoints)
                if not problems:
                    ok, msg = self.sendToRobot(home_waypoints)
                    if ok:
                        sent = True
                        self.sent_count += 1
                        self.setStatus(msg, '#2e7d32')
                    else:
                        self.setStatus(msg, '#b71c1c')
                else:
                    self.setStatus(
                        'EKLEM SINIRI AŞILDI, gönderim engellendi:\n' + '\n'.join(problems[:4]), '#b71c1c'
                    )
                continue
            if decision == 'send':
                ok, msg = self.sendToRobot(active_waypoints)
                if ok:
                    sent = True
                    self.sent_count += 1
                    if mode_label == 'Grasp Planı':
                        self.setStatus(
                            f'Konuma ulaşıldı, {self.grasp_close_delay_s:.1f} sn bekleniyor...',
                            '#1a5fb4',
                        )
                        self.spinFor(self.grasp_close_delay_s)
                        self.setStatus('Gripper kapatılıyor...', '#b26a00')
                        self.closeGripper()
                        self.setStatus(
                            msg + "\nGripper kapatıldı. Taşımak için 'Taşı' butonuna basabilirsin.",
                            '#2e7d32',
                        )
                    else:
                        self.setStatus(
                            f'Taşıma konumuna ulaşıldı, {self.grasp_close_delay_s:.1f} sn bekleniyor...',
                            '#1a5fb4',
                        )
                        self.spinFor(self.grasp_close_delay_s)
                        self.setStatus('Nesneyi bırakmak için gripper açılıyor...', '#2e7d32')
                        self.openGripper()
                        self.setStatus(msg + '\nGripper açıldı.', '#2e7d32')
                    continue
                self.setStatus(msg + '\nTekrar deneyebilirsin.', '#b71c1c')
        return sent

    def _onJointStates(self, msg: JointState) -> None:
        if self.publish_joint_states:
            return
        name_to_pos = dict(zip(msg.name, msg.position))
        ref = self.getJointList() if self.state_synced else None
        for joint_name in JOINTS:
            if joint_name == JOINTS[J6_INDEX]:
                self.current[joint_name] = J6_FIXED_RAD
                continue
            if joint_name in name_to_pos:
                val = float(name_to_pos[joint_name])
                if ref is not None and joint_name in CONTINUOUS_JOINTS:
                    val = wrapNear(val, self.current[joint_name])
                self.current[joint_name] = val
        self.state_synced = True

    def publishJointStates(self) -> None:
        if not self.publish_joint_states or self.js_pub is None:
            return
        self.current[JOINTS[J6_INDEX]] = J6_FIXED_RAD
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = JOINTS + WHEELS
        msg.position = [self.current[j] for j in JOINTS] + [0.0] * len(WHEELS)
        self.js_pub.publish(msg)

    def spinFor(self, sec: float) -> None:
        if sec <= 0.0:
            return
        deadline = time.monotonic() + sec
        while time.monotonic() < deadline and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.02)
            self.uiPump()

    def playDuration(
        self, path: Sequence[Sequence[float]], duration: float, direct: bool = False
    ) -> None:
        if not path:
            return
        pts = []
        for pt in path:
            row = [float(x) for x in pt]
            if len(row) > J6_INDEX:
                row[J6_INDEX] = J6_FIXED_RAD
            pts.append(row)
        start_q = self.getJointList()
        if max(abs(a - b) for a, b in zip(pts[0], start_q)) > 1e-9:
            pts.insert(0, start_q)
        if len(pts) == 1:
            self.current = dict(zip(JOINTS, pts[0]))
            self.current[JOINTS[J6_INDEX]] = J6_FIXED_RAD
            self.spinFor(max(0.0, duration))
            return

        total_dur = max(0.05, float(duration))
        cum = [0.0]
        for a, b in zip(pts, pts[1:]):
            cum.append(
                cum[-1] + math.sqrt(sum((x - y) ** 2 for x, y in zip(a, b)))
            )
        total_len = cum[-1]
        if total_len < 1e-9:
            self.current = dict(zip(JOINTS, pts[-1]))
            self.current[JOINTS[J6_INDEX]] = J6_FIXED_RAD
            self.spinFor(total_dur)
            return

        if direct:
            p0 = list(pts[0])
            p1 = list(pts[-1])
            p0[J6_INDEX] = J6_FIXED_RAD
            p1[J6_INDEX] = J6_FIXED_RAD
            t0 = time.monotonic()
            while rclpy.ok():
                u = min(1.0, (time.monotonic() - t0) / total_dur)
                interp = [a + u * (b - a) for a, b in zip(p0, p1)]
                interp[J6_INDEX] = J6_FIXED_RAD
                self.current = dict(zip(JOINTS, interp))
                if u >= 1.0:
                    break
                rclpy.spin_once(self, timeout_sec=0.002)
            self.current = dict(zip(JOINTS, p1))
            self.current[JOINTS[J6_INDEX]] = J6_FIXED_RAD
            self.uiPump()
            return

        t0 = time.monotonic()
        last_ui = 0.0
        seg = 0
        while rclpy.ok():
            now = time.monotonic()
            elapsed = now - t0
            u = min(1.0, elapsed / total_dur)
            target_len = u * total_len
            while seg < len(pts) - 2 and cum[seg + 1] < target_len:
                seg += 1
            while seg > 0 and cum[seg] > target_len:
                seg -= 1
            seg_len = cum[seg + 1] - cum[seg]
            local_t = 0.0 if seg_len < 1e-12 else (target_len - cum[seg]) / seg_len
            local_t = min(1.0, max(0.0, local_t))
            interp = [a + local_t * (b - a) for a, b in zip(pts[seg], pts[seg + 1])]
            interp[J6_INDEX] = J6_FIXED_RAD
            self.current = dict(zip(JOINTS, interp))
            if u >= 1.0:
                break
            rclpy.spin_once(self, timeout_sec=0.002)
            if (now - last_ui) >= 0.04:
                last_ui = now
                self.uiPump()
        self.current = dict(zip(JOINTS, pts[-1]))
        self.current[JOINTS[J6_INDEX]] = J6_FIXED_RAD

    def getJointList(self) -> List[float]:
        out = [float(self.current[j]) for j in JOINTS]
        out[J6_INDEX] = J6_FIXED_RAD
        return out

    def callService(self, client, request, timeout: float = 5.0):
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout)
        return future.result()

    def buildRobotState(self, joints_input) -> RobotState:
        rs = RobotState()
        if isinstance(joints_input, dict):
            names = list(joints_input.keys())
            positions = [float(v) for v in joints_input.values()]
        elif isinstance(joints_input, (list, tuple)):
            names = list(JOINTS[: len(joints_input)])
            positions = [float(v) for v in joints_input]
        else:
            raise TypeError(
                f'Desteklenmeyen eklem tipi: {type(joints_input).__name__}'
            )
        for idx, name in enumerate(names):
            if name == JOINTS[J6_INDEX]:
                positions[idx] = J6_FIXED_RAD
        rs.joint_state.name = names
        rs.joint_state.position = positions
        return rs

    def buildPose(
        self, xyz: Sequence[float], quat: Sequence[float]
    ) -> Pose:
        pose = Pose()
        pose.position.x = float(xyz[0])
        pose.position.y = float(xyz[1])
        pose.position.z = float(xyz[2])
        pose.orientation.x = float(quat[0])
        pose.orientation.y = float(quat[1])
        pose.orientation.z = float(quat[2])
        pose.orientation.w = float(quat[3])
        return pose

    def _timeoutToDuration(self, sec: float) -> Duration:
        sec_clamped = max(0.0, float(sec))
        whole_sec = int(math.floor(sec_clamped))
        nanosec = int(round((sec_clamped - whole_sec) * 1e9))
        if nanosec >= 1_000_000_000:
            whole_sec += 1
            nanosec -= 1_000_000_000
        return Duration(sec=whole_sec, nanosec=nanosec)

    def waitForTransform(self, timeout_sec: float = 5.0) -> bool:
        if self.spawn_frame == self.plan_frame:
            return True
        deadline = time.monotonic() + timeout_sec
        while time.monotonic() < deadline and rclpy.ok():
            if self.tf_buffer.can_transform(
                self.plan_frame,
                self.spawn_frame,
                Time(),
                timeout=RclpyDuration(seconds=0.05),
            ):
                return True
            rclpy.spin_once(self, timeout_sec=0.05)
        return False

    def transformPointToPlanFrame(
        self, xyz_in_spawn: Sequence[float]
    ) -> Optional[Tuple[float, float, float]]:
        if self.spawn_frame == self.plan_frame:
            return (
                float(xyz_in_spawn[0]),
                float(xyz_in_spawn[1]),
                float(xyz_in_spawn[2]),
            )
        try:
            tf_stamped = self.tf_buffer.lookup_transform(
                self.plan_frame,
                self.spawn_frame,
                Time(),
                timeout=RclpyDuration(seconds=1.0),
            )
        except TransformException as exc:
            self.logError(
                f'TF dönüşümü alınamadı ({self.spawn_frame} -> {self.plan_frame}): {exc}'
            )
            return None

        t = tf_stamped.transform.translation
        r = tf_stamped.transform.rotation
        rotated = rotateVecByQuat(xyz_in_spawn, (r.x, r.y, r.z, r.w))
        return (
            round(rotated[0] + t.x, 4),
            round(rotated[1] + t.y, 4),
            round(rotated[2] + t.z, 4),
        )

    def logLinkPosition(self) -> None:
        if not self.log_link:
            return
        try:
            lt = self.tf_buffer.lookup_transform(
                self.spawn_frame,
                self.log_link,
                Time(),
                timeout=RclpyDuration(seconds=0.5),
            ).transform.translation
            self.logInfo(
                f'{self.log_link} konumu [{self.spawn_frame}]: '
                f'({lt.x:.3f}, {lt.y:.3f}, {lt.z:.3f})'
            )
        except TransformException:
            self.logWarn(
                f'{self.log_link} konumu alınamadı (TF yok): '
                f'{self.spawn_frame} -> {self.log_link}'
            )

    def spawnCube(self, xyz_in_spawn: Sequence[float]) -> bool:
        co = CollisionObject()
        co.header.frame_id = self.spawn_frame
        co.header.stamp = self.get_clock().now().to_msg()
        co.id = CUBE_ID
        co.operation = CollisionObject.ADD

        box = SolidPrimitive()
        box.type = SolidPrimitive.BOX
        box.dimensions = [self.cube_size, self.cube_size, self.cube_size]

        co.primitives = [box]
        co.primitive_poses = [self.buildPose(xyz_in_spawn, (0.0, 0.0, 0.0, 1.0))]

        scene = PlanningScene()
        scene.is_diff = True
        scene.world.collision_objects = [co]
        scene.object_colors = [
            ObjectColor(
                id=CUBE_ID,
                color=ColorRGBA(r=1.0, g=0.15, b=0.15, a=1.0),
            )
        ]

        req = ApplyPlanningScene.Request()
        req.scene = scene
        res = self.callService(self.scene_cli, req, timeout=5.0)
        return res is not None and bool(res.success)

    def removeCube(self) -> bool:
        co = CollisionObject()
        co.header.frame_id = self.spawn_frame
        co.header.stamp = self.get_clock().now().to_msg()
        co.id = CUBE_ID
        co.operation = CollisionObject.REMOVE

        scene = PlanningScene()
        scene.is_diff = True
        scene.world.collision_objects = [co]

        req = ApplyPlanningScene.Request()
        req.scene = scene
        res = self.callService(self.scene_cli, req, timeout=5.0)
        return res is not None and bool(res.success)

    def computeIk(
        self,
        xyz_in_plan: Sequence[float],
        quat: Sequence[float],
        seed: Sequence[float],
        avoid_collisions: bool = True,
    ) -> Optional[List[float]]:
        req = GetPositionIK.Request()
        ik_req = req.ik_request
        ik_req.group_name = self.group
        ik_req.ik_link_name = self.ee_link
        ik_req.pose_stamped = PoseStamped()
        ik_req.pose_stamped.header.frame_id = self.plan_frame
        ik_req.pose_stamped.header.stamp = self.get_clock().now().to_msg()
        ik_req.pose_stamped.pose = self.buildPose(xyz_in_plan, quat)
        seed_fixed = list(seed)
        if len(seed_fixed) > J6_INDEX:
            seed_fixed[J6_INDEX] = J6_FIXED_RAD
        ik_req.robot_state = self.buildRobotState(seed_fixed)
        ik_req.avoid_collisions = bool(avoid_collisions)
        ik_req.timeout = self._timeoutToDuration(self.ik_timeout)

        res = self.callService(
            self.ik_cli, req, timeout=max(5.0, self.ik_timeout + 1.0)
        )
        if res is None:
            self.ik_errors[-999] += 1
            return None
        self.ik_errors[int(res.error_code.val)] += 1
        if res.error_code.val != 1:
            return None
        sol_map = dict(
            zip(res.solution.joint_state.name, res.solution.joint_state.position)
        )
        if not all(j in sol_map for j in JOINTS):
            return None
        q_real = [float(sol_map[j]) for j in JOINTS]
        q_real[J6_INDEX] = J6_FIXED_RAD
        if avoid_collisions:
            ok, _ = self.checkValidity(
                self._applyOffsets(q_real), ignore_cube=not avoid_collisions
            )
            if not ok:
                return None
        return stripJointOffsets(q_real)

    def solveWithSeeds(
        self,
        xyz_in_plan: Sequence[float],
        quat: Sequence[float],
        seeds: Sequence[Sequence[float]],
        avoid_collisions: bool,
        ignore_cube: bool = False,
        validate: bool = False,
        label: str = 'IK çözümü',
    ) -> Optional[List[float]]:
        for seed_q in seeds:
            raw = self.computeIk(xyz_in_plan, quat, seed_q, avoid_collisions)
            if raw is None:
                continue
            q = alignToReference(raw, seed_q)
            q[J6_INDEX] = J6_FIXED_RAD
            if validate:
                ok, pairs = self.checkValidity(
                    self._applyOffsets(q), ignore_cube=ignore_cube
                )
                if not ok:
                    self.stats['ik_cozum_carpisma'] += 1
                    if self.first_collision is None:
                        self.first_collision = (label, pairs)
                    continue
            return q
        return None

    def computeFk(self, q: Sequence[float]) -> Optional[PoseStamped]:
        req = GetPositionFK.Request()
        req.header.frame_id = self.plan_frame
        req.header.stamp = self.get_clock().now().to_msg()
        req.fk_link_names = [self.ee_link]
        q_fixed = list(q)
        if len(q_fixed) > J6_INDEX:
            q_fixed[J6_INDEX] = J6_FIXED_RAD
        req.robot_state = self.buildRobotState(q_fixed)

        res = self.callService(self.fk_cli, req, timeout=5.0)
        if res is None or res.error_code.val != 1 or not res.pose_stamped:
            return None
        return res.pose_stamped[0]

    def toolTiltDeg(self, quat: Sequence[float]) -> float:
        world_axis = rotateVecByQuat(axisVector(self.tool_axis), quat)
        norm_w = math.sqrt(sum(c * c for c in world_axis))
        if norm_w < 1e-9:
            return 180.0
        d = min(1.0, max(-1.0, -world_axis[2] / norm_w))
        return math.degrees(math.acos(d))

    def checkVertical(
        self, pose_stamped: Optional[PoseStamped]
    ) -> Tuple[bool, float]:
        if not self.verify_vertical:
            return True, 0.0
        if pose_stamped is None:
            return False, 180.0
        ori = pose_stamped.pose.orientation
        quat = (ori.x, ori.y, ori.z, ori.w)
        angle_deg = self.toolTiltDeg(quat)
        if self.strict_vertical:
            return angle_deg <= self.tilt_tolerance_deg, angle_deg
        max_t = self.max_tilt_deg if self.relax_tilt else self.tilt_tolerance_deg
        return angle_deg <= max_t, angle_deg

    def computeCartesian(
        self,
        start_q: Sequence[float],
        target_xyz_in_plan: Sequence[float],
        quat: Sequence[float],
        avoid_collisions: bool = True,
        min_fraction: float = 0.99,
    ) -> Optional[List[List[float]]]:
        req = GetCartesianPath.Request()
        req.header.frame_id = self.plan_frame
        req.header.stamp = self.get_clock().now().to_msg()
        start_fixed = list(start_q)
        if len(start_fixed) > J6_INDEX:
            start_fixed[J6_INDEX] = J6_FIXED_RAD
        req.start_state = self.buildRobotState(start_fixed)
        req.group_name = self.group
        req.link_name = self.ee_link
        req.waypoints = [self.buildPose(target_xyz_in_plan, quat)]
        req.max_step = 0.005
        req.jump_threshold = 0.0
        req.avoid_collisions = bool(avoid_collisions)

        res = self.callService(self.cart_cli, req, timeout=10.0)
        if res is None:
            return None
        if res.error_code.val != 1 or res.fraction < min_fraction:
            return None
        jt = res.solution.joint_trajectory
        if not jt.points:
            return None
        try:
            indices = [list(jt.joint_names).index(j) for j in JOINTS]
        except ValueError:
            return None
        raw_pts = [
            stripJointOffsets([float(pt.positions[idx]) for idx in indices])
            for pt in jt.points
        ]
        aligned_pts = [list(raw_pts[0])]
        for pt in raw_pts[1:]:
            row = alignToReference(pt, aligned_pts[-1])
            row[J6_INDEX] = J6_FIXED_RAD
            aligned_pts.append(row)
        return aligned_pts

    def checkValidity(
        self, q: Sequence[float], ignore_cube: bool = False
    ) -> Tuple[bool, List[str]]:
        req = GetStateValidity.Request()
        req.group_name = ''
        q_fixed = list(q)
        if len(q_fixed) > J6_INDEX:
            q_fixed[J6_INDEX] = J6_FIXED_RAD
        req.robot_state = self.buildRobotState(q_fixed)

        res = self.callService(self.valid_cli, req, timeout=5.0)
        if res is None:
            raise RuntimeError('/check_state_validity yanıt vermedi')
        pairs: List[str] = []
        for c in res.contacts:
            b1 = str(c.contact_body_1)
            b2 = str(c.contact_body_2)
            if ignore_cube and (b1 == CUBE_ID or b2 == CUBE_ID):
                continue
            if b1 in self.ignore_links or b2 in self.ignore_links:
                continue
            pairs.append(f'{b1} <-> {b2}')
        unique_pairs = sorted(set(pairs))
        return len(unique_pairs) == 0, unique_pairs

    def checkPath(
        self, path: Sequence[Sequence[float]], ignore_cube: bool = False
    ) -> Tuple[bool, float, List[str]]:
        n = len(path)
        if n == 0:
            return True, 1.0, []
        if self.check_points <= 0 or self.check_points >= n:
            indices = list(range(n))
        elif self.check_points == 1:
            indices = [0]
        else:
            indices = sorted(
                {
                    round(i * (n - 1) / (self.check_points - 1))
                    for i in range(self.check_points)
                }
            )
        denom = max(1, n - 1)
        for idx in indices:
            valid, pairs = self.checkValidity(
                self._applyOffsets(path[idx]), ignore_cube=ignore_cube
            )
            if not valid:
                return False, idx / denom, pairs
        return True, 1.0, []

    def randomSpawnCube(self) -> Tuple[float, float, float]:
        for _ in range(200):
            r = math.sqrt(random.uniform(self.r_min ** 2, self.r_max ** 2))
            az_deg = random.uniform(-70.0, 100.0)
            if abs(az_deg - self.keepout_center_deg) < self.keepout_half_deg:
                continue
            az = math.radians(az_deg)
            z = random.uniform(self.z_min, self.z_max)
            return (
                round(self.arm_base_x + r * math.cos(az), 3),
                round(r * math.sin(az), 3),
                round(z, 3),
            )
        return self.fixed_cube

    def _seedVariants(self, start_q: Sequence[float]) -> List[List[float]]:
        seeds: List[List[float]] = [
            list(start_q),
            list(HOME_Q),
            [0.0, -0.5, -0.5, 0.0, 1.0, J6_FIXED_RAD],
            [0.0, -0.7, -0.3, 0.0, 1.0, J6_FIXED_RAD],
            [0.0, -0.35, -0.8, 0.0, 1.15, J6_FIXED_RAD],
            [0.0, 0.5, 0.5, 0.0, -1.0, J6_FIXED_RAD],
        ]
        for sol in reversed(self.successful_solutions[-5:]):
            s_copy = list(sol)
            s_copy[J6_INDEX] = J6_FIXED_RAD
            seeds.append(s_copy)
        return seeds

    def orientationCandidates(
        self, azimuth: float
    ) -> List[Tuple[float, Tuple[float, float, float, float]]]:
        items: List[Tuple[float, Tuple[float, float, float, float]]] = []
        seen = set()

        def add_quat(q: Tuple[float, float, float, float]) -> None:
            key = tuple(round(v, 4) for v in q)
            if key in seen:
                return
            seen.add(key)
            items.append((self.toolTiltDeg(q), q))

        for roll in (0.0, 90.0, 180.0, 270.0, 45.0, 135.0, 225.0, 315.0):
            add_quat(buildToolQuat(self.tool_axis, (0.0, 0.0, -1.0), roll))

        if self.strict_vertical and not self.relax_tilt:
            return items

        max_t = self.max_tilt_deg if self.relax_tilt else self.tilt_tolerance_deg
        t = self.tilt_step_deg
        while t <= max_t + 1e-9:
            rad = math.radians(t)
            direction = (
                math.sin(rad) * math.cos(azimuth),
                math.sin(rad) * math.sin(azimuth),
                -math.cos(rad),
            )
            for roll in (0.0, 90.0, 180.0, 270.0):
                add_quat(buildToolQuat(self.tool_axis, direction, roll))
            t += self.tilt_step_deg

        items.sort(key=lambda pair: pair[0])
        return items

    def approachOptions(self) -> List[float]:
        opts: List[float] = []
        for a in (self.approach_len, 0.04, 0.03):
            a = min(a, self.approach_len)
            if a > 1e-9 and all(abs(a - o) > 1e-9 for o in opts):
                opts.append(a)
        return opts

    def planGraspAndDescend(
        self, cube_xyz_in_plan: Tuple[float, float, float]
    ) -> dict:
        self.ik_errors.clear()
        self.stats.clear()
        self.first_collision = None
        self.ik_target_logged = False

        home_valid, home_pairs = self.checkValidity(self._applyOffsets(HOME_Q))
        if not home_valid:
            return {
                'ok': False,
                'reason': 'collision',
                'where': 'home pozisyonu',
                'pairs': home_pairs,
            }

        start_q = self.getJointList()
        start_valid, start_pairs = self.checkValidity(self._applyOffsets(start_q))
        if not start_valid:
            return {
                'ok': False,
                'reason': 'collision',
                'where': 'mevcut pozisyon',
                'pairs': start_pairs,
            }

        seeds = self._seedVariants(start_q)

        cx, cy, cz = cube_xyz_in_plan
        top_xyz = (cx, cy, cz + self.cube_size * 0.5)
        azimuth = math.atan2(cy, cx) if math.hypot(cx, cy) > 1e-3 else 0.0
        stand_off = max(0.0, self.gripper_len - self.grasp_descend)
        approach_opts = self.approachOptions()
        allow_contact = self.allow_cube_contact_on_grasp

        for tilt_est, quat in self.orientationCandidates(azimuth):
            world_axis = rotateVecByQuat(axisVector(self.tool_axis), quat)
            norm_w = math.sqrt(sum(c * c for c in world_axis))
            unit_axis = (
                tuple(c / norm_w for c in world_axis)
                if norm_w > 1e-9
                else (0.0, 0.0, -1.0)
            )
            grasp_xyz = tuple(top_xyz[i] - unit_axis[i] * stand_off for i in range(3))

            if self.log_ik_target and not self.ik_target_logged:
                self.ik_target_logged = True
                self.logWarn(
                    f'İlk IK hedefi [{self.plan_frame}]: '
                    f'grasp_xyz=({grasp_xyz[0]:.4f}, {grasp_xyz[1]:.4f}, {grasp_xyz[2]:.4f}), '
                    f'quat=({quat[0]:.4f}, {quat[1]:.4f}, {quat[2]:.4f}, {quat[3]:.4f}), '
                    f'tilt~{tilt_est:.1f}°, avoid_collisions={not allow_contact}'
                )

            q_grasp = self.solveWithSeeds(
                grasp_xyz,
                quat,
                seeds,
                avoid_collisions=not allow_contact,
                ignore_cube=allow_contact,
                validate=True,
                label='grasp pozu',
            )
            if q_grasp is None:
                self.stats['ik_grasp_basarisiz'] += 1
                continue

            fk_grasp = self.computeFk(q_grasp)
            vert_ok, actual_tilt = self.checkVertical(fk_grasp)
            if not vert_ok:
                self.stats['dikeylik_red'] += 1
                continue
            self.stats['ik_grasp_basarili'] += 1

            pre_seeds = [list(q_grasp)] + [list(s) for s in seeds]
            for appr in approach_opts:
                pre_xyz = tuple(
                    grasp_xyz[i] - unit_axis[i] * appr for i in range(3)
                )
                q_pre = self.solveWithSeeds(
                    pre_xyz,
                    quat,
                    pre_seeds,
                    avoid_collisions=False,
                    ignore_cube=False,
                    validate=True,
                    label='hazır poz',
                )
                if q_pre is None:
                    self.stats['ik_hazir_basarisiz'] += 1
                    continue

                to_pre_path = lerpPath(start_q, q_pre, steps=12)
                ok_pre, frac_pre, pairs_pre = self.checkPath(to_pre_path)
                if not ok_pre:
                    self.stats['hazir_poza_yol_carpisma'] += 1
                    if self.first_collision is None:
                        self.first_collision = (
                            f'hazır poza giderken (%{frac_pre * 100:.0f})',
                            pairs_pre,
                        )
                    continue

                descend_path = self.computeCartesian(
                    q_pre,
                    grasp_xyz,
                    quat,
                    avoid_collisions=not allow_contact,
                    min_fraction=0.99,
                )
                if descend_path is None:
                    self.stats['cartesian_basarisiz'] += 1
                    continue

                ok_desc, frac_desc, pairs_desc = self.checkPath(
                    descend_path, ignore_cube=allow_contact
                )
                if not ok_desc:
                    self.stats['inis_carpisma'] += 1
                    if self.first_collision is None:
                        self.first_collision = (
                            f'dikey inişte (%{frac_desc * 100:.0f})',
                            pairs_desc,
                        )
                    continue

                sent_pre = self._applyOffsets(q_pre)
                sent_grasp = self._applyOffsets(descend_path[-1])
                sent_to_pre = [self._applyOffsets(pt) for pt in to_pre_path]
                sent_descend = [self._applyOffsets(pt) for pt in descend_path]

                self.logInfo(
                    f'Çözüm bulundu: FK eğim açısı = {actual_tilt:.1f}°, '
                    f'hazır poz yüksekliği = {(stand_off + appr) * 100:.1f} cm, '
                    f'durma yüksekliği = {stand_off * 100:.1f} cm (küp üstünden)'
                )
                self.last_grasp_xyz = (
                    float(grasp_xyz[0]),
                    float(grasp_xyz[1]),
                    float(grasp_xyz[2]),
                )
                self.last_grasp_quat = (
                    float(quat[0]),
                    float(quat[1]),
                    float(quat[2]),
                    float(quat[3]),
                )
                self.last_q_grasp = list(sent_grasp)
                return {
                    'ok': True,
                    'q_pre': sent_pre,
                    'q_grasp': sent_grasp,
                    'to_pre_path': sent_to_pre,
                    'descend_path': sent_descend,
                    'return_path': list(reversed(sent_descend)),
                }

        if self.first_collision is not None:
            return {
                'ok': False,
                'reason': 'collision',
                'where': self.first_collision[0],
                'pairs': self.first_collision[1],
                'ik_errors': dict(self.ik_errors),
                'stats': dict(self.stats),
            }
        return {
            'ok': False,
            'reason': 'unreachable',
            'ik_errors': dict(self.ik_errors),
            'stats': dict(self.stats),
        }

    def runDiagnostics(self, cube_xyz_in_plan: Tuple[float, float, float]) -> None:
        self.logWarn('--- TANI BAŞLADI ---')

        fk_home = self.computeFk(HOME_Q)
        if fk_home is None:
            self.logError(
                f'FK(HOME) alınamadı: ee_link={self.ee_link} / plan_frame='
                f'{self.plan_frame} adlarını ve /compute_fk servisini kontrol edin.'
            )
        else:
            p = fk_home.pose.position
            o = fk_home.pose.orientation
            quat = (o.x, o.y, o.z, o.w)
            axes = {
                name: tuple(round(c, 2) for c in rotateVecByQuat(vec, quat))
                for name, vec in (
                    ('x', (1.0, 0.0, 0.0)),
                    ('y', (0.0, 1.0, 0.0)),
                    ('z', (0.0, 0.0, 1.0)),
                )
            }
            self.logWarn(
                f'HOME: {self.ee_link} konumu ({p.x:.3f}, {p.y:.3f}, {p.z:.3f}) '
                f'[{self.plan_frame}], yerel eksenler dünyada: {axes}'
            )

        q_test = [0.3, 0.3, 0.3, 0.3, 0.3, J6_FIXED_RAD]
        fk_t = self.computeFk(q_test)
        if fk_t is None:
            self.logError('IK öz-testi için FK alınamadı.')
        else:
            pos = fk_t.pose.position
            ori = fk_t.pose.orientation
            sol = self.computeIk(
                (pos.x, pos.y, pos.z),
                (ori.x, ori.y, ori.z, ori.w),
                HOME_Q,
                avoid_collisions=False,
            )
            if sol is None:
                self.logError(
                    'IK öz-testi BAŞARISIZ: IK çözücü kendi FK pozunu bile çözemedi '
                    '(kinematics.yaml, ee_link, group).'
                )
            else:
                self.logWarn('IK öz-testi BAŞARILI: çözücü çalışıyor.')

        cx, cy, cz = cube_xyz_in_plan
        z_flange = cz + self.cube_size * 0.5 + max(0.0, self.gripper_len - self.grasp_descend)
        azimuth = math.atan2(cy, cx) if math.hypot(cx, cy) > 1e-3 else 0.0
        seeds = self._seedVariants(self.getJointList())[:3]
        orient_list = self.orientationCandidates(azimuth)[:12]
        self.logWarn(
            f'Erişim taraması (flanş z={z_flange:.3f} m, azimut={math.degrees(azimuth):.0f}°, '
            f'çarpışma kapalı); gerçek küp yarıçapı = {math.hypot(cx, cy):.3f} m'
        )
        r = 0.08
        while r <= 0.301:
            xyz = (r * math.cos(azimuth), r * math.sin(azimuth), z_flange)
            found: Optional[float] = None
            for tilt_est, quat in orient_list:
                if self.solveWithSeeds(xyz, quat, seeds, False) is not None:
                    found = tilt_est
                    break
            if found is None:
                self.logWarn(f'  r={r:.2f} m: ulaşılamaz')
            else:
                self.logWarn(f'  r={r:.2f} m: erişilebilir, sapma ~ {found:.0f}°')
            r += 0.02
        self.logWarn('--- TANI BİTTİ ---')

    def reportCollision(
        self,
        cycle_num: int,
        where: str,
        cube_xyz_in_spawn: Tuple[float, float, float],
        pairs: Sequence[str],
    ) -> None:
        x, y, z = cube_xyz_in_spawn
        self.logError(
            f'#{cycle_num} ÇARPIŞMA ({where}): '
            f'3cm küp ({x:.3f}, {y:.3f}, {z:.3f}) [{self.spawn_frame}]'
        )
        for pair in pairs:
            self.logError(f'  {pair}')

    def returnHome(
        self, cycle_num: int, return_path: Sequence[Sequence[float]]
    ) -> None:
        if return_path:
            self.playDuration(return_path, self.move_duration * 0.4)
        anchor = self.getJointList()
        home_aligned = alignToReference(HOME_Q, anchor)
        home_aligned[J6_INDEX] = J6_FIXED_RAD
        to_home = lerpPath(anchor, home_aligned, steps=15)
        self.playDuration(to_home, self.move_duration * 0.5)
        self.current = dict(zip(JOINTS, HOME_Q))
        self.current[JOINTS[J6_INDEX]] = J6_FIXED_RAD
        if self.debug:
            self.get_logger().debug(f'#{cycle_num} Home pozisyonuna dönüldü.')

    def playPreview(self, plan: dict) -> None:
        self.playDuration(plan['to_pre_path'], self.move_duration * 0.55)
        self.playDuration(plan['descend_path'], max(0.4, self.move_duration * 0.45))
        self.spinFor(self.hold_time)
        if self.send_return:
            self.returnHome(0, plan['return_path'])

    def runCycle(self, cycle_num: int) -> str:
        if self.manual_coords:
            sx, sy, sz = self.fixed_cube
            src_topic = 'MANUAL_OVERRIDE(base_footprint)'
            self.setStatus(
                f'#{cycle_num} Manuel koordinat aktif (topic atlandı): ({sx:.3f}, {sy:.3f}, {sz:.3f}) [base_footprint]'
            )
        else:
            self.setStatus(
                f'#{cycle_num} {self.nesne_algi_topic} / {self.nesne_robotta_topic} bekleniyor...'
            )
            received = self.waitForNextObjectInBaseFootprint(self.algi_timeout_s)
            if received is None:
                self.logWarn(
                    f'#{cycle_num} {self.algi_timeout_s:.1f} sn içinde nesne koordinatı gelmedi.'
                )
                return 'skipped'

            (sx, sy, sz), src_topic = received
        cube_spawn_xyz = (float(sx), float(sy), float(sz))
        self.last_cube_base_xyz = cube_spawn_xyz
        self.last_cube_joint1_xyz = None
        self.refreshJointsPanel(force=True)

        cube_plan_xyz = self.transformPointToPlanFrame(cube_spawn_xyz)
        if cube_plan_xyz is None:
            return 'skipped'
        px, py, pz = cube_plan_xyz
        self.last_cube_joint1_xyz = (float(px), float(py), float(pz))
        self.refreshJointsPanel(force=True)

        self.logInfo(
            f'#{cycle_num} [{src_topic}] -> 3cm küp [{self.spawn_frame}]: '
            f'({sx:.3f}, {sy:.3f}, {sz:.3f}) -> '
            f'plan hedefi [{self.plan_frame}]: ({px:.3f}, {py:.3f}, {pz:.3f})'
        )
        self.logLinkPosition()

        if not self.spawnCube(cube_spawn_xyz):
            self.logError(f'#{cycle_num} Küp sahneye eklenemedi.')
            return 'skipped'

        self.spinFor(0.3)

        try:
            plan = self.planGraspAndDescend(cube_plan_xyz)
            if not plan['ok']:
                if plan['reason'] == 'collision':
                    self.reportCollision(
                        cycle_num, plan['where'], cube_spawn_xyz, plan['pairs']
                    )
                    if plan.get('stats'):
                        self.logError(
                            f'  Eleme sayaçları: {plan.get("stats")}'
                        )
                    self.spinFor(self.hold_time)
                    return 'collision'
                self.logWarn(
                    f'#{cycle_num} Planlama başarısız (ulaşılamaz): küp '
                    f'({sx:.3f}, {sy:.3f}, {sz:.3f}) [{self.spawn_frame}] / '
                    f'({px:.3f}, {py:.3f}, {pz:.3f}) [{self.plan_frame}].'
                )
                self.logWarn(
                    f'  IK hata kodları (1=başarı, -31=çözüm yok, -12=çarpışma, '
                    f'-999=servis zaman aşımı): {plan.get("ik_errors")}'
                )
                self.logWarn(f'  Eleme sayaçları: {plan.get("stats")}')
                if self.diagnose and not self.diag_done:
                    self.diag_done = True
                    self.runDiagnostics(cube_plan_xyz)
                return 'skipped'

            stand_cm = max(0.0, self.gripper_len - self.grasp_descend) * 100.0
            self.logInfo(
                f'#{cycle_num} Çarpışma yok, RViz\'de küpün tam üstüne gidilip dikey olarak '
                f'{stand_cm:.1f} cm üstüne inilecek.'
            )
            self.setStatus("RViz'de hareket oynatılıyor...")
            self.playPreview(plan)

            waypoints = self.buildRobotWaypoints(plan)
            if self.root is not None and not self.ui_closed:
                self.askApproval(cycle_num, cube_spawn_xyz, plan, waypoints)
            else:
                self.logInfo(
                    f'#{cycle_num} UI yok/kapalı: robota gönderilmedi '
                    f'({len(waypoints)} nokta hazırdı).'
                )

            self.successful_solutions.append(list(plan['q_grasp']))
            self.spinFor(self.pause_time)
            return 'success'
        finally:
            self.removeCube()

    def runLoop(self) -> None:
        required_services = [
            (self.ik_cli, '/compute_ik'),
            (self.fk_cli, '/compute_fk'),
            (self.cart_cli, '/compute_cartesian_path'),
            (self.scene_cli, '/apply_planning_scene'),
            (self.valid_cli, '/check_state_validity'),
        ]
        for client, srv_name in required_services:
            if not client.wait_for_service(timeout_sec=10.0):
                self.logError(
                    f'Gerekli MoveIt servisi bulunamadı: {srv_name}. '
                    f'move_group / demo başlatılmış mı kontrol edin.'
                )
                return

        self.spinFor(0.5)
        if not self.waitForTransform(timeout_sec=5.0):
            self.logError(
                f'TF dönüşümü bulunamadı: {self.spawn_frame} -> {self.plan_frame}. '
                f'robot_state_publisher / demo.launch.py çalışıyor mu kontrol edin.'
            )
            return

        self.removeCube()
        self.openGripper()

        total_cycles = 0
        success_cycles = 0
        collision_cycles = 0

        try:
            while rclpy.ok():
                if self.cycles > 0 and total_cycles >= self.cycles:
                    break
                total_cycles += 1
                outcome = self.runCycle(total_cycles)
                if outcome == 'success':
                    success_cycles += 1
                elif outcome == 'collision':
                    collision_cycles += 1
        finally:
            self.removeCube()
            self.logInfo(
                f'Özet -> Toplam tur: {total_cycles}, '
                f'Başarılı tur: {success_cycles}, '
                f'Çarpışma sayısı: {collision_cycles}, '
                f'Robota gönderilen: {self.sent_count}'
            )


def main() -> None:
    rclpy.init()
    node = CubeGraspDescendNode()
    try:
        node.runLoop()
    except KeyboardInterrupt:
        pass
    finally:
        node.closeUi()
        node.ssh_executor.shutdown(wait=False)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()


"""

cd ~/myc280_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch myc280_moveit_config demo.launch.py



cd ~/myc280_ws && colcon build --symlink-install && source install/setup.bash
ros2 run myc280_sim cube_grasp --ros-args \
  -p gripper_len:=0.095 \
  -p approach_len:=0.02 \
  -p grasp_descend:=0.02 \
  -p strict_vertical:=false \
  -p relax_tilt:=true \
  -p max_tilt_deg:=15.0 \
  -p j2_offset_deg:=10.0 \
  -p j4_offset_deg:=4.0 \
  -p j2:=false \
  -p gripper:=false \
  -p remote_cmd:="python3 /tmp/run_joints.py {file} --speed 12; rm -f {file}"




cd ~/myc280_ws && colcon build --symlink-install && source install/setup.bash
ros2 run myc280_sim cube_grasp --ros-args \
  -p cube_frame:=base_footprint \
  -p cube_x:=0.22 \
  -p cube_y:=0.0 \
  -p cube_z:=0.09 \
  -p gripper_len:=0.095 \
  -p approach_len:=0.02 \
  -p grasp_descend:=0.02 \
  -p strict_vertical:=false \
  -p relax_tilt:=true \
  -p max_tilt_deg:=15.0 \
  -p j2_offset_deg:=10.0 \
  -p j4_offset_deg:=4.0 \
  -p j2:=false \
  -p gripper:=false \
  -p remote_cmd:="python3 /tmp/run_joints.py {file} --speed 12; rm -f {file}"



mode: Çalışma modunu belirler.
    Varsayılan değer: "onayli"
    Alabileceği değerler:
        "onayli"  : İşlemlerin onay mekanizmasıyla yürütülmesini sağlar.
        "guvenli" : Güvenli çalışma modunu etkinleştirir.

cube_frame: Küp koordinatlarının hangi referans koordinat sistemine göre tanımlandığını belirtir.
    Varsayılan değer: ""
    Alabileceği değerler:
        TF ağacında bulunan geçerli bir koordinat çerçevesi.
        Örnek: "base_footprint", "base_link"
        Boş bırakıldığında base_footprint kullanılır.

cube_x: Küpün X eksenindeki konumunu metre cinsinden belirtir.
    Varsayılan değer: NaN (Tanımsız).
    Alabileceği değerler:
        Ondalıklı veya tam sayı : Örnek: 0.22

cube_y: Küpün Y eksenindeki konumunu metre cinsinden belirtir.
    Varsayılan değer: NaN (Tanımsız).
    Alabileceği değerler:
        Ondalıklı veya tam sayı : Örnek: 0.0

cube_z: Küpün Z eksenindeki konumunu metre cinsinden belirtir.
    Varsayılan değer: NaN (Tanımsız).
    Alabileceği değerler:
        Ondalıklı veya tam sayı : Örnek: 0.09

cycles: Gerçekleştirilecek kavrama ve bırakma işlemi sayısını belirtir.
    Varsayılan değer: 0
    Alabileceği değerler:
        0 ve pozitif tam sayılar.
        0 : Kodun varsayılan döngü davranışını kullanır.
        1 : Bir kez işlem gerçekleştirir.

gripper_len: Gripper'ın uç noktasından referans alınan uzunluğu metre cinsinden belirtir.
    Çarpışma kontrolü ve uç nokta hesaplamalarında kullanılır.
    Varsayılan değer: 0.095
    Alabileceği değerler:
        0 veya pozitif ondalıklı sayılar : Örnek: 0.095

approach_len: Robotun küpe kavrama öncesinde ne kadar mesafeden yaklaşacağını metre cinsinden belirtir.
    Varsayılan değer: 0.02
    Alabileceği değerler:
        Pozitif ondalıklı sayılar : Örnek: 0.02
        Minimum değer: 0.01

grasp_descend: Robotun kavrama gerçekleştirmeden önce küpe doğru ne kadar aşağı ineceğini metre cinsinden belirtir.
    Varsayılan değer: 0.02
    Alabileceği değerler:
        0 veya pozitif ondalıklı sayılar : Örnek: 0.02

strict_vertical: Gripper'ın dikey yönelimde tutulmasının zorunlu olup olmadığını belirler.
    Varsayılan değer: true
    Alabileceği değerler:
        true  : Dikey yönelim zorunludur.
        false : Dikey yönelim zorunlu değildir.

relax_tilt: Robotun hedef yönelimi hesaplarken eğim toleransını gevşetip gevşetmeyeceğini belirler.
    Varsayılan değer: false
    Alabileceği değerler:
        true  : Eğim toleransının gevşetilmesine izin verir.
        false : Eğim toleransını gevşetmez.

max_tilt_deg: İzin verilen maksimum eğim açısını derece cinsinden belirtir.
    Varsayılan değer: 25.0
    Alabileceği değerler:
        0 veya pozitif ondalıklı sayılar : Örnek: 15.0

j2_offset_deg: Robotun J2 eklemine uygulanacak açı düzeltmesini derece cinsinden belirtir.
    Varsayılan değer: 10.0
    Alabileceği değerler:
        Pozitif veya negatif ondalıklı sayılar : Örnek: 10.0

j4_offset_deg: Robotun J4 eklemine uygulanacak açı düzeltmesini derece cinsinden belirtir.
    Varsayılan değer: 3.0
    Alabileceği değerler:
        Pozitif veya negatif ondalıklı sayılar : Örnek: 4.0

j2: Arayüzde J2 kontrol butonlarının gösterilip gösterilmeyeceğini belirler.
    Varsayılan değer: false
    Alabileceği değerler:
        true  : J2 kontrol butonları görünür.
        false : J2 kontrol butonları gizlenir.

gripper: Arayüzde gripper kontrol bileşenlerinin gösterilip gösterilmeyeceğini belirler.
    Varsayılan değer: false
    Alabileceği değerler:
        true  : Gripper kontrol arayüzü görünür.
        false : Gripper kontrol arayüzü gizlenir.
    NOT:
        Bu parametre gripper'ın fiziksel hareketlerini devre dışı bırakmaz.
        Yalnızca arayüzdeki kontrol bileşenlerinin görünürlüğünü etkiler.

remote_cmd: Robot üzerinde SSH bağlantısı aracılığıyla çalıştırılacak komutu belirtir.
    Varsayılan değer: "python3 /tmp/run_joints.py {file} --speed 12; rm -f {file}"
    Alabileceği değerler:
        Robot üzerinde çalıştırılabilecek geçerli bir terminal komutu.
        {file} ifadesi gönderilen dosyanın yolu ile değiştirilir.

"""