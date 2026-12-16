"""
Hedef noktayı seçer, hedef küpü MoveIt sahnesine ekler ve robot kolu için
çarpışma kontrollü bir yaklaşma ve Kartezyen iniş yörüngesi planlar.
Uç elemanın dikeyliğini doğrular; plan geçerliyse hedefe gider, bekler ve
başlangıç pozisyonuna döner.
"""

import math
import random
import time

import rclpy
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import Pose, PoseStamped
from moveit_msgs.msg import (
    CollisionObject,
    ObjectColor,
    PlanningScene,
    RobotState,
)
from moveit_msgs.srv import (
    ApplyPlanningScene,
    GetCartesianPath,
    GetPositionFK,
    GetPositionIK,
    GetStateValidity,
)
from rclpy.action import ActionClient
from rclpy.node import Node
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import ColorRGBA
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint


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

HOME_Q = [0.0] * len(JOINTS)

CONTINUOUS_JOINTS = {'joint6output_to_joint6'}

CUBE_ID = 'target_cube'


def wrapNear(value, reference):
    delta = (float(value) - float(reference) + math.pi) % (2.0 * math.pi) - math.pi
    return float(reference) + delta


def lerpPath(start, end, steps=12):
    n = max(1, int(steps))

    return [
        [
            a + (i / n) * (b - a)
            for a, b in zip(start, end)
        ]
        for i in range(0, n + 1)
    ]


def multiplyQuat(q1, q2):
    x1, y1, z1, w1 = q1
    x2, y2, z2, w2 = q2

    return (
        w1*x2 + x1*w2 + y1*z2 - z1*y2,
        w1*y2 - x1*z2 + y1*w2 + z1*x2,
        w1*z2 + x1*y2 - y1*x2 + z1*w2,
        w1*w2 - x1*x2 - y1*y2 - z1*z2,
    )


def quatAxisY(deg):
    half = math.radians(deg) * 0.5
    return (0.0, math.sin(half), 0.0, math.cos(half))


def det3(m):
    return (
        m[0][0] * (m[1][1]*m[2][2] - m[1][2]*m[2][1])
        - m[0][1] * (m[1][0]*m[2][2] - m[1][2]*m[2][0])
        + m[0][2] * (m[1][0]*m[2][1] - m[1][1]*m[2][0])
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
        s = math.sqrt(
            1.0 + m[0][0] - m[1][1] - m[2][2]
        ) * 2.0
        return (
            0.25 * s,
            (m[0][1] + m[1][0]) / s,
            (m[0][2] + m[2][0]) / s,
            (m[2][1] - m[1][2]) / s,
        )

    if m[1][1] > m[2][2]:
        s = math.sqrt(
            1.0 + m[1][1] - m[0][0] - m[2][2]
        ) * 2.0
        return (
            (m[0][1] + m[1][0]) / s,
            0.25 * s,
            (m[1][2] + m[2][1]) / s,
            (m[0][2] - m[2][0]) / s,
        )

    s = math.sqrt(
        1.0 + m[2][2] - m[0][0] - m[1][1]
    ) * 2.0

    return (
        (m[0][2] + m[2][0]) / s,
        (m[1][2] + m[2][1]) / s,
        0.25 * s,
        (m[1][0] - m[0][1]) / s,
    )


def makeCandidates():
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
            candidates.append(
                multiplyQuat(q_tilt, q_base)
            )

    return candidates


def cross(u, v):
    return (
        u[1]*v[2] - u[2]*v[1],
        u[2]*v[0] - u[0]*v[2],
        u[0]*v[1] - u[1]*v[0],
    )


def rotateVecByQuat(vec, quat):
    vx, vy, vz = float(vec[0]), float(vec[1]), float(vec[2])
    qx, qy, qz, qw = quat

    norm = math.sqrt(
        qx*qx + qy*qy + qz*qz + qw*qw
    )

    if norm > 0.0:
        qx, qy, qz, qw = (
            qx/norm, qy/norm, qz/norm, qw/norm
        )

    u = (qx, qy, qz)
    v = (vx, vy, vz)

    uv = cross(u, v)
    uuv = cross(u, uv)

    return (
        vx + 2.0*(qw*uv[0] + uuv[0]),
        vy + 2.0*(qw*uv[1] + uuv[1]),
        vz + 2.0*(qw*uv[2] + uuv[2]),
    )


def axisVector(axis_str):
    mapping = {
        '+x': (1.0, 0.0, 0.0),
        '-x': (-1.0, 0.0, 0.0),
        '+y': (0.0, 1.0, 0.0),
        '-y': (0.0, -1.0, 0.0),
        '+z': (0.0, 0.0, 1.0),
        '-z': (0.0, 0.0, -1.0),
    }

    key = axis_str.strip().lower()

    if key not in mapping:
        raise ValueError(
            f'Gecersiz eksen tanimi: {axis_str}'
        )

    return mapping[key]


class CartesianApproachNode(Node):

    def __init__(self):
        super().__init__('cartesian_approach')

        param_defs = [
            ('group', 'arm_group'),
            ('ee_link', 'tool'),
            ('frame', 'joint1'),

            ('random', True),
            ('cycles', 0),

            ('r_min', 0.10),
            ('r_max', 0.26),
            ('z_min', 0.0),
            ('z_max', 0.25),
            ('max_reach', 0.28),

            ('theta_min_deg', -165.0),
            ('theta_max_deg', 165.0),

            ('ik_timeout', 0.3),
            ('spawn_max_attempts', 40),
            ('reachable_probability', 0.9),

            ('check_points', 0),

            ('hold_time', 3.0),
            ('pause_time', 2.0),
            ('move_duration', 5.0),
            ('approach_len', 0.08),

            ('cube_size', 0.04),
            ('cube_z_offset', -0.02),

            ('tool_axis', '+z'),
            ('verify_vertical', True),
            ('tilt_tolerance_deg', 3.0),

            ('publish_joint_states', False),
            ('trajectory_action', '/arm_group_controller/follow_joint_trajectory'),

            ('debug', False),
        ]

        for name, default_val in param_defs:
            self.declare_parameter(name, default_val)

        self.group = str(self.get_parameter('group').value)
        self.ee_link = str(self.get_parameter('ee_link').value)
        self.frame = str(self.get_parameter('frame').value)

        self.random_mode = bool(
            self.get_parameter('random').value
        )

        self.cycles = int(
            self.get_parameter('cycles').value
        )

        self.r_min = float(
            self.get_parameter('r_min').value
        )

        self.r_max = float(
            self.get_parameter('r_max').value
        )

        self.z_min = float(
            self.get_parameter('z_min').value
        )

        self.z_max = float(
            self.get_parameter('z_max').value
        )

        self.max_reach = float(
            self.get_parameter('max_reach').value
        )

        self.theta_min_deg = float(
            self.get_parameter('theta_min_deg').value
        )

        self.theta_max_deg = float(
            self.get_parameter('theta_max_deg').value
        )

        self.ik_timeout = float(
            self.get_parameter('ik_timeout').value
        )

        self.spawn_max_attempts = max(
            1,
            int(self.get_parameter('spawn_max_attempts').value)
        )

        self.reachable_probability = min(
            1.0,
            max(
                0.0,
                float(
                    self.get_parameter(
                        'reachable_probability'
                    ).value
                )
            )
        )

        self.check_points = max(
            0,
            int(self.get_parameter('check_points').value)
        )

        self.hold_time = float(
            self.get_parameter('hold_time').value
        )

        self.pause_time = float(
            self.get_parameter('pause_time').value
        )

        self.move_duration = max(
            0.05,
            float(self.get_parameter('move_duration').value)
        )

        self.approach_len = float(
            self.get_parameter('approach_len').value
        )

        self.cube_size = max(
            0.005,
            float(self.get_parameter('cube_size').value)
        )

        self.cube_z_offset = float(
            self.get_parameter('cube_z_offset').value
        )

        self.tool_axis = str(
            self.get_parameter('tool_axis').value
        )

        self.verify_vertical = bool(
            self.get_parameter('verify_vertical').value
        )

        self.tilt_tolerance_deg = float(
            self.get_parameter('tilt_tolerance_deg').value
        )

        self.publish_joint_states = bool(
            self.get_parameter('publish_joint_states').value
        )

        self.trajectory_action = str(
            self.get_parameter('trajectory_action').value
        )

        self.debug = bool(
            self.get_parameter('debug').value
        )

        if self.r_min < 0.0 or self.r_max < self.r_min:
            raise ValueError('r_min ve r_max degerlerini kontrol edin.')

        if self.z_max < self.z_min:
            raise ValueError('z_min ve z_max degerlerini kontrol edin.')

        if self.max_reach <= 0.0:
            raise ValueError('max_reach pozitif olmalidir.')

        if self.theta_max_deg < self.theta_min_deg:
            raise ValueError('Acilari kontrol edin.')

        if self.r_min > self.max_reach:
            raise ValueError('r_min, max_reach degerinden buyuk olamaz.')

        self.current = {
            j: 0.0 for j in JOINTS
        }

        self.successful_solutions = []
        self.candidates = makeCandidates()

        self.state_synced = False

        self.js_sub = self.create_subscription(
            JointState,
            '/joint_states',
            self._onJointStates,
            10
        )

        self.js_pub = None
        self.js_timer = None

        if self.publish_joint_states:
            self.js_pub = self.create_publisher(
                JointState,
                '/joint_states',
                10
            )

            self.js_timer = self.create_timer(
                1.0 / 100.0,
                self.publishJointStates
            )

        self.traj_client = ActionClient(
            self,
            FollowJointTrajectory,
            self.trajectory_action
        )

        self.ik_cli = self.create_client(
            GetPositionIK,
            '/compute_ik'
        )

        self.fk_cli = self.create_client(
            GetPositionFK,
            '/compute_fk'
        )

        self.cart_cli = self.create_client(
            GetCartesianPath,
            '/compute_cartesian_path'
        )

        self.scene_cli = self.create_client(
            ApplyPlanningScene,
            '/apply_planning_scene'
        )

        self.valid_cli = self.create_client(
            GetStateValidity,
            '/check_state_validity'
        )

    def _applyPlanningScene(self, scene_msg):
        req = ApplyPlanningScene.Request()
        req.scene = scene_msg
        res = self.callService(self.scene_cli, req, timeout=5.0)
        return res is not None and bool(res.success)

    def spawnCubeAtTarget(self, target):
        cube_obj = CollisionObject()
        cube_obj.header.frame_id = self.frame
        cube_obj.header.stamp = self.get_clock().now().to_msg()
        cube_obj.id = CUBE_ID
        cube_obj.operation = CollisionObject.ADD

        primitive = SolidPrimitive()
        primitive.type = SolidPrimitive.BOX
        primitive.dimensions = [self.cube_size, self.cube_size, self.cube_size]

        pose = Pose()
        pose.position.x = float(target[0])
        pose.position.y = float(target[1])
        pose.position.z = float(target[2]) + self.cube_z_offset
        pose.orientation.w = 1.0

        cube_obj.primitives = [primitive]
        cube_obj.primitive_poses = [pose]

        scene = PlanningScene()
        scene.is_diff = True
        scene.world.collision_objects = [cube_obj]
        scene.object_colors = [
            ObjectColor(
                id=CUBE_ID,
                color=ColorRGBA(r=1.0, g=0.1, b=0.1, a=1.0),
            )
        ]

        return self._applyPlanningScene(scene)

    def removeCube(self):
        cube_obj = CollisionObject()
        cube_obj.header.frame_id = self.frame
        cube_obj.header.stamp = self.get_clock().now().to_msg()
        cube_obj.id = CUBE_ID
        cube_obj.operation = CollisionObject.REMOVE

        scene = PlanningScene()
        scene.is_diff = True
        scene.world.collision_objects = [cube_obj]

        return self._applyPlanningScene(scene)

    def _onJointStates(self, msg):
        if self.publish_joint_states and self.state_synced:
            return

        name_to_pos = dict(
            zip(msg.name, msg.position)
        )

        ref = self.getJointList() if self.state_synced else None

        for joint_name in JOINTS:
            if joint_name in name_to_pos:
                val = float(name_to_pos[joint_name])
                if ref is not None and joint_name in CONTINUOUS_JOINTS:
                    val = wrapNear(val, self.current[joint_name])
                self.current[joint_name] = val

        self.state_synced = True

    def publishJointStates(self):
        if not self.publish_joint_states or self.js_pub is None:
            return

        if not self.state_synced:
            return

        msg = JointState()

        msg.header.stamp = self.get_clock().now().to_msg()

        msg.name = JOINTS + WHEELS

        msg.position = (
            [self.current[j] for j in JOINTS]
            + [0.0] * len(WHEELS)
        )

        self.js_pub.publish(msg)

    def syncInitialState(self, timeout=5.0):
        deadline = time.monotonic() + max(0.0, float(timeout))

        while rclpy.ok() and time.monotonic() < deadline and not self.state_synced:
            rclpy.spin_once(
                self,
                timeout_sec=0.05
            )

        if not self.state_synced:
            self.get_logger().warn(
                '/joint_states alinamadi; sifir pozisyonundan baslaniyor.'
            )

        self.state_synced = True

    def spinFor(self, sec):
        if sec <= 0.0:
            return

        deadline = time.monotonic() + sec

        while time.monotonic() < deadline and rclpy.ok():
            rclpy.spin_once(
                self,
                timeout_sec=0.02
            )

    def _smoothMonotonicPath(self, pts):
        if len(pts) <= 2:
            return pts

        smoothed = [list(pts[0])]

        for i in range(1, len(pts) - 1):
            prev_q = smoothed[-1]
            curr_q = pts[i]
            next_q = pts[i + 1]

            avg_q = [
                0.25 * p + 0.5 * c + 0.25 * n
                for p, c, n in zip(prev_q, curr_q, next_q)
            ]

            clamped_q = []
            for a_val, c_val, p_val, n_val in zip(avg_q, curr_q, prev_q, next_q):
                lo = min(p_val, c_val, n_val)
                hi = max(p_val, c_val, n_val)
                clamped_q.append(min(hi, max(lo, a_val)))

            smoothed.append(clamped_q)

        smoothed.append(list(pts[-1]))
        return smoothed

    def _buildTrajectoryMsg(self, pts, duration):
        traj = JointTrajectory()
        traj.joint_names = list(JOINTS)

        if not pts:
            return traj

        cum = [0.0]
        for a, b in zip(pts, pts[1:]):
            cum.append(
                cum[-1] + math.sqrt(sum((x - y) ** 2 for x, y in zip(a, b)))
            )

        total_len = cum[-1]
        total_dur = max(0.05, float(duration))
        n = len(pts)

        for i, q in enumerate(pts):
            if i == 0:
                t_sec = 0.0
            elif i == n - 1:
                t_sec = total_dur
            elif total_len > 1e-9:
                u = cum[i] / total_len
                t_sec = total_dur * u
            else:
                t_sec = total_dur * (i / max(1, n - 1))

            pt_msg = JointTrajectoryPoint()
            pt_msg.positions = [float(x) for x in q]
            pt_msg.time_from_start = self._timeoutToDuration(t_sec)
            traj.points.append(pt_msg)

        return traj

    def _sendTrajectoryAndWait(self, pts, duration):
        if not pts:
            return True

        if not self.traj_client.wait_for_server(timeout_sec=5.0):
            self.get_logger().error(
                f'Trajectory action sunucusu bulunamadi: {self.trajectory_action}'
            )
            return False

        traj_msg = self._buildTrajectoryMsg(pts, duration)
        goal_msg = FollowJointTrajectory.Goal()
        goal_msg.trajectory = traj_msg

        send_future = self.traj_client.send_goal_async(goal_msg)
        rclpy.spin_until_future_complete(
            self,
            send_future,
            timeout_sec=10.0
        )

        goal_handle = send_future.result()
        if goal_handle is None or not goal_handle.accepted:
            self.get_logger().error('Trajectory goal reddedildi.')
            return False

        wait_sec = max(10.0, float(duration) + 10.0)
        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(
            self,
            result_future,
            timeout_sec=wait_sec
        )

        res_wrap = result_future.result()
        if res_wrap is None:
            self.get_logger().error('Trajectory sonucu alinamadi.')
            return False

        if res_wrap.result.error_code != 0:
            self.get_logger().error(
                f'Trajectory hata kodu: {res_wrap.result.error_code}'
            )
            return False

        return True

    def playDuration(self, path, duration):
        if not path:
            return

        pts = [
            [float(x) for x in pt]
            for pt in path
        ]

        start_q = self.getJointList()
        if max(abs(a - b) for a, b in zip(pts[0], start_q)) > 1e-9:
            pts.insert(0, start_q)

        pts = self._smoothMonotonicPath(pts)

        if len(pts) == 1:
            self.current = dict(
                zip(JOINTS, pts[0])
            )
            self.spinFor(max(0.0, duration))
            return

        total_dur = max(0.05, float(duration))

        if self.publish_joint_states:
            cum = [0.0]
            for a, b in zip(pts, pts[1:]):
                cum.append(
                    cum[-1] + math.sqrt(sum((x - y) ** 2 for x, y in zip(a, b)))
                )

            total_len = cum[-1]

            if total_len < 1e-9:
                self.current = dict(
                    zip(JOINTS, pts[-1])
                )
                self.spinFor(total_dur)
                return

            t0 = time.monotonic()
            seg = 0

            while rclpy.ok():
                elapsed = time.monotonic() - t0
                u = min(1.0, elapsed / total_dur)

                s = u * u * u * (u * (u * 6.0 - 15.0) + 10.0)

                target_len = s * total_len

                while seg < len(pts) - 2 and cum[seg + 1] < target_len:
                    seg += 1
                while seg > 0 and cum[seg] > target_len:
                    seg -= 1

                seg_len = cum[seg + 1] - cum[seg]
                local_t = 0.0 if seg_len < 1e-12 else (target_len - cum[seg]) / seg_len
                local_t = min(1.0, max(0.0, local_t))

                q = [a + local_t * (b - a) for a, b in zip(pts[seg], pts[seg + 1])]
                self.current = dict(
                    zip(JOINTS, q)
                )

                if u >= 1.0:
                    break

                rclpy.spin_once(
                    self,
                    timeout_sec=0.005
                )

            self.current = dict(
                zip(JOINTS, pts[-1])
            )
            return

        ok = self._sendTrajectoryAndWait(pts, total_dur)
        if ok:
            self.current = dict(
                zip(JOINTS, pts[-1])
            )
            self.spinFor(0.15)

    def playSequence(self, paths, duration):
        merged = []

        for path in paths:
            if not path:
                continue

            pts = [[float(x) for x in pt] for pt in path]

            if merged and max(abs(a - b) for a, b in zip(merged[-1], pts[0])) < 1e-9:
                pts = pts[1:]

            merged.extend(pts)

        if merged:
            self.playDuration(merged, duration)

    def alignToReference(self, q, reference):
        return [
            wrapNear(v, r) if name in CONTINUOUS_JOINTS else float(v)
            for name, v, r in zip(JOINTS, q, reference)
        ]

    def getJointList(self):
        return [
            float(self.current[j])
            for j in JOINTS
        ]

    def callService(self, client, request, timeout=5.0):
        future = client.call_async(request)

        rclpy.spin_until_future_complete(
            self,
            future,
            timeout_sec=timeout
        )

        return future.result()

    def buildRobotState(self, joints_input):
        rs = RobotState()

        if isinstance(joints_input, dict):
            names = list(joints_input.keys())

            positions = [
                float(v)
                for v in joints_input.values()
            ]

        elif isinstance(joints_input, (list, tuple)):
            names = list(
                JOINTS[:len(joints_input)]
            )

            positions = [
                float(v)
                for v in joints_input
            ]

        else:
            raise TypeError(
                f'Desteklenmeyen eklem tipi: '
                f'{type(joints_input).__name__}'
            )

        rs.joint_state.name = names
        rs.joint_state.position = positions

        return rs

    def buildPose(self, xyz, quat):
        pose = Pose()

        pose.position.x = float(xyz[0])
        pose.position.y = float(xyz[1])
        pose.position.z = float(xyz[2])

        pose.orientation.x = float(quat[0])
        pose.orientation.y = float(quat[1])
        pose.orientation.z = float(quat[2])
        pose.orientation.w = float(quat[3])

        return pose

    def _timeoutToDuration(self, sec):
        sec_clamped = max(0.0, float(sec))

        whole_sec = int(math.floor(sec_clamped))

        nanosec = int(
            round((sec_clamped - whole_sec) * 1e9)
        )

        if nanosec >= 1_000_000_000:
            whole_sec += 1
            nanosec -= 1_000_000_000

        return Duration(
            sec=whole_sec,
            nanosec=nanosec
        )

    def computeIk(self, xyz, quat, seed):
        req = GetPositionIK.Request()

        ik_req = req.ik_request

        ik_req.group_name = self.group
        ik_req.ik_link_name = self.ee_link

        ik_req.pose_stamped = PoseStamped()

        ik_req.pose_stamped.header.frame_id = self.frame

        ik_req.pose_stamped.header.stamp = (
            self.get_clock().now().to_msg()
        )

        ik_req.pose_stamped.pose = self.buildPose(
            xyz,
            quat
        )

        ik_req.robot_state = self.buildRobotState(seed)

        ik_req.avoid_collisions = True

        ik_req.timeout = self._timeoutToDuration(
            self.ik_timeout
        )

        res = self.callService(
            self.ik_cli,
            req,
            timeout=max(5.0, self.ik_timeout + 1.0)
        )

        if res is None or res.error_code.val != 1:
            return None

        sol_map = dict(
            zip(
                res.solution.joint_state.name,
                res.solution.joint_state.position
            )
        )

        if not all(j in sol_map for j in JOINTS):
            return None

        return [
            float(sol_map[j])
            for j in JOINTS
        ]

    def computeFk(self, q):
        req = GetPositionFK.Request()

        req.header.frame_id = self.frame

        req.header.stamp = (
            self.get_clock().now().to_msg()
        )

        req.fk_link_names = [self.ee_link]

        req.robot_state = self.buildRobotState(
            list(q)
        )

        res = self.callService(
            self.fk_cli,
            req,
            timeout=5.0
        )

        if (
            res is None
            or res.error_code.val != 1
            or not res.pose_stamped
        ):
            return None

        return res.pose_stamped[0]

    def checkVertical(self, pose_stamped):
        if not self.verify_vertical:
            return True, 0.0

        if pose_stamped is None:
            return False, 180.0

        ori = pose_stamped.pose.orientation

        quat = (
            ori.x,
            ori.y,
            ori.z,
            ori.w
        )

        local_axis = axisVector(self.tool_axis)

        world_axis = rotateVecByQuat(
            local_axis,
            quat
        )

        target_dir = (0.0, 0.0, -1.0)

        norm_w = math.sqrt(
            sum(c*c for c in world_axis)
        )

        if norm_w < 1e-9:
            return False, 180.0

        dot = sum(
            a*b
            for a, b in zip(world_axis, target_dir)
        ) / norm_w

        dot = min(
            1.0,
            max(-1.0, dot)
        )

        angle_deg = math.degrees(
            math.acos(dot)
        )

        return (
            angle_deg <= self.tilt_tolerance_deg,
            angle_deg
        )

    def computeCartesian(self, start_q, target_xyz, quat):
        req = GetCartesianPath.Request()

        req.header.frame_id = self.frame

        req.header.stamp = (
            self.get_clock().now().to_msg()
        )

        req.start_state = self.buildRobotState(
            list(start_q)
        )

        req.group_name = self.group
        req.link_name = self.ee_link

        req.waypoints = [
            self.buildPose(target_xyz, quat)
        ]

        req.max_step = 0.005
        req.jump_threshold = 0.0
        req.avoid_collisions = True

        res = self.callService(
            self.cart_cli,
            req,
            timeout=10.0
        )

        if res is None:
            return None

        if (
            res.error_code.val != 1
            or abs(res.fraction - 1.0) > 1e-6
        ):
            return None

        jt = res.solution.joint_trajectory

        if not jt.points:
            return None

        try:
            indices = [
                list(jt.joint_names).index(j)
                for j in JOINTS
            ]

        except ValueError:
            return None

        raw_pts = [
            [
                float(pt.positions[idx])
                for idx in indices
            ]
            for pt in jt.points
        ]

        aligned_pts = [list(raw_pts[0])]
        for pt in raw_pts[1:]:
            aligned_pts.append(
                self.alignToReference(pt, aligned_pts[-1])
            )

        return aligned_pts

    def checkValidity(self, q):
        req = GetStateValidity.Request()

        req.group_name = ''

        req.robot_state = self.buildRobotState(
            list(q)
        )

        res = self.callService(
            self.valid_cli,
            req,
            timeout=5.0
        )

        if res is None:
            raise RuntimeError(
                '/check_state_validity yanit vermedi'
            )

        pairs = sorted({
            f'{c.contact_body_1} <-> {c.contact_body_2}'
            for c in res.contacts
        })

        return bool(res.valid), pairs

    def checkPath(self, path):
        n = len(path)

        if n == 0:
            return True, 1.0, []

        if self.check_points <= 0 or self.check_points >= n:
            indices = list(range(n))

        elif self.check_points == 1:
            indices = [0]

        else:
            indices = sorted({
                round(
                    i * (n - 1) / (self.check_points - 1)
                )
                for i in range(self.check_points)
            })

        denom = max(1, n - 1)

        for idx in indices:
            valid, pairs = self.checkValidity(
                path[idx]
            )

            if not valid:
                return False, idx / denom, pairs

        return True, 1.0, []

    def randomTarget(self):
        theta_min = math.radians(
            self.theta_min_deg
        )

        theta_max = math.radians(
            self.theta_max_deg
        )

        for _ in range(1000):

            r_sq = random.uniform(
                self.r_min ** 2,
                self.r_max ** 2
            )

            r = math.sqrt(r_sq)

            theta = random.uniform(
                theta_min,
                theta_max
            )

            z = random.uniform(
                self.z_min,
                self.z_max
            )

            x = r * math.cos(theta)
            y = r * math.sin(theta)

            distance = math.sqrt(
                x*x + y*y + z*z
            )

            if distance <= self.max_reach:

                return (
                    round(x, 3),
                    round(y, 3),
                    round(z, 3)
                )

        raise RuntimeError(
            'Gecerli hedef uretilemedi. '
            'Calisma alani parametrelerini kontrol edin.'
        )

    def selectTarget(self, cycle_num):
        last_reason = 'IK veya Cartesian yol bulunamadi'

        for attempt in range(
            1,
            self.spawn_max_attempts + 1
        ):

            target = self.randomTarget()

            prefer_reachable = (
                random.random()
                <= self.reachable_probability
            )

            ok, reason = self.probeTarget(
                cycle_num=cycle_num,
                attempt=attempt,
                target=target,
                prefer_reachable=prefer_reachable
            )

            if ok:
                return target, ''

            last_reason = reason

        return None, last_reason

    def probeTarget(
        self,
        cycle_num,
        attempt,
        target,
        prefer_reachable
    ):
        seeds = [
            self.getJointList(),
            list(HOME_Q)
        ]

        for sol in reversed(
            self.successful_solutions[-5:]
        ):
            seeds.append(list(sol))

        down_quat = (1.0, 0.0, 0.0, 0.0)

        quat_list = [down_quat] + [
            q for q in self.candidates
            if q != down_quat
        ]

        ik_found = False
        tilt_rejected = False

        for quat in quat_list:

            for seed_idx, seed_q in enumerate(seeds):

                sol_q = self.computeIk(
                    target,
                    quat,
                    seed_q
                )

                if sol_q is None:
                    if self.debug:
                        self.get_logger().debug(
                            f'#{cycle_num} deneme {attempt}: '
                            f'IK reddedildi (seed #{seed_idx})'
                        )
                    continue

                ik_found = True

                fk_pose = self.computeFk(sol_q)

                vert_ok, err_deg = self.checkVertical(
                    fk_pose
                )

                if not vert_ok:
                    tilt_rejected = True

                    if self.debug:
                        self.get_logger().debug(
                            f'Dikeylik reddedildi: '
                            f'{err_deg:.2f} derece'
                        )

                    continue

                cart_path = self.computeCartesian(
                    sol_q,
                    target,
                    quat
                )

                if cart_path is None:
                    if self.debug:
                        self.get_logger().debug(
                            'Cartesian yol tamamlanamadi.'
                        )
                    continue

                return True, ''

        if tilt_rejected and not ik_found:
            return False, 'IK ve dikeylik kosulu saglanamadi'

        if tilt_rejected:
            return False, 'Dikeylik toleransi asildi veya yol tamamlanamadi'

        if ik_found:
            return False, 'Cartesian yol tamamlanamadi'

        return False, 'IK cozumu bulunamadi'

    def planTrajectory(self, target):
        home_valid, home_pairs = self.checkValidity(
            HOME_Q
        )

        if not home_valid:
            return {
                'ok': False,
                'reason': 'collision',
                'where': 'home pozisyonu',
                'pairs': home_pairs
            }

        start_q = self.getJointList()

        start_valid, start_pairs = self.checkValidity(
            start_q
        )

        if not start_valid:
            return {
                'ok': False,
                'reason': 'collision',
                'where': 'mevcut pozisyon',
                'pairs': start_pairs
            }

        seeds = [
            list(start_q),
            list(HOME_Q)
        ]

        for sol in reversed(
            self.successful_solutions[-5:]
        ):
            seeds.append(list(sol))

        down_quat = (1.0, 0.0, 0.0, 0.0)

        quat_list = [down_quat] + [
            q for q in self.candidates
            if q != down_quat
        ]

        first_collision = None

        for quat in quat_list:

            approach_z = max(
                self.z_min,
                target[2] + self.approach_len
            )

            pre_target = (
                target[0],
                target[1],
                approach_z
            )

            for seed_q in seeds:

                q_goal = self.computeIk(
                    target,
                    quat,
                    seed_q
                )

                if q_goal is None:
                    continue

                q_goal = self.alignToReference(q_goal, seed_q)

                fk_pose = self.computeFk(q_goal)

                vert_ok, err_deg = self.checkVertical(
                    fk_pose
                )

                if not vert_ok:
                    continue

                goal_valid, goal_pairs = self.checkValidity(
                    q_goal
                )

                if not goal_valid:
                    if first_collision is None:
                        first_collision = (
                            'hedef poz',
                            goal_pairs
                        )
                    continue

                q_pre_raw = self.computeIk(
                    pre_target,
                    quat,
                    q_goal
                )
                q_pre = (
                    self.alignToReference(q_pre_raw, q_goal)
                    if q_pre_raw is not None
                    else q_goal
                )

                pre_valid, pre_pairs = self.checkValidity(
                    q_pre
                )

                if not pre_valid:
                    if first_collision is None:
                        first_collision = (
                            'hazir poz',
                            pre_pairs
                        )
                    continue

                to_pre_path = lerpPath(
                    start_q,
                    q_pre,
                    steps=12
                )

                ok_pre, frac_pre, pairs_pre = self.checkPath(
                    to_pre_path
                )

                if not ok_pre:
                    if first_collision is None:
                        first_collision = (
                            f'hazir poza giderken '
                            f'(%{frac_pre * 100:.0f})',
                            pairs_pre
                        )
                    continue

                cart_path = self.computeCartesian(
                    q_pre,
                    target,
                    quat
                )

                if cart_path is None:
                    cart_path = lerpPath(
                        q_pre,
                        q_goal,
                        steps=15
                    )

                elif not cart_path:
                    cart_path = [q_goal]

                ok_cart, frac_cart, pairs_cart = self.checkPath(
                    cart_path
                )

                if not ok_cart:
                    if first_collision is None:
                        first_collision = (
                            f'Cartesian yolda '
                            f'(%{frac_cart * 100:.0f})',
                            pairs_cart
                        )
                    continue

                return_path = list(
                    reversed(cart_path)
                )

                ok_ret, frac_ret, pairs_ret = self.checkPath(
                    return_path
                )

                if not ok_ret:
                    if first_collision is None:
                        first_collision = (
                            f'geri donus yolunda '
                            f'(%{frac_ret * 100:.0f})',
                            pairs_ret
                        )
                    continue

                return {
                    'ok': True,
                    'q_pre': q_pre,
                    'q_goal': q_goal,
                    'to_pre_path': to_pre_path,
                    'cart_path': cart_path,
                    'return_path': return_path
                }

        if first_collision is not None:
            return {
                'ok': False,
                'reason': 'collision',
                'where': first_collision[0],
                'pairs': first_collision[1]
            }

        return {
            'ok': False,
            'reason': 'unreachable'
        }

    def reportCollision(
        self,
        cycle_num,
        where,
        target,
        pairs
    ):
        x, y, z = target

        self.get_logger().error(
            f'#{cycle_num} CARPISMA ({where}): '
            f'hedef ({x:.3f}, {y:.3f}, {z:.3f}) '
            f'[{self.frame}]'
        )

        for pair in pairs:
            self.get_logger().error(
                f'  {pair}'
            )

    def returnHome(self, cycle_num, return_path):
        anchor = (
            [float(x) for x in return_path[-1]]
            if return_path else self.getJointList()
        )

        home_target = [
            wrapNear(h, a) if j in CONTINUOUS_JOINTS else float(h)
            for j, h, a in zip(JOINTS, HOME_Q, anchor)
        ]

        to_home = lerpPath(anchor, home_target, steps=15)

        self.playSequence([return_path, to_home], self.move_duration)

        self.current = dict(
            zip(JOINTS, home_target)
        )

        if self.debug:
            self.get_logger().debug(
                f'#{cycle_num} Home pozisyonuna donuldu.'
            )

    def runCycle(self, cycle_num):
        target, fail_reason = self.selectTarget(
            cycle_num
        )

        if target is None:
            self.get_logger().warn(
                f'#{cycle_num} Hedef secilemedi '
                f'({self.spawn_max_attempts} deneme basarisiz: '
                f'{fail_reason}). Tur atlandi. '
                f'Kesin erisilemezlik kaniti degildir.'
            )

            return 'skipped'

        x, y, z = target

        self.get_logger().info(
            f'#{cycle_num} Hedef: '
            f'({x:.3f}, {y:.3f}, {z:.3f}) '
            f'[{self.frame}]'
        )

        self.spawnCubeAtTarget(target)

        try:
            plan = self.planTrajectory(target)

            if not plan['ok']:

                if plan['reason'] == 'collision':

                    self.reportCollision(
                        cycle_num,
                        plan['where'],
                        target,
                        plan['pairs']
                    )

                    self.spinFor(self.hold_time)

                    return 'collision'

                self.get_logger().warn(
                    f'#{cycle_num} Yorunge planlanamadi: '
                    f'({x:.3f}, {y:.3f}, {z:.3f}) '
                    f'[{self.frame}]. '
                    f'Kesin erisilemezlik kaniti degildir.'
                )

                return 'skipped'

            self.get_logger().info(
                f'#{cycle_num} Carpisma yok, hedefe gidiliyor: '
                f'({x:.3f}, {y:.3f}, {z:.3f})'
            )

            self.playSequence(
                [plan['to_pre_path'], plan['cart_path']],
                self.move_duration
            )

            self.get_logger().info(
                f'#{cycle_num} Hedefe varildi.'
            )

            self.spinFor(self.hold_time)

            self.returnHome(
                cycle_num,
                plan['return_path']
            )

            self.successful_solutions.append(
                list(plan['q_goal'])
            )

            self.spinFor(self.pause_time)

            return 'success'

        finally:
            self.removeCube()

    def runLoop(self):
        required_services = [
            (self.ik_cli, '/compute_ik'),
            (self.fk_cli, '/compute_fk'),
            (self.cart_cli, '/compute_cartesian_path'),
            (self.scene_cli, '/apply_planning_scene'),
            (self.valid_cli, '/check_state_validity'),
        ]

        for client, srv_name in required_services:

            if not client.wait_for_service(
                timeout_sec=10.0
            ):

                self.get_logger().error(
                    f'Gerekli MoveIt servisi bulunamadi: '
                    f'{srv_name}. '
                    f'move_group / demo baslatilmis mi kontrol edin.'
                )

                return

        self.syncInitialState(timeout=5.0)
        self.removeCube()

        total_cycles = 0
        success_cycles = 0
        collision_cycles = 0

        try:

            while rclpy.ok():

                if (
                    self.cycles > 0
                    and total_cycles >= self.cycles
                ):
                    break

                total_cycles += 1

                outcome = self.runCycle(
                    total_cycles
                )

                if outcome == 'success':
                    success_cycles += 1

                elif outcome == 'collision':
                    collision_cycles += 1

                if (
                    not self.random_mode
                    and self.cycles <= 0
                ):
                    break

        finally:
            self.removeCube()

            self.get_logger().info(
                f'Ozet -> Toplam tur: {total_cycles}, '
                f'Basarili tur: {success_cycles}, '
                f'Carpisma sayisi: {collision_cycles}'
            )


def main():
    rclpy.init()

    node = CartesianApproachNode()

    try:
        node.runLoop()

    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

"""
cd ~/myc280_ws
source /opt/ros/humble/setup.bash
source ~/myc280_ws/install/setup.bash
ros2 launch myc280_moveit_config demo.launch.py


cd ~/myc280_ws
source /opt/ros/humble/setup.bash
source ~/myc280_ws/install/setup.bash
ros2 run myc280_sim cartesian_approach --ros-args -p publish_joint_states:=false

"""