#!/usr/bin/env python3
"""
Seçilen tek bir nokta için üstten / yandan yaklaşımı RViz'de gösteren ROS 2 düğümü.

Ne yapar:
  1. Noktayı RViz'de işaretçi (küre + yaklaşma oku + yazı) olarak koyar.
  2. workspace_limits ile aynı mantıkla IK çözümlerini arar (radyal yön +/- yaw aralığı).
  3. Bulunan her çözüm için /check_state_validity ile çarpışma kontrolü yapar ve çarpışan
     link çiftlerini log'a yazar.
  4. Yaklaşma yolunu (ön-tutuş noktasından noktaya) /display_planned_path üzerinden RViz'de
     animasyon olarak oynatır. Birden fazla çözüm varsa sırayla gösterilir.

Çarpışma kontrolüyle çözüm bulunamazsa kontrol kapatılarak tekrar denenir ve bulunan çözüm
"çarpışmalı" olarak kırmızı işaretlenip gösterilir; böylece neden elendiği görülebilir.
"""

import math
import random

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy

from builtin_interfaces.msg import Duration
from geometry_msgs.msg import Pose, Point
from std_msgs.msg import ColorRGBA
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from moveit_msgs.srv import GetPositionIK, GetCartesianPath, GetStateValidity
from moveit_msgs.msg import PositionIKRequest, RobotState, RobotTrajectory, DisplayTrajectory
from visualization_msgs.msg import Marker, MarkerArray


def quatMultiply(q1, q2):
    x1, y1, z1, w1 = q1
    x2, y2, z2, w2 = q2
    return (
        w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
        w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
        w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
        w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
    )


class ApproachViewer(Node):
    def __init__(self):
        super().__init__('approach_viewer')

        self.declare_parameter('group_name', 'arm_group')
        self.declare_parameter('base_frame', 'base_footprint')
        self.declare_parameter('ee_link', 'tool')
        self.declare_parameter('joint_names', [
            'joint2_to_joint1', 'joint4_to_joint3', 'joint5_to_joint4',
            'joint6_to_joint5', 'joint3_to_joint2', 'joint6output_to_joint6'])
        self.declare_parameter('joint_limit', 2.8)

        # İncelenecek nokta (base_frame'e göre, metre): [x, y, z]
        self.declare_parameter('point', [0.10, 0.0, 0.0])
        # 'top', 'side' veya 'both'
        self.declare_parameter('mode', 'top')

        self.declare_parameter('yaw_count', 5)
        self.declare_parameter('yaw_range_deg', 20.0)
        self.declare_parameter('n_seeds', 30)
        self.declare_parameter('ik_timeout_ms', 200)
        self.declare_parameter('sol_tol', 0.05)
        # Her yaklaşım için gösterilecek en fazla farklı çözüm sayısı
        self.declare_parameter('max_solutions', 3)
        self.declare_parameter('avoid_collisions', True)

        # Ön-tutuş noktasının tutuş noktasına uzaklığı (üstten: yukarıda, yandan: yaklaşma ekseninin gerisinde)
        self.declare_parameter('approach_dist', 0.08)
        # Animasyonda iki yol noktası arasındaki süre (sn)
        self.declare_parameter('step_time', 0.15)
        # Çözümler arasında geçiş / animasyonu yeniden oynatma periyodu (sn)
        self.declare_parameter('replay_period_s', 6.0)
        self.declare_parameter('marker_topic', '/workspace_markers')

        self.groupName = self.get_parameter('group_name').value
        self.baseFrame = self.get_parameter('base_frame').value
        self.eeLink = self.get_parameter('ee_link').value
        self.jointNames = list(self.get_parameter('joint_names').value)
        self.jointLimit = self.get_parameter('joint_limit').value

        self.ikClient = self.create_client(GetPositionIK, '/compute_ik')
        self.cartClient = self.create_client(GetCartesianPath, '/compute_cartesian_path')
        self.validClient = self.create_client(GetStateValidity, '/check_state_validity')

        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.markerPub = self.create_publisher(
            MarkerArray, self.get_parameter('marker_topic').value, qos)
        self.displayPub = self.create_publisher(DisplayTrajectory, '/display_planned_path', 10)

        self.shows = []
        self.showIdx = 0
        self.timer = None

    # ------------------------------------------------------------------ yardımcılar
    def waitForServices(self):
        for client in (self.ikClient, self.cartClient):
            while not client.wait_for_service(timeout_sec=2.0):
                self.get_logger().info(f'{client.srv_name} bekleniyor...')
        if not self.validClient.wait_for_service(timeout_sec=3.0):
            self.get_logger().warn(
                f'{self.validClient.srv_name} bulunamadi: cakisma kontrolu raporu yapilamayacak')

    def buildSeedState(self):
        js = JointState()
        js.name = self.jointNames
        js.position = [random.uniform(-self.jointLimit, self.jointLimit) for _ in self.jointNames]
        rs = RobotState()
        rs.joint_state = js
        return rs

    def buildYawList(self, x, y):
        count = max(1, int(self.get_parameter('yaw_count').value))
        rangeRad = math.radians(float(self.get_parameter('yaw_range_deg').value))
        radial = math.atan2(y, x)
        if count == 1:
            return [radial]
        offsets = [-rangeRad + 2.0 * rangeRad * k / (count - 1) for k in range(count)]
        offsets.sort(key=abs)
        return [radial + off for off in offsets]

    def buildTopPose(self, x, y, z, yaw):
        # Alet Z ekseni dümdüz aşağı, alet düzlemi yere paralel
        p = Pose()
        p.position.x, p.position.y, p.position.z = x, y, z
        p.orientation.x = math.cos(yaw / 2.0)
        p.orientation.y = math.sin(yaw / 2.0)
        p.orientation.z = 0.0
        p.orientation.w = 0.0
        return p

    def buildSidePose(self, x, y, z, yaw):
        # Alet Z ekseni yatayda yaw yönüne bakar
        qYaw = (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))
        qPitch = (0.0, math.sin(math.pi / 4.0), 0.0, math.cos(math.pi / 4.0))
        qx, qy, qz, qw = quatMultiply(qYaw, qPitch)
        p = Pose()
        p.position.x, p.position.y, p.position.z = x, y, z
        p.orientation.x = qx
        p.orientation.y = qy
        p.orientation.z = qz
        p.orientation.w = qw
        return p

    def buildPose(self, mode, x, y, z, yaw):
        return self.buildTopPose(x, y, z, yaw) if mode == 'top' else self.buildSidePose(x, y, z, yaw)

    def preGraspPosition(self, mode, x, y, z, yaw):
        dist = float(self.get_parameter('approach_dist').value)
        if mode == 'top':
            return (x, y, z + dist)
        return (x - dist * math.cos(yaw), y - dist * math.sin(yaw), z)

    def solveIk(self, pose, seed, avoidCollisions):
        timeoutMs = max(10, int(self.get_parameter('ik_timeout_ms').value))
        req = GetPositionIK.Request()
        ikReq = PositionIKRequest()
        ikReq.group_name = self.groupName
        ikReq.ik_link_name = self.eeLink
        ikReq.avoid_collisions = avoidCollisions
        ikReq.timeout.sec = timeoutMs // 1000
        ikReq.timeout.nanosec = (timeoutMs % 1000) * 1000000
        ikReq.robot_state = seed
        ikReq.pose_stamped.header.frame_id = self.baseFrame
        ikReq.pose_stamped.pose = pose
        req.ik_request = ikReq
        fut = self.ikClient.call_async(req)
        rclpy.spin_until_future_complete(self, fut)
        res = fut.result()
        if res is not None and res.error_code.val == 1:
            return res.solution
        return None

    def findSolutions(self, x, y, z, mode, avoidCollisions):
        nSeeds = int(self.get_parameter('n_seeds').value)
        maxSol = int(self.get_parameter('max_solutions').value)
        tol = float(self.get_parameter('sol_tol').value)

        found = []
        for yaw in self.buildYawList(x, y):
            pose = self.buildPose(mode, x, y, z, yaw)
            for _ in range(nSeeds):
                sol = self.solveIk(pose, self.buildSeedState(), avoidCollisions)
                if sol is None:
                    continue
                pos = list(sol.joint_state.position)
                if any(max(abs(a - b) for a, b in zip(pos, f['pos'])) < tol for f in found):
                    continue
                found.append({'mode': mode, 'yaw': yaw, 'pose': pose, 'state': sol, 'pos': pos})
                if len(found) >= maxSol:
                    return found
        return found

    def checkValidity(self, state):
        """(valid, [çarpışan çiftler]) döner. Servis yoksa (None, [])."""
        if not self.validClient.service_is_ready():
            return None, []
        req = GetStateValidity.Request()
        req.robot_state = state
        req.group_name = self.groupName
        fut = self.validClient.call_async(req)
        rclpy.spin_until_future_complete(self, fut)
        res = fut.result()
        if res is None:
            return None, []
        pairs = sorted({f'{c.contact_body_1} <-> {c.contact_body_2}' for c in res.contacts})
        return bool(res.valid), pairs

    def retreatPath(self, state, pose, mode, yaw):
        """Tutuş noktasından ön-tutuş noktasına kartezyen yol (yaklaşmanın tersi)."""
        x, y, z = pose.position.x, pose.position.y, pose.position.z
        px, py, pz = self.preGraspPosition(mode, x, y, z, yaw)
        target = Pose()
        target.orientation = pose.orientation
        target.position.x, target.position.y, target.position.z = px, py, pz

        req = GetCartesianPath.Request()
        req.header.frame_id = self.baseFrame
        req.start_state = state
        req.group_name = self.groupName
        req.link_name = self.eeLink
        req.waypoints = [target]
        req.max_step = 0.005
        req.jump_threshold = 0.0
        req.avoid_collisions = bool(self.get_parameter('avoid_collisions').value)
        fut = self.cartClient.call_async(req)
        rclpy.spin_until_future_complete(self, fut)
        res = fut.result()
        if res is None:
            return 0.0, None
        return float(res.fraction), res.solution

    @staticmethod
    def stateWithPositions(baseState, names, positions):
        rs = RobotState()
        js = JointState()
        js.name = list(baseState.joint_state.name)
        js.position = list(baseState.joint_state.position)
        idx = {n: i for i, n in enumerate(js.name)}
        for n, p in zip(names, positions):
            if n in idx:
                js.position[idx[n]] = p
        rs.joint_state = js
        return rs

    @staticmethod
    def positionsFor(state, names):
        idx = {n: i for i, n in enumerate(state.joint_state.name)}
        return [state.joint_state.position[idx[n]] for n in names if n in idx]

    def buildDisplay(self, sol, retreatTraj):
        """Ön-tutuş -> tutuş yönünde animasyon: kartezyen geri çekilme yolunu tersine çevirir."""
        stepTime = float(self.get_parameter('step_time').value)
        names = list(self.jointNames)
        pts = []
        if retreatTraj is not None and retreatTraj.joint_trajectory.points:
            names = list(retreatTraj.joint_trajectory.joint_names)
            pts = [list(p.positions) for p in retreatTraj.joint_trajectory.points]
            pts.reverse()
        if not pts:
            pts = [self.positionsFor(sol, names)]

        traj = JointTrajectory()
        traj.joint_names = names
        for i, positions in enumerate(pts):
            pt = JointTrajectoryPoint()
            pt.positions = positions
            t = i * stepTime
            pt.time_from_start = Duration(sec=int(t), nanosec=int((t - int(t)) * 1e9))
            traj.points.append(pt)

        rt = RobotTrajectory()
        rt.joint_trajectory = traj
        disp = DisplayTrajectory()
        disp.trajectory_start = self.stateWithPositions(sol, names, pts[0])
        disp.trajectory = [rt]
        return disp

    # ------------------------------------------------------------------ işaretçiler
    def buildMarkers(self, point, prePoint, label, color):
        px, py, pz = point
        sphere = Marker()
        sphere.header.frame_id = self.baseFrame
        sphere.ns = 'approach_viewer'
        sphere.id = 0
        sphere.type = Marker.SPHERE
        sphere.action = Marker.ADD
        sphere.pose.position.x, sphere.pose.position.y, sphere.pose.position.z = px, py, pz
        sphere.pose.orientation.w = 1.0
        sphere.scale.x = sphere.scale.y = sphere.scale.z = 0.03
        sphere.color = color

        markers = [sphere]

        if prePoint is not None:
            arrow = Marker()
            arrow.header.frame_id = self.baseFrame
            arrow.ns = 'approach_viewer'
            arrow.id = 1
            arrow.type = Marker.ARROW
            arrow.action = Marker.ADD
            arrow.pose.orientation.w = 1.0
            arrow.points = [Point(x=prePoint[0], y=prePoint[1], z=prePoint[2]),
                            Point(x=px, y=py, z=pz)]
            arrow.scale.x = 0.008
            arrow.scale.y = 0.018
            arrow.scale.z = 0.025
            arrow.color = ColorRGBA(r=1.0, g=0.5, b=0.0, a=0.95)
            markers.append(arrow)

        text = Marker()
        text.header.frame_id = self.baseFrame
        text.ns = 'approach_viewer'
        text.id = 2
        text.type = Marker.TEXT_VIEW_FACING
        text.action = Marker.ADD
        text.pose.position.x, text.pose.position.y, text.pose.position.z = px, py, pz + 0.12
        text.pose.orientation.w = 1.0
        text.scale.z = 0.03
        text.color = ColorRGBA(r=1.0, g=1.0, b=1.0, a=1.0)
        text.text = label
        markers.append(text)
        return markers

    def publishMarkers(self, markers):
        now = self.get_clock().now().to_msg()
        for m in markers:
            m.header.stamp = now
        self.markerPub.publish(MarkerArray(markers=markers))

    # ------------------------------------------------------------------ ana akış
    def prepareShow(self, sol, idx, total, ikCollisionFree):
        mode = sol['mode']
        yaw = sol['yaw']
        pose = sol['pose']
        state = sol['state']
        x, y, z = pose.position.x, pose.position.y, pose.position.z

        valid, contacts = self.checkValidity(state)
        if valid is None:
            valid = ikCollisionFree
        fraction, retreatTraj = self.retreatPath(state, pose, mode, yaw)

        names = list(state.joint_state.name)
        degs = ', '.join(
            f'{n}={math.degrees(p):.0f}' for n, p in zip(names, state.joint_state.position)
            if n in self.jointNames)
        yawDeg = math.degrees(yaw)
        self.get_logger().info(
            f'[{mode} {idx}/{total}] yaw={yawDeg:.0f} derece | tutus durumu: '
            f'{"CARPISMASIZ" if valid else "CARPISMALI"} | yaklasma yolu: %{fraction * 100:.0f}')
        self.get_logger().info(f'    eklemler (derece): {degs}')
        for pair in contacts:
            self.get_logger().warn(f'    carpisma: {pair}')

        prePoint = self.preGraspPosition(mode, x, y, z, yaw)
        color = (ColorRGBA(r=0.0, g=0.8, b=1.0, a=0.95) if valid
                 else ColorRGBA(r=1.0, g=0.0, b=0.0, a=0.95))
        label = f'{mode} yaw={yawDeg:.0f} {"OK" if valid else "CARPISMA"} yol=%{fraction * 100:.0f}'
        markers = self.buildMarkers((x, y, z), prePoint, label, color)
        display = self.buildDisplay(state, retreatTraj)
        self.shows.append({'display': display, 'markers': markers, 'label': label})

    def run(self):
        self.waitForServices()
        point = list(self.get_parameter('point').value)
        x, y, z = float(point[0]), float(point[1]), float(point[2])
        modeParam = self.get_parameter('mode').value
        modes = ['top', 'side'] if modeParam == 'both' else [modeParam]

        # Çözüm aranırken nokta hemen görünsün
        self.publishMarkers(self.buildMarkers(
            (x, y, z), None, f'({x:.3f}, {y:.3f}, {z:.3f}) araniyor...',
            ColorRGBA(r=1.0, g=1.0, b=1.0, a=0.95)))
        self.get_logger().info(f'nokta: x={x:.3f} y={y:.3f} z={z:.3f} | mod: {modes}')

        for mode in modes:
            avoid = bool(self.get_parameter('avoid_collisions').value)
            sols = self.findSolutions(x, y, z, mode, avoid)
            ikCollisionFree = avoid
            if not sols and avoid:
                self.get_logger().warn(
                    f'[{mode}] cakisma kontrolu acikken cozum yok; kontrol kapatilip tekrar deneniyor '
                    f'(bulunursa kirmizi / carpismali gosterilecek)')
                sols = self.findSolutions(x, y, z, mode, False)
                ikCollisionFree = False
            if not sols:
                self.get_logger().error(f'[{mode}] kontrol kapali olsa bile IK cozumu bulunamadi')
                continue
            for i, sol in enumerate(sols, start=1):
                self.prepareShow(sol, i, len(sols), ikCollisionFree)

        if not self.shows:
            self.publishMarkers(self.buildMarkers(
                (x, y, z), None, 'COZUM YOK', ColorRGBA(r=1.0, g=0.0, b=0.0, a=0.95)))
            return

        period = float(self.get_parameter('replay_period_s').value)
        self.timer = self.create_timer(period, self.onTimer)
        self.onTimer()

    def onTimer(self):
        if not self.shows:
            return
        show = self.shows[self.showIdx % len(self.shows)]
        self.publishMarkers(show['markers'])
        self.displayPub.publish(show['display'])
        self.get_logger().info(
            f'gosteriliyor ({self.showIdx % len(self.shows) + 1}/{len(self.shows)}): {show["label"]}')
        self.showIdx += 1


def main():
    rclpy.init()
    node = ApproachViewer()
    node.run()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()