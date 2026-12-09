#!/usr/bin/env python3
"""
Robotun önündeki 90 derecelik sektörde (base eksenine göre +/-45 derece) çalışma hacmindeki
noktaların üst ve yan yaklaşımla erişilebilirliğini tarayıp RViz işaretçileri ve JSON çıktıları üreten ROS 2 düğümü.

Yaklaşım yönleri:
  - top  : alet Z ekseni dümdüz aşağı bakar (alet düzlemi yere paralel). Yaw, noktanın radyal yönüne göre
           +/- yaw_range_deg aralığında taranır.
  - side : alet Z ekseni (yaklaşma ekseni) yatay ve noktaya radyal yönde (base -> nokta doğrultusu) gelir.
           Yaw yine radyal yöne göre +/- yaw_range_deg aralığında taranır.
"""

import json
import math
import os
import random

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy

from geometry_msgs.msg import Pose, Point
from std_msgs.msg import ColorRGBA
from sensor_msgs.msg import JointState
from moveit_msgs.srv import GetPositionIK, GetCartesianPath
from moveit_msgs.msg import PositionIKRequest, RobotState
from visualization_msgs.msg import Marker, MarkerArray


# JSON dosyalarının kaydedileceği varsayılan dizin
DEFAULT_MAPS_DIR = os.path.expanduser('~/myc280_ws/src/myc280_sim/myc280_sim/workspace_maps')


def makeAxisValues(minVal, maxVal, stepVal):
    count = max(0, int(round((maxVal - minVal) / stepVal)))
    return [round(minVal + i * stepVal, 6) for i in range(count + 1)]


def quatMultiply(q1, q2):
    x1, y1, z1, w1 = q1
    x2, y2, z2, w2 = q2
    return (
        w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
        w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
        w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
        w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
    )


def writeWorkspaceJson(filePath, frameId, markerSize, items):
    parentDir = os.path.dirname(os.path.abspath(filePath))
    if parentDir:
        os.makedirs(parentDir, exist_ok=True)
    payload = {
        'frame_id': frameId,
        'marker_size': markerSize,
        'points': items,
    }
    with open(filePath, 'w', encoding='utf-8') as f:
        json.dump(payload, f, indent=2)


def pointKey(x, y, z, ndigits=4):
    return (round(x, ndigits), round(y, ndigits), round(z, ndigits))


def inFrontSector(x, y, halfAngleRad, maxRadius):
    """Nokta, +x ekseni etrafındaki (+/- halfAngleRad) sektörde ve maxRadius içinde mi?"""
    r = math.hypot(x, y)
    if r > maxRadius + 1e-9:
        return False
    if r < 1e-9:
        return True
    return abs(math.atan2(y, x)) <= halfAngleRad + 1e-9


def isNearBase(x, y, z):
    """Robot gövdesine/taban kolonuna çok yakın noktalar atlanır."""
    return math.hypot(x, y) < 0.04 and z < 0.12


class WorkspaceMap(Node):
    def __init__(self):
        super().__init__('workspace_map')

        self.declare_parameter('group_name', 'arm_group')
        self.declare_parameter('base_frame', 'base_footprint')
        self.declare_parameter('ee_link', 'tool')
        self.declare_parameter('joint_names', [
            'joint2_to_joint1', 'joint4_to_joint3', 'joint5_to_joint4',
            'joint6_to_joint5', 'joint3_to_joint2', 'joint6output_to_joint6'])
        self.declare_parameter('joint_limit', 2.8)

        # Tarama kutusu (base_frame'e göre). Asıl sınırlama aşağıdaki ön sektör filtresiyle yapılır.
        self.declare_parameter('x_range', [0.0, 0.35])
        self.declare_parameter('y_range', [-0.35, 0.35])
        # Alt sınır yere daha yakın olacak şekilde düşürüldü. Yerin base_frame'e göre z değerine göre ayarla.
        self.declare_parameter('z_range', [-0.20, 0.40])
        # Robotun önündeki sektör: +x ekseninin iki yanına bu kadar derece (45 -> toplam 90 derece)
        self.declare_parameter('sector_half_angle_deg', 45.0)
        # Taban eksenine olan en büyük yatay uzaklık (m)
        self.declare_parameter('max_radius', 0.35)
        self.declare_parameter('filter_z', False)

        # Daha sık ızgara (seyrek 5 cm, detay 2.5 cm; detay adımı seyrek adımın tam yarısı)
        self.declare_parameter('coarse_step', 0.05)
        self.declare_parameter('fine_step', 0.025)
        self.declare_parameter('refine_radius', 0.05)

        self.declare_parameter('n_seeds', 6)
        # Yaw artık radyal yöne göre küçük bir aralıkta taranır: yaw_count adet, +/- yaw_range_deg arasında
        self.declare_parameter('yaw_count', 5)
        self.declare_parameter('yaw_range_deg', 20.0)
        self.declare_parameter('ik_timeout_ms', 150)
        # Bir yaklaşımda çözüm bulunamazsa (veya iniş yolu başarısızsa) tüm yaw/seed turunu kaç kez daha deneyeceği
        self.declare_parameter('ik_retry_rounds', 1)
        self.declare_parameter('sol_tol', 0.05)
        self.declare_parameter('approach_mode', 'both')
        self.declare_parameter('count_solutions', True)
        self.declare_parameter('avoid_collisions', True)
        self.declare_parameter('check_descent', False)
        self.declare_parameter('descent_dist', 0.08)
        self.declare_parameter('descent_dir', 'auto')
        self.declare_parameter('min_descent_fraction', 0.90)
        self.declare_parameter('show_unreachable', True)
        self.declare_parameter('marker_size', 0.012)
        self.declare_parameter('output_dir', DEFAULT_MAPS_DIR)
        self.declare_parameter('output_json', os.path.join(DEFAULT_MAPS_DIR, 'workspace_map.json'))

        self.groupName = self.get_parameter('group_name').value
        self.baseFrame = self.get_parameter('base_frame').value
        self.eeLink = self.get_parameter('ee_link').value
        self.jointNames = list(self.get_parameter('joint_names').value)
        self.jointLimit = self.get_parameter('joint_limit').value

        self.ikClient = self.create_client(GetPositionIK, '/compute_ik')
        self.cartClient = self.create_client(GetCartesianPath, '/compute_cartesian_path')
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.markerPub = self.create_publisher(MarkerArray, '/workspace_markers', qos)

    def waitForServices(self):
        clients = [self.ikClient]
        if self.get_parameter('check_descent').value:
            clients.append(self.cartClient)
        for client in clients:
            while not client.wait_for_service(timeout_sec=2.0):
                self.get_logger().info(f'{client.srv_name} bekleniyor...')

    def buildSeedState(self):
        js = JointState()
        js.name = self.jointNames
        js.position = [random.uniform(-self.jointLimit, self.jointLimit) for _ in self.jointNames]
        rs = RobotState()
        rs.joint_state = js
        return rs

    def buildYawList(self, x, y):
        """
        Yaw değerleri noktanın radyal yönüne (base -> nokta) göre +/- yaw_range_deg aralığında üretilir.
        Radyal yön (offset = 0) en başa alınır, sonra küçük sapmalar gelir.
        """
        count = max(1, int(self.get_parameter('yaw_count').value))
        rangeRad = math.radians(float(self.get_parameter('yaw_range_deg').value))
        radial = math.atan2(y, x)
        if count == 1:
            return [radial]
        offsets = [-rangeRad + 2.0 * rangeRad * k / (count - 1) for k in range(count)]
        offsets.sort(key=abs)
        return [radial + off for off in offsets]

    def buildTopPose(self, x, y, z, yaw):
        # Alet Z ekseni dümdüz aşağı (-Z dünya), alet X ekseni yaw yönünde.
        # Alet düzlemi yere paraleldir: eğim (pitch/roll) yoktur.
        p = Pose()
        p.position.x, p.position.y, p.position.z = x, y, z
        p.orientation.x = math.cos(yaw / 2.0)
        p.orientation.y = math.sin(yaw / 2.0)
        p.orientation.z = 0.0
        p.orientation.w = 0.0
        return p

    def buildSidePose(self, x, y, z, yaw):
        # Alet Z ekseni (yaklaşma ekseni) yatayda yaw yönüne bakar. yaw radyal yöne yakın olduğu için
        # alet noktaya base'den dışarı doğru, yüzeye dik gelir.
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

    def solveIkPose(self, pose, seed):
        timeoutMs = max(10, int(self.get_parameter('ik_timeout_ms').value))
        req = GetPositionIK.Request()
        ikReq = PositionIKRequest()
        ikReq.group_name = self.groupName
        ikReq.ik_link_name = self.eeLink
        ikReq.avoid_collisions = self.get_parameter('avoid_collisions').value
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

    def checkDescentPath(self, pose, startState, mode, yaw):
        dist = self.get_parameter('descent_dist').value
        dDir = self.get_parameter('descent_dir').value
        minFrac = self.get_parameter('min_descent_fraction').value
        # Başlangıç durumu tutuş noktasıdır; yaklaşma yolunun tersine (geri çekilme) kartezyen yol denenir.
        # Üstten: yukarı, yandan: yaklaşma ekseninin tersi.
        if dDir == 'auto':
            dDir = 'up' if mode == 'top' else 'backward'

        target = Pose()
        target.orientation = pose.orientation
        if dDir == 'up':
            target.position.x = pose.position.x
            target.position.y = pose.position.y
            target.position.z = pose.position.z + dist
        elif dDir == 'down':
            target.position.x = pose.position.x
            target.position.y = pose.position.y
            target.position.z = pose.position.z - dist
        elif dDir == 'forward':
            target.position.x = pose.position.x + dist * math.cos(yaw)
            target.position.y = pose.position.y + dist * math.sin(yaw)
            target.position.z = pose.position.z
        else:
            target.position.x = pose.position.x - dist * math.cos(yaw)
            target.position.y = pose.position.y - dist * math.sin(yaw)
            target.position.z = pose.position.z

        req = GetCartesianPath.Request()
        req.header.frame_id = self.baseFrame
        req.start_state = startState
        req.group_name = self.groupName
        req.link_name = self.eeLink
        req.waypoints = [target]
        req.max_step = 0.005
        req.jump_threshold = 0.0
        req.avoid_collisions = self.get_parameter('avoid_collisions').value
        fut = self.cartClient.call_async(req)
        rclpy.spin_until_future_complete(self, fut)
        res = fut.result()
        return res is not None and res.fraction >= minFrac

    @staticmethod
    def isDistinctJointState(pos, sols, tol):
        for q in sols:
            if max(abs(a - b) for a, b in zip(pos, q)) < tol:
                return False
        return True

    def evalApproach(self, x, y, z, mode):
        nSeeds = int(self.get_parameter('n_seeds').value)
        countSol = self.get_parameter('count_solutions').value
        checkDesc = self.get_parameter('check_descent').value
        tol = self.get_parameter('sol_tol').value
        retryRounds = max(0, int(self.get_parameter('ik_retry_rounds').value))
        yaws = self.buildYawList(x, y)

        positions = []
        descOk = not checkDesc
        # IK rastgele seed ile çalıştığı için çözüm kaçabilir; çözüm yoksa
        # (veya iniş yolu doğrulanamadıysa) tüm tur ek denemelerle tekrarlanır.
        for _round in range(1 + retryRounds):
            if positions and descOk:
                break
            for yaw in yaws:
                pose = self.buildTopPose(x, y, z, yaw) if mode == 'top' else self.buildSidePose(x, y, z, yaw)
                for _ in range(nSeeds):
                    sol = self.solveIkPose(pose, self.buildSeedState())
                    if sol is None:
                        continue
                    pos = list(sol.joint_state.position)
                    if not self.isDistinctJointState(pos, positions, tol):
                        continue
                    positions.append(pos)
                    if checkDesc and not descOk:
                        descOk = self.checkDescentPath(pose, sol, mode, yaw)
                    if not countSol and len(positions) >= 2:
                        break
                if not countSol and len(positions) >= 2 and (not checkDesc or descOk):
                    break
        return len(positions), descOk

    def classifyPoint(self, n, descOk, checkDesc, usedModes):
        if n == 0 or (checkDesc and not descOk):
            return 'yok', ColorRGBA(r=1.0, g=0.0, b=0.0, a=0.75)
        if 'top' in usedModes and 'side' in usedModes:
            return 'ikisi', ColorRGBA(r=0.85, g=0.2, b=1.0, a=0.85)
        if usedModes == ['top']:
            return 'ustten', ColorRGBA(r=0.0, g=1.0, b=0.0, a=0.85)
        return 'yandan', ColorRGBA(r=1.0, g=0.85, b=0.0, a=0.85)

    def evalGridPoint(self, x, y, z):
        mode = self.get_parameter('approach_mode').value
        modes = ['top', 'side'] if mode == 'both' else [mode]
        checkDesc = self.get_parameter('check_descent').value

        totalSol = 0
        anyDescOk = False
        usedModes = []
        # Her nokta için önce üstten ('top'), sonra yandan ('side') denenir.
        # check_descent açıksa iniş yolu başarısız olan yaklaşım geçerli sayılmaz.
        for m in modes:
            n, dOk = self.evalApproach(x, y, z, m)
            if n > 0 and (not checkDesc or dOk):
                usedModes.append(m)
                totalSol += n
                anyDescOk = True

        status, color = self.classifyPoint(totalSol, anyDescOk, checkDesc, usedModes)
        modeTag = '+'.join(usedModes) if usedModes else 'none'
        return {
            'x': x,
            'y': y,
            'z': z,
            'status': status,
            'mode': modeTag,
            'solutions': totalSol,
            'r': color.r,
            'g': color.g,
            'b': color.b,
            'a': color.a,
        }

    def collectFineCandidates(self, reachableCenters, xr, yr, zr, fineStep, radius, halfAngle, maxRadius):
        xs = makeAxisValues(xr[0], xr[1], fineStep)
        ys = makeAxisValues(yr[0], yr[1], fineStep)
        zs = makeAxisValues(zr[0], zr[1], fineStep)
        r2 = radius * radius

        candidates = []
        for x in xs:
            for y in ys:
                if not inFrontSector(x, y, halfAngle, maxRadius):
                    continue
                for z in zs:
                    if isNearBase(x, y, z):
                        continue
                    for cx, cy, cz in reachableCenters:
                        dx, dy, dz = x - cx, y - cy, z - cz
                        if dx * dx + dy * dy + dz * dz <= r2:
                            candidates.append((x, y, z))
                            break
        return candidates

    def buildDisplayArrays(self, records, showBad, zr, filterZ):
        pts = []
        cols = []
        for item in records:
            if filterZ and not (zr[0] <= item['z'] <= zr[1]):
                continue
            if item['status'] == 'yok' and not showBad:
                continue
            pts.append(Point(x=item['x'], y=item['y'], z=item['z']))
            cols.append(ColorRGBA(r=item['r'], g=item['g'], b=item['b'], a=item['a']))
        return pts, cols

    def publishWorkspaceMarkers(self, pts, cols):
        marker = Marker()
        marker.header.frame_id = self.baseFrame
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = 'workspace_map'
        marker.id = 0
        marker.type = Marker.SPHERE_LIST
        marker.action = Marker.ADD
        sizeVal = self.get_parameter('marker_size').value
        marker.scale.x = marker.scale.y = marker.scale.z = sizeVal
        marker.pose.orientation.w = 1.0
        marker.points = list(pts)
        marker.colors = list(cols)
        self.markerPub.publish(MarkerArray(markers=[marker]))

    def runScan(self):
        self.waitForServices()
        xr = self.get_parameter('x_range').value
        yr = self.get_parameter('y_range').value
        zr = self.get_parameter('z_range').value
        filterZ = bool(self.get_parameter('filter_z').value)
        coarseStep = float(self.get_parameter('coarse_step').value)
        fineStep = float(self.get_parameter('fine_step').value)
        radius = float(self.get_parameter('refine_radius').value)
        showBad = self.get_parameter('show_unreachable').value
        # "~" ile verilen yolları da çözebilmek için expanduser uygulanıyor
        outDir = os.path.expanduser(str(self.get_parameter('output_dir').value))
        outJson = os.path.expanduser(str(self.get_parameter('output_json').value))
        markerSize = float(self.get_parameter('marker_size').value)
        halfAngleDeg = float(self.get_parameter('sector_half_angle_deg').value)
        halfAngle = math.radians(halfAngleDeg)
        maxRadius = float(self.get_parameter('max_radius').value)

        xs = makeAxisValues(xr[0], xr[1], coarseStep)
        ys = makeAxisValues(yr[0], yr[1], coarseStep)
        zs = makeAxisValues(zr[0], zr[1], coarseStep)

        self.get_logger().info(
            f'tarama bolgesi: on taraf +/-{halfAngleDeg:.0f} derece, max yaricap {maxRadius} m, '
            f'z {zr[0]}..{zr[1]} m')

        coarsePoints = []
        for x in xs:
            for y in ys:
                if not inFrontSector(x, y, halfAngle, maxRadius):
                    continue
                for z in zs:
                    if isNearBase(x, y, z):
                        continue
                    coarsePoints.append((x, y, z))

        evaluated = {}
        reachableCenters = []
        totalCoarse = len(coarsePoints)
        self.get_logger().info(f'1. asama (seyrek tarama): {totalCoarse} nokta')

        for idx, (x, y, z) in enumerate(coarsePoints, start=1):
            key = pointKey(x, y, z)
            item = self.evalGridPoint(x, y, z)
            evaluated[key] = item
            if item['status'] != 'yok':
                reachableCenters.append((x, y, z))
            if idx % 25 == 0 or idx == totalCoarse:
                pts, cols = self.buildDisplayArrays(list(evaluated.values()), showBad, zr, filterZ)
                self.publishWorkspaceMarkers(pts, cols)
                self.get_logger().info(f'seyrek ilerleme: {idx}/{totalCoarse}')

        fineCandidates = self.collectFineCandidates(
            reachableCenters, xr, yr, zr, fineStep, radius, halfAngle, maxRadius)
        newFinePoints = [pt for pt in fineCandidates if pointKey(*pt) not in evaluated]
        totalFine = len(newFinePoints)
        self.get_logger().info(f'2. asama (cozum etrafi detay tarama): {totalFine} yeni nokta')

        for idx, (x, y, z) in enumerate(newFinePoints, start=1):
            key = pointKey(x, y, z)
            item = self.evalGridPoint(x, y, z)
            evaluated[key] = item
            if idx % 25 == 0 or idx == totalFine:
                pts, cols = self.buildDisplayArrays(list(evaluated.values()), showBad, zr, filterZ)
                self.publishWorkspaceMarkers(pts, cols)
                self.get_logger().info(f'detay ilerleme: {idx}/{totalFine}')

        allItems = list(evaluated.values())
        pts, cols = self.buildDisplayArrays(allItems, showBad, zr, filterZ)
        self.publishWorkspaceMarkers(pts, cols)

        grouped = {'ustten': [], 'yandan': [], 'ikisi': [], 'yok': []}
        counts = {'ustten': 0, 'yandan': 0, 'ikisi': 0, 'yok': 0}
        for item in allItems:
            st = item['status']
            counts[st] = counts.get(st, 0) + 1
            if st in grouped:
                grouped[st].append(item)

        if outDir:
            fileNames = {
                'ustten': 'workspace_ustten.json',
                'yandan': 'workspace_yandan.json',
                'ikisi': 'workspace_ikisi.json',
                'yok': 'workspace_yok.json',
            }
            for key, fileName in fileNames.items():
                fullPath = os.path.join(outDir, fileName)
                writeWorkspaceJson(fullPath, self.baseFrame, markerSize, grouped[key])
                self.get_logger().info(f'json kaydedildi: {fullPath} ({len(grouped[key])} nokta)')

        if outJson:
            writeWorkspaceJson(outJson, self.baseFrame, markerSize, allItems)
            self.get_logger().info(f'json kaydedildi: {outJson} ({len(allItems)} nokta)')

        self.get_logger().info(f'tamamlandi: {counts}')


def main():
    rclpy.init()
    node = WorkspaceMap()
    node.runScan()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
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
ros2 run myc280_sim workspace_limits --ros-args \
  -p approach_mode:=both \
  -p check_descent:=true \
  -p descent_dist:=0.08 \
  -p descent_dir:=auto \
  -p min_descent_fraction:=0.90 \
  -p avoid_collisions:=true \
  -p show_unreachable:=false


Mor: Hem üstten hem de yandan yaklaşımla ters kinematik (IK) çözümü bulunan noktalar.
Yeşil: Yalnızca üstten yaklaşımla çözüm bulunan noktalar.
Sarı: Yalnızca yandan yaklaşımla çözüm bulunan noktalar.
Kırmızı: Hiç IK çözümü bulunamayan veya check_descent:=true iken düz iniş/yaklaşma yolu başarısız olan noktalar.

"""