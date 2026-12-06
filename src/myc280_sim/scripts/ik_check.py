#!/usr/bin/env python3
import math
import random
import rclpy
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import PoseStamped
from moveit_msgs.msg import RobotState
from moveit_msgs.srv import GetCartesianPath, GetPositionFK, GetPositionIK
from rclpy.node import Node

JOINTS = [
    'joint2_to_joint1',
    'joint3_to_joint2',
    'joint4_to_joint3',
    'joint5_to_joint4',
    'joint6_to_joint5',
    'joint6output_to_joint6',
]


def qmul(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    )


def qaxis_z(deg):
    h = math.radians(deg) / 2.0
    return (0.0, 0.0, math.sin(h), math.cos(h))


def make_state(q):
    rs = RobotState()
    rs.is_diff = True
    rs.joint_state.name = JOINTS
    rs.joint_state.position = [float(v) for v in q]
    return rs


class IkDiag(Node):
    def __init__(self):
        super().__init__('ik_diag')
        self.declare_parameter('group', 'arm_group')
        self.declare_parameter('ee_link', 'joint6_flange')
        self.declare_parameter('frame', 'joint1')
        self.group = self.get_parameter('group').value
        self.ee = self.get_parameter('ee_link').value
        self.frame = self.get_parameter('frame').value
        self.ik_cli = self.create_client(GetPositionIK, '/compute_ik')
        self.fk_cli = self.create_client(GetPositionFK, '/compute_fk')
        self.cart_cli = self.create_client(GetCartesianPath, '/compute_cartesian_path')

    def call_srv(self, cli, req, timeout=5.0):
        fut = cli.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=timeout)
        return fut.result()

    def fk_test(self, q):
        req = GetPositionFK.Request()
        req.header.frame_id = self.frame
        req.fk_link_names = [self.ee]
        req.robot_state = make_state(q)
        res = self.call_srv(self.fk_cli, req)
        if not res or res.error_code.val != 1 or not res.pose_stamped:
            self.get_logger().error(f'FK basarisiz: {res.error_code.val if res else None}')
            return None
        pose = res.pose_stamped[0].pose
        ik_req = GetPositionIK.Request()
        ik_req.ik_request.group_name = self.group
        ik_req.ik_request.ik_link_name = self.ee
        ik_req.ik_request.pose_stamped = PoseStamped()
        ik_req.ik_request.pose_stamped.header.frame_id = self.frame
        ik_req.ik_request.pose_stamped.pose = pose
        ik_req.ik_request.robot_state = make_state([0.0] * 6)
        ik_req.ik_request.timeout = Duration(sec=0, nanosec=200_000_000)
        ik_res = self.call_srv(self.ik_cli, ik_req)
        code = ik_res.error_code.val if ik_res else None
        self.get_logger().info(f'FK->IK geri donus kodu: {code}')
        return pose

    def probe_point(self, xyz, base_quat=(1.0, 0.0, 0.0, 0.0)):
        seeds = [[0.0] * 6] + [
            [random.uniform(-1.0, 1.0) for _ in range(6)] for _ in range(5)
        ]
        for deg in range(0, 360, 30):
            q_target = qmul(qaxis_z(deg), base_quat)
            for idx, seed in enumerate(seeds):
                req = GetPositionIK.Request()
                req.ik_request.group_name = self.group
                req.ik_request.ik_link_name = self.ee
                req.ik_request.pose_stamped = PoseStamped()
                req.ik_request.pose_stamped.header.frame_id = self.frame
                req.ik_request.pose_stamped.pose.position.x = float(xyz[0])
                req.ik_request.pose_stamped.pose.position.y = float(xyz[1])
                req.ik_request.pose_stamped.pose.position.z = float(xyz[2])
                req.ik_request.pose_stamped.pose.orientation.x = float(q_target[0])
                req.ik_request.pose_stamped.pose.orientation.y = float(q_target[1])
                req.ik_request.pose_stamped.pose.orientation.z = float(q_target[2])
                req.ik_request.pose_stamped.pose.orientation.w = float(q_target[3])
                req.ik_request.robot_state = make_state(seed)
                req.ik_request.timeout = Duration(sec=0, nanosec=200_000_000)
                res = self.call_srv(self.ik_cli, req)
                code = res.error_code.val if res else None
                if code == 1:
                    self.get_logger().info(
                        f'COZUM BULUNDU xyz={xyz} yaw={deg} seed={idx} code={code}'
                    )
                    return res.solution.joint_state.position
        self.get_logger().warn(f'COZUM YOK xyz={xyz} (tum yaw ve seed denemeleri basarisiz)')
        return None


def main():
    rclpy.init()
    node = IkDiag()
    for cli in (node.ik_cli, node.fk_cli, node.cart_cli):
        cli.wait_for_service(timeout_sec=10.0)
    node.fk_test([0.0, -0.5, -0.8, 0.0, 0.3, 0.0])
    node.probe_point((0.17, 0.0, 0.22))
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()