import random
import time

import rclpy
from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

ACTION_NAME = "/arm_group_controller/follow_joint_trajectory"

# `ros2 param get /arm_group_controller joints` çıktısını buraya yaz.
# Boş bırakılırsa /joint_states'teki tüm joint'ler kullanılır; bu tekerlekleri de kapsar.
ARM_JOINTS = ["joint1", "joint2", "joint3", "joint4", "joint5"]

MAX_DELTA_RAD = 0.08
MOVE_SEC = 6.0
STEPS = 40
PAUSE_SEC = 3.0


def build_trajectory(joint_names, start_pos, target_pos, duration_sec, steps=STEPS):
    traj = JointTrajectory()
    traj.joint_names = list(joint_names)
    for i in range(1, steps + 1):
        ratio = i / steps
        smooth = ratio * ratio * (3.0 - 2.0 * ratio)  # yumuşak başlangıç ve bitiş
        pt = JointTrajectoryPoint()
        pt.positions = [s + (t - s) * smooth for s, t in zip(start_pos, target_pos)]
        total = duration_sec * ratio
        sec = int(total)
        pt.time_from_start = Duration(sec=sec, nanosec=int((total - sec) * 1e9))
        traj.points.append(pt)
    return traj


def spin_for(node, seconds):
    """time.sleep yerine: bekleme boyunca callback'leri işle."""
    end = time.monotonic() + seconds
    while rclpy.ok() and time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.05)


def wait_joint_state(node, holder, timeout_sec=10.0):
    end = time.monotonic() + timeout_sec
    while rclpy.ok() and time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
        if holder["names"] and holder["positions"]:
            return True
    return False


def positions_for(holder, joints):
    index = {n: i for i, n in enumerate(holder["names"])}
    missing = [j for j in joints if j not in index]
    if missing:
        raise RuntimeError(f"/joint_states icinde yok: {missing}")
    return [holder["positions"][index[j]] for j in joints]


def send_and_wait(node, client, traj, timeout_sec):
    goal = FollowJointTrajectory.Goal()
    goal.trajectory = traj
    goal.trajectory.header.stamp = node.get_clock().now().to_msg()

    send_future = client.send_goal_async(goal)
    rclpy.spin_until_future_complete(node, send_future, timeout_sec=10.0)
    handle = send_future.result()
    if handle is None or not handle.accepted:
        raise RuntimeError("Trajectory goal kabul edilmedi.")

    res_future = handle.get_result_async()
    rclpy.spin_until_future_complete(node, res_future, timeout_sec=timeout_sec)
    response = res_future.result()
    if response is None:
        raise RuntimeError(f"Sonuc {timeout_sec:.0f} sn icinde gelmedi.")

    if response.status != GoalStatus.STATUS_SUCCEEDED:
        raise RuntimeError(f"Hareket basarisiz, status={response.status}")
    if response.result.error_code != FollowJointTrajectory.Result.SUCCESSFUL:
        raise RuntimeError(f"Denetleyici hata dondurdu: {response.result.error_string}")
    return response


def main():
    rclpy.init()
    node = Node("test1_random_move")
    holder = {"names": [], "positions": []}

    def on_joint_state(msg):
        if msg.name and msg.position:
            holder["names"] = list(msg.name)
            holder["positions"] = list(msg.position)

    node.create_subscription(JointState, "/joint_states", on_joint_state, 10)
    client = ActionClient(node, FollowJointTrajectory, ACTION_NAME)

    try:
        if not wait_joint_state(node, holder):
            raise RuntimeError("/joint_states verisi alinamadi.")

        joints = ARM_JOINTS or list(holder["names"])
        node.get_logger().info(f"Kullanilan joint'ler: {joints}")

        if not client.wait_for_server(timeout_sec=10.0):
            raise RuntimeError(f"{ACTION_NAME} action sunucusu bulunamadi.")

        while rclpy.ok():
            # Her turda guncel pozisyondan basla, bayat referans kullanma
            home = positions_for(holder, joints)
            target = [p + random.uniform(-MAX_DELTA_RAD, MAX_DELTA_RAD) for p in home]

            send_and_wait(
                node, client,
                build_trajectory(joints, home, target, MOVE_SEC),
                timeout_sec=MOVE_SEC + 10.0,
            )
            spin_for(node, PAUSE_SEC)

            now = positions_for(holder, joints)  # gerceklesen pozisyon
            send_and_wait(
                node, client,
                build_trajectory(joints, now, home, MOVE_SEC),
                timeout_sec=MOVE_SEC + 10.0,
            )
            spin_for(node, PAUSE_SEC)

    except KeyboardInterrupt:
        pass
    except RuntimeError as exc:
        node.get_logger().error(str(exc))
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()