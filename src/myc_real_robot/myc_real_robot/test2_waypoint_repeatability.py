import math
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


def buildTrajectory(jointNames, startPos, targetPos, durationSec, steps=50):
    traj = JointTrajectory()
    traj.joint_names = list(jointNames)
    for i in range(1, steps + 1):
        ratio = i / steps
        smooth = ratio * ratio * (3.0 - 2.0 * ratio)
        pt = JointTrajectoryPoint()
        pt.positions = [s + (t - s) * smooth for s, t in zip(startPos, targetPos)]
        total = durationSec * ratio
        sec = int(total)
        pt.time_from_start = Duration(
            sec=sec, nanosec=int((total - sec) * 1e9)
        )
        traj.points.append(pt)
    return traj


def spinFor(node, seconds):
    end = time.monotonic() + seconds
    while rclpy.ok() and time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.05)


def waitJointState(node, holder, timeoutSec=10.0):
    end = time.monotonic() + timeoutSec
    while rclpy.ok() and time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
        if holder["names"] and holder["positions"]:
            return True
    return False


def positionsFor(holder, joints):
    index = {n: i for i, n in enumerate(holder["names"])}
    missing = [j for j in joints if j not in index]
    if missing:
        raise RuntimeError(f"/joint_states icinde yok: {missing}")
    return [holder["positions"][index[j]] for j in joints]


def sendAndWait(node, client, traj, timeoutSec):
    goal = FollowJointTrajectory.Goal()
    goal.trajectory = traj
    goal.trajectory.header.stamp = node.get_clock().now().to_msg()

    sendFuture = client.send_goal_async(goal)
    rclpy.spin_until_future_complete(node, sendFuture, timeout_sec=10.0)
    handle = sendFuture.result()
    if handle is None or not handle.accepted:
        raise RuntimeError("Trajectory goal kabul edilmedi.")

    resFuture = handle.get_result_async()
    rclpy.spin_until_future_complete(node, resFuture, timeout_sec=timeoutSec)
    response = resFuture.result()
    if response is None:
        raise RuntimeError(f"Sonuc {timeoutSec:.0f} sn icinde gelmedi.")

    if response.status != GoalStatus.STATUS_SUCCEEDED:
        raise RuntimeError(f"Hareket basarisiz, status={response.status}")
    if response.result.error_code != FollowJointTrajectory.Result.SUCCESSFUL:
        raise RuntimeError(
            f"Denetleyici hata dondurdu: {response.result.error_string}"
        )
    return response


def logRepeatability(node, lapIdx, wpName, targetPos, actualPos):
    diffsDeg = [
        math.degrees(abs(t - a)) for t, a in zip(targetPos, actualPos)
    ]
    maxErrDeg = max(diffsDeg)
    rmsErrDeg = math.sqrt(sum(d * d for d in diffsDeg) / len(diffsDeg))
    formatted = ", ".join(f"{d:.3f}deg" for d in diffsDeg)
    node.get_logger().info(
        f"[Tur {lapIdx} | {wpName}] max_hata={maxErrDeg:.3f}deg, "
        f"rms={rmsErrDeg:.3f}deg | eklem_farklari=[{formatted}]"
    )


def resolveWaypoints(node, holder, joints, relativeFromStart):
    if relativeFromStart:
        base = positionsFor(holder, joints)
        count = len(joints)
        d1 = [0.06 if i == 0 else (-0.05 if i == 1 else 0.0) for i in range(count)]
        d2 = [-0.06 if i == 0 else (0.04 if i == 1 else 0.03) for i in range(count)]
        d3 = [0.0 if i == 0 else (-0.04 if i == 1 else -0.03) for i in range(count)]
        p1 = [b + x for b, x in zip(base, d1)]
        p2 = [b + x for b, x in zip(base, d2)]
        p3 = [b + x for b, x in zip(base, d3)]
        return [("P1", p1), ("P2", p2), ("P3", p3)]

    raw1 = list(node.get_parameter("p1_rad").value)
    raw2 = list(node.get_parameter("p2_rad").value)
    raw3 = list(node.get_parameter("p3_rad").value)
    for label, arr in (("P1", raw1), ("P2", raw2), ("P3", raw3)):
        if len(arr) != len(joints):
            raise RuntimeError(
                f"{label} uzunlugu ({len(arr)}) joint sayisina ({len(joints)}) esit degil."
            )
    return [("P1", raw1), ("P2", raw2), ("P3", raw3)]


def main():
    rclpy.init()
    node = Node("test2_waypoint_repeatability")
    node.declare_parameter(
        "action_name", "/arm_group_controller/follow_joint_trajectory"
    )
    node.declare_parameter("joint_states_topic", "/joint_states")
    node.declare_parameter("arm_joints", [""])
    node.declare_parameter("relative_from_start", True)
    node.declare_parameter("p1_rad", [0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
    node.declare_parameter("p2_rad", [0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
    node.declare_parameter("p3_rad", [0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
    node.declare_parameter("laps", 6)
    node.declare_parameter("move_duration_sec", 6.0)
    node.declare_parameter("pause_sec", 2.0)
    node.declare_parameter("steps", 50)
    node.declare_parameter("shuffle_order", False)

    actionName = str(node.get_parameter("action_name").value)
    jointStatesTopic = str(node.get_parameter("joint_states_topic").value)
    paramJoints = [
        str(j) for j in node.get_parameter("arm_joints").value if str(j).strip()
    ]
    relativeFromStart = bool(node.get_parameter("relative_from_start").value)
    laps = max(1, int(node.get_parameter("laps").value))
    moveDurationSec = float(node.get_parameter("move_duration_sec").value)
    pauseSec = float(node.get_parameter("pause_sec").value)
    steps = max(10, int(node.get_parameter("steps").value))
    shuffleOrder = bool(node.get_parameter("shuffle_order").value)

    holder = {"names": [], "positions": []}

    def onJointState(msg):
        if msg.name and msg.position:
            holder["names"] = list(msg.name)
            holder["positions"] = list(msg.position)

    node.create_subscription(JointState, jointStatesTopic, onJointState, 10)
    client = ActionClient(node, FollowJointTrajectory, actionName)

    try:
        if not waitJointState(node, holder):
            raise RuntimeError(f"{jointStatesTopic} verisi alinamadi.")

        joints = paramJoints or list(holder["names"])
        waypoints = resolveWaypoints(node, holder, joints, relativeFromStart)
        route = list(waypoints) + [waypoints[0]]

        if not client.wait_for_server(timeout_sec=10.0):
            raise RuntimeError(f"{actionName} action sunucusu bulunamadi.")

        node.get_logger().info(
            f"Tekrarlanabilirlik testi basliyor: {laps} tur, rota={[n for n, _ in route]}"
        )

        for lap in range(1, laps + 1):
            if not rclpy.ok():
                break
            if shuffleOrder:
                mid = list(waypoints)
                random.shuffle(mid)
                lapRoute = mid + [mid[0]]
            else:
                lapRoute = route

            for wpName, targetPos in lapRoute:
                if not rclpy.ok():
                    break
                curPos = positionsFor(holder, joints)
                traj = buildTrajectory(
                    joints, curPos, targetPos, moveDurationSec, steps=steps
                )
                sendAndWait(
                    node, client, traj, timeoutSec=moveDurationSec + 10.0
                )
                spinFor(node, 0.2)
                actualPos = positionsFor(holder, joints)
                logRepeatability(node, lap, wpName, targetPos, actualPos)
                spinFor(node, pauseSec)

        node.get_logger().info("Tekrarlanabilirlik testi tamamlandi.")
    except KeyboardInterrupt:
        node.get_logger().info("Test kullanici tarafindan durduruldu.")
    except RuntimeError as exc:
        node.get_logger().error(str(exc))
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()



"""
cd ~/myc280_ws
source /opt/ros/humble/setup.bash
source ~/myc280_ws/install/setup.bash
python3 src/myc_real_robot/myc_real_robot/test2_waypoint_repeatability.py --ros-args \
  -p arm_joints:="['joint2_to_joint1','joint3_to_joint2','joint4_to_joint3','joint5_to_joint4','joint6_to_joint5','joint6output_to_joint6']" \
  -p laps:=6 \
  -p move_duration_sec:=6.0 \
  -p pause_sec:=2.0

"""