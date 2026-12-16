import time
from typing import Optional, Tuple

from geometry_msgs.msg import PointStamped
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration as RclpyDuration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
import rclpy
from std_srvs.srv import Trigger
import tf2_geometry_msgs  # noqa: F401
import tf2_ros
from tf2_ros import TransformException


def _makeBridgeNode(node: Node) -> None:
    cb = ReentrantCallbackGroup()

    node.declare_parameter('nesne_robotta_topic', '/kavrama/nesne_robotta')
    node.declare_parameter('plan_frame', 'base_footprint')
    node.declare_parameter('max_age_s', 10.0)
    node.declare_parameter('kavra_service', '/kol/kavra')
    node.declare_parameter('birak_service', '/kol/birak')
    node.declare_parameter('kavra_handler_service', '/kol/_kavra_ic')
    node.declare_parameter('birak_handler_service', '/kol/_birak_ic')
    node.declare_parameter('service_timeout_s', 25.0)

    topic_name = str(node.get_parameter('nesne_robotta_topic').value)
    plan_frame = str(node.get_parameter('plan_frame').value)
    max_age_s = float(node.get_parameter('max_age_s').value)
    kavra_srv_name = str(node.get_parameter('kavra_service').value)
    birak_srv_name = str(node.get_parameter('birak_service').value)
    kavra_ic_name = str(node.get_parameter('kavra_handler_service').value)
    birak_ic_name = str(node.get_parameter('birak_handler_service').value)
    srv_timeout = float(node.get_parameter('service_timeout_s').value)

    son_mesaj: Optional[PointStamped] = None
    son_zaman: Optional[float] = None
    tf_buf = tf2_ros.Buffer()
    tf2_ros.TransformListener(tf_buf, node)

    kavra_ic_cli = node.create_client(Trigger, kavra_ic_name, callback_group=cb)
    birak_ic_cli = node.create_client(Trigger, birak_ic_name, callback_group=cb)

    def _onNesne(msg: PointStamped) -> None:
        nonlocal son_mesaj, son_zaman
        son_mesaj = msg
        son_zaman = time.monotonic()

    def _getFreshPoint() -> Tuple[Optional[PointStamped], str]:
        if son_mesaj is None or son_zaman is None:
            return None, 'nesne_robotta yok/eski'
        if (time.monotonic() - son_zaman) > max_age_s:
            return None, 'nesne_robotta yok/eski'

        pt = PointStamped()
        pt.header = son_mesaj.header
        pt.header.frame_id = (son_mesaj.header.frame_id or '').strip() or 'base_footprint'
        pt.point = son_mesaj.point

        if pt.header.frame_id != plan_frame:
            try:
                pt = tf_buf.transform(
                    pt, plan_frame, timeout=RclpyDuration(seconds=1.0)
                )
            except TransformException as exc:
                return None, f'TF donusumu basarisiz: {exc}'

        return pt, 'ok'

    def _callInner(client, req: Trigger.Request, res: Trigger.Response) -> Trigger.Response:
        if not client.wait_for_service(timeout_sec=min(2.0, srv_timeout)):
            res.success = False
            res.message = 'ic kol servisi hazir degil'
            return res
        fut = client.call_async(req)
        deadline = time.monotonic() + srv_timeout
        while not fut.done() and rclpy.ok() and time.monotonic() < deadline:
            time.sleep(0.01)
        if not fut.done():
            res.success = False
            res.message = 'zaman asimi'
            return res
        inner_res = fut.result()
        if inner_res is None:
            res.success = False
            res.message = 'ic kol servisi yanit vermedi'
            return res
        res.success = bool(inner_res.success)
        res.message = str(inner_res.message)
        return res

    def _onKavra(req: Trigger.Request, res: Trigger.Response) -> Trigger.Response:
        pt, status = _getFreshPoint()
        if pt is None:
            res.success = False
            res.message = status
            return res
        return _callInner(kavra_ic_cli, req, res)

    def _onBirak(req: Trigger.Request, res: Trigger.Response) -> Trigger.Response:
        return _callInner(birak_ic_cli, req, res)

    node.create_subscription(
        PointStamped, topic_name, _onNesne, 10, callback_group=cb
    )
    node.create_service(Trigger, kavra_srv_name, _onKavra, callback_group=cb)
    node.create_service(Trigger, birak_srv_name, _onBirak, callback_group=cb)


def main() -> None:
    rclpy.init()
    node = Node('kol_koprusu')
    _makeBridgeNode(node)
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()