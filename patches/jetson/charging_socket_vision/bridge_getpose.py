"""Single-flight read-only GetPose for the two visualization bridges."""
import signal
import time

import rclpy
from dobot_msgs_v4.srv import GetPose
from rclpy.executors import ExternalShutdownException
from rclpy.signals import SignalHandlerOptions
from rclpy.utilities import try_shutdown


class BridgePoseQuery:
    def __init__(self, node, on_pose):
        self.client = node.create_client(GetPose, '/dobot_bringup_ros2/srv/GetPose')
        self.log = node.get_logger()
        self.on_pose = on_pose
        self.pending = None
        self.stopping = False

    def request(self):
        if self.stopping:
            return
        if self.pending is not None:
            age = time.monotonic() - self.sent_at
            if age > 5.0:
                self.detach()
                self.log.warning(f'GetPose request timed out after {age:.3f}s')
            return
        if not self.client.service_is_ready():
            self.log.warning('GetPose service not ready yet...', throttle_duration_sec=3.0)
            return
        if self.stopping:
            return
        self.sent_at = time.monotonic()
        try:
            self.pending = self.client.call_async(GetPose.Request(user=0, tool=0))
        except Exception as error:
            self.log.error(f'GetPose submit failed: {error}', throttle_duration_sec=3.0)
            return
        self.pending.add_done_callback(self.completed)

    def completed(self, future):
        if future is not self.pending:
            return
        self.pending = None
        age = time.monotonic() - self.sent_at
        error = future.exception()
        if error is not None:
            self.log.error(f'GetPose future exception: {error}')
            return
        response = future.result()
        if response is None or response.res != 0:
            self.log.error(f'GetPose failed: res={getattr(response, "res", None)}')
        elif self.stopping:
            self.log.info(f'GetPose drained on exit, reply discarded, age_s={age:.3f}')
        elif not 0 <= age <= 0.5:
            self.log.warning(f'GetPose stale reply discarded, age_s={age:.3f}', throttle_duration_sec=3.0)
        else:
            self.on_pose(response, self.sent_at)

    def detach(self):
        future, self.pending = self.pending, None
        if not future.done():
            self.client.remove_pending_request(future)

    def stop(self, signum, frame):
        self.stopping = True

    def drain(self, spin_once):
        # Keep the reader matched for at most one query period. Never resend here.
        deadline = time.monotonic() + 0.2
        while self.pending is not None and rclpy.ok():
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                break
            spin_once(timeout_sec=remaining)


def spin_bridge(bridge):
    # Let SIGINT stop the timers before ROS destroys the reply subscription.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = bridge()
    query = node.pose_query
    executor = rclpy.get_global_executor()
    executor.add_node(node)
    previous = {sig: signal.signal(sig, query.stop) for sig in (signal.SIGINT, signal.SIGTERM)}
    try:
        while rclpy.ok() and not query.stopping:
            executor.spin_once(timeout_sec=0.05)
        query.drain(executor.spin_once)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        for sig, handler in previous.items():
            signal.signal(sig, handler)
        if query.pending is not None:
            query.detach()
            age = time.monotonic() - query.sent_at
            print(f'GetPose unresolved on exit, detached local request, age_s={age:.3f}', flush=True)
        executor.remove_node(node)
        node.destroy_node()
        try_shutdown()
