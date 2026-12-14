import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.duration import Duration
from rclpy.parameter import Parameter
from rcl_interfaces.msg import SetParametersResult
from autoware_auto_perception_msgs.msg import DetectedObjects
import yaml
import argparse
from std_msgs.msg import String
import json
import random
import threading
import time
from collections import deque


# Run with: python3 temporalDelayAttack.py --config attack_config.yaml
#
#   1. Uses ROS/sim time (via self.get_clock(), with use_sim_time enabled)
#      instead of time.monotonic(), so delay_ms is measured in the same
#      clock domain Autoware's own timeout_ms parameter is evaluated in.
#      Without this, wall-clock delay and sim-time delay can drift apart
#      under simulation load.
#   2. delay_ms and activation_probability are now live ROS parameters,
#      settable at runtime via `ros2 param set`, so the attack can be
#      toggled/adjusted mid-run without restarting the node (which would
#      otherwise briefly zero out the topic's publisher count, since the
#      remap means nothing else publishes to it).
#   3. Publishes an explicit /attack/latency_debug message per delayed
#      frame, recording header stamp, sim-time-of-arrival, and the delay
#      actually applied -- this is the ground truth for "how late did this
#      specific message really arrive", rather than inferring it from
#      topic hz or from ignored_objects (which only reflects a narrow,
#      confidence-dependent subset of objects and was not informative in
#      testing).
#


class LatencyPipeline:
    def __init__(self, mode="constant", delay_ms=150.0, jitter_ms=30.0,
                 burst_probability=0.0, burst_delay_ms=400.0,
                 activation_probability=1.0, max_queue_size=200):
        self.mode = mode
        self.delay_ms = delay_ms
        self.jitter_ms = jitter_ms
        self.burst_probability = burst_probability
        self.burst_delay_ms = burst_delay_ms
        self.activation_probability = activation_probability
        self.max_queue_size = max_queue_size

    def should_attack_frame(self) -> bool:
        return random.random() < self.activation_probability

    def compute_delay_ms(self) -> float:
        if self.mode == "constant":
            return self.delay_ms
        if self.mode == "random":
            return max(0.0, self.delay_ms + random.uniform(-self.jitter_ms, self.jitter_ms))
        if self.mode == "burst":
            return self.burst_delay_ms if random.random() < self.burst_probability else self.delay_ms
        raise ValueError(f"Unknown latency mode: {self.mode}")


# ROS2 NODE
class LatencyAttack(Node):

    def __init__(self, pipeline: LatencyPipeline, input_topic: str, output_topic: str):
        super().__init__('latency_attack')

        # Use sim time so delay_ms is measured in the same clock Autoware's
        # own timeout_ms is evaluated in, rather than wall-clock time.
        self.set_parameters([Parameter('use_sim_time', Parameter.Type.BOOL, True)])

        self.pipeline = pipeline

        # Expose delay_ms / activation_probability as live parameters so
        # they can be changed mid-run via `ros2 param set` without
        # restarting this node.
        self.declare_parameter('delay_ms', pipeline.delay_ms)
        self.declare_parameter('activation_probability', pipeline.activation_probability)
        self.add_on_set_parameters_callback(self._on_param_update)

        self.sub = self.create_subscription(
            DetectedObjects,
            input_topic,
            self.callback,
            10
        )

        self.pub = self.create_publisher(
            DetectedObjects,
            output_topic,
            10
        )

        self.get_logger().info(f"Subscribed to: {input_topic}")
        self.get_logger().info(f"Publishing to: {output_topic}")

        # Ground-truth attack labeling -- same topic/schema as
        # boundingboxModifier.py, so the dataset collector needs no changes.
        self.attack_status_pub = self.create_publisher(
            String,
            "/attack/status",
            10
        )

        # Explicit per-message delay instrumentation -- the actual evidence
        # for "how late did this arrive", instead of inferring it from
        # topic hz or ignored_objects.
        self.latency_debug_pub = self.create_publisher(
            String,
            "/attack/latency_debug",
            10
        )

        self._queue = deque()  # (release_time: rclpy.time.Time, msg)
        self._lock = threading.Lock()
        self._stop_event = threading.Event()
        self._worker = threading.Thread(target=self._delivery_loop, daemon=True)
        self._worker.start()

    def _on_param_update(self, params):
        for p in params:
            if p.name == 'delay_ms':
                self.pipeline.delay_ms = p.value
                self.get_logger().info(f"delay_ms updated live -> {p.value}")
            elif p.name == 'activation_probability':
                self.pipeline.activation_probability = p.value
                self.get_logger().info(f"activation_probability updated live -> {p.value}")
        return SetParametersResult(successful=True)

    def callback(self, msg: DetectedObjects):
        attacked = self.pipeline.should_attack_frame()
        self._publish_status(msg, attack_applied=attacked)

        if not attacked:
            self.pub.publish(msg)
            return

        delay_ms = self.pipeline.compute_delay_ms()
        release_time = self.get_clock().now() + Duration(seconds=delay_ms / 1000.0)

        with self._lock:
            if len(self._queue) >= self.pipeline.max_queue_size:
                self._queue.popleft()
            self._queue.append((release_time, msg, delay_ms))

    def _delivery_loop(self):
        while not self._stop_event.is_set():
            now = self.get_clock().now()
            due = []
            with self._lock:
                while self._queue and self._queue[0][0] <= now:
                    due.append(self._queue.popleft())
            for release_time, msg, delay_ms in due:
                self.pub.publish(msg)
                self._publish_latency_debug(msg, delay_ms, release_time)
            # Plain wall-clock poll interval -- this only controls how often
            # we check the queue, not the measured delay itself (that
            # comparison above uses sim time via self.get_clock().now()).
            # Do NOT call rclpy.spin_once() here: the node is already being
            # spun on the main thread via rclpy.spin(node) in main(), and
            # spinning the same node from two threads concurrently is
            # unsupported. Sim time still advances correctly because the
            # main thread's spin is what processes /clock updates; this
            # thread only reads the already-updated clock.
            time.sleep(0.001)

    def _publish_latency_debug(self, msg: DetectedObjects, delay_ms: float, release_time: Time):
        debug_msg = String()
        payload = {
            "header_stamp_sec": msg.header.stamp.sec,
            "header_stamp_nanosec": msg.header.stamp.nanosec,
            "delay_applied_ms": delay_ms,
            "released_at_sim_ns": release_time.nanoseconds,
        }
        debug_msg.data = json.dumps(payload)
        self.latency_debug_pub.publish(debug_msg)

    def _publish_status(self, msg: DetectedObjects, attack_applied: bool):
        status_msg = String()
        payload = {
            "attack_name": "LatencyAttack",
            "timestamp_sec": msg.header.stamp.sec,
            "timestamp_nanosec": msg.header.stamp.nanosec,
            "attack_applied": attack_applied
        }
        status_msg.data = json.dumps(payload)
        self.attack_status_pub.publish(status_msg)

    def destroy_node(self):
        self._stop_event.set()
        self._worker.join(timeout=2.0)
        super().destroy_node()


def build_pipeline_from_yaml(config_path):
    with open(config_path, 'r') as f:
        config = yaml.safe_load(f)

    print("\nLoaded YAML Config:")
    print(yaml.dump(config, sort_keys=False))

    pipeline_cfg = config.get("pipeline", {})
    activation_cfg = pipeline_cfg.get("activation", {})
    latency_cfg = pipeline_cfg.get("latency", {})

    pipeline = LatencyPipeline(
        mode=latency_cfg.get("mode", "constant"),
        delay_ms=latency_cfg.get("delay_ms", 150.0),
        jitter_ms=latency_cfg.get("jitter_ms", 30.0),
        burst_probability=latency_cfg.get("burst_probability", 0.0),
        burst_delay_ms=latency_cfg.get("burst_delay_ms", 400.0),
        activation_probability=activation_cfg.get("probability", 1.0),
        max_queue_size=latency_cfg.get("max_queue_size", 200),
    )

    return (
        pipeline,
        config["topics"]["input"],
        config["topics"]["output"]
    )


# MAIN
def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", required=True, help="Path to YAML config file")
    args = parser.parse_args()

    pipeline, input_topic, output_topic = build_pipeline_from_yaml(args.config)

    rclpy.init()

    node = LatencyAttack(
        pipeline=pipeline,
        input_topic=input_topic,
        output_topic=output_topic
    )

    node.get_logger().info(
        f"Loaded latency pipeline: mode={pipeline.mode} "
        f"delay_ms={pipeline.delay_ms} "
        f"activation_probability={pipeline.activation_probability}"
    )

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("Shutting down (Ctrl+C)")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
