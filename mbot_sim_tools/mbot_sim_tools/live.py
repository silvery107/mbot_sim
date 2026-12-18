"""Collect a Recording from live topics with rclpy."""

import time

from mbot_sim_tools.recording import PublisherInfo, Recording, TF_MESSAGE
import rclpy
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rosidl_runtime_py.utilities import get_message

_RELIABILITY = {'reliable': ReliabilityPolicy.RELIABLE,
                'best_effort': ReliabilityPolicy.BEST_EFFORT}
_DURABILITY = {'volatile': DurabilityPolicy.VOLATILE,
               'transient_local': DurabilityPolicy.TRANSIENT_LOCAL}


def subscription_qos(reliability, durability, msg_type):
    return QoSProfile(history=HistoryPolicy.KEEP_LAST,
                      depth=100 if msg_type == TF_MESSAGE else 20,
                      reliability=_RELIABILITY[reliability],
                      durability=_DURABILITY[durability])


def _publishers(node, topic):
    infos = []
    for p in node.get_publishers_info_by_topic(topic):
        namespace = p.node_namespace.rstrip('/')
        name = f'{namespace}/{p.node_name}'
        infos.append(PublisherInfo(name, p.topic_type,
                                   p.qos_profile.reliability.name.lower(),
                                   p.qos_profile.durability.name.lower()))
    return infos


# Messages queued while the subscriptions connect arrive in a burst once the
# executor spins. Their receive times would shrink the measured span and push
# rates 5 to 15 % up on a busy host, so the window starts after this delay.
WARMUP_S = 1.0


def collect_live(topics, duration, node_name, warmup=WARMUP_S):
    """
    Subscribe to topics for warmup + duration seconds of wall time.

    topics maps a topic name to a dict with 'type' ('pkg/msg/Name'),
    'reliability' and 'durability' (contract names), and 'raw' (optional:
    keep the serialized bytes, for topics that only need arrival times). Messages of volatile
    topics count only after warmup. Latched (transient local) topics count
    from the start. Returns a Recording whose publisher info comes from the
    ROS graph at the end of the window.
    """
    rec = Recording()
    recording = [False]
    rclpy.init()
    node = rclpy.create_node(node_name)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    try:
        for topic, spec in topics.items():
            msg_type = spec['type']
            latched = spec['durability'] == 'transient_local'

            def callback(msg, topic=topic, msg_type=msg_type, latched=latched):
                if latched or recording[0]:
                    rec.add(topic, msg_type, msg, time.time())

            node.create_subscription(
                get_message(msg_type), topic, callback,
                subscription_qos(spec['reliability'], spec['durability'], msg_type),
                raw=spec.get('raw', False))
        start = time.monotonic()
        try:
            while time.monotonic() < start + warmup:
                executor.spin_once(timeout_sec=0.05)
            recording[0] = True
            end = time.monotonic() + duration
            while time.monotonic() < end:
                executor.spin_once(timeout_sec=0.05)
        except ExternalShutdownException:
            raise KeyboardInterrupt from None
        for topic in topics:
            rec.publishers[topic] = _publishers(node, topic)
        rec.graph_topics = {name for name, _ in node.get_topic_names_and_types()}
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()
    return rec
