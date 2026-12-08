"""
Read rosbag2 recordings into a Recording.

Each storage file is opened directly with rosbag2_py.SequentialReader and
metadata.yaml is parsed with PyYAML. This avoids the rosbag2 metadata parser,
so a Jazzy bag (metadata version 9) also reads on Humble.
"""

from dataclasses import dataclass
from pathlib import Path

from mbot_sim_tools.recording import PublisherInfo, Recording
from rclpy.serialization import deserialize_message
import rosbag2_py
from rosidl_runtime_py.utilities import get_message
import yaml

STORAGE_BY_SUFFIX = {'.mcap': 'mcap', '.db3': 'sqlite3'}

# rmw enum values used by bags written before QoS policies were stored as names.
_RELIABILITY_BY_ID = {0: 'system_default', 1: 'reliable', 2: 'best_effort', 3: 'unknown',
                      4: 'best_available'}
_DURABILITY_BY_ID = {0: 'system_default', 1: 'transient_local', 2: 'volatile', 3: 'unknown',
                     4: 'best_available'}


@dataclass
class BagInfo:
    """Storage files, topic types and offered QoS of a bag."""

    files: list
    storage_id: str
    types: dict             # topic -> 'pkg/msg/Name'
    qos: dict               # topic -> [(reliability, durability)], one per offered profile
    ros_distro: str
    duration_s: float


def _policy_name(value, by_id):
    if value is None:
        return 'unknown'
    if isinstance(value, int):
        return by_id.get(value, 'unknown')
    name = getattr(value, 'name', value)  # rclpy policy enums carry a name
    return str(name).lower()


def parse_qos_profiles(value):
    """
    Return [(reliability, durability)] from offered_qos_profiles.

    Accepts the YAML string of older bags and of the mcap channel metadata, the
    list of mappings of metadata version 9, or a list of rclpy QoSProfile objects.
    """
    if isinstance(value, str):
        value = yaml.safe_load(value) if value.strip() else []
    profiles = []
    for p in value or []:
        if isinstance(p, dict):
            rel, dur = p.get('reliability'), p.get('durability')
        else:
            rel, dur = getattr(p, 'reliability', None), getattr(p, 'durability', None)
        profiles.append((_policy_name(rel, _RELIABILITY_BY_ID),
                         _policy_name(dur, _DURABILITY_BY_ID)))
    return profiles


def _resolve(bag_dir, relative):
    for candidate in (bag_dir / relative, bag_dir.parent / relative,
                      bag_dir / Path(relative).name):
        if candidate.is_file():
            return candidate
    raise FileNotFoundError(f'{relative} listed in the metadata of {bag_dir} not found')


def _open(path, storage_id, topics=None):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(path), storage_id=storage_id),
                rosbag2_py.ConverterOptions('', ''))
    if topics is not None:
        reader.set_filter(rosbag2_py.StorageFilter(topics=list(topics)))
    return reader


def load_bag_info(path):
    """Describe a bag given its directory, or one storage file (.mcap, .db3)."""
    path = Path(path).expanduser().resolve()
    bag_dir = path if path.is_dir() else path.parent
    meta = {}
    meta_file = bag_dir / 'metadata.yaml'
    if meta_file.is_file():
        meta = yaml.safe_load(meta_file.read_text())['rosbag2_bagfile_information']
        listed = [Path(f).name for f in meta.get('relative_file_paths', [])]
        if path.is_file() and path.name not in listed:
            meta = {}  # metadata of a different bag in the same directory

    if path.is_file():
        files = [path]
    elif meta:
        files = [_resolve(bag_dir, f) for f in meta['relative_file_paths']]
    else:
        files = sorted(f for f in bag_dir.iterdir() if f.suffix in STORAGE_BY_SUFFIX)
    if not files:
        raise FileNotFoundError(f'no bag storage files in {path}')
    storage_id = meta.get('storage_identifier') or STORAGE_BY_SUFFIX.get(files[0].suffix, 'mcap')

    reader = _open(files[0], storage_id)
    types, qos = {}, {}
    for t in reader.get_all_topics_and_types():
        types[t.name] = t.type
        qos[t.name] = parse_qos_profiles(t.offered_qos_profiles)
    for entry in meta.get('topics_with_message_count', []):
        md = entry['topic_metadata']
        qos[md['name']] = parse_qos_profiles(md.get('offered_qos_profiles'))

    duration = meta.get('duration', {}).get('nanoseconds')
    return BagInfo(
        files=files,
        storage_id=storage_id,
        types=types,
        qos=qos,
        ros_distro=meta.get('ros_distro', 'unknown'),
        duration_s=duration * 1e-9 if duration else float('nan'),
    )


def read_messages(info, topics=None):
    """Yield (topic, type, message, receive_time_s) in record order."""
    wanted = [t for t in info.types if topics is None or t in topics]
    if not wanted:
        return  # an empty filter would select every topic
    classes = {t: get_message(info.types[t]) for t in wanted}
    for f in info.files:
        reader = _open(f, info.storage_id, wanted)
        while reader.has_next():
            topic, data, t_ns = reader.read_next()
            yield topic, info.types[topic], deserialize_message(data, classes[topic]), t_ns * 1e-9


def record_bag(info, topics=None):
    """Build a Recording from a bag. Publisher info comes from the offered QoS profiles."""
    rec = Recording()
    for topic, msg_type in info.types.items():
        if topics is None or topic in topics:
            profiles = info.qos.get(topic) or [('unknown', 'unknown')]
            rec.publishers[topic] = [PublisherInfo('', msg_type, r, d) for r, d in profiles]
    for topic, msg_type, msg, recv_time in read_messages(info, topics):
        rec.add(topic, msg_type, msg, recv_time)
    return rec
