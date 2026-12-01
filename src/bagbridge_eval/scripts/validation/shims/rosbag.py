"""Stand-in for ROS1's rosbag.Bag on top of the pure-Python `rosbags` reader."""
import re
from rosbags.rosbag1 import Reader
from rosbags.serde import deserialize_cdr, ros1_to_cdr
from rosbags.typesys import get_types_from_msg, register_types
from rosbags.typesys import types as _types


class _Time:
    def __init__(self, ns):
        self.ns = ns

    def to_sec(self):
        return self.ns * 1e-9


# Header stamps in ROS1 code use .to_sec().
_types.builtin_interfaces__msg__Time.to_sec = lambda self: self.sec + self.nanosec * 1e-9


def _register(msgtype, msgdef):
    sections = re.split(r'\n=+\n', msgdef)
    found = {}
    name = msgtype
    for i, sec in enumerate(sections):
        if i > 0:
            first, _, sec = sec.partition('\n')
            name = first.replace('MSG: ', '').strip()
        name = name if '/msg/' in name else name.replace('/', '/msg/')
        if name.replace('/', '__') in dir(_types):
            continue  # built-in (ROS2-style) definition is wire-compatible via ros1_to_cdr
        found.update(get_types_from_msg(sec, name))
    if found:
        register_types(found)


class Bag:
    def __init__(self, path):
        self._reader = Reader(path)
        self._reader.open()
        for c in self._reader.connections:
            _register(c.msgtype, c.msgdef)

    def get_start_time(self):
        return self._reader.start_time * 1e-9

    def get_end_time(self):
        return self._reader.end_time * 1e-9

    def read_messages(self, topics=None):
        conns = [c for c in self._reader.connections if topics is None or c.topic in topics]
        # rosbags yields (time, file position) order; ROS1's rosbag merges per-connection
        # indexes, so equal timestamps come out by connection id first. A stable sort on
        # (time, connection id) over the file-ordered stream reproduces that.
        entries = sorted(self._reader.messages(connections=conns), key=lambda e: (e[1], e[0].id))
        for conn, t, raw in entries:
            msg = deserialize_cdr(ros1_to_cdr(raw, conn.msgtype), conn.msgtype)
            yield conn.topic, msg, _Time(t)
