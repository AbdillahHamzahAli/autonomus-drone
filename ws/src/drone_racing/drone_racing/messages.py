"""Konversi Gate <-> vision_msgs dan nama topik PX4."""
import math

import numpy as np
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from vision_msgs.msg import Detection3D, Detection3DArray, ObjectHypothesisWithPose

from .track import Gate

LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL, history=HistoryPolicy.KEEP_LAST)
PX4_QOS = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL, history=HistoryPolicy.KEEP_LAST)


def px4_topic(direction, name, msg_type):
    """PX4 menambahkan _vN pada topik yang pesannya sudah berversi."""
    version = getattr(msg_type, 'MESSAGE_VERSION', 0)
    return f'/fmu/{direction}/{name}' + (f'_v{version}' if version else '')


def gates_to_msg(gates, stamp, scores=None):
    """gates: dict id -> Gate"""
    msg = Detection3DArray()
    msg.header.stamp = stamp
    msg.header.frame_id = 'map'
    for gate_id, gate in gates.items():
        det = Detection3D(header=msg.header, id=str(gate_id))
        det.bbox.center.position.x, det.bbox.center.position.y, det.bbox.center.position.z = \
            (float(v) for v in gate.center)
        det.bbox.center.orientation.z = math.sin(gate.yaw / 2)
        det.bbox.center.orientation.w = math.cos(gate.yaw / 2)
        hyp = ObjectHypothesisWithPose()
        hyp.hypothesis.class_id = 'gate'
        hyp.hypothesis.score = float(scores[gate_id]) if scores else 1.0
        det.results.append(hyp)
        msg.detections.append(det)
    return msg


def msg_to_gates(msg):
    gates = {}
    for det in msg.detections:
        p, q = det.bbox.center.position, det.bbox.center.orientation
        gates[int(det.id)] = Gate(np.array([p.x, p.y, p.z]), 2 * math.atan2(q.z, q.w))
    return gates
