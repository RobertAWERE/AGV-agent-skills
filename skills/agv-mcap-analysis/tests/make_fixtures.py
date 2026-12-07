#!/usr/bin/env python3
"""Generate small synthetic MCAPs in each supported format, for smoke-testing the analyser.

Each fixture: a 20 s drive (accelerate, cruise 0.5 m/s, stop), one WARN log, one diagnostic going ERROR,
an e-stop boolean going true, a lift joint moving, and a 3 s dropout on the pose topic.

Usage: python3 make_fixtures.py OUT_DIR
"""
import json
import os
import sys

from mcap.writer import Writer

T0 = 1_796_040_000_000_000_000
DT = 0.1


def profile():
    """Yield (t_ns, x_m, v_mps, lift_m, estop, in_dropout)."""
    x = 0.0
    for i in range(int(20 / DT)):
        s = i * DT
        v = 0.0 if s < 2 or s > 16 else min(0.5, (s - 2) * 0.5) if s < 12 else max(0.0, 0.5 - (s - 12) * 0.25)
        x += v * DT
        lift = 0.08 if s < 17 else min(0.48, 0.08 + (s - 17) * 0.15)
        yield T0 + int(s * 1e9), x, v, lift, s >= 18.5, 8.0 <= s < 11.0


ODOM_DEF = """std_msgs/Header header
string child_frame_id
geometry_msgs/PoseWithCovariance pose
geometry_msgs/TwistWithCovariance twist
================================================================================
MSG: std_msgs/Header
builtin_interfaces/Time stamp
string frame_id
================================================================================
MSG: builtin_interfaces/Time
int32 sec
uint32 nanosec
================================================================================
MSG: geometry_msgs/PoseWithCovariance
geometry_msgs/Pose pose
float64[36] covariance
================================================================================
MSG: geometry_msgs/Pose
geometry_msgs/Point position
geometry_msgs/Quaternion orientation
================================================================================
MSG: geometry_msgs/Point
float64 x
float64 y
float64 z
================================================================================
MSG: geometry_msgs/Quaternion
float64 x
float64 y
float64 z
float64 w
================================================================================
MSG: geometry_msgs/TwistWithCovariance
geometry_msgs/Twist twist
float64[36] covariance
================================================================================
MSG: geometry_msgs/Twist
geometry_msgs/Vector3 linear
geometry_msgs/Vector3 angular
================================================================================
MSG: geometry_msgs/Vector3
float64 x
float64 y
float64 z"""

LOG_DEF = """builtin_interfaces/Time stamp
uint8 level
string name
string msg
string file
string function
uint32 line
================================================================================
MSG: builtin_interfaces/Time
int32 sec
uint32 nanosec"""

DIAG_DEF = """std_msgs/Header header
diagnostic_msgs/DiagnosticStatus[] status
================================================================================
MSG: std_msgs/Header
builtin_interfaces/Time stamp
string frame_id
================================================================================
MSG: builtin_interfaces/Time
int32 sec
uint32 nanosec
================================================================================
MSG: diagnostic_msgs/DiagnosticStatus
byte level
string name
string message
string hardware_id
diagnostic_msgs/KeyValue[] values
================================================================================
MSG: diagnostic_msgs/KeyValue
string key
string value"""

JOINT_DEF = """std_msgs/Header header
string[] name
float64[] position
float64[] velocity
float64[] effort
================================================================================
MSG: std_msgs/Header
builtin_interfaces/Time stamp
string frame_id
================================================================================
MSG: builtin_interfaces/Time
int32 sec
uint32 nanosec"""


def ros2(path):
    from mcap_ros2.writer import Writer as R2
    with open(path, "wb") as f:
        w = R2(f)
        odom = w.register_msgdef("nav_msgs/msg/Odometry", ODOM_DEF)
        log = w.register_msgdef("rcl_interfaces/msg/Log", LOG_DEF)
        diag = w.register_msgdef("diagnostic_msgs/msg/DiagnosticArray", DIAG_DEF)
        estop = w.register_msgdef("std_msgs/msg/Bool", "bool data")
        joint = w.register_msgdef("sensor_msgs/msg/JointState", JOINT_DEF)
        hdr = lambda t: {"stamp": {"sec": t // 10**9, "nanosec": t % 10**9}, "frame_id": "odom"}
        for t, x, v, lift, es, drop in profile():
            if not drop:
                w.write_message("/odom", odom, {"header": hdr(t), "child_frame_id": "base_link",
                                "pose": {"pose": {"position": {"x": x, "y": 0.0, "z": 0.0}, "orientation": {"x": 0, "y": 0, "z": 0, "w": 1}}, "covariance": [0.0] * 36},
                                "twist": {"twist": {"linear": {"x": v, "y": 0, "z": 0}, "angular": {"x": 0, "y": 0, "z": 0}}, "covariance": [0.0] * 36}},
                                log_time=t, publish_time=t)
            w.write_message("/safety/estop", estop, {"data": es}, log_time=t, publish_time=t)
            w.write_message("/joint_states", joint, {"header": hdr(t), "name": ["lift_joint"], "position": [lift], "velocity": [0.0], "effort": [0.0]}, log_time=t, publish_time=t)
            s = (t - T0) / 1e9
            if abs(s - 5.0) < 1e-6:
                w.write_message("/rosout", log, {"stamp": hdr(t)["stamp"], "level": 30, "name": "nav", "msg": "Obstacle close, slowing down", "file": "", "function": "", "line": 0}, log_time=t, publish_time=t)
            if abs(s % 1.0) < 1e-6:
                lvl = 2 if s >= 14 else 0
                w.write_message("/diagnostics", diag, {"header": hdr(t), "status": [{"level": lvl, "name": "drive", "message": "overcurrent" if lvl else "ok", "hardware_id": "motor1", "values": []}]}, log_time=t, publish_time=t)
        w.finish()


def protobuf(path):
    from foxglove_schemas_protobuf.PoseInFrame_pb2 import PoseInFrame
    from foxglove_schemas_protobuf.Log_pb2 import Log
    from mcap_protobuf.writer import Writer as PW
    with open(path, "wb") as f, PW(f) as w:
        for t, x, v, lift, es, drop in profile():
            if not drop:
                m = PoseInFrame()
                m.timestamp.FromNanoseconds(t)
                m.frame_id = "map"
                m.pose.position.x = x
                m.pose.orientation.w = 1.0
                w.write_message("/pose", m, log_time=t, publish_time=t)
            if abs((t - T0) / 1e9 - 5.0) < 1e-6:
                lg = Log()
                lg.timestamp.FromNanoseconds(t)
                lg.level = Log.WARNING
                lg.message = "Obstacle close, slowing down"
                lg.name = "nav"
                w.write_message("/log", lg, log_time=t, publish_time=t)


def json_generic(path):
    with open(path, "wb") as f:
        w = Writer(f)
        w.start(profile="", library="fixture")
        s1 = w.register_schema("Odom", "jsonschema", json.dumps({"type": "object"}).encode())
        s2 = w.register_schema("Event", "jsonschema", json.dumps({"type": "object"}).encode())
        c1 = w.register_channel("/odom", "json", s1)
        c2 = w.register_channel("/events", "json", s2)
        for t, x, v, lift, es, drop in profile():
            if not drop:
                w.add_message(c1, log_time=t, publish_time=t, data=json.dumps({"pose": {"position": {"x": x, "y": 0}, "orientation": {"w": 1}},
                                                                         "twist": {"twist": {"linear": {"x": v}}}, "estop": es}).encode())
            if abs((t - T0) / 1e9 - 5.0) < 1e-6:
                w.add_message(c2, log_time=t, publish_time=t, data=json.dumps({"level": 4, "msg": "Obstacle close, slowing down", "name": "nav"}).encode())
        w.finish()


def ros1(path):
    """ROS 1: an e-stop Bool and one ERROR on /rosout (no odometry)."""
    from mcap_ros1._vendor.genpy.dynamic import generate_dynamic
    from mcap_ros1.writer import Writer as R1
    Log = generate_dynamic("rosgraph_msgs/Log", "Header header\nbyte level\nstring name\nstring msg\nstring file\n"
                           "string function\nuint32 line\nstring[] topics\n" + "=" * 80 +
                           "\nMSG: std_msgs/Header\nuint32 seq\ntime stamp\nstring frame_id")["rosgraph_msgs/Log"]
    Bool = generate_dynamic("std_msgs/Bool", "bool data")["std_msgs/Bool"]
    with open(path, "wb") as f:
        w = R1(f)
        for t, x, v, lift, es, drop in profile():
            w.write_message("/estop", Bool(data=es), log_time=t, publish_time=t)
            if abs((t - T0) / 1e9 - 5.0) < 1e-6:
                w.write_message("/rosout", Log(level=8, name="drive", msg="Motor overcurrent"), log_time=t, publish_time=t)
        w.finish()


def unsupported(path):
    with open(path, "wb") as f:
        w = Writer(f)
        w.start(profile="", library="fixture")
        s = w.register_schema("Thing", "flatbuffer", b"\x00")
        c = w.register_channel("/thing", "flatbuffer", s)
        for i in range(10):
            w.add_message(c, log_time=T0 + i * 10**8, publish_time=T0 + i * 10**8, data=b"\x00\x01")
        w.finish()


def _json(path, gen):
    with open(path, "wb") as f:
        w = Writer(f)
        w.start(profile="", library="fixture")
        s = w.register_schema("Pose", "jsonschema", b"{}")
        c = w.register_channel("/pose", "json", s)
        for t, d in gen():
            w.add_message(c, log_time=t, publish_time=t, data=json.dumps(d).encode())
        w.finish()


def stress(out):
    """Recordings that broke v1: pose in millimetres with a 2 m localisation jump while parked; one shared timestamp."""
    _json(os.path.join(out, "mm_jump.mcap"),
          lambda: ((T0 + i * 100_000_000, {"pose": {"position": {"x": 143000 + (2000 if i > 100 else 0), "y": 25900}}}) for i in range(200)))
    _json(os.path.join(out, "same_ts.mcap"),
          lambda: ((T0, {"pose": {"position": {"x": i * 0.01, "y": 0}}, "twist": {"twist": {"linear": {"x": 0.5}}}}) for i in range(50)))
    # a truncated copy of a valid recording
    src = os.path.join(out, "ros2.mcap")
    if os.path.exists(src):
        data = open(src, "rb").read()
        open(os.path.join(out, "truncated.mcap"), "wb").write(data[: len(data) // 2])


if __name__ == "__main__":
    out = sys.argv[1] if len(sys.argv) > 1 else "fixtures"
    os.makedirs(out, exist_ok=True)
    ros2(os.path.join(out, "ros2.mcap"))
    protobuf(os.path.join(out, "protobuf.mcap"))
    json_generic(os.path.join(out, "json.mcap"))
    ros1(os.path.join(out, "ros1.mcap"))
    unsupported(os.path.join(out, "flatbuffer.mcap"))
    print("fixtures written to", out)
