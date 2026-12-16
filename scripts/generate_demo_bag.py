#!/usr/bin/env python3
"""Generate the synthetic sample bag bundled with the browser demo.

Reuses the CDR builders from tests/conftest.py to create a small,
deterministic handheld-SLAM-flavored .db3 with a mix of good and
warning findings:

- /imu        sensor_msgs/msg/Imu      100 Hz (low for LIO -> warning)
- /gnss/fix   sensor_msgs/msg/NavSatFix  5 Hz with a degraded patch
- /odom       nav_msgs/msg/Odometry     30 Hz
- /tf         tf2_msgs/msg/TFMessage    30 Hz

Three files are written next to each other (all deterministic):

- sample_bag.db3           the bag above
- sample_bag_degraded.db3  same rig, worse run: noisy IMU with a dropout,
                           longer GNSS outage and a TF stall (for `compare`)
- sample_bag.mcap          sample_bag.db3 re-packed as MCAP with full
                           ros2msg schemas

Usage:
    python3 scripts/generate_demo_bag.py [output_dir]
"""

from __future__ import annotations

import importlib.util
import sys
from pathlib import Path

import numpy as np

REPO_ROOT = Path(__file__).resolve().parent.parent
DEFAULT_OUTPUT_DIR = REPO_ROOT / "docs" / "demo"

spec = importlib.util.spec_from_file_location(
    "bagx_test_conftest", REPO_ROOT / "tests" / "conftest.py"
)
conftest = importlib.util.module_from_spec(spec)
spec.loader.exec_module(conftest)

START_SEC = 1_700_000_000
DURATION_S = 8.0


def _stamp(t: float) -> tuple[int, int, int]:
    """Return (sec, nanosec, timestamp_ns) for offset t seconds."""
    ns = int((START_SEC + t) * 1e9)
    return ns // 1_000_000_000, ns % 1_000_000_000, ns


TOPICS = [
    {"name": "/imu", "type": "sensor_msgs/msg/Imu", "format": "cdr"},
    {"name": "/gnss/fix", "type": "sensor_msgs/msg/NavSatFix", "format": "cdr"},
    {"name": "/odom", "type": "nav_msgs/msg/Odometry", "format": "cdr"},
    {"name": "/tf", "type": "tf2_msgs/msg/TFMessage", "format": "cdr"},
]


def build_messages(degraded: bool = False) -> list[dict]:
    """Build the sample's messages; ``degraded`` makes a worse run of the same rig."""
    rng = np.random.default_rng(43 if degraded else 42)
    messages = []

    # IMU: 100 Hz, static (accel ~ 9.81) with realistic noise levels.
    # Degraded: 6x the noise and a 0.6 s dropout.
    imu_rate = 100
    accel_sigma = 0.3 if degraded else 0.05
    gyro_sigma = 0.012 if degraded else 0.002
    for i in range(int(DURATION_S * imu_rate)):
        t = i / imu_rate
        if degraded and 5.0 <= t < 5.6:
            continue
        sec, nanosec, ts = _stamp(t)
        accel = (
            float(rng.normal(0.0, accel_sigma)),
            float(rng.normal(0.0, accel_sigma)),
            float(9.81 + rng.normal(0.0, accel_sigma)),
        )
        gyro = tuple(float(rng.normal(0.0, gyro_sigma)) for _ in range(3))
        messages.append(
            {
                "topic": "/imu",
                "timestamp_ns": ts,
                "data": conftest.build_imu_cdr(sec, nanosec, accel=accel, gyro=gyro),
            }
        )

    # GNSS: 5 Hz, good fix except a degraded patch in the middle
    # (longer in the degraded run).
    gnss_rate = 5
    n_gnss = int(DURATION_S * gnss_rate)
    patch = (n_gnss // 5, n_gnss * 4 // 5) if degraded else (n_gnss * 2 // 5, n_gnss * 3 // 5)
    for i in range(n_gnss):
        sec, nanosec, ts = _stamp(i / gnss_rate)
        in_patch = patch[0] <= i < patch[1]
        status = -1 if in_patch else 0
        hdop_sq = 9.0 if in_patch else 1.2
        messages.append(
            {
                "topic": "/gnss/fix",
                "timestamp_ns": ts,
                "data": conftest.build_navsatfix_cdr(
                    sec,
                    nanosec,
                    status=status,
                    latitude=35.6812 + i * 1e-6,
                    longitude=139.7671 + i * 1e-6,
                    altitude=40.0,
                    hdop_squared=hdop_sq,
                ),
            }
        )

    # Odometry + TF: 30 Hz, slow forward motion. Degraded: TF stalls for 1 s.
    odom_rate = 30
    for i in range(int(DURATION_S * odom_rate)):
        t = i / odom_rate
        sec, nanosec, ts = _stamp(t)
        position = (0.5 * t, 0.0, 0.0)
        orientation = (0.0, 0.0, 0.0, 1.0)
        messages.append(
            {
                "topic": "/odom",
                "timestamp_ns": ts,
                "data": conftest.build_odometry_cdr(
                    sec, nanosec, position, orientation, (0.5, 0.0, 0.0), (0.0, 0.0, 0.0)
                ),
            }
        )
        if degraded and 3.0 <= t < 4.0:
            continue
        messages.append(
            {
                "topic": "/tf",
                "timestamp_ns": ts,
                "data": conftest.build_tf_message_cdr(
                    sec, nanosec, position, orientation, "odom", "base_link"
                ),
            }
        )
    return messages


# Full ros2msg definitions (with dependencies) so MCAP readers can decode
# the sample with mcap-ros2-support instead of falling back to raw CDR.
_HEADER = """
================================================================================
MSG: std_msgs/Header
builtin_interfaces/Time stamp
string frame_id
================================================================================
MSG: builtin_interfaces/Time
int32 sec
uint32 nanosec"""
_VEC3 = """
================================================================================
MSG: geometry_msgs/Vector3
float64 x
float64 y
float64 z"""
_QUAT = """
================================================================================
MSG: geometry_msgs/Quaternion
float64 x 0
float64 y 0
float64 z 0
float64 w 1"""
_POINT = """
================================================================================
MSG: geometry_msgs/Point
float64 x
float64 y
float64 z"""
_POSE = """
================================================================================
MSG: geometry_msgs/Pose
Point position
Quaternion orientation"""
_TWIST = """
================================================================================
MSG: geometry_msgs/Twist
Vector3 linear
Vector3 angular"""

MCAP_SCHEMAS = {
    "sensor_msgs/msg/Imu": """std_msgs/Header header
geometry_msgs/Quaternion orientation
float64[9] orientation_covariance
geometry_msgs/Vector3 angular_velocity
float64[9] angular_velocity_covariance
geometry_msgs/Vector3 linear_acceleration
float64[9] linear_acceleration_covariance"""
    + _HEADER
    + _QUAT
    + _VEC3,
    "sensor_msgs/msg/NavSatFix": """std_msgs/Header header
sensor_msgs/NavSatStatus status
float64 latitude
float64 longitude
float64 altitude
float64[9] position_covariance
uint8 position_covariance_type"""
    + _HEADER
    + """
================================================================================
MSG: sensor_msgs/NavSatStatus
int8 status
uint16 service""",
    "nav_msgs/msg/Odometry": """std_msgs/Header header
string child_frame_id
geometry_msgs/PoseWithCovariance pose
geometry_msgs/TwistWithCovariance twist"""
    + _HEADER
    + """
================================================================================
MSG: geometry_msgs/PoseWithCovariance
Pose pose
float64[36] covariance"""
    + _POSE
    + _POINT
    + _QUAT
    + """
================================================================================
MSG: geometry_msgs/TwistWithCovariance
Twist twist
float64[36] covariance"""
    + _TWIST
    + _VEC3,
    "tf2_msgs/msg/TFMessage": """geometry_msgs/TransformStamped[] transforms
================================================================================
MSG: geometry_msgs/TransformStamped
std_msgs/Header header
string child_frame_id
Transform transform"""
    + _HEADER
    + """
================================================================================
MSG: geometry_msgs/Transform
Vector3 translation
Quaternion rotation"""
    + _VEC3
    + _QUAT,
}


def _write_db3(output: Path, messages: list[dict]) -> None:
    output.unlink(missing_ok=True)
    for suffix in ("-shm", "-wal"):
        Path(str(output) + suffix).unlink(missing_ok=True)
    conftest._create_db3(output, TOPICS, messages)


def _write_mcap(output: Path, messages: list[dict]) -> None:
    from mcap.writer import CompressionType, Writer

    output.unlink(missing_ok=True)
    with open(output, "wb") as f:
        writer = Writer(f, compression=CompressionType.ZSTD)
        writer.start(profile="ros2", library="bagx generate_demo_bag")
        channel_ids = {}
        for topic in TOPICS:
            schema_id = writer.register_schema(
                name=topic["type"],
                encoding="ros2msg",
                data=MCAP_SCHEMAS[topic["type"]].encode(),
            )
            channel_ids[topic["name"]] = writer.register_channel(
                topic=topic["name"], message_encoding="cdr", schema_id=schema_id
            )
        for seq, msg in enumerate(sorted(messages, key=lambda m: m["timestamp_ns"])):
            writer.add_message(
                channel_id=channel_ids[msg["topic"]],
                log_time=msg["timestamp_ns"],
                publish_time=msg["timestamp_ns"],
                data=msg["data"],
                sequence=seq,
            )
        writer.finish()


def main() -> None:
    out_dir = Path(sys.argv[1]) if len(sys.argv) > 1 else DEFAULT_OUTPUT_DIR
    out_dir.mkdir(parents=True, exist_ok=True)

    good = build_messages()
    outputs = [
        (out_dir / "sample_bag.db3", lambda p: _write_db3(p, good), len(good)),
    ]
    degraded = build_messages(degraded=True)
    outputs.append(
        (out_dir / "sample_bag_degraded.db3", lambda p: _write_db3(p, degraded), len(degraded))
    )
    outputs.append((out_dir / "sample_bag.mcap", lambda p: _write_mcap(p, good), len(good)))

    for path, write, count in outputs:
        write(path)
        print(f"wrote {path} ({count} msgs, {path.stat().st_size / 1024:.0f} KiB)")


if __name__ == "__main__":
    main()
