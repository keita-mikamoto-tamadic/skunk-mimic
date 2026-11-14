"""Robot configuration loader (Python port of robot_config.cpp)."""

from dataclasses import dataclass
from typing import List
import json
import math


@dataclass
class AxisConfig:
    """Configuration for a single axis (motor)."""
    index: int
    name: str
    device_id: int
    comm_ch: int  # index into RobotConfig.comm_ch (default: 0)
    motdir: int
    initial_position: float
    mech_lim_max: float  # mechanical range upper limit [rad] (stopper angle)
    mech_lim_min: float  # mechanical range lower limit [rad]
    reset_at: str  # stopper the zero-set pushes against: "max" | "min" (default "min")
    velocity_limit: float
    accel_limit: float
    torque_limit: float

    @property
    def reset_limit(self) -> float:
        """Angle injected by the zero-set (SET_POSITION): the stopper pushed against."""
        return self.mech_lim_max if self.reset_at == "max" else self.mech_lim_min


@dataclass
class RobotConfig:
    """Robot configuration."""
    robot_name: str
    axis_count: int
    interpolation_time: float
    transport: str  # "socketcan" or "dummy"
    protocol: str  # "moteus" (default) or "foctive"
    imu_mount_rpy_deg: List[float]  # IMU mount rotation [roll, pitch, yaw] deg
    comm_ch: List[str]  # SocketCAN netdev names, e.g. ["can0", "can1"]
    axes: List[AxisConfig]
    model_mjcf: str = ""  # repo-relative MJCF path (e.g. "robot_file/mimic_v2_5/mimic_v2_5.xml"), default ""


def _parse_double(value) -> float:
    """Parse double with NaN support for string values."""
    if isinstance(value, str):
        return math.nan
    return float(value)


def parse(json_str: str) -> RobotConfig:
    """Parse JSON string to RobotConfig.

    Args:
        json_str: JSON string containing robot configuration

    Returns:
        RobotConfig object
    """
    data = json.loads(json_str)

    axes = []
    for ax in data["axes"]:
        reset_at = ax.get("reset_at", "min")
        if reset_at not in ("max", "min"):
            raise ValueError(f"robot_config: axis '{ax['name']}' reset_at must be "
                             f"\"max\" or \"min\": {reset_at}")
        axes.append(AxisConfig(
            index=ax["index"],
            name=ax["name"],
            device_id=ax["device_id"],
            comm_ch=ax.get("comm_ch", 0),
            motdir=ax["motdir"],
            initial_position=ax["initial_position"],
            mech_lim_max=ax["mech_lim_max"],
            mech_lim_min=ax["mech_lim_min"],
            reset_at=reset_at,
            velocity_limit=_parse_double(ax["velocity_limit"]),
            accel_limit=_parse_double(ax["accel_limit"]),
            torque_limit=ax["torque_limit"]
        ))

    return RobotConfig(
        robot_name=data["robot_name"],
        axis_count=data["axis_count"],
        interpolation_time=data["interpolation_time"],
        transport=data.get("transport", "socketcan"),
        protocol=data.get("protocol", "moteus"),
        imu_mount_rpy_deg=data.get("imu_mount_rpy_deg", [0.0, 0.0, 0.0]),
        comm_ch=data.get("comm_ch", ["can0"]),
        axes=axes,
        model_mjcf=data.get("model_mjcf", ""),
    )


def load_from_file(path: str) -> RobotConfig:
    """Load RobotConfig from JSON file.

    Args:
        path: Path to JSON configuration file

    Returns:
        RobotConfig object
    """
    with open(path, "r", encoding="utf-8") as f:
        return parse(f.read())
