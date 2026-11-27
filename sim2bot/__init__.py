"""Python client for the Sim2Bot browser robot simulator.

Starts (or connects to) the local bridge and talks to the simulator in your
browser: build the scene, drive the robots, read telemetry and camera feeds —
the same way you'd talk to a real robot.

    from sim2bot import Sim

    with Sim(auto_bridge=True, wait_for_sim=True) as sim:
        with sim.scene.batch(clear=True, environment="studio"):
            arm = sim.scene.add_robot("franka-emika-panda")
            table = sim.scene.add_object("table", at=(0.55, 0, 0))
            apple = sim.scene.add_object("apple", on=table)
        arm.move_to_pose(apple.pose.above(0.10), wait=True)
        print(sim.scene.describe())

``Robot`` is the original name of ``Sim`` and still works.
"""

from .client import (
    CameraFrame,
    CameraStream,
    Reply,
    Robot,
    RobotInfo,
    RobotState,
    RoomDeviceInfo,
    Sim,
)
from .bridge import BridgeInfo, ensure_bridge, is_bridge_running, shutdown_managed_bridges
from .catalog import CatalogItem
from .errors import (
    CommandRejected,
    MotionError,
    MotionTimeout,
    NoSimulatorError,
    NotConnectedError,
    RequestError,
    RequestTimeout,
    RobotNotFound,
    SceneError,
    Sim2BotError,
    Unreachable,
    UnsupportedError,
)
from .frames import DepthFrame, SegmentationFrame
from .geometry import Pose, quat_from_yaw
from .handles import Grasp, RobotHandle
from .ui import Button, Panel, Text, Toggle
from .scene import (
    CameraHandle,
    Contact,
    LightHandle,
    ObjectHandle,
    Scene,
    SceneReport,
    SettleReport,
    Zone,
)

__all__ = [
    "Sim",
    "Robot",
    "RobotHandle",
    "Grasp",
    "RobotState",
    "RobotInfo",
    "RoomDeviceInfo",
    "CameraFrame",
    "CameraStream",
    "Reply",
    "Scene",
    "SceneReport",
    "SettleReport",
    "ObjectHandle",
    "CameraHandle",
    "LightHandle",
    "Zone",
    "Contact",
    "Panel",
    "Button",
    "Toggle",
    "Text",
    "CatalogItem",
    "DepthFrame",
    "SegmentationFrame",
    "Pose",
    "quat_from_yaw",
    "Sim2BotError",
    "NotConnectedError",
    "NoSimulatorError",
    "UnsupportedError",
    "RequestTimeout",
    "RequestError",
    "SceneError",
    "RobotNotFound",
    "CommandRejected",
    "MotionError",
    "MotionTimeout",
    "Unreachable",
    "BridgeInfo",
    "ensure_bridge",
    "is_bridge_running",
    "shutdown_managed_bridges",
]
