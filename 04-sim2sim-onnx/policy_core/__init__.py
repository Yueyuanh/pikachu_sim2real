"""Pure numpy + onnxruntime 4-model gating inference core (shared by Stage 04 & Stage 05).

ZERO dependency on mjlab, mujoco, torch, or viser.
"""

from .bundle import BundleMeta, ControllerMeta, load_bundle
from .gamepad import (
    DEFAULT_GAMEPAD_CONFIG_PATH,
    DriveGate,
    DriveMapping,
    GamepadActions,
    GamepadCommand,
    GamepadCommandBackend,
    GamepadSnapshot,
    LinuxGamepad,
    load_drive_mapping,
    save_drive_mapping,
)
from .gating import GateConfig, GatedController, PostureBrake, PostureSlew
from .observations import HoldState, MotionClipPlayer, ObservationBuilder, RobotState
from .onnx_runner import OnnxPolicySession
from .safety import Rule, RuleMonitor, SafetyPolicy
from .topology import RobotTopology, load_topology

__all__ = (
    "BundleMeta",
    "ControllerMeta",
    "DEFAULT_GAMEPAD_CONFIG_PATH",
    "DriveGate",
    "DriveMapping",
    "GamepadActions",
    "GamepadCommand",
    "GamepadCommandBackend",
    "GamepadSnapshot",
    "GateConfig",
    "GatedController",
    "HoldState",
    "LinuxGamepad",
    "MotionClipPlayer",
    "ObservationBuilder",
    "OnnxPolicySession",
    "PostureBrake",
    "PostureSlew",
    "RobotState",
    "RobotTopology",
    "Rule",
    "RuleMonitor",
    "SafetyPolicy",
    "load_bundle",
    "load_drive_mapping",
    "load_topology",
    "save_drive_mapping",
)
