"""Core engine for Stage 06 Real2Sim short-horizon rollout and diagnostics."""

from .log_loader import (
    RealRecording,
    RecordingSegment,
    discover_recordings,
    load_recording,
    load_topology_meta,
)
from .metrics import (
    BatchEvalSummary,
    RolloutMetrics,
    SweepResult,
    compute_rollout_metrics,
    run_parameter_sensitivity_sweep,
    run_sliding_window_batch,
)
from .physics_rollout import (
    L0ParityResult,
    RolloutConfig,
    RolloutResult,
    ShortHorizonRolloutEngine,
)

__all__ = [
    "BatchEvalSummary",
    "L0ParityResult",
    "RealRecording",
    "RecordingSegment",
    "RolloutConfig",
    "RolloutMetrics",
    "RolloutResult",
    "ShortHorizonRolloutEngine",
    "SweepResult",
    "compute_rollout_metrics",
    "discover_recordings",
    "load_recording",
    "load_topology_meta",
    "run_parameter_sensitivity_sweep",
    "run_sliding_window_batch",
]
