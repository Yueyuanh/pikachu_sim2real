"""Render the operator views using real XML poses, no hardware or browser."""
from io import BytesIO
from pathlib import Path
import sys

import numpy as np
from PIL import Image

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from runtime.config import load_deploy_config
from preflight.check_hw_readonly import IMU_STEPS
from web.robot_renderer import RobotXmlRenderer, _euler_rpy_deg_to_quat_wxyz


def test_all_joint_markers_and_signed_imu_targets():
    cfg = load_deploy_config()
    renderer = RobotXmlRenderer(cfg)
    try:
        for joint in cfg.policy_joints:
            frames = []
            for pose in ("low", "live", "high"):
                jpeg = renderer.render_joint(joint.name, pose, cfg.default_biped_policy)
                rgb = np.array(Image.open(BytesIO(jpeg)))
                h, w = rgb.shape[:2]
                # Bright center of the dark pivot marker, surrounded by a dark ring.
                dark = rgb.max(axis=2) < 105
                white = rgb.min(axis=2) > 224
                ring = white.copy()
                for axis in (0, 1):
                    for offset in (-10, 10):
                        ring &= np.roll(dark, offset, axis=axis)
                assert ring[h//6:-h//6, w//6:-w//6].any(), (joint.name, pose)
                frames.append(rgb)
            assert np.count_nonzero(frames[0] != frames[2]) > 500, joint.name
        assert len(IMU_STEPS) == 7
        poses = []
        for step in IMU_STEPS:
            target = renderer.render_imu_target(step["id"], step["target_rpy_deg"])
            live = renderer.render_imu_live(step["id"], _euler_rpy_deg_to_quat_wxyz(*step["target_rpy_deg"]))
            # Compare rendered pixels, allowing subpixel rasterization and JPEG noise.
            expected = np.asarray(Image.open(BytesIO(target)), dtype=float)
            actual = np.asarray(Image.open(BytesIO(live)), dtype=float)
            diff = np.abs(expected - actual)
            assert diff.mean() < 0.1 and (diff > 15).mean() < 0.001, (step["id"], diff.mean())
            for previous in poses:
                assert np.abs(previous - expected).mean() > 0.5, step["id"]
            poses.append(expected)
    finally:
        renderer.close()
