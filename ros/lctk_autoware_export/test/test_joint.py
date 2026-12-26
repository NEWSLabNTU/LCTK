"""Multi-entry export of a Constellation solution (joint.py)."""

import numpy as np
from lctk_autoware_export.frames import (
    OPTICAL_IN_CAMERA_LINK,
    entry_to_transform,
    inv_transform,
    make_transform,
    rpy_to_matrix,
)
from lctk_autoware_export.joint import kit_entries


def _pose(roll, pitch, yaw, t):
    return make_transform(rpy_to_matrix(roll, pitch, yaw), t)


# Ground truth in the kit frame: two lidars and a camera (camera_link).
KIT = {
    "top": _pose(0.0, 0.0, 0.1, [0.5, 0.0, 1.8]),
    "front": _pose(0.02, -0.05, 0.0, [2.1, 0.1, 0.6]),
    "cam_link": _pose(0.0, 0.1, -0.2, [1.9, -0.3, 1.2]),
}
KINDS = {"top": "lidar", "front": "lidar", "cam": "camera"}


def _solution(reference="top"):
    """Poses in the reference frame, cameras as optical frames, like the solver writes."""
    world = {
        "top": KIT["top"],
        "front": KIT["front"],
        "cam": KIT["cam_link"] @ OPTICAL_IN_CAMERA_LINK,
    }
    ref = inv_transform(world[reference])
    return {name: ref @ pose for name, pose in world.items()}


def _check(entries, child, expected):
    np.testing.assert_allclose(entry_to_transform(entries[child]), expected, atol=1e-9)


def test_lidar_anchor_recovers_every_entry():
    entries = kit_entries(
        _solution(), KINDS, "top", KIT["top"], {"front": "front", "cam": "cam_link"}
    )
    _check(entries, "front", KIT["front"])
    _check(entries, "cam_link", KIT["cam_link"])


def test_camera_anchor_uses_its_camera_link_entry():
    """The kit entry of a camera is its camera_link, not the optical frame solved for."""
    entries = kit_entries(
        _solution("cam"),
        KINDS,
        "cam",
        KIT["cam_link"],
        {"top": "top", "front": "front"},
    )
    _check(entries, "top", KIT["top"])
    _check(entries, "front", KIT["front"])


def test_patch_joint_writes_every_mapped_sensor(tmp_path):
    """#15: one solution, every sensor into the kit YAML; the anchor stays untouched."""
    from lctk_autoware_export.frames import transform_to_entry
    from lctk_autoware_export.joint import patch_joint

    target = tmp_path / "sensor_kit_calibration.yaml"
    target.write_text(
        "# kit calibration\nsensor_kit_base_link:\n  top:\n"
        + "".join(f"    {k}: {v}\n" for k, v in transform_to_entry(KIT["top"]).items())
    )
    solution = {
        "poses": {n: p.tolist() for n, p in _solution().items()},
        "kinds": KINDS,
    }
    patch_joint(target, solution, "top", "top", {"front": "front", "cam": "cam_link"})
    import yaml

    kit = yaml.safe_load(target.read_text())["sensor_kit_base_link"]
    assert set(kit) == {"top", "front", "cam_link"}
    _check(kit, "front", KIT["front"])
    _check(kit, "cam_link", KIT["cam_link"])
    assert "# kit calibration" in target.read_text()
