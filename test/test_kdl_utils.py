import math

import PyKDL

from teleop_core import kdl_utils


def _frame(x, y, z, r, p, yaw):
    return PyKDL.Frame(PyKDL.Rotation.RPY(r, p, yaw), PyKDL.Vector(x, y, z))


def _close(a, b, tol=1e-9):
    return PyKDL.Equal(a, b, tol)


def test_pose_round_trip():
    f = _frame(0.1, -0.2, 0.3, 0.4, -0.5, 0.6)
    assert _close(kdl_utils.pose_to_frame(kdl_utils.frame_to_pose(f)), f)


def test_rotvec_round_trip():
    f = _frame(1.0, 2.0, 3.0, 0.1, 0.2, 0.3)
    r = f.M.GetRot()
    g = kdl_utils.frame_from_rotvec([f.p.x(), f.p.y(), f.p.z(), r.x(), r.y(), r.z()])
    assert _close(f, g)
    assert _close(kdl_utils.frame_from_rotvec([0, 0, 0, 0, 0, 0]), PyKDL.Frame())


def test_no_haptic_motion_commands_tcp0():
    anchor = _frame(0.05, 0.0, -0.02, 0.3, 0.1, -0.2)
    tcp0 = _frame(0.5, 0.1, 0.4, math.pi, 0.0, 0.2)
    viewer_rb = kdl_utils.rotation_from_list([0, -1, 0, 1, 0, 0, 0, 0, 1])
    t0a = kdl_utils.anchor_transform(anchor, tcp0, viewer_rb)
    cmd = kdl_utils.relative_command(anchor, anchor, tcp0, t0a, 5.0, 1.0)
    assert _close(cmd, tcp0)


def test_position_scaling_and_lock():
    rel = _frame(0.01, 0.02, -0.03, 0.1, 0.0, 0.0)
    scaled = kdl_utils.scale(rel, 2.0, 1.0)
    assert _close(scaled.p, rel.p * 2.0)
    assert _close(scaled.M, rel.M)
    locked = kdl_utils.scale(rel, 2.0, 1.0, lock_position=True)
    assert _close(locked.p, PyKDL.Vector())


def test_translation_maps_through_viewer_frames():
    # Haptic anchored at identity, robot TCP0 at identity, viewer->robotbase identity.
    # A +y move in the haptic frame is +z in the viewer frame (VIEWER_HAPTIC).
    anchor = PyKDL.Frame()
    tcp0 = PyKDL.Frame()
    t0a = kdl_utils.anchor_transform(anchor, tcp0, PyKDL.Frame())
    now = PyKDL.Frame(PyKDL.Vector(0.0, 0.01, 0.0))
    cmd = kdl_utils.relative_command(anchor, now, tcp0, t0a)
    assert _close(cmd.p, PyKDL.Vector(0.0, 0.0, 0.01))


def _haptic_delta(anchor, tcp0, viewer_rb, dp=PyKDL.Vector(), drot=PyKDL.Rotation()):
    """Command for a stylus move/rotation given in the haptic BASE frame.

    Returns (robot translation, robot rotation) in the robot base frame.
    """
    t0a = kdl_utils.anchor_transform(anchor, tcp0, viewer_rb)
    now = PyKDL.Frame(drot * anchor.M, anchor.p + dp)
    cmd = kdl_utils.relative_command(anchor, now, tcp0, t0a)
    return cmd.p - tcp0.p, cmd.M * tcp0.M.Inverse()


def test_similarity_transform_is_independent_of_stylus_and_tool_orientation():
    # Kinova default: operator behind the robot, looking along robot +x.
    viewer_rb = kdl_utils.rotation_from_list([0, -1, 0, 1, 0, 0, 0, 0, 1])
    cases = [  # (haptic-base delta, expected robot-base delta)
        (PyKDL.Vector(0.01, 0, 0), PyKDL.Vector(0, -0.01, 0)),   # right -> robot right (-y)
        (PyKDL.Vector(0, 0.01, 0), PyKDL.Vector(0, 0, 0.01)),    # up -> +z
        (PyKDL.Vector(0, 0, -0.01), PyKDL.Vector(0.01, 0, 0)),   # away from operator -> +x
    ]
    for anchor in (PyKDL.Frame(), _frame(0.0, -0.065, -0.088, -0.42, 0.1, -0.13)):
        for tcp0 in (PyKDL.Frame(), _frame(0.5, 0.1, 0.4, math.pi, 0.3, 0.7)):
            for dp, expected in cases:
                d, rot = _haptic_delta(anchor, tcp0, viewer_rb, dp=dp)
                assert _close(d, expected)
                assert _close(rot, PyKDL.Rotation())
            # Twisting the stylus about the haptic up axis (+y) turns the tool about robot +z,
            # applied in the base frame (pre-multiplied), whatever the tool orientation.
            d, rot = _haptic_delta(anchor, tcp0, viewer_rb, drot=PyKDL.Rotation.RotY(0.2))
            assert _close(d, PyKDL.Vector())
            assert _close(rot, PyKDL.Rotation.RotZ(0.2))
