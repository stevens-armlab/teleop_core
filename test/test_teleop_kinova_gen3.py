"""Smoke test for teleop_kinova_gen3 with simulated stylus, button, and robot topics.

Runs both nodes in-process on a private ROS domain so it cannot reach a live robot.
"""

import math
import os
import time

import PyKDL
import pytest
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.executors import SingleThreadedExecutor
from sensor_msgs.msg import Joy
from std_msgs.msg import Float64, String

from teleop_core import kdl_utils
from teleop_core.hand_mode_gui import HandModeGui
from teleop_core.teleop_kinova_gen3 import HAND_MODE_QOS, TeleopKinovaGen3

TCP = PyKDL.Frame(PyKDL.Rotation.RPY(math.pi, 0.2, 0.5), PyKDL.Vector(0.45, 0.05, 0.40))
ANCHOR = PyKDL.Frame(PyKDL.Rotation.RPY(-0.4, 0.1, -0.1), PyKDL.Vector(0.0, -0.06, -0.08))


class Harness:
    def __init__(self, context):
        self.teleop = TeleopKinovaGen3(context=context)
        self.peer = rclpy.create_node('teleop_kinova_gen3_test_peer', context=context)
        self.executor = SingleThreadedExecutor(context=context)
        self.executor.add_node(self.teleop)
        self.executor.add_node(self.peer)
        self.haptic_pub = self.peer.create_publisher(PoseStamped, '/arm/measured_cp', 10)
        self.clutch_pub = self.peer.create_publisher(Joy, '/arm/front', 10)
        self.robot_pub = self.peer.create_publisher(
            PoseStamped, '/cartesian_pose_publisher/pose', 10)
        self.grasp_pub = self.peer.create_publisher(Joy, '/arm/back', 10)
        self.mode_pub = self.peer.create_publisher(String, '/hand/mode', HAND_MODE_QOS)
        self.scale_pub = self.peer.create_publisher(Float64, '/teleop/position_scale',
                                                    HAND_MODE_QOS)
        self.spreads = []
        self.peer.create_subscription(Float64, '/hand/spread_command',
                                      lambda m: self.spreads.append(m.data), 50)
        self.curls = []
        self.peer.create_subscription(Float64, '/hand/curl_command',
                                      lambda m: self.curls.append(m.data), 50)
        self.commands = []
        self.peer.create_subscription(PoseStamped, '/resolved_rate_controller/desired_pose',
                                      self.commands.append, 50)
        self.haptic = ANCHOR
        self.stream_haptic = True

    def spin(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            robot = PoseStamped()
            robot.header.frame_id = 'base_link'
            robot.pose = kdl_utils.frame_to_pose(TCP)
            self.robot_pub.publish(robot)
            if self.stream_haptic:
                haptic = PoseStamped()
                haptic.header.frame_id = 'base'
                haptic.pose = kdl_utils.frame_to_pose(self.haptic)
                self.haptic_pub.publish(haptic)
            self.executor.spin_once(timeout_sec=0.005)

    def clutch(self, pressed):
        self.clutch_pub.publish(Joy(buttons=[1 if pressed else 0]))
        self.spin(0.1)

    def grasp(self, pressed):
        self.grasp_pub.publish(Joy(buttons=[1 if pressed else 0]))
        self.spin(0.1)

    def mode(self, mode):
        self.mode_pub.publish(String(data=mode))
        self.spin(0.2)

    def take(self):
        out, self.commands[:] = list(self.commands), []
        return out


@pytest.fixture
def harness():
    context = rclpy.Context()
    rclpy.init(context=context, domain_id=150 + os.getpid() % 40)
    h = Harness(context)
    h.spin(0.5)  # discovery
    yield h
    h.executor.shutdown()
    h.teleop.destroy_node()
    h.peer.destroy_node()
    rclpy.shutdown(context=context)


def _frame(msg):
    return kdl_utils.pose_to_frame(msg.pose)


def test_clutch_drives_releases_and_stops(harness):
    harness.spin(0.3)
    assert harness.take() == [], 'nothing may be published before the clutch is pressed'

    harness.clutch(True)
    harness.spin(0.2)
    # Stylus anchored and unmoved: commands equal the anchored tool pose.
    held = harness.take()
    assert held and all(PyKDL.Equal(_frame(m), TCP, 1e-6) for m in held)
    assert all(m.header.frame_id == 'base_link' for m in held)

    # Stylus 2 cm right and 1 cm up in its own base frame -> robot -y 2 cm, +z 1 cm.
    harness.haptic = PyKDL.Frame(ANCHOR.M, ANCHOR.p + PyKDL.Vector(0.02, 0.01, 0.0))
    harness.spin(0.2)
    last = _frame(harness.take()[-1])
    assert PyKDL.Equal(last.p - TCP.p, PyKDL.Vector(0.0, -0.02, 0.01), 1e-6)
    assert PyKDL.Equal(last.M, TCP.M, 1e-6)

    # Release: exactly one hold command at the measured tool pose, then silence.
    harness.clutch(False)
    harness.spin(0.3)
    released = harness.take()
    assert len(released) == 1 and PyKDL.Equal(_frame(released[0]), TCP, 1e-6)

    # Stylus moves while released: nothing. Re-press re-anchors there: no jump.
    harness.haptic = PyKDL.Frame(ANCHOR.M, ANCHOR.p + PyKDL.Vector(0.05, 0.0, 0.0))
    harness.spin(0.2)
    assert harness.take() == []
    harness.clutch(True)
    harness.spin(0.2)
    assert all(PyKDL.Equal(_frame(m), TCP, 1e-6) for m in harness.take())


def test_stylus_dropout_while_clutched_holds_until_new_press(harness):
    harness.clutch(True)
    harness.spin(0.2)
    harness.take()
    harness.stream_haptic = False
    harness.spin(0.6)  # > haptic_timeout
    dropped = harness.take()
    assert len(dropped) >= 1 and PyKDL.Equal(_frame(dropped[-1]), TCP, 1e-6)
    # Stream resumes with the button still held: still no motion until a new press.
    harness.stream_haptic = True
    harness.haptic = PyKDL.Frame(ANCHOR.M, ANCHOR.p + PyKDL.Vector(0.03, 0.0, 0.0))
    harness.spin(0.3)
    assert harness.take() == []
    harness.clutch(False)
    harness.clutch(True)
    harness.spin(0.2)
    assert all(PyKDL.Equal(_frame(m), TCP, 1e-6) for m in harness.take())


def test_position_scale_changes_live_without_a_jump(harness):
    harness.clutch(True)
    harness.spin(0.2)
    # Scale 1: stylus 2 cm right -> robot -y 2 cm.
    harness.haptic = PyKDL.Frame(ANCHOR.M, ANCHOR.p + PyKDL.Vector(0.02, 0.0, 0.0))
    harness.spin(0.2)
    before = _frame(harness.take()[-1])
    assert PyKDL.Equal(before.p - TCP.p, PyKDL.Vector(0.0, -0.02, 0.0), 1e-6)

    # Switch to 2x while clutched: the arm stays where it was commanded.
    harness.scale_pub.publish(Float64(data=2.0))
    harness.spin(0.2)
    assert harness.teleop.pos_sf == 2.0
    assert all(PyKDL.Equal(_frame(m), before, 1e-6) for m in harness.take())

    # Another 1 cm of stylus now moves the robot 2 cm.
    harness.haptic = PyKDL.Frame(ANCHOR.M, ANCHOR.p + PyKDL.Vector(0.03, 0.0, 0.0))
    harness.spin(0.2)
    last = _frame(harness.take()[-1])
    assert PyKDL.Equal(last.p - before.p, PyKDL.Vector(0.0, -0.02, 0.0), 1e-6)
    assert PyKDL.Equal(last.M, TCP.M, 1e-6)

    # Non-positive values are ignored.
    harness.scale_pub.publish(Float64(data=0.0))
    harness.spin(0.2)
    assert harness.teleop.pos_sf == 2.0

    # Released: a change just applies from the next press.
    harness.clutch(False)
    harness.scale_pub.publish(Float64(data=0.5))
    harness.spin(0.2)
    harness.take()
    harness.clutch(True)
    harness.spin(0.2)
    harness.haptic = PyKDL.Frame(ANCHOR.M, ANCHOR.p + PyKDL.Vector(0.05, 0.0, 0.0))
    harness.spin(0.2)
    last = _frame(harness.take()[-1])
    assert PyKDL.Equal(last.p - TCP.p, PyKDL.Vector(0.0, -0.01, 0.0), 1e-6)


def test_grasp_button_alternates_curl_and_extend(harness):
    def curls(seconds):
        harness.curls.clear()
        harness.spin(seconds)
        return set(harness.curls)

    assert curls(0.2) == set(), 'nothing before the first press'
    harness.grasp(True)
    assert curls(0.3) == {1.0}            # first press: curl, streamed while held
    harness.grasp(False)
    assert harness.curls[-1] == 0.0       # release: one 0 ...
    assert curls(0.3) == set()            # ... then silence
    harness.grasp(True)
    assert curls(0.3) == {-1.0}           # second press: extend
    harness.grasp(False)
    harness.grasp(True)
    assert curls(0.3) == {1.0}            # third press: curl again
    assert harness.take() == [], 'the grasp button never moves the arm'


def test_hand_mode_routes_the_grasp_button(harness):
    def window(seconds=0.3):
        harness.curls.clear()
        harness.spreads.clear()
        harness.spin(seconds)
        return set(harness.curls), set(harness.spreads)

    harness.grasp(True)
    assert window() == ({1.0}, set())                    # default mode: curl
    harness.grasp(False)
    harness.mode('spread')
    harness.grasp(True)
    assert window() == (set(), {1.0})                    # first spread press: spread
    harness.grasp(False)
    assert harness.spreads[-1] == 0.0
    harness.grasp(True)
    assert window() == (set(), {-1.0})                   # second spread press: close
    # Switching mode while held stops the motion until the next press.
    harness.mode('curl')
    assert harness.spreads[-1] == 0.0
    assert window() == (set(), set())
    harness.grasp(False)
    harness.grasp(True)
    assert window() == ({-1.0}, set())                   # curl kept its own alternation
    harness.grasp(False)
    harness.mode('bogus')                                # ignored
    harness.grasp(True)
    assert window() == ({1.0}, set())


def test_hand_mode_gui_toggle_publishes_latched_mode():
    context = rclpy.Context()
    rclpy.init(context=context, domain_id=150 + (os.getpid() + 7) % 40)
    try:
        gui = HandModeGui(context=context)
        gui.toggle()                     # -> spread, published before anyone subscribes
        late = rclpy.create_node('late_listener', context=context)
        got = []
        late.create_subscription(String, '/hand/mode', lambda m: got.append(m.data),
                                 HAND_MODE_QOS)
        executor = SingleThreadedExecutor(context=context)
        executor.add_node(gui)
        executor.add_node(late)
        end = time.monotonic() + 1.0
        while time.monotonic() < end and not got:
            executor.spin_once(timeout_sec=0.05)
        assert got == ['spread']         # latched: the late subscriber gets the current mode
        gui.toggle()
        assert gui.mode == 'curl'
        executor.shutdown()
        gui.destroy_node()
        late.destroy_node()
    finally:
        rclpy.shutdown(context=context)


def test_gui_button_tiles_follow_the_stylus_buttons():
    from teleop_core.hand_mode_gui import (CLUTCH_COLOUR, NO_SIGNAL_COLOUR, RELEASED_COLOUR,
                                           STYLE)
    context = rclpy.Context()
    rclpy.init(context=context, domain_id=150 + (os.getpid() + 13) % 40)
    try:
        gui = HandModeGui(context=context)
        driver = rclpy.create_node('fake_touch_buttons', context=context)
        front = driver.create_publisher(Joy, '/arm/front', 10)
        back = driver.create_publisher(Joy, '/arm/back', 10)
        executor = SingleThreadedExecutor(context=context)
        executor.add_node(gui)
        executor.add_node(driver)

        def press(pub, value, seconds=0.4):
            pub.publish(Joy(buttons=[value]))
            end = time.monotonic() + seconds
            while time.monotonic() < end:
                executor.spin_once(timeout_sec=0.02)

        assert gui.tile('front')[1] == NO_SIGNAL_COLOUR    # nothing from the driver yet
        assert 'no signal' in gui.tile('back')[0]
        press(front, 1)
        assert gui.tile('front') == ('Button 1 (front)\nCLUTCH\nENGAGED', CLUTCH_COLOUR)
        press(front, 0)
        assert gui.tile('front')[1] == RELEASED_COLOUR
        press(back, 1)
        text, colour = gui.tile('back')
        assert colour == STYLE['curl'][1] and 'curl / extend' in text and 'ENGAGED' in text
        gui.toggle()                                       # spread mode: tile follows
        text, colour = gui.tile('back')
        assert colour == STYLE['spread'][1] and 'spread / close' in text
        press(back, 0)
        assert gui.tile('back')[1] == RELEASED_COLOUR
        executor.shutdown()
        gui.destroy_node()
        driver.destroy_node()
    finally:
        rclpy.shutdown(context=context)


def test_gui_scale_buttons_publish_latched_scale():
    from teleop_core.hand_mode_gui import SCALE_IDLE_COLOUR, SCALE_SELECTED_COLOUR
    context = rclpy.Context()
    rclpy.init(context=context, domain_id=150 + (os.getpid() + 19) % 40)
    try:
        gui = HandModeGui(context=context)
        assert gui.scales == [0.5, 1.0, 2.0] and gui.scale == 1.0
        assert gui.scale_button(1.0) == ('1x', SCALE_SELECTED_COLOUR)
        gui.set_scale(2.0)               # published before anyone subscribes
        assert gui.scale_button(2.0) == ('2x', SCALE_SELECTED_COLOUR)
        assert gui.scale_button(1.0)[1] == SCALE_IDLE_COLOUR
        late = rclpy.create_node('late_scale_listener', context=context)
        got = []
        late.create_subscription(Float64, '/teleop/position_scale',
                                 lambda m: got.append(m.data), HAND_MODE_QOS)
        executor = SingleThreadedExecutor(context=context)
        executor.add_node(gui)
        executor.add_node(late)
        end = time.monotonic() + 1.0
        while time.monotonic() < end and not got:
            executor.spin_once(timeout_sec=0.05)
        assert got == [2.0]              # latched: the late subscriber gets the current scale
        executor.shutdown()
        gui.destroy_node()
        late.destroy_node()
    finally:
        rclpy.shutdown(context=context)
