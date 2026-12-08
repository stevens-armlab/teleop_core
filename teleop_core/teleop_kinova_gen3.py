"""Single-arm Cartesian teleop for the Kinova Gen3 7-DoF.

Hold the clutch button (button 1, the Touch's front button, by default) to drive
the arm. On the press edge the stylus pose and the robot's tool pose are captured
as the anchor; while held, the stylus motion since the anchor is mapped through
the viewer frames (``kdl_utils.anchor_transform`` / ``relative_command``) and
applied to the anchored tool pose. On release (or if the stylus stream stops
while clutched) the current measured tool pose is sent once, so the arm stops
where it is and the next press re-anchors.

Publishes ``geometry_msgs/PoseStamped`` goals for
``kinova_gen3_resolved_rate_control``'s ``resolved_rate_controller``, which turns
them into joint velocities. Robot feedback comes from
``kinova_gen3_pose_publisher`` (tool pose in ``base_link``).

Hand: hold the grasp button (button 2, the back button, by default) to move the fingers.
What it moves depends on the hand mode (std_msgs/String on ``hand_mode_topic``, latched,
set by teleop_core's hand_mode_gui; default ``curl``):
- ``curl``: the first press curls the fingers, each later press reverses (curl, extend,
  ...). Published on ``curl_command_topic``.
- ``spread``: the first press spreads finger1/finger2 apart, each later press reverses
  (spread, close, ...). Published on ``spread_command_topic``.
Each mode keeps its own alternation. While held, +1 or -1 (std_msgs/Float64) is published
every cycle; on release, 0 once. Changing mode while the button is held stops the motion
until the next press. kinova_gen3_mujoco's hand_tendon_motor and hand_spread act on these
commands. The grasp button works with or without the clutch.

Position scale: ``position_scale`` sets the start-up value. A std_msgs/Float64 on
``position_scale_topic`` (latched; hand_mode_gui's scale buttons publish it) changes it live.
If the clutch is held, the node re-anchors at the current stylus pose and the last
commanded tool pose, so the arm does not jump; only motion after the change uses the new
scale. Non-positive values are ignored.

Mapping, with the default ``viewer_R_robotbase`` (operator behind the robot,
looking along its +x): stylus right -> robot -y, stylus up -> robot +z, stylus
away from the operator -> robot +x. Stylus rotations map about the same axes.
"""

import time

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Joy
from std_msgs.msg import Float64, String

from teleop_core import kdl_utils

HAND_MODES = ('curl', 'spread')
# Latched, so a node that starts after the GUI still gets the current mode.
HAND_MODE_QOS = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                           durability=DurabilityPolicy.TRANSIENT_LOCAL)


class TeleopKinovaGen3(Node):

    def __init__(self, **kwargs):
        super().__init__('teleop_kinova_gen3', **kwargs)
        self.declare_parameter('rate', 100.0)
        self.declare_parameter('position_scale', 1.0)
        self.declare_parameter('orientation_scale', 1.0)
        # Robot base axes expressed in the viewer frame (x right, y away from the
        # operator, z up), row-major. Default: operator behind the robot, facing its +x.
        # Facing the robot instead (robot +x toward the operator): [0,1,0, -1,0,0, 0,0,1].
        self.declare_parameter('viewer_R_robotbase',
                               [0.0, -1.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0])
        self.declare_parameter('haptic_pose_topic', '/arm/measured_cp')
        # sawSensablePhantom (devel) publishes button 1 on /arm/front, button 2 on /arm/back.
        self.declare_parameter('clutch_topic', '/arm/front')
        self.declare_parameter('robot_pose_topic', '/cartesian_pose_publisher/pose')
        self.declare_parameter('command_topic', '/resolved_rate_controller/desired_pose')
        self.declare_parameter('grasp_topic', '/arm/back')
        self.declare_parameter('curl_command_topic', '/hand/curl_command')
        self.declare_parameter('spread_command_topic', '/hand/spread_command')
        self.declare_parameter('hand_mode_topic', '/hand/mode')
        self.declare_parameter('position_scale_topic', '/teleop/position_scale')
        # Inputs older than this (seconds since receipt) are not used.
        self.declare_parameter('haptic_timeout', 0.25)
        self.declare_parameter('robot_pose_timeout', 0.25)

        gp = lambda n: self.get_parameter(n).value  # noqa: E731
        rate = float(gp('rate'))
        self.pos_sf = float(gp('position_scale'))
        self.ori_sf = float(gp('orientation_scale'))
        self.haptic_timeout = float(gp('haptic_timeout'))
        self.robot_pose_timeout = float(gp('robot_pose_timeout'))
        for name, value in (('rate', rate), ('position_scale', self.pos_sf),
                            ('orientation_scale', self.ori_sf),
                            ('haptic_timeout', self.haptic_timeout),
                            ('robot_pose_timeout', self.robot_pose_timeout)):
            if not value > 0.0:
                raise ValueError(f'{name} must be positive, got {value}')
        self.viewer_robotbase = kdl_utils.rotation_from_list(gp('viewer_R_robotbase'))

        self.haptic = None
        self.haptic_received = None     # time.monotonic() of the last stylus pose
        self.tcp = None
        self.robot_msg = None           # last robot PoseStamped (supplies frame_id)
        self.robot_received = None
        self.clutch = False
        self.await_new_press = False    # set when the stylus stream drops mid-press
        self.anchor = None
        self.tcp0 = None
        self.tcp0_anchor = None
        self.last_command = None        # last pose published while anchored
        self.grasp_pressed = False      # physical button state
        self.grasp_held = False         # button down and driving the current mode
        self.hand_mode = 'curl'
        # Per mode: flipped on each press, so the first press curls / spreads.
        self.direction = {mode: -1.0 for mode in HAND_MODES}

        self.create_subscription(Joy, gp('grasp_topic'), self.grasp_cb, 10)
        self.create_subscription(String, gp('hand_mode_topic'), self.mode_cb, HAND_MODE_QOS)
        self.hand_pubs = {
            'curl': self.create_publisher(Float64, gp('curl_command_topic'), 10),
            'spread': self.create_publisher(Float64, gp('spread_command_topic'), 10),
        }
        self.create_subscription(Float64, gp('position_scale_topic'), self.scale_cb,
                                 HAND_MODE_QOS)
        self.create_subscription(Joy, gp('clutch_topic'), self.clutch_cb, 10)
        self.create_subscription(PoseStamped, gp('haptic_pose_topic'), self.haptic_cb, 10)
        self.create_subscription(PoseStamped, gp('robot_pose_topic'), self.robot_cb, 10)
        self.pub = self.create_publisher(PoseStamped, gp('command_topic'), 10)
        self.create_timer(1.0 / rate, self.teleop)
        self.get_logger().info(
            f'Hold the clutch ({gp("clutch_topic")}) to drive the arm; commands go to '
            f'{gp("command_topic")}. position_scale={self.pos_sf}, '
            f'orientation_scale={self.ori_sf}')

    # ----------------------------------------------------------------- callbacks

    def clutch_cb(self, msg):
        pressed = bool(msg.buttons) and msg.buttons[0] == 1
        if pressed == self.clutch:
            return
        self.clutch = pressed
        self.await_new_press = False
        if pressed:
            self.get_logger().info('Clutch engaged')
        else:
            self.get_logger().info('Clutch released')
            self.release()

    def grasp_cb(self, msg):
        pressed = bool(msg.buttons) and msg.buttons[0] == 1
        if pressed == self.grasp_pressed:
            return
        self.grasp_pressed = pressed
        if pressed:
            mode = self.hand_mode
            self.direction[mode] = -self.direction[mode]
            self.grasp_held = True
            words = {'curl': ('curling', 'extending'), 'spread': ('spreading', 'closing')}
            self.get_logger().info('Fingers ' + words[mode][self.direction[mode] < 0])
            self.hand_pubs[mode].publish(Float64(data=self.direction[mode]))
        elif self.grasp_held:
            self.grasp_held = False
            self.hand_pubs[self.hand_mode].publish(Float64(data=0.0))

    def mode_cb(self, msg):
        mode = msg.data.strip().lower()
        if mode not in HAND_MODES:
            self.get_logger().warn(f'Ignoring unknown hand mode {msg.data!r}')
            return
        if mode == self.hand_mode:
            return
        if self.grasp_held:   # stop the old mode's motion; the next press uses the new mode
            self.hand_pubs[self.hand_mode].publish(Float64(data=0.0))
            self.grasp_held = False
        self.hand_mode = mode
        self.get_logger().info(f'Hand mode: {mode}')

    def scale_cb(self, msg):
        value = float(msg.data)
        if not value > 0.0:
            self.get_logger().warn(f'Ignoring non-positive position scale {value}')
            return
        if value == self.pos_sf:
            return
        self.pos_sf = value
        if self.anchor is not None and self.last_command is not None:
            # Re-anchor where the arm is being commanded now: no jump, new scale from here.
            self.anchor = self.haptic
            self.tcp0 = self.last_command
            self.tcp0_anchor = kdl_utils.anchor_transform(
                self.anchor, self.tcp0, self.viewer_robotbase)
        self.get_logger().info(f'Position scale: {value}')

    def haptic_cb(self, msg):
        self.haptic = kdl_utils.pose_to_frame(msg.pose)
        self.haptic_received = time.monotonic()

    def robot_cb(self, msg):
        self.tcp = kdl_utils.pose_to_frame(msg.pose)
        self.robot_msg = msg
        self.robot_received = time.monotonic()

    # ------------------------------------------------------------------- helpers

    @staticmethod
    def _fresh(received, timeout):
        return received is not None and time.monotonic() - received <= timeout

    def _publish(self, frame):
        out = PoseStamped()
        out.header.frame_id = self.robot_msg.header.frame_id
        out.header.stamp = self.get_clock().now().to_msg()
        out.pose = kdl_utils.frame_to_pose(frame)
        self.pub.publish(out)

    def release(self):
        """Drop the anchor and, if the robot pose is current, hold the arm where it is."""
        was_anchored = self.anchor is not None
        self.anchor = None
        self.tcp0 = None
        self.tcp0_anchor = None
        self.last_command = None
        if was_anchored and self._fresh(self.robot_received, self.robot_pose_timeout):
            self._publish(self.tcp)

    # -------------------------------------------------------------- control loop

    def teleop(self):
        if self.grasp_held:
            self.hand_pubs[self.hand_mode].publish(Float64(data=self.direction[self.hand_mode]))
        if not self.clutch:
            return
        if not self._fresh(self.haptic_received, self.haptic_timeout):
            if self.anchor is not None:
                self.get_logger().error('Stylus pose stream stopped while clutched; holding '
                                        'the arm. Release and press the clutch to resume.')
                self.release()
                self.await_new_press = True
            else:
                self.get_logger().warn('Clutch held but no current stylus pose',
                                       throttle_duration_sec=2.0)
            return
        if self.await_new_press:
            return
        if self.anchor is None:
            if not self._fresh(self.robot_received, self.robot_pose_timeout):
                self.get_logger().warn('Clutch held but no current robot pose on '
                                       f'{self.get_parameter("robot_pose_topic").value}',
                                       throttle_duration_sec=2.0)
                return
            self.anchor = self.haptic
            self.tcp0 = self.tcp
            self.tcp0_anchor = kdl_utils.anchor_transform(
                self.anchor, self.tcp0, self.viewer_robotbase)
            self.last_command = self.tcp0
            return
        command = kdl_utils.relative_command(self.anchor, self.haptic, self.tcp0,
                                             self.tcp0_anchor, self.pos_sf, self.ori_sf)
        self.last_command = command
        self._publish(command)


def main(args=None):
    rclpy.init(args=args)
    node = TeleopKinovaGen3()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
