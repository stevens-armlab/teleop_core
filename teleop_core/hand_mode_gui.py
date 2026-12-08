"""Teleop panel: the hand-mode switch plus live tiles for the stylus buttons.

- Switch: click to toggle between CURL (the back button curls / extends the fingers) and
  SPREAD (the back button spreads / closes finger1 and finger2). Publishes the mode as
  std_msgs/String (``curl`` or ``spread``) on ``hand_mode_topic`` (default ``/hand/mode``),
  latched, at start-up and on every click. teleop_kinova_gen3 listens to it.
- Tiles: one per stylus button, read from the Touch driver (``front_topic`` /
  ``back_topic``, sensor_msgs/Joy, ``buttons[0]``). A tile lights up while its button is
  pressed (engaged): orange for button 1 (clutch), and the current mode's colour for button 2
  (hand). Dark grey = released; light grey "no signal" = nothing received from the driver
  yet. The tiles only display the buttons; they don't command anything.
- Position scale: one button per preset (``position_scales``, default 0.5 / 1 / 2). Click
  one to set teleop_kinova_gen3's position scale live; the selected one is highlighted.
  Publishes std_msgs/Float64 on ``position_scale_topic`` (default
  ``/teleop/position_scale``), latched, at start-up (``initial_position_scale``) and on
  every click.

Closing the window stops the node.
"""

import tkinter as tk

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Joy
from std_msgs.msg import Float64, String

from teleop_core.teleop_kinova_gen3 import HAND_MODE_QOS, HAND_MODES

STYLE = {  # mode: (switch text, colour)
    'curl': ('CURL mode\nback button: curl / extend', '#2e7d32'),
    'spread': ('SPREAD mode\nback button: spread / close', '#1565c0'),
}
CLUTCH_COLOUR = '#ef6c00'
RELEASED_COLOUR = '#424242'
NO_SIGNAL_COLOUR = '#9e9e9e'
SCALE_SELECTED_COLOUR = '#6a1b9a'
SCALE_IDLE_COLOUR = '#616161'
BUTTONS = ('front', 'back')   # button 1 (clutch), button 2 (hand)


class HandModeGui(Node):

    def __init__(self, **kwargs):
        super().__init__('hand_mode_gui', **kwargs)
        self.mode = self.declare_parameter('initial_mode', 'curl').value
        if self.mode not in HAND_MODES:
            raise ValueError(f'initial_mode must be one of {HAND_MODES}')
        topic = self.declare_parameter('hand_mode_topic', '/hand/mode').value
        self.pub = self.create_publisher(String, topic, HAND_MODE_QOS)
        # None = no message yet, else True while pressed.
        self.pressed = {name: None for name in BUTTONS}
        for name in BUTTONS:
            button_topic = self.declare_parameter(f'{name}_topic', f'/arm/{name}').value
            self.create_subscription(Joy, button_topic,
                                     lambda msg, n=name: self._on_button(n, msg), 10)
        self.scales = [float(v) for v in
                       self.declare_parameter('position_scales', [0.5, 1.0, 2.0]).value]
        self.scale = float(self.declare_parameter('initial_position_scale', 1.0).value)
        if not self.scales or not all(v > 0.0 for v in self.scales) or not self.scale > 0.0:
            raise ValueError('position_scales and initial_position_scale must be positive')
        scale_topic = self.declare_parameter('position_scale_topic',
                                             '/teleop/position_scale').value
        self.scale_pub = self.create_publisher(Float64, scale_topic, HAND_MODE_QOS)
        self.publish()
        self.set_scale(self.scale)

    def set_scale(self, value):
        self.scale = float(value)
        self.scale_pub.publish(Float64(data=self.scale))
        self.get_logger().info(f'Position scale: {self.scale:g}')

    def scale_button(self, value):
        """(text, background colour) for a scale preset button."""
        colour = SCALE_SELECTED_COLOUR if value == self.scale else SCALE_IDLE_COLOUR
        return f'{value:g}x', colour

    def _on_button(self, name, msg):
        self.pressed[name] = bool(msg.buttons) and msg.buttons[0] == 1

    def publish(self):
        self.pub.publish(String(data=self.mode))
        self.get_logger().info(f'Hand mode: {self.mode}')

    def toggle(self):
        self.mode = HAND_MODES[(HAND_MODES.index(self.mode) + 1) % len(HAND_MODES)]
        self.publish()

    def tile(self, name):
        """(text, background colour) for a button tile."""
        if name == 'front':
            title, colour = 'Button 1 (front)\nCLUTCH', CLUTCH_COLOUR
        else:
            action = 'curl / extend' if self.mode == 'curl' else 'spread / close'
            title, colour = f'Button 2 (back)\nHAND: {action}', STYLE[self.mode][1]
        state = self.pressed[name]
        if state is None:
            return f'{title}\nno signal', NO_SIGNAL_COLOUR
        return (f'{title}\nENGAGED', colour) if state else (f'{title}\nreleased',
                                                            RELEASED_COLOUR)


def main(args=None):
    rclpy.init(args=args)
    node = HandModeGui()
    root = tk.Tk()
    root.title('Teleop panel')
    root.resizable(False, False)
    font = ('TkDefaultFont', 14, 'bold')
    switch = tk.Button(root, width=26, height=4, fg='white', activeforeground='white',
                       font=font, relief='raised', bd=3)
    switch.grid(row=0, column=0, columnspan=2, padx=12, pady=(12, 6), sticky='ew')
    tiles = {}
    for column, name in enumerate(BUTTONS):
        tiles[name] = tk.Label(root, width=20, height=4, fg='white', font=font,
                               relief='ridge', bd=3)
        tiles[name].grid(row=1, column=column, padx=(12 if column == 0 else 6, 12 * column),
                         pady=6, sticky='nsew')
    tk.Label(root, text='Position scale (robot / stylus motion)', font=font).grid(
        row=2, column=0, columnspan=2, padx=12, pady=(6, 0))
    scale_frame = tk.Frame(root)
    scale_frame.grid(row=3, column=0, columnspan=2, padx=12, pady=(4, 12), sticky='ew')
    scale_buttons = {}
    for i, value in enumerate(node.scales):
        scale_frame.columnconfigure(i, weight=1)
        button = tk.Button(scale_frame, height=2, fg='white', activeforeground='white',
                           font=font, relief='raised', bd=3,
                           command=lambda v=value: on_scale(v))
        button.grid(row=0, column=i, padx=4, sticky='ew')
        scale_buttons[value] = button

    def refresh():
        text, colour = STYLE[node.mode]
        switch.config(text=text, bg=colour, activebackground=colour)
        for name, label in tiles.items():
            text, colour = node.tile(name)
            label.config(text=text, bg=colour)
        for value, button in scale_buttons.items():
            text, colour = node.scale_button(value)
            button.config(text=text, bg=colour, activebackground=colour)

    def on_scale(value):
        node.set_scale(value)
        refresh()

    def on_click():
        node.toggle()
        refresh()

    def spin():
        if not rclpy.ok():
            root.destroy()
            return
        rclpy.spin_once(node, timeout_sec=0.0)
        refresh()
        root.after(30, spin)

    switch.config(command=on_click)
    refresh()
    root.after(30, spin)
    try:
        root.mainloop()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
