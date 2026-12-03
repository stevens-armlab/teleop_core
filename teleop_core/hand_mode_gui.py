"""Small window with one switch: the hand mode used by the stylus's grasp button.

Click to toggle between CURL (the back button curls / extends the fingers) and SPREAD (the
back button spreads / closes finger1 and finger2). Publishes the mode as std_msgs/String
(``curl`` or ``spread``) on ``hand_mode_topic`` (default ``/hand/mode``), latched, at start-up
and on every click. teleop_kinova_gen3 listens to it. Closing the window stops the node.
"""

import tkinter as tk

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from teleop_core.teleop_kinova_gen3 import HAND_MODE_QOS, HAND_MODES

STYLE = {  # mode: (button text, background colour)
    'curl': ('CURL mode\nback button: curl / extend', '#2e7d32'),
    'spread': ('SPREAD mode\nback button: spread / close', '#1565c0'),
}


class HandModeGui(Node):

    def __init__(self, **kwargs):
        super().__init__('hand_mode_gui', **kwargs)
        self.mode = self.declare_parameter('initial_mode', 'curl').value
        if self.mode not in HAND_MODES:
            raise ValueError(f'initial_mode must be one of {HAND_MODES}')
        topic = self.declare_parameter('hand_mode_topic', '/hand/mode').value
        self.pub = self.create_publisher(String, topic, HAND_MODE_QOS)
        self.publish()

    def publish(self):
        self.pub.publish(String(data=self.mode))
        self.get_logger().info(f'Hand mode: {self.mode}')

    def toggle(self):
        self.mode = HAND_MODES[(HAND_MODES.index(self.mode) + 1) % len(HAND_MODES)]
        self.publish()


def main(args=None):
    rclpy.init(args=args)
    node = HandModeGui()
    root = tk.Tk()
    root.title('Hand mode')
    root.resizable(False, False)
    button = tk.Button(root, width=26, height=4, fg='white', activeforeground='white',
                       font=('TkDefaultFont', 14, 'bold'), relief='raised', bd=3)

    def refresh():
        text, colour = STYLE[node.mode]
        button.config(text=text, bg=colour, activebackground=colour)

    def on_click():
        node.toggle()
        refresh()

    def spin():
        if not rclpy.ok():
            root.destroy()
            return
        rclpy.spin_once(node, timeout_sec=0.0)
        root.after(50, spin)

    button.config(command=on_click)
    button.pack(padx=12, pady=12)
    refresh()
    root.after(50, spin)
    try:
        root.mainloop()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
