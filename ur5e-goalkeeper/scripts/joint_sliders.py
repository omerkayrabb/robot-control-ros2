#!/usr/bin/env python3
"""Send real six-joint position targets to the simulated UR5e."""
import math
import time
import tkinter as tk
from tkinter import ttk
import xml.etree.ElementTree as ET
from pathlib import Path

import rclpy
from ament_index_python.packages import get_package_share_directory
from controller_manager_msgs.srv import ListControllers
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

JOINTS = ('shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint',
          'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint')


class JointSliders:
    def __init__(self, root):
        self.root = root
        self.node = rclpy.create_node('ur5e_joint_sliders')
        self.publisher = self.node.create_publisher(Float64MultiArray, '/ur5e/arm_controller/commands', 10)
        self.node.create_subscription(JointState, '/ur5e/joint_states', self.on_joints, qos_profile_sensor_data)
        self.controllers = self.node.create_client(ListControllers, '/ur5e/controller_manager/list_controllers')
        self.future = None
        self.next_check = 0.0
        self.active = False
        self.actual = None
        self.last_feedback = 0.0
        self.initialized = False
        self.ready = False
        self.dirty = False
        self.setting_values = False
        self.closed = False
        urdf = ET.parse(Path(get_package_share_directory('keeperbot')) / 'urdf/ur5e.urdf.xacro').getroot()
        self.limits = [(float(urdf.find(f"joint[@name='{n}']/limit").get('lower')),
                        float(urdf.find(f"joint[@name='{n}']/limit").get('upper'))) for n in JOINTS]
        self.home = [float(urdf.find(f"ros2_control/joint[@name='{n}']/state_interface[@name='position']/param[@name='initial_value']").text) for n in JOINTS]
        root.title('UR5e joint test')
        root.geometry('740x440')
        root.minsize(620, 420)
        panel = ttk.Frame(root, padding=16)
        panel.pack(fill='both', expand=True)
        panel.columnconfigure(1, weight=1)
        ttk.Label(panel, text='Drag a slider to move the simulated joint.', font=('', 12)).grid(row=0, column=0, columnspan=3, sticky='w', pady=(0, 10))
        ttk.Label(panel, text='Target (radians)').grid(row=1, column=1)
        ttk.Label(panel, text='Measured').grid(row=1, column=2)
        self.values = [tk.DoubleVar(root, value=v) for v in self.home]
        self.scales = []
        self.readouts = []
        for i, (name, bounds) in enumerate(zip(JOINTS, self.limits)):
            ttk.Label(panel, text=name.removesuffix('_joint').replace('_', ' ').title()).grid(row=i+2, column=0, sticky='w', padx=(0, 12))
            scale = tk.Scale(panel, from_=bounds[0], to=bounds[1], resolution=0.001,
                             orient='horizontal', variable=self.values[i], command=self.on_slider,
                             state='disabled', length=390)
            scale.grid(row=i+2, column=1, sticky='ew', padx=8)
            self.scales.append(scale)
            label = ttk.Label(panel, text='—', width=9, anchor='e')
            label.grid(row=i+2, column=2)
            self.readouts.append(label)
        buttons = ttk.Frame(panel)
        buttons.grid(row=8, column=0, columnspan=3, sticky='w', pady=12)
        self.home_button = ttk.Button(buttons, text='Ready pose', command=lambda: self.set_targets(self.home), state='disabled')
        self.home_button.pack(side='left', padx=(0, 8))
        self.current_button = ttk.Button(buttons, text='Use current positions', command=lambda: self.set_targets(self.actual), state='disabled')
        self.current_button.pack(side='left')
        self.status = ttk.Label(panel, text='Waiting for Gazebo joint feedback and the position controller…', wraplength=680)
        self.status.grid(row=9, column=0, columnspan=3, sticky='w')
        root.protocol('WM_DELETE_WINDOW', self.close)
        self.after_id = root.after(50, self.pump)

    def on_joints(self, msg):
        positions = dict(zip(msg.name, msg.position))
        if all(n in positions and math.isfinite(positions[n]) for n in JOINTS):
            self.actual = [positions[n] for n in JOINTS]
            self.last_feedback = time.monotonic()

    def on_slider(self, _value):
        if self.ready and not self.setting_values:
            self.dirty = True

    def set_targets(self, positions):
        if not self.ready or positions is None:
            return
        self.setting_values = True
        for value, position, (lower, upper) in zip(self.values, positions, self.limits):
            value.set(min(upper, max(lower, position)))
        self.root.update_idletasks()
        self.setting_values = False
        self.dirty = True

    def pump(self):
        if self.closed:
            return
        if not rclpy.ok():
            self.close()
            return
        rclpy.spin_once(self.node, timeout_sec=0)
        now = time.monotonic()
        if self.future is not None and self.future.done():
            response = self.future.result()
            self.active = response is not None and any(c.name == 'arm_controller' and c.state == 'active' for c in response.controller)
            self.future = None
        if self.future is None and now >= self.next_check:
            self.next_check = now + 1.0
            if self.controllers.service_is_ready():
                self.future = self.controllers.call_async(ListControllers.Request())
            else:
                self.active = False
        fresh = self.actual is not None and now - self.last_feedback < 1.0
        if fresh:
            for label, position in zip(self.readouts, self.actual):
                label.configure(text=f'{position:.3f}')
        ready = fresh and self.active
        if ready and not self.initialized:
            self.setting_values = True
            for value, position in zip(self.values, self.actual):
                value.set(position)
            self.root.update_idletasks()
            self.setting_values = False
            self.initialized = True
        if ready != self.ready:
            self.ready = ready
            for control in [*self.scales, self.home_button, self.current_button]:
                control.configure(state='normal' if ready else 'disabled')
            self.status.configure(text='Connected — moving a slider sends a position target.' if ready else 'Waiting for live joint feedback and an active controller…')
            if not ready:
                self.dirty = False
                self.initialized = False
        if self.ready and self.dirty:
            self.publisher.publish(Float64MultiArray(data=[v.get() for v in self.values]))
            self.dirty = False
        self.after_id = self.root.after(50, self.pump)

    def close(self):
        if self.closed:
            return
        self.closed = True
        self.root.after_cancel(self.after_id)
        self.node.destroy_node()
        self.root.destroy()


def main():
    rclpy.init()
    panel = None
    try:
        panel = JointSliders(tk.Tk())
        panel.root.mainloop()
    except KeyboardInterrupt:
        pass
    finally:
        if panel is not None:
            panel.close()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
