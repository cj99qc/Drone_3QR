"""Live hover controls. Only the Tk thread touches widgets."""
import math
import time
import tkinter as tk
from tkinter import ttk
from queue import SimpleQueue, Empty
from threading import Thread

import rclpy
from rclpy.executors import ExternalShutdownException
from geometry_msgs.msg import Point, Vector3Stamped
from std_msgs.msg import String


def main():
    rclpy.init()
    node = rclpy.create_node('command_box')
    pub = node.create_publisher(Point, '/hover/set_target', 1)
    events = SimpleQueue()
    requests = SimpleQueue()
    window = tk.Tk()
    window.title('X3 • Live coordinates')
    panel = ttk.Frame(window, padding=18)
    panel.pack(fill='both', expand=True)
    ttk.Label(panel, text='Metres from launch position').pack(anchor='w')
    row = ttk.Frame(panel)
    row.pack(fill='x', pady=10)
    fields = []
    for axis in 'XYZ':
        ttk.Label(row, text=axis).pack(side='left', padx=5)
        field = ttk.Entry(row, width=9, font=('Monospace', 13))
        field.pack(side='left')
        fields.append(field)
    fields[0].focus_set()
    note = tk.StringVar(value='Enter one number per field and press Enter.')
    labels = {key: tk.StringVar(value='—') for key in ('Position', 'Target', 'Hover')}
    pending = None
    last = 0.0

    def notify(message):
        note.set(message)
        print(message, flush=True)

    def send(event=None):
        nonlocal pending
        try:
            xyz = tuple(float(field.get()) for field in fields)
            if not all(map(math.isfinite, xyz)) or xyz[2] < 0:
                raise ValueError
        except ValueError:
            notify('Enter three numbers. Z must be zero or higher.')
            return
        if pending:
            notify('Waiting for the previous request to finish.')
            return
        pending = (xyz, time.monotonic())
        notify(f'Requesting {xyz} m…')
        requests.put(pending)

    window.bind('<Return>', send)
    window.bind('<KP_Enter>', send)
    ttk.Button(panel, text='Move to coordinates', command=send).pack(fill='x')
    ttk.Label(panel, textvariable=note, wraplength=390, foreground='#12588a').pack(
        fill='x', pady=10)
    for name, value in labels.items():
        row = ttk.Frame(panel)
        row.pack(fill='x', pady=3)
        ttk.Label(row, text=name).pack(side='left')
        ttk.Label(row, textvariable=value, font=('Monospace', 11)).pack(side='right')

    def vector(key, msg):
        v = msg.vector
        events.put((key, (v.x, v.y, v.z), time.monotonic()))

    node.create_subscription(Vector3Stamped, '/hover/relative', lambda m: vector('Position', m), 1)
    node.create_subscription(Vector3Stamped, '/hover/target', lambda m: vector('Target', m), 1)
    def status_update(msg):
        stamp = time.monotonic()
        events.put(('Hover', msg.data, stamp))
        if msg.data == 'TARGET_ACCEPTED':
            events.put(('accepted', msg.data, stamp))

    node.create_subscription(String, '/hover/status', status_update, 1)

    def publish_request():
        try:
            xyz, started = requests.get_nowait()
        except Empty:
            return
        if time.monotonic() - started > 2:
            return
        try:
            if not pub.get_subscription_count():
                events.put(('error', 'No PID listener. Start autonomous.launch.py.', started))
                return
            pub.publish(Point(x=xyz[0], y=xyz[1], z=xyz[2]))
            events.put(('sent', xyz, time.monotonic()))
        except Exception as exc:
            events.put(('error', str(exc), started))

    node.create_timer(0.05, publish_request)

    def spin():
        try:
            rclpy.spin(node)
        except ExternalShutdownException:
            pass
        except Exception as exc:
            events.put(('error', str(exc), time.monotonic()))

    def refresh():
        nonlocal pending, last
        if not rclpy.ok():
            window.destroy()
            return
        while not events.empty():
            key, value, stamp = events.get()
            if key == 'error':
                pending = None
                notify(value)
            elif key == 'sent':
                notify(f'Sent {value} m. Waiting for PID feedback…')
                pending = (value, stamp, True)
            elif key == 'accepted':
                notify(f'PID accepted target {pending[0] if pending else ""}')
                pending = None
            elif key == 'Hover':
                labels[key].set(value)
            else:
                labels[key].set('   '.join(f'{x:.2f}' for x in value))
                if key == 'Position':
                    last = stamp
                elif pending and len(pending) == 3 and value == pending[0]:
                    notify(f'PID target confirmed {value} m')
                    pending = None
        now = time.monotonic()
        if now - last > 1:
            labels['Hover'].set('No live position')
        if pending and now - pending[1] > 3:
            pending = None
            notify('Target unconfirmed. Check PID and resume Gazebo if paused.')
        window.after(50, refresh)

    worker = Thread(target=spin, daemon=True)
    worker.start()
    try:
        refresh()
        window.mainloop()
    finally:
        if rclpy.ok():
            rclpy.shutdown()
        worker.join(timeout=1)
        node.destroy_node()
