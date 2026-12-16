"""Plot measured hover topics and compute sampled performance metrics from a ROS 2 bag."""
import argparse
import csv
import json
from pathlib import Path


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('bag', help='ROS 2 bag directory')
    parser.add_argument('--output', default='hover_analysis')
    args = parser.parse_args()
    import matplotlib.pyplot as plt
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=args.bag, storage_id='sqlite3'),
                rosbag2_py.ConverterOptions('', ''))
    types = {entry.name: get_message(entry.type) for entry in reader.get_all_topics_and_types()}
    samples = {}
    while reader.has_next():
        topic, raw, receive_ns = reader.read_next()
        if topic not in types or not topic.startswith('/hover/'):
            continue
        msg = deserialize_message(raw, types[topic])
        stamp = getattr(msg, 'header', None)
        if stamp:
            t = stamp.stamp.sec + stamp.stamp.nanosec * 1e-9
        else:
            t = receive_ns * 1e-9
        if hasattr(msg, 'vector'):
            value = [msg.vector.x, msg.vector.y, msg.vector.z]
        elif hasattr(msg, 'twist'):
            value = [msg.twist.linear.x, msg.twist.linear.y, msg.twist.linear.z]
        elif hasattr(msg, 'data'):
            value = msg.data
        else:
            continue
        samples.setdefault(topic, []).append((t, value))

    required = ['/hover/relative', '/hover/target', '/hover/error', '/hover/command']
    missing = [topic for topic in required if topic not in samples]
    if missing:
        raise SystemExit('Bag is missing hover topics: ' + ', '.join(missing))
    output = Path(args.output)
    output.mkdir(parents=True, exist_ok=True)
    colors = ['tab:blue', 'tab:orange', 'tab:green']
    metrics = {}
    relative = samples['/hover/relative']
    target = samples['/hover/target']
    errors = samples['/hover/error']
    commands = samples['/hover/command']
    for axis, label in enumerate('xyz'):
        rt, rv = zip(*relative)
        tt, tv = zip(*target)
        et, ev = zip(*errors)
        ct, cv = zip(*commands)
        fig, panels = plt.subplots(3, 1, sharex=True, figsize=(11, 8))
        panels[0].plot(rt, [v[axis] for v in rv], label=f'actual {label}')
        panels[0].step(tt, [v[axis] for v in tv], where='post', label=f'target {label}')
        panels[0].set_ylabel('position (m)'); panels[0].legend(); panels[0].grid(True)
        panels[1].plot(et, [v[axis] for v in ev], color=colors[axis])
        panels[1].axhspan(-0.2, 0.2, color='green', alpha=0.12)
        panels[1].set_ylabel('error (m)'); panels[1].grid(True)
        panels[2].plot(ct, [v[axis] for v in cv], color=colors[axis])
        panels[2].set_ylabel('velocity (m/s)'); panels[2].set_xlabel('simulation time (s)'); panels[2].grid(True)
        fig.suptitle(f'{label.upper()} measured position control')
        fig.tight_layout()
        fig.savefig(output / f'{label}_performance.png', dpi=140)
        plt.close(fig)
        times = list(et)
        axis_errors = [v[axis] for v in ev]
        axis_commands = [v[axis] for v in cv]
        positions = [v[axis] for v in rv]
        targets = [v[axis] for v in tv]
        delta = targets[-1] - positions[0]
        threshold = 0.9 * delta
        rise_index = next((i for i, value in enumerate(positions)
                           if (value - positions[0]) * (1 if delta >= 0 else -1) >= abs(threshold)), None)
        outside = [i for i, error in enumerate(axis_errors) if abs(error) > 0.2]
        settling = times[outside[-1] + 1] - times[0] if outside and outside[-1] + 1 < len(times) else (
            0.0 if not outside else None)
        longest = current = 0.0
        for i, error in enumerate(axis_errors):
            if abs(error) <= 0.2:
                dt = times[i] - times[i - 1] if i else 0.0
                current += max(0.0, dt)
                longest = max(longest, current)
            else:
                current = 0.0
        metrics[label] = {
            'rise_time_to_90_percent_s': None if rise_index is None else times[rise_index] - times[0],
            'settling_time_to_0.2_m_s': settling,
            'overshoot_m': max(0.0, max((p - g) * (1 if delta >= 0 else -1)
                                         for p, g in zip(positions, targets))),
            'rmse_m': (sum(x*x for x in axis_errors) / len(axis_errors)) ** 0.5,
            'steady_state_error_m': axis_errors[-1],
            'maximum_abs_command_m_s': max(map(abs, axis_commands)),
            'longest_sampled_interval_within_0.2_m_s': longest,
            'samples': len(axis_errors)}
    longest, start, previous = 0.0, None, None
    for stamp, error in errors:
        if all(abs(v) <= 0.2 for v in error):
            if start is None:
                start = stamp
            previous = stamp
            longest = max(longest, previous - start)
        else:
            start = previous = None
    csv_path = output / 'metrics.json'
    metrics['all_axes'] = {'longest_sampled_continuous_interval_inside_tolerance_s': longest,
                           'acceptance_threshold_s': 10.0}
    csv_path.write_text(json.dumps(metrics, indent=2))
    with (output / 'samples.csv').open('w', newline='') as stream:
        writer = csv.writer(stream)
        writer.writerow(['sim_time_s', 'rel_x', 'rel_y', 'rel_z', 'target_x', 'target_y', 'target_z',
                         'error_x', 'error_y', 'error_z', 'cmd_x', 'cmd_y', 'cmd_z'])
        # Join by closest simulation stamp, allowing normal small topic scheduling offsets.
        for t, rel in relative:
            nearest = [min(items, key=lambda row: abs(row[0] - t))[1]
                       for items in (target, errors, commands)]
            writer.writerow([t, *rel, *nearest[0], *nearest[1], *nearest[2]])
    print(f'Wrote measured plots and metrics to {output.resolve()}')


if __name__ == '__main__':
    main()
