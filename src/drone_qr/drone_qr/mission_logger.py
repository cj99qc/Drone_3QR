import csv, json, math, subprocess, sys
from pathlib import Path
from datetime import datetime

GROUND_TRUTH = {'BOX_A1': (2.0,1.5,0.25), 'BOX_B2': (5.0,3.0,0.25), 'BOX_C3': (1.5,4.5,0.25)}

class MissionLogger:
    def __init__(self, root='results'):
        stamp = datetime.now().strftime('%Y%m%d_%H%M%S_%f'); self.path = Path(root) / stamp; self.path.mkdir(parents=True, exist_ok=True)
        self.detections = []; self.duplicates = 0
        self.csv_path = self.path/'detections.csv'
        with self.csv_path.open('w', newline='') as f: csv.writer(f).writerow(['box_id','estimated_x','estimated_y','estimated_z','actual_x','actual_y','actual_z','error_x','error_y','error_z','horizontal_error','detection_time','confirmation_time','passed'])
    def record(self, box_id, xyz, detection_time, confirmation_time):
        actual = GROUND_TRUTH.get(box_id, (math.nan,math.nan,math.nan)); e = tuple(float(x)-float(a) for x,a in zip(xyz,actual)); h=math.hypot(e[0],e[1]); passed=max(abs(e[0]),abs(e[1])) <= .30 + 1e-9
        row = [box_id,*xyz,*actual,*e,h,detection_time,confirmation_time,passed]
        with self.csv_path.open('a', newline='') as f: csv.writer(f).writerow(row)
        self.detections.append(row); return passed
    def completion_report(self, position, elapsed, landed=False):
        status = 'Landed at home' if landed else 'Hovering at home'
        lines = [f'Mission complete in {elapsed:.1f} s. {status}.',
                 'Estimated QR locations in world coordinates (metres)',
                 'QR ID            X        Y        Z']
        for name, x, y, z, *_ in self.detections:
            lines.append(f'{name:<10}{x:8.3f} {y:8.3f} {z:8.3f}')
        x, y, z = position
        if landed:
            lines.append('Home target (m)    X=0.000  Y=0.000  Z=0.000')
        lines.append(f'Drone centre (m)  X={x:.3f}  Y={y:.3f}  Z={z:.3f}')
        report = '\n'.join(lines)
        (self.path/'mission_report.txt').write_text(report + '\n')
        return report

    def summary(self, sim_duration=None, wall_duration=None, waypoints=0, complete=False):
        errors=[r[10] for r in self.detections]
        data={'simulation_duration_s':sim_duration,'wall_clock_duration_s':wall_duration,'unique_boxes':len(self.detections),'duplicate_reports':self.duplicates,'mean_localization_error_m':sum(errors)/len(errors) if errors else None,'maximum_localization_error_m':max(errors) if errors else None,'waypoints_completed':waypoints,'mission_complete':complete}
        (self.path/'mission_summary.json').write_text(json.dumps(data, indent=2)); return data


def plots(path):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    import numpy as np
    from .search_controller import WAYPOINTS
    a = np.loadtxt(path/'trajectory.csv',skiprows=1,delimiter=',',ndmin=2)
    t = a[:,0]
    def save(name,x,y):
        plt.xlabel(x)
        plt.ylabel(y)
        plt.legend()
        plt.tight_layout()
        plt.savefig(path/(name+'.png'))
        plt.close()
    plt.plot(t,a[:,9],label='target')
    plt.plot(t,a[:,3],label='actual')
    save('altitude','simulation s','m')
    plt.plot(*np.array(WAYPOINTS).T[:2],'--',label='planned')
    plt.plot(a[:,1],a[:,2],label='actual')
    plt.axis('equal')
    save('route','X m','Y m')
    for i,k in enumerate('xyz'):
        plt.plot(t,a[:,4+i],label=k)
    save('velocity','simulation s','m/s')
    plt.plot(t,np.linalg.norm(a[:,7:10]-a[:,1:4],axis=1),label='distance to target')
    save('tracking','simulation s','m')
    with (path/'detections.csv').open() as f:
        rows = list(csv.DictReader(f))
    if rows:
        for key,marker in [('actual','o'),('estimated','x')]:
            plt.scatter(*[[float(r[key+'_'+k]) for r in rows] for k in 'xy'],marker=marker,label=key)
        save('boxes','X m','Y m')


def main():
    import time
    import rclpy
    from rclpy.node import Node
    from std_msgs.msg import String
    from sensor_msgs.msg import Image
    from cv_bridge import CvBridge
    import cv2

    class Logger(Node):
        def __init__(self):
            super().__init__('mission_logger')
            self.store = MissionLogger(self.declare_parameter('results_root','results').value)
            self.start = self.image = self.state = None
            self.seen = set()
            self.show_results = self.declare_parameter('show_results', True).value
            self.window = None
            self.track = (self.store.path/'trajectory.csv').open('w',buffering=1)
            self.track.write('time,x,y,z,vx,vy,vz,tx,ty,tz\n')
            self.create_subscription(String,'/qr/status',self.record,50)
            self.create_subscription(Image,'/qr/debug_image',self.cache,1)
            self.get_logger().info(str(self.store.path.absolute()))

        def cache(self,msg):
            self.image = msg

        def record(self,msg):
            d = json.loads(msg.data)
            if self.start is None:
                self.start = time.monotonic()
            csv.writer(self.track).writerow([d['t'],*d['p'],*d['v'],*d['target']])
            if d['state'] != self.state:
                self.state = d['state']
                with (self.store.path/'mission.log').open('a') as log:
                    print(msg.data,file=log)
            box = d['report']
            if box:
                name = box['id']
                if name in self.seen:
                    self.store.duplicates += 1
                else:
                    self.seen.add(name)
                    self.store.record(name,[box[k] for k in 'xyz'],d['detection'],d['t'])
                    if self.image is not None:
                        cv2.imwrite(str(self.store.path/(name+'.png')),CvBridge().imgmsg_to_cv2(self.image,'bgr8'))
            if self.state in ('DONE','ERROR'):
                summary = self.store.summary(d['t'],time.monotonic()-self.start,d['completed'],
                                   self.state=='DONE' and self.seen==set(GROUND_TRUTH))
                if summary['mission_complete']:
                    self.store.completion_report(d['p'], d['t'], d['target'][2] == 0)
                    if self.show_results:
                        self.window = subprocess.Popen([
                            sys.executable, '-m', 'drone_qr.results_window',
                            str(self.store.path/'mission_report.txt')])
                try:
                    plots(self.store.path)
                except ImportError:
                    self.get_logger().warning('Matplotlib unavailable')
    rclpy.init()
    node = Logger()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if node.window and node.window.poll() is None:
            node.window.terminate()
            node.window.wait()
        node.track.close()
        node.destroy_node()
        rclpy.try_shutdown()
