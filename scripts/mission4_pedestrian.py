#!/usr/bin/env python3
"""RAMP-360 Mission 4: repeatable, LiDAR-visible kinematic pedestrian crossing.
Run inside the ROS Jazzy container, with the same GZ_PARTITION as full_task.launch.py.
Ground truth is used only by the experiment driver; it is not fed into navigation.
The human-shaped model is translated using discrete Gazebo pose commands, not gait/contact physics.
"""
import argparse
import csv
import math
import os
from pathlib import Path
import subprocess
import tempfile
import time
import xml.etree.ElementTree as ET

NAME = 'ramp_pedestrian'


def model_sdf():
    root = ET.Element('sdf', version='1.9')
    model = ET.SubElement(root, 'model', name=NAME)
    ET.SubElement(model, 'static').text = 'true'
    link = ET.SubElement(model, 'link', name='body')
    def shape(name, xyz, kind, dimensions, rgb, collision=True):
        for tag in (['visual', 'collision'] if collision else ['visual']):
            el = ET.SubElement(link, tag, name=f'{tag}_{name}')
            ET.SubElement(el, 'pose').text = ' '.join(map(str, (*xyz, 0, 0, 0)))
            geom = ET.SubElement(ET.SubElement(el, 'geometry'), kind)
            for k, v in dimensions.items():
                ET.SubElement(geom, k).text = str(v)
            if tag == 'visual':
                mat = ET.SubElement(el, 'material')
                ET.SubElement(mat, 'ambient').text = rgb + ' 1'
                ET.SubElement(mat, 'diffuse').text = rgb + ' 1'
    for side, y in [('l', .10), ('r', -.10)]:
        shape('leg_'+side, (0,y,.45), 'cylinder', {'radius':.075,'length':.9}, '0.15 0.20 0.32')
        shape('shoe_'+side, (.05,y,.035), 'box', {'size':'0.26 0.11 0.07'}, '0.12 0.12 0.12')
        shape('arm_'+side, (0,y*2.6,1.13), 'cylinder', {'radius':.05,'length':.6}, '0.18 0.24 0.38')
    shape('torso', (0,0,1.18), 'box', {'size':'0.24 0.42 0.58'}, '0.18 0.24 0.38')
    shape('vest', (0,0,1.21), 'box', {'size':'0.26 0.44 0.40'}, '0.85 0.90 0.15', False)
    shape('head', (0,0,1.61), 'sphere', {'radius':.11}, '0.80 0.64 0.52')
    shape('helmet', (0,0,1.68), 'sphere', {'radius':.115}, '0.95 0.95 0.95', False)
    return ET.tostring(root, encoding='unicode')


def crossing_x(start, end, speed, elapsed):
    return start + math.copysign(min(abs(end-start), max(0., elapsed)*speed), end-start)


def gz_call(world, service, reqtype, req):
    cmd = ['gz','service','-s',f'/world/{world}/{service}', '--reqtype',reqtype,
           '--reptype','gz.msgs.Boolean','--timeout','2500','--req',req]
    result = subprocess.run(cmd, capture_output=True, text=True, timeout=5)
    output = result.stdout + result.stderr
    if result.returncode or 'data: true' not in output:
        raise RuntimeError(f'{service} not acknowledged: {output.strip()}')


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--out', required=True, type=Path)
    ap.add_argument('--world', default='ramp')
    ap.add_argument('--start-x', type=float, default=1.8)
    ap.add_argument('--end-x', type=float, default=5.4)
    ap.add_argument('--cross-y', type=float, default=3.25)
    ap.add_argument('--trigger-y', type=float, default=2.25)
    ap.add_argument('--speed', type=float, default=.60)
    ap.add_argument('--step', type=float, default=.15, help='minimum sim seconds between pose commands')
    args = ap.parse_args()
    if not os.environ.get('GZ_PARTITION'):
        ap.error('Set the same GZ_PARTITION in both terminals before launch.')
    if not (args.speed > 0 and args.step > 0 and args.start_x != args.end_x and args.trigger_y < args.cross_y):
        ap.error('Invalid crossing parameters')
    import rclpy
    from nav_msgs.msg import Odometry
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    rclpy.init(args=[])
    node = rclpy.create_node('mission4_pedestrian_driver')
    latest = None
    def on_odom(msg):
        nonlocal latest
        p, v, s = msg.pose.pose.position, msg.twist.twist.linear, msg.header.stamp
        latest = (s.sec + s.nanosec*1e-9, p.x, p.y, math.hypot(v.x,v.y))
    sub = node.create_subscription(Odometry, '/ramp/ground_truth/odom', on_odom,
                                   QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT))
    def pose(x):
        yaw = 0.0 if args.end_x > args.start_x else math.pi
        return (f'position: {{x: {x:.6f} y: {args.cross_y:.6f} z: 0}} '
                f'orientation: {{x: 0 y: 0 z: {math.sin(yaw/2):.6f} w: {math.cos(yaw/2):.6f}}}')
    args.out.parent.mkdir(parents=True,exist_ok=True)
    spawned = False
    try:
        with args.out.open('x',newline='') as f, tempfile.TemporaryDirectory(prefix='ramp_ped_') as tmp:
            path = Path(tmp)/'pedestrian.sdf'
            path.write_text(model_sdf())
            writer=csv.writer(f)
            writer.writerow(['event','sim_time_s','robot_gt_x_m','robot_gt_y_m','robot_gt_speed_mps','pedestrian_command_x_m','pedestrian_command_y_m','center_distance_to_commanded_pose_m'])
            def log(event, x):
                t,rx,ry,v=latest
                writer.writerow([event,f'{t:.4f}',f'{rx:.5f}',f'{ry:.5f}',f'{v:.5f}',f'{x:.5f}',f'{args.cross_y:.5f}',f'{math.hypot(rx-x,ry-args.cross_y):.5f}'])
                f.flush()
            print('Waiting for robot ground truth in demo_open ...',flush=True)
            deadline=time.monotonic()+120
            while rclpy.ok() and latest is None and time.monotonic()<deadline:
                rclpy.spin_once(node,timeout_sec=.2)
            if latest is None: raise RuntimeError('No ground-truth odometry received')
            if latest[2] >= args.trigger_y: raise RuntimeError('Robot already passed trigger; restart both terminals')
            gz_call(args.world,'create','gz.msgs.EntityFactory',f'sdf_filename: "{path}" name: "{NAME}" pose: {{{pose(args.start_x)}}}')
            spawned=True
            log('spawn_ack',args.start_x)
            print('Pedestrian spawned; waiting for robot to approach crossing.',flush=True)
            deadline=time.monotonic()+180
            t0=None; last_t=-math.inf; done_t=None; x=args.start_x
            while rclpy.ok() and time.monotonic()<deadline:
                rclpy.spin_once(node,timeout_sec=.2)
                t,rx,ry,v=latest
                if t0 is None:
                    if ry < args.trigger_y: continue
                    t0=t
                    log('crossing_start',x)
                    print(f'Crossing starts at sim t={t:.2f} s',flush=True)
                if t-last_t < args.step: continue
                if done_t is None:
                    x=crossing_x(args.start_x,args.end_x,args.speed,t-t0)
                    gz_call(args.world,'set_pose','gz.msgs.Pose',f'name: "{NAME}" {pose(x)}')
                    log('pose_ack',x)
                    if x==args.end_x:
                        done_t=t
                        print('Crossing finished; logging robot for 10 more sim seconds.',flush=True)
                        log('crossing_end',x)
                else:
                    log('post_crossing',x)
                    if t-done_t>=10:
                        print(f'Crossing experiment complete. CSV: {args.out}',flush=True)
                        return
                last_t=t
            raise RuntimeError('Crossing did not complete before timeout')
    finally:
        if spawned:
            try:
                gz_call(args.world,'remove','gz.msgs.Entity',f'name: "{NAME}" type: MODEL')
            except Exception as e:
                print(f'Could not remove pedestrian: {e}',flush=True)
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()


if __name__=='__main__':
    main()
