#!/usr/bin/env python3
"""ROS 2 Humble: dynamic mesh TF for Delta CAD links, offline demo or angles topic.

Run: python3 delta_twin_tf.py --ros-args -p demo:=true
Input: /delta_twin/angles_deg (Float64MultiArray, URDF angles in degrees).
Output: /tf for upper arms, six rods and platform. No STM32 commands.
Requires original reference URDF and delta_geometry.yaml under $DELTA_WS (default: the ros2_ws folder of this repo).
"""
import os
from pathlib import Path
import math
import xml.etree.ElementTree as ET

import numpy as np
import yaml
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster

WS = Path(os.environ.get('DELTA_WS', str(Path(__file__).resolve().parents[1])))
ORIGINAL_URDF = WS / 'src/delta_description/urdf/delta_robot.urdf'
GEOMETRY = WS / 'src/delta_digital_twin/config/delta_geometry.yaml'
RODS = ['lower_rod_1a', 'lower_rod_1b', 'lower_rod_2a',
        'lower_rod_2b', 'lower_rod_3a', 'lower_rod_3b']


def frame_transform(origin):
    xyz = [0., 0., 0.]
    rpy = [0., 0., 0.]
    if origin is not None:
        xyz = [float(v) for v in origin.get('xyz', '0 0 0').split()]
        rpy = [float(v) for v in origin.get('rpy', '0 0 0').split()]
    roll, pitch, yaw = rpy
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    Rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    Ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    Rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    T = np.eye(4)
    T[:3, :3] = Rz@Ry@Rx
    T[:3, 3] = xyz*1 if isinstance(xyz, np.ndarray) else np.array(xyz)
    return T


def axis_rotation(axis, angle):
    a = np.asarray(axis, dtype=float)
    a /= np.linalg.norm(a)
    x, y, z = a
    c, s = math.cos(angle), math.sin(angle)
    C = 1.0-c
    R = np.array([[c+x*x*C, x*y*C-z*s, x*z*C+y*s],
                  [y*x*C+z*s, c+y*y*C, y*z*C-x*s],
                  [z*x*C-y*s, z*y*C+x*s, c+z*z*C]])
    T = np.eye(4)
    T[:3, :3] = R
    return T


def read_original_joints():
    root = ET.parse(ORIGINAL_URDF).getroot()
    return {j.find('child').get('link'): (j.find('parent').get('link'), j)
            for j in root.findall('joint')}


def transforms(joints, angles):
    cached = {'base_link': np.eye(4)}
    angles_map = {f'motor_joint_{i+1}': math.radians(float(a)) for i, a in enumerate(angles)}

    def calc(link):
        if link in cached:
            return cached[link]
        parent, joint = joints[link]
        T = calc(parent) @ frame_transform(joint.find('origin'))
        angle = angles_map.get(joint.get('name'), 0.0)
        if angle:
            tag = joint.find('axis')
            axis = [float(t) for t in tag.get('xyz').split()] if tag is not None else [1., 0., 0.]
            T = T @ axis_rotation(axis, angle)
        cached[link] = T
        return T
    for link in joints:
        calc(link)
    return cached


def point_mm(T, xyz):
    return T[:3, :3] @ np.asarray(xyz, dtype=float) + T[:3, 3]*1000.


def platform_fit(seed, R, rods, upper_T, nominal):
    """Least-squares solve of all six A-B rod constraints, platform orientation fixed."""
    p = np.array(seed, dtype=float)

    def residual_jac(q):
        residual, J = [], []
        for upper, a, b in rods:
            A = point_mm(upper_T[upper], a)
            B = q+R@b
            v = B-A
            d = np.linalg.norm(v)
            if d < 1.e-9:
                raise RuntimeError('Coincident rod ends')
            residual.append(d-nominal)
            J.append(v/d)
        return np.asarray(residual), np.asarray(J)
    for _ in range(45):
        res, J = residual_jac(p)
        if np.max(np.abs(res)) < 1e-8:
            break
        move = np.linalg.lstsq(J, -res, rcond=None)[0]
        old = np.dot(res, res)
        for alpha in [2**(-k) for k in range(17)]:
            q = p+alpha*move
            rr, _ = residual_jac(q)
            if np.dot(rr, rr) <= old:
                p = q
                break
        else:
            break
    res, _ = residual_jac(p)
    return p, res


def align_vectors(v0, v1):
    """Proper rotation minimizing twist, sending reference rod direction to current."""
    a = np.asarray(v0, dtype=float)
    b = np.asarray(v1, dtype=float)
    a /= np.linalg.norm(a)
    b /= np.linalg.norm(b)
    c = float(np.clip(np.dot(a, b), -1, 1))
    if c > 1-1e-12:
        return np.eye(3)
    if c < -1+1e-12:
        axis = np.cross(a, [1., 0., 0.])
        if np.linalg.norm(axis) < 1e-7:
            axis = np.cross(a, [0., 1., 0.])
        axis /= np.linalg.norm(axis)
        return 2*np.outer(axis, axis)-np.eye(3)
    v = np.cross(a, b)
    K = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
    return np.eye(3)+K+K@K/(1+c)


def quat_xyzw(R):
    """Stable quaternion conversion with numpy only."""
    t = np.trace(R)
    if t > 0:
        s = 2*math.sqrt(1+t)
        w = s/4
        x = (R[2, 1]-R[1, 2])/s
        y = (R[0, 2]-R[2, 0])/s
        z = (R[1, 0]-R[0, 1])/s
    else:
        i = int(np.argmax(np.diag(R)))
        if i == 0:
            s = 2*math.sqrt(max(0, 1+R[0, 0]-R[1, 1]-R[2, 2]))
            x = s/4
            y = (R[0, 1]+R[1, 0])/s
            z = (R[0, 2]+R[2, 0])/s
            w = (R[2, 1]-R[1, 2])/s
        elif i == 1:
            s = 2*math.sqrt(max(0, 1+R[1, 1]-R[0, 0]-R[2, 2]))
            y = s/4
            x = (R[0, 1]+R[1, 0])/s
            z = (R[1, 2]+R[2, 1])/s
            w = (R[0, 2]-R[2, 0])/s
        else:
            s = 2*math.sqrt(max(0, 1+R[2, 2]-R[0, 0]-R[1, 1]))
            z = s/4
            x = (R[0, 2]+R[2, 0])/s
            y = (R[1, 2]+R[2, 1])/s
            w = (R[1, 0]-R[0, 1])/s
    q = np.array([x, y, z, w], dtype=float)
    return q/np.linalg.norm(q)


class DeltaTwinTF(Node):
    def __init__(self):
        super().__init__('delta_twin_tf')
        self.declare_parameter('demo', True)
        self.declare_parameter('amplitude_deg', 8.0)
        self.declare_parameter('period_sec', 12.0)
        self.demo = bool(self.get_parameter('demo').value)
        self.amplitude = float(self.get_parameter('amplitude_deg').value)
        self.period = max(1.0, float(self.get_parameter('period_sec').value))
        with GEOMETRY.open(encoding='utf-8') as f:
            g = yaml.safe_load(f)
        self.nominal = float(g['nominal_dimensions']['lower_rod_length'])
        self.joints = read_original_joints()
        self.zero_T = transforms(self.joints, (0., 0., 0.))
        self.platform_R = self.zero_T['moving_platform'][:3, :3].copy()
        self.platform_p = self.zero_T['moving_platform'][:3, 3]*1000.
        self.rods = []
        for name in RODS:
            conn = g['rod_connections'][name]
            upper = 'upper_arm_'+name.split('_')[2][0]
            a = np.asarray(g['upper_ball_centers'][upper][conn['upper_point']], dtype=float)
            b = np.asarray(g['platform_ball_centers'][conn['platform_point']], dtype=float)
            A0 = point_mm(self.zero_T[upper], a)
            B0 = self.platform_p + self.platform_R@b
            rod_T0 = self.zero_T[name]
            # CAD mesh local frame is preserved: a_local is A in rod's original frame.
            a_local = rod_T0[:3, :3].T @ (A0 - rod_T0[:3, 3]*1000.)
            self.rods.append({'name': name, 'upper': upper, 'a': a, 'b': b,
                              'a_local': a_local, 'rod_R0': rod_T0[:3, :3].copy(),
                              'dir0': B0-A0})
        self.angles = np.zeros(3)
        self.elapsed = 0.0
        self.tf_pub = TransformBroadcaster(self)
        self.create_subscription(Float64MultiArray, '/delta_twin/angles_deg', self.on_angles, 10)
        self.create_timer(0.05, self.step)
        self.get_logger().info('CAD mesh TF ready, demo=%s. No STM32 needed.' % self.demo)

    def on_angles(self, msg):
        if len(msg.data) != 3 or not all(math.isfinite(v) for v in msg.data):
            self.get_logger().warning('Expected 3 finite motor angles (degrees)')
            return
        self.angles = np.asarray(msg.data, dtype=float)

    def step(self):
        if self.demo:
            self.elapsed += 0.05
            w = 2*math.pi/self.period
            self.angles = self.amplitude*np.array([
                math.sin(w*self.elapsed),
                math.sin(w*self.elapsed+1.1),
                math.sin(w*self.elapsed+2.2),
            ])
        current_T = transforms(self.joints, self.angles)
        pair_data = [(r['upper'], r['a'], r['b']) for r in self.rods]
        p, residual = platform_fit(self.platform_p, self.platform_R,
                                   pair_data, current_T, self.nominal)
        if np.max(np.abs(residual)) > 0.5 or not np.all(np.isfinite(p)):
            self.get_logger().warning('Invalid fixed-orientation pose, residual %.4f mm' % np.max(np.abs(residual)))
            return
        self.platform_p = p
        poses = {f'upper_arm_{i}': current_T[f'upper_arm_{i}'] for i in (1, 2, 3)}
        platform_T = np.eye(4)
        platform_T[:3, :3] = self.platform_R
        platform_T[:3, 3] = p/1000.
        poses['moving_platform'] = platform_T
        for rod in self.rods:
            A = point_mm(current_T[rod['upper']], rod['a'])
            B = p+self.platform_R@rod['b']
            align = align_vectors(rod['dir0'], B-A)
            Rnew = align@rod['rod_R0']
            origin_mm = A-Rnew@rod['a_local']
            T = np.eye(4)
            T[:3, :3] = Rnew
            T[:3, 3] = origin_mm/1000.
            poses[rod['name']] = T
        stamp = self.get_clock().now().to_msg()
        msglist = []
        for name, T in poses.items():
            tf = TransformStamped()
            tf.header.stamp = stamp
            tf.header.frame_id = 'base_link'
            tf.child_frame_id = name
            tf.transform.translation.x = float(T[0, 3])
            tf.transform.translation.y = float(T[1, 3])
            tf.transform.translation.z = float(T[2, 3])
            q = quat_xyzw(T[:3, :3])
            tf.transform.rotation.x = float(q[0])
            tf.transform.rotation.y = float(q[1])
            tf.transform.rotation.z = float(q[2])
            tf.transform.rotation.w = float(q[3])
            msglist.append(tf)
        self.tf_pub.sendTransform(msglist)


def main():
    rclpy.init()
    node = None
    try:
        node = DeltaTwinTF()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
