#!/usr/bin/env python3
"""Koşu sırasında bacakların ve gövdenin tarhlara/duvarlara en küçük gerçek mesafesini ölçer.

Kullanım: python3 ayak_payi_olc.py <dunya.world> <iz.csv> [x,y,en,boy]   (Ctrl+C ya da kill ile durur, özeti yazar)
[x,y,en,boy]: dünya dosyasında olmayan, koşu sırasında konan bir kutu (engel_koy.py).

Konumlar Gazebo'nun /link_states konusundan gürültüsüz gelir; bunun için dünya dosyasının <world> etiketinde
  <plugin name="gazebo_ros_state" filename="libgazebo_ros_state.so"><update_rate>50</update_rate></plugin>
olmalı. Ölçüm ilk /cmd_vel hareketiyle başlar. Engeller yerden yükselen, eksenlere paralel kutular olduğu
için mesafe yatay düzlemde hesaplanır. Negatif mesafe, parçanın engelin içine girdiğini gösterir.
"""
import csv
import json
import signal
import sys
import xml.etree.ElementTree as ET

import numpy as np
import rclpy
from gazebo_msgs.msg import LinkStates
from geometry_msgs.msg import Twist
from rclpy.signals import SignalHandlerOptions

FOOT_RADIUS = 0.004
LEGS = ('RF', 'LF', 'RM', 'LM', 'RR', 'LR')


def load_boxes(world_file):
    """[(ad, merkez_x, merkez_y, yarı_x, yarı_y)]: dünyadaki çarpışan kutular."""
    def xy(el):
        p = el.find('pose') if el is not None else None
        v = [float(t) for t in p.text.split()] if p is not None else [0.0] * 6
        assert not any(v[3:]), 'dönük kutu desteklenmiyor'
        return np.array(v[:2])
    out = []
    for model in ET.parse(world_file).getroot().find('world').findall('model'):
        for link in model.findall('link'):
            for col in link.findall('collision'):
                size = col.find('geometry/box/size')
                if size is None:
                    continue
                c = xy(model) + xy(link) + xy(col)
                sx, sy = [float(t) / 2 for t in size.text.split()[:2]]
                out.append((f"{model.get('name')}/{col.get('name')}", c[0], c[1], sx, sy))
    return out


def box_points(center, size):
    """Bir çarpışma kutusunun yüzeyini örten 5x5x5 nokta (bağlantı çerçevesinde)."""
    t = np.linspace(-0.5, 0.5, 5)
    g = np.stack(np.meshgrid(t, t, t), -1).reshape(-1, 3)
    return np.array(center) + g * np.array(size)


# Parça türü -> (bağlantı çerçevesindeki noktalar, yarıçap). Ölçüler hexapod_model.xacro'dan.
def parts():
    out = {'base_footprint': [('govde', box_points((0, 0, 0.0685), (0.128, 0.084, 0.047)), 0.0)]}
    for leg in LEGS:
        s = 1 if leg[0] == 'L' else -1
        out[f'coxa_{leg}'] = [('coxa', box_points((0.0153, s * 0.0044, 0.0042), (0.043, 0.038, 0.038)), 0.0)]
        out[f'femur_{leg}'] = [('diz', box_points((0.0227, 0.0058, s * 0.0044), (0.054, 0.020, 0.029)), 0.0)]
        out[f'tibia_{leg}'] = [('ayak', np.array([[0.0691, 0, 0]]), FOOT_RADIUS)]
    return out


def rotate(q, pts):
    v, w = np.array([q.x, q.y, q.z]), q.w
    t = 2 * np.cross(v, pts)
    return pts + w * t + np.cross(v, t)


def distance(p, box):
    """Noktaların (Nx2) kutuya işaretli mesafesi."""
    _, cx, cy, sx, sy = box
    d = np.abs(p - (cx, cy)) - (sx, sy)
    return np.linalg.norm(np.maximum(d, 0), axis=1) + np.minimum(d.max(axis=1), 0)


class Meter:
    def __init__(self, node, boxes, writer):
        self.node, self.boxes, self.writer = node, boxes, writer
        self.parts = parts()
        self.moving = False
        self.samples = 0
        self.best = {}      # tür -> en küçük mesafe kaydı
        node.create_subscription(Twist, '/cmd_vel', self.cmd, 10)
        node.create_subscription(LinkStates, '/link_states', self.links, 10)

    def cmd(self, m):
        self.moving = self.moving or m.linear.x != 0 or m.angular.z != 0

    def links(self, m):
        if not self.moving:
            return
        poses = {n.split('::')[-1]: p for n, p in zip(m.name, m.pose) if n.startswith('Golem::')}
        c = poses['base_footprint'].position
        yaw_q = poses['base_footprint'].orientation
        yaw = float(np.arctan2(2 * (yaw_q.w * yaw_q.z + yaw_q.x * yaw_q.y), 1 - 2 * (yaw_q.y ** 2 + yaw_q.z ** 2)))
        t = self.node.get_clock().now().nanoseconds / 1e9
        now = {'merkez': self.nearest(np.array([[c.x, c.y]]), 0.0, 'merkez')}
        reach = 0.0
        for link, items in self.parts.items():
            p = poses[link]
            origin = np.array([p.position.x, p.position.y, p.position.z])
            for kind, pts, r in items:
                xy = (origin + rotate(p.orientation, pts))[:, :2]
                if kind == 'ayak':
                    reach = max(reach, float(np.hypot(xy[0, 0] - c.x, xy[0, 1] - c.y)) + r)
                rec = self.nearest(xy, r, link)
                if kind not in now or rec['mesafe_m'] < now[kind]['mesafe_m']:
                    now[kind] = rec
        self.samples += 1
        for kind, rec in now.items():
            if kind not in self.best or rec['mesafe_m'] < self.best[kind]['mesafe_m']:
                self.best[kind] = dict(rec, t=round(t, 2), robot=[round(c.x, 3), round(c.y, 3), round(yaw, 2)])
        self.best['ayak_erisimi_m'] = max(reach, self.best.get('ayak_erisimi_m', 0.0))
        self.writer.writerow([f'{t:.3f}', f'{c.x:.4f}', f'{c.y:.4f}', f'{yaw:.3f}'] +
                             [f"{now[k]['mesafe_m']:.4f}" for k in ('merkez', 'ayak', 'diz', 'coxa', 'govde')])

    def nearest(self, xy, r, link):
        ds = [distance(xy, b).min() - r for b in self.boxes]
        i = int(np.argmin(ds))
        return {'mesafe_m': round(float(ds[i]), 4), 'parca': link, 'engel': self.boxes[i][0]}


def main():
    world_file, trace = sys.argv[1:3]
    boxes = load_boxes(world_file)
    if len(sys.argv) > 3:
        x, y, w, h = (float(v) for v in sys.argv[3].split(','))
        boxes.append(('sonradan_konan', x, y, w / 2, h / 2))
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    # Sinyal yalnızca bayrak kaldırır: mesaj okunurken istisna fırlatmak özetin yazılmasını engelliyordu
    stop = []
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: stop.append(1))
    node = rclpy.create_node('ayak_payi_olc', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
    with open(trace, 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['t', 'x', 'y', 'yaw', 'merkez_m', 'ayak_m', 'diz_m', 'coxa_m', 'govde_m'])
        meter = Meter(node, boxes, w)
        while not stop:
            rclpy.spin_once(node, timeout_sec=0.2)
    print(json.dumps(dict(meter.best, ornek=meter.samples), ensure_ascii=False))
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
