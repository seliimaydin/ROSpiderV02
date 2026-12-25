#!/usr/bin/env python3
"""Robot yürürken geçide bir kutu koyar ve planlayıcının tepkisini ölçer.

Kullanım: python3 engel_koy.py <x,y,en,boy> <tetik_x>   (Ctrl+C ya da kill ile durur, özeti JSON yazar)

Robotun x'i tetik_x'i geçince kutu Gazebo'ya eklenir. Ölçülenler (simülasyon saati, kutu eklendikten sonra):
  gorme_s      kutunun bir lidar ışınına ilk girdiği an
  yeni_rota_s  kutudan geçmeyen ilk rotanın yayınlandığı an
  durma_s      robotun ayakta beklediği toplam süre (cmd_vel = 0); yeniden yürümediği son duruş (hedef) sayılmaz
"""
import json
import math
import signal
import sys

import rclpy
from gazebo_msgs.srv import SpawnEntity
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry, Path
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import LaserScan

SDF = """<sdf version="1.6"><model name="engel"><static>1</static><pose>{x} {y} 0.35 0 0 0</pose><link name="link">
<collision name="c"><geometry><box><size>{w} {h} 0.7</size></box></geometry></collision>
<visual name="v"><geometry><box><size>{w} {h} 0.7</size></box></geometry></visual></link></model></sdf>"""


class Blocker:
    def __init__(self, node, box, trigger_x):
        self.node, self.box, self.trigger_x = node, box, trigger_x
        self.pos = None
        self.placed = None       # kutunun Gazebo'ya eklendiği an
        self.asked = False
        self.still_since = None  # süren duruşun başladığı an
        self.out = {'engel_konma': None, 'gorme_s': None, 'yeni_rota_s': None, 'durma_s': 0.0,
                    'eski_rota_m': None, 'yeni_rota_m': None}
        self.spawn = node.create_client(SpawnEntity, '/spawn_entity')
        node.create_subscription(Odometry, '/odom', self.odom, 10)
        node.create_subscription(Path, '/planned_path', self.path, 10)
        node.create_subscription(Twist, '/cmd_vel', self.cmd, 10)
        node.create_subscription(LaserScan, '/scan', self.scan, 10)

    def now(self):
        return self.node.get_clock().now().nanoseconds / 1e9

    def inside(self, x, y, margin):
        bx, by, w, h = self.box
        return abs(x - bx) <= w / 2 + margin and abs(y - by) <= h / 2 + margin

    def odom(self, m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        self.pos = (p.x, p.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))
        if not self.asked and p.x > self.trigger_x:
            self.asked = True
            x, y, w, h = self.box
            req = SpawnEntity.Request(name='engel', xml=SDF.format(x=x, y=y, w=w, h=h))
            self.spawn.call_async(req).add_done_callback(self.spawned)

    def spawned(self, future):
        if not future.result().success:
            self.out['hata'] = future.result().status_message
            return
        self.placed = self.now()
        self.out['engel_konma'] = {'t': round(self.placed, 2), 'robot': [round(v, 3) for v in self.pos]}

    def scan(self, m):
        if self.placed is None or self.out['gorme_s'] is not None:
            return
        x, y, yaw = self.pos
        for i, r in enumerate(m.ranges):
            if math.isfinite(r):
                a = yaw + m.angle_min + i * m.angle_increment
                if self.inside(x + r * math.cos(a), y + r * math.sin(a), 0.03):
                    self.out['gorme_s'] = round(self.now() - self.placed, 2)
                    return

    def path(self, m):
        pts = [(p.pose.position.x, p.pose.position.y) for p in m.poses]
        total = sum(math.dist(a, b) for a, b in zip(pts, pts[1:]))
        if self.placed is None:
            self.out['eski_rota_m'] = round(total, 2)
        elif self.out['yeni_rota_s'] is None:
            hit = any(self.inside(a[0] + (b[0] - a[0]) * k / 20, a[1] + (b[1] - a[1]) * k / 20, 0.0)
                      for a, b in zip(pts, pts[1:]) for k in range(21))
            if not hit:
                self.out['yeni_rota_s'] = round(self.now() - self.placed, 2)
                self.out['yeni_rota_m'] = round(total, 2)

    def cmd(self, m):
        t, still = self.now(), m.linear.x == 0 and m.angular.z == 0
        if self.placed is None:
            return
        if still:
            self.still_since = t if self.still_since is None else self.still_since
        elif self.still_since is not None:
            self.out['durma_s'] += t - self.still_since
            self.still_since = None


def main():
    box = [float(v) for v in sys.argv[1].split(',')]
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    stop = []
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: stop.append(1))
    node = rclpy.create_node('engel_koy', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
    b = Blocker(node, box, float(sys.argv[2]))
    while not stop:
        rclpy.spin_once(node, timeout_sec=0.2)
    b.out['durma_s'] = round(b.out['durma_s'], 2)
    print(json.dumps(b.out, ensure_ascii=False))
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
