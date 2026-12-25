"""Ortak planlayıcı iskeleti: harita, güvenlik, rota takibi, kayıt.

Her algoritma dosyası PlannerBase'den türer ve yalnızca plan() (ve isterse publish_debug()) yazar.
Konum tek yerden gelir (on_pose); engeller tek yerden işlenir (integrate_rays). Kamera ya da
SLAM'e geçişte yalnızca bu iki girişi besleyen kod değişir.
"""
import math
import os
import signal
import statistics
import threading
import time
from datetime import datetime

import numpy as np
import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from geometry_msgs.msg import PoseStamped, TransformStamped, Twist
from nav_msgs.msg import Odometry, Path
from sensor_msgs.msg import LaserScan
from tf2_ros import TransformBroadcaster

# Kenar maliyetleri tamsayı: düz adım 1.000.000, çapraz adım round(1.000.000 * sqrt(2)). Toplamlar ve
# karşılaştırmalar kesin olur; D* Lite'ın anahtar karşılaştırmaları (makaledeki gibi) kesin aritmetik ister,
# kayan noktada son basamak farkları aramayı erken durdurur. Üç ızgara planlayıcı aynı modeli kullanır.
STRAIGHT = 1_000_000
DIAGONAL = 1_414_214
NEIGHBORS = ((1, 0, STRAIGHT), (-1, 0, STRAIGHT), (0, 1, STRAIGHT), (0, -1, STRAIGHT),
             (1, 1, DIAGONAL), (1, -1, DIAGONAL), (-1, 1, DIAGONAL), (-1, -1, DIAGONAL))


def successors(occ, cell):
    """Izgarada bir hücreden geçilebilen komşular ve kenar maliyetleri.

    occ: liste listesi, occ[x][y] = 1 dolu. Dolu hücreden çıkış yok. Çapraz adım ancak iki yanındaki
    düz komşu da boşsa var (köşe kesme yok). Kural simetrik: u'dan v'ye geçilebiliyorsa v'den u'ya da.
    """
    x, y = cell
    w, h = len(occ), len(occ[0])
    if occ[x][y]:
        return
    for dx, dy, c in NEIGHBORS:
        nx, ny = x + dx, y + dy
        if not (0 <= nx < w and 0 <= ny < h) or occ[nx][ny]:
            continue
        if dx and dy and (occ[x + dx][y] or occ[x][y + dy]):
            continue
        yield (nx, ny), c


def octile(a, b):
    """8 komşulu ızgarada tutarlı (consistent) sezgisel: engelsiz en kısa yolun maliyeti."""
    dx, dy = abs(a[0] - b[0]), abs(a[1] - b[1])
    return STRAIGHT * max(dx, dy) + (DIAGONAL - STRAIGHT) * min(dx, dy)


def inflate(hits, cells):
    """Engel hücrelerini `cells` yarıçaplı bir daireyle büyütür (robotun izi yuvarlak)."""
    out = hits.copy()
    w, h = hits.shape
    for dx in range(-cells, cells + 1):
        for dy in range(-cells, cells + 1):
            if (dx or dy) and dx * dx + dy * dy <= cells * cells:
                xs, xd = (slice(0, w - dx), slice(dx, w)) if dx >= 0 else (slice(-dx, w), slice(0, w + dx))
                ys, yd = (slice(0, h - dy), slice(dy, h)) if dy >= 0 else (slice(-dy, h), slice(0, h + dy))
                out[xd, yd] |= hits[xs, ys]
    return out


class PlannerBase(Node):
    """Izgara haritası tutan, planlamayı ayrı iş parçacığında çalıştıran ve robotu süren ortak düğüm."""

    def __init__(self, node_name, algorithm):
        super().__init__(node_name)
        self.algorithm = algorithm

        # Görev süresi ve zamanlayıcılar simülasyon saatiyle işler
        self.set_parameters([rclpy.parameter.Parameter('use_sim_time', rclpy.Parameter.Type.BOOL, True)])

        # Harita ve hedef ayarları; varsayılanlar çilek serası (greenhouse.world) içindir.
        # Labirent (maze.world) için: -p map_size:=20.0 -p resolution:=0.1 -p inflation:=0.5 -p min_scan_range:=0.6
        #   -p clear_radius:=0.3 -p goal_tolerance:=0.4 -p goal_x:=4.0 -p goal_y:=4.0 -p lookahead:=0.25
        self.res = self.declare_parameter('resolution', 0.05).value
        self.width = int(round(self.declare_parameter('map_size', 3.0).value / self.res))
        self.offset = self.width * self.res / 2
        self.inflation_cells = int(round(self.declare_parameter('inflation', 0.15).value / self.res))
        self.min_scan_range = self.declare_parameter('min_scan_range', 0.1).value
        self.max_view_dist = self.declare_parameter('max_view_dist', 6.0).value
        self.clear_cells = int(round(self.declare_parameter('clear_radius', 0.15).value / self.res))
        self.target = (self.declare_parameter('goal_x', 0.3).value, self.declare_parameter('goal_y', -0.6).value)
        self.goal_tolerance = self.declare_parameter('goal_tolerance', 0.1).value
        # İyi görülmüş bir engelin silinmesi için, içinden boş geçilmesi gereken tarama sayısı (lidar 10 Hz: 3 s)
        self.forget_scans = self.declare_parameter('forget_scans', 30).value
        # Planlama ve sürüş
        self.replan_interval = self.declare_parameter('replan_interval', 1.0).value
        # Uzun lookahead köşeyi kestirir: 0,25 m'de RRT* koşularında robotun dizi tarha değdi (ayak_payi_olc.py)
        self.lookahead = self.declare_parameter('lookahead', 0.12).value
        self.sensor_timeout = self.declare_parameter('sensor_timeout', 0.5).value
        self.block_stop_dist = self.declare_parameter('block_stop_distance', 0.5).value
        self.publish_odom_tf = self.declare_parameter('publish_odom_tf', True).value

        # Harita: engel kanıtı (score), ham engel hücreleri (hits = score > 0) ve robot izine göre büyütülmüş
        # harita (grid, 1 = dolu)
        self.score = np.zeros((self.width, self.width), dtype=int)
        self.hits = np.zeros((self.width, self.width), dtype=bool)
        self.grid = np.zeros((self.width, self.width), dtype=np.uint8)
        self.map_lock = threading.Lock()

        # Durum
        self.pos = None                  # (x, y, yaw), dünya çerçevesinde
        self.frame_id = 'world'          # /odom mesajının çerçevesi; rota ve harita bu çerçevede yayınlanır
        self.last_scan_time = None
        self.path = None                 # (noktalar Nx2, kümülatif uzunluk N, planlama anındaki harita); None = dur
        self._tracked = None             # sürüşün izlediği rota ve üzerindeki ilerleme (yalnızca sürüş yazar)
        self._progress = 0
        self.replan_requested = True
        self.last_plan_time = None
        self.goal_reached = False
        self.mission_over = False        # görev satırı yazıldı (hedef ya da kapanış); sonraki planlamalar atılır

        # Metrikler
        self.mission_start_time = None   # ilk planlamada (iki sensör de gelmişken) başlar
        self.last_time = 0.0
        self.gercek_gidilen_yol = 0.0
        self.eski_konum = None
        self.run_id = datetime.now().strftime('%Y%m%d-%H%M%S')
        self.plan_times_ms = []
        user = os.environ.get('ROSPIDER_USER') or os.environ.get('USER', 'unknown')
        self.plan_csv = f'planlama_{user}.csv'
        self.mission_csv = f'gorev_{user}.csv'

        # Sensör + sürüş bir grupta, planlama ayrı grupta: planlama sürerken robot sürülmeye devam eder
        sense = MutuallyExclusiveCallbackGroup()
        planning = MutuallyExclusiveCallbackGroup()
        self.create_subscription(Odometry, '/odom', self.odom_cb, 10, callback_group=sense)
        self.create_subscription(LaserScan, '/scan', self.scan_cb, 10, callback_group=sense)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.path_pub = self.create_publisher(Path, '/planned_path', 10)
        self.tf_broadcaster = TransformBroadcaster(self)
        self.create_timer(0.05, self.plan_tick, callback_group=planning)

    # ------------------------------------------------------------------ ızgara yardımcıları
    def world_to_grid(self, x, y):
        return int(math.floor((x + self.offset) / self.res)), int(math.floor((y + self.offset) / self.res))

    def grid_to_world(self, gx, gy):
        """Hücrenin merkezi."""
        return (gx + 0.5) * self.res - self.offset, (gy + 0.5) * self.res - self.offset

    def in_map(self, gx, gy):
        return 0 <= gx < self.width and 0 <= gy < self.width

    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    # ------------------------------------------------------------------ algoritmanın yazacağı kısım
    def plan(self, grid, start, goal):
        """grid: haritanın anlık kopyası (uint8, 1 = dolu). start, goal: dünya (x, y).

        Döndürür: (başlangıçtan hedefe dünya noktaları listesi ya da None, genişletilen düğüm sayısı).
        """
        raise NotImplementedError

    def publish_debug(self):
        """Algoritmaya özel görselleştirme; kronometre durduktan sonra çağrılır."""

    def cells_to_path(self, cells, start, goal):
        """Hücre rotasını dünya noktalarına çevirir; uçlara robotun ve hedefin gerçek konumunu koyar."""
        if len(cells) < 2:                # robot hedefle aynı hücrede
            return [(start[0], start[1]), (goal[0], goal[1])]
        pts = [self.grid_to_world(*c) for c in cells]
        pts[0] = (start[0], start[1])
        pts[-1] = (goal[0], goal[1])
        return pts

    # ------------------------------------------------------------------ sensörler
    def odom_cb(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.frame_id = msg.header.frame_id or 'world'
        if self.publish_odom_tf:
            t = TransformStamped()
            t.header.stamp = msg.header.stamp
            t.header.frame_id = self.frame_id
            t.child_frame_id = msg.child_frame_id or 'base_footprint'
            t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = p.x, p.y, p.z
            t.transform.rotation = q
            self.tf_broadcaster.sendTransform(t)
        self.on_pose(p.x, p.y, yaw)

    def on_pose(self, x, y, yaw):
        """Konumun tek giriş noktası (simülasyonda /odom; gerçek robotta SLAM/lokalizasyon konumu)."""
        self.pos = (x, y, yaw)
        self.last_time = self.now()
        # Kilometre sayacı: /odom 50 Hz'de 1 cm gürültülü; robot son noktadan 0,1 m uzaklaşınca eklenir
        if self.mission_start_time is not None and not self.goal_reached:
            if self.eski_konum is None:
                self.eski_konum = (x, y)
            else:
                d = math.hypot(x - self.eski_konum[0], y - self.eski_konum[1])
                if d >= 0.1:
                    self.gercek_gidilen_yol += d
                    self.eski_konum = (x, y)
        self.drive()

    def scan_cb(self, msg):
        if self.pos is None:
            return
        n = len(msg.ranges)
        angles = msg.angle_min + msg.angle_increment * np.arange(n)
        self.integrate_rays(self.pos[:2], self.pos[2] + angles, np.asarray(msg.ranges, dtype=float))
        self.last_scan_time = self.now()

    def integrate_rays(self, origin, angles, ranges):
        """Engellerin tek giriş noktası: origin'den angles yönlerinde ölçülen ranges mesafeleri.

        Işının ucundaki hücre engel olur, puanı her taramada 1 artar (en çok forget_scans). Işının geçtiği
        hücrenin puanı 1 azalır, 0'da hücre boşalır. Tek ışınla silinseydi, robot yana saparken engelin
        kenarını sıyıran ışınlar onu unutturur ve robot kapalı geçide dönüp dururdu.
        inf = görüş mesafesinde engel yok; NaN ve min_scan_range altı yok sayılır. Harita dışı atılır.
        """
        ox, oy = origin
        ok = ~np.isnan(ranges) & (ranges > self.min_scan_range)
        angles, ranges = angles[ok], ranges[ok]
        hit = ranges < self.max_view_dist
        # Boşaltma uç hücreden bir hücre önce durur; dar açıyla gelen ışın yandaki engel hücresini silmesin
        free_len = np.where(hit, ranges - self.res, self.max_view_dist)
        cos, sin = np.cos(angles), np.sin(angles)

        steps = np.arange(self.res / 2, self.max_view_dist, self.res / 2)
        along = steps[None, :] < free_len[:, None]
        fx = (ox + cos[:, None] * steps[None, :])[along]
        fy = (oy + sin[:, None] * steps[None, :])[along]
        hx, hy = ox + cos[hit] * ranges[hit], oy + sin[hit] * ranges[hit]

        def cells(x, y):
            gx = np.floor((x + self.offset) / self.res).astype(int)
            gy = np.floor((y + self.offset) / self.res).astype(int)
            m = (gx >= 0) & (gx < self.width) & (gy >= 0) & (gy < self.width)
            return gx[m], gy[m]

        with self.map_lock:
            hit_cells = np.zeros_like(self.hits)
            hit_cells[cells(hx, hy)] = True
            passed = np.zeros_like(self.hits)
            passed[cells(fx, fy)] = True
            self.score[passed & ~hit_cells] -= 1
            self.score[hit_cells] += 1
            np.clip(self.score, 0, self.forget_scans, out=self.score)
            self.hits = self.score > 0
            self.grid = inflate(self.hits, self.inflation_cells).astype(np.uint8)

    # ------------------------------------------------------------------ planlama (ayrı iş parçacığı)
    def plan_tick(self):
        if self.goal_reached or self.pos is None or self.last_scan_time is None:
            return
        # Önceki koşudan hedefte kalmış robot: görev başlatılmaz, yoksa 0 saniyelik "başarılı" satır yazılır.
        # Robot toleransın hemen içinde durduğu ve /odom gürültülü olduğu için sınır toleransın iki katı.
        if self.mission_start_time is None and \
                math.hypot(self.target[0] - self.pos[0], self.target[1] - self.pos[1]) < 2 * self.goal_tolerance:
            self.get_logger().warn("Robot zaten hedefte; görev başlatılmadı. Gazebo'yu yeniden başlatın.",
                                   throttle_duration_sec=5.0)
            return
        now = self.now()
        if self.last_plan_time is not None:
            since = now - self.last_plan_time
            # Düzenli aralık dolmadıysa planlanmaz; engellenen rota için istenen planlama en erken 0,2 s sonra
            if since < self.replan_interval and not (self.replan_requested and since >= 0.2):
                return
        self.replan_requested = False
        self.last_plan_time = now
        if self.mission_start_time is None:
            self.mission_start_time = now
        self.replan()

    def replan(self):
        x, y, _ = self.pos
        start, goal = (x, y), self.target
        sx, sy = self.world_to_grid(*start)
        gx, gy = self.world_to_grid(*goal)
        if not (self.in_map(sx, sy) and self.in_map(gx, gy)):
            self.get_logger().warn("Robot ya da hedef haritanın dışında; planlanamıyor, robot duruyor.")
            self.path = None
            return

        # Haritanın anlık kopyası; robotun kendi çevresi (clear_radius) boş sayılır ki engele yakınken de
        # planlanabilsin. Ham engel bilgisi (hits) silinmez.
        with self.map_lock:
            grid = self.grid.copy()
        known = grid.copy()              # planlama anındaki harita; "rota engellendi" buna göre anlaşılır
        r = self.clear_cells
        xs = np.arange(max(0, sx - r), min(self.width, sx + r + 1))
        ys = np.arange(max(0, sy - r), min(self.width, sy + r + 1))
        near = (xs[:, None] - sx) ** 2 + (ys[None, :] - sy) ** 2 <= r * r
        sub = grid[np.ix_(xs, ys)]
        sub[near] = 0
        grid[np.ix_(xs, ys)] = sub
        if grid[gx, gy]:
            self.get_logger().warn("Hedef hücresi engel içinde (ya da şişirme payında).")

        # Kronometre: yalnızca bu iş parçacığının işlemci süresi (sürüş iş parçacığının araları karışmaz)
        t0 = time.thread_time()
        path, nodes = self.plan(grid, start, goal)
        computation_time_ms = (time.thread_time() - t0) * 1000.0
        if self.goal_reached or self.mission_over:   # planlama sürerken görev bitti; sonuç kaydedilmez
            return

        path_length_m = 0.0
        if path and len(path) > 1:
            pts = np.asarray(path, dtype=float)
            seg = np.hypot(*np.diff(pts, axis=0).T)
            path_length_m = float(seg.sum())
            cum = np.concatenate(([0.0], np.cumsum(seg)))
            self.path = (pts, cum, known)
        else:
            self.path = None
            self.get_logger().warn("Rota hesaplanamadı; robot duruyor.")

        self.get_logger().info(f"Süre: {computation_time_ms:.2f}ms | Düğüm: {nodes} | Planlanan Rota: {path_length_m:.2f}m")
        self.plan_times_ms.append(computation_time_ms)
        try:
            file_exists = os.path.isfile(self.plan_csv)
            with open(self.plan_csv, 'a') as f:
                if not file_exists:
                    f.write("Deneme_ID,Algoritma,Hesaplama_Suresi_ms,Ziyaret_Edilen_Dugum,Yol_Uzunlugu_m\n")
                f.write(f"{self.run_id},{self.algorithm},{computation_time_ms:.4f},{nodes},{path_length_m:.4f}\n")
        except Exception as e:
            self.get_logger().error(f"Veri kaydedilemedi: {e}")

        if self.path is not None:
            self.publish_path(self.path[0])
        self.publish_debug()

    # ------------------------------------------------------------------ sürüş (her /odom'da)
    def stop(self):
        self.cmd_pub.publish(Twist())

    def drive(self):
        x, y, yaw = self.pos
        if self.goal_reached:
            self.stop()
            return
        if math.hypot(self.target[0] - x, self.target[1] - y) < self.goal_tolerance and self.mission_start_time is not None:
            self.on_goal_reached()
            self.stop()
            return
        if self.last_scan_time is None or self.now() - self.last_scan_time > self.sensor_timeout:
            self.stop()            # engel bilgisi yok ya da eski: kör yürüme
            return
        path = self.path
        if path is None:
            self.stop()
            return
        pts, cum, known = path

        # Robotun rotadaki en yakın noktası (geri gitmez), oradan lookahead kadar ilerideki nokta hedeflenir
        if path is not self._tracked:
            self._tracked, self._progress = path, 0
        i0 = self._progress
        d2 = (pts[i0:, 0] - x) ** 2 + (pts[i0:, 1] - y) ** 2
        i = i0 + int(np.argmin(d2))
        self._progress = i
        if self.path_blocked(pts, cum, i, known):
            return
        j = int(np.searchsorted(cum, cum[i] + self.lookahead))
        tx, ty = pts[min(j, len(pts) - 1)]

        t = Twist()
        err = math.atan2(ty - y, tx - x) - yaw
        err = math.atan2(math.sin(err), math.cos(err))
        if abs(err) > 0.4:
            t.angular.z = 0.8 if err > 0 else -0.8
        else:
            t.linear.x = 0.35
            t.angular.z = err * 1.5
        self.cmd_pub.publish(t)

    def path_blocked(self, pts, cum, i, known):
        """Rotanın kalanında, rota çizildiğinde boş olup sonradan dolan bir hücre var mı.

        Varsa yeniden planlama ister; o hücre block_stop_distance'tan yakınsa robotu da durdurur.
        Planlamanın bilerek geçtiği hücreler (robotun yanındaki şişirme payı) ve robotun şu anki çevresi
        (planlamayla aynı ölçü: clear_radius hücre) engel sayılmaz.
        """
        cx, cy = self.world_to_grid(*self.pos[:2])
        rest = pts[i:]
        gx = np.floor((rest[:, 0] + self.offset) / self.res).astype(int)
        gy = np.floor((rest[:, 1] + self.offset) / self.res).astype(int)
        inside = (gx >= 0) & (gx < self.width) & (gy >= 0) & (gy < self.width)
        blocked = np.zeros(len(rest), dtype=bool)
        grid = self.grid
        blocked[inside] = (grid[gx[inside], gy[inside]] == 1) & (known[gx[inside], gy[inside]] == 0)
        blocked &= (gx - cx) ** 2 + (gy - cy) ** 2 > self.clear_cells ** 2
        if not blocked.any():
            return False
        self.replan_requested = True
        k = int(np.argmax(blocked))
        if cum[i + k] - cum[i] < self.block_stop_dist:
            self.stop()
            return True
        return False

    # ------------------------------------------------------------------ görev sonu ve kayıt
    def on_goal_reached(self):
        self.goal_reached = True
        self.path = None
        total = self.now() - self.mission_start_time
        avg = self.gercek_gidilen_yol / total if total > 0 else 0.0
        self.get_logger().info("\n" + "=" * 40 +
                               "\n🏆 HEDEFE BAŞARIYLA VARILDI!" +
                               f"\n⏱️ Toplam Seyahat Süresi: {total:.2f} Saniye" +
                               f"\n📏 Gerçekte Gidilen Yol : {self.gercek_gidilen_yol:.2f} Metre" +
                               f"\n🚀 Ortalama Hareket Hızı: {avg:.3f} m/s\n" + "=" * 40)
        self.write_mission_row(True, total)

    def write_mission_row(self, success, total_mission_time):
        median_ms = statistics.median(self.plan_times_ms) if self.plan_times_ms else 0.0
        try:
            file_exists = os.path.isfile(self.mission_csv)
            with open(self.mission_csv, 'a') as f:
                if not file_exists:
                    f.write("Deneme_ID,Zaman_Damgasi,Algoritma,Hedef_X,Hedef_Y,Basari,Toplam_Sure_s,"
                            "Gidilen_Yol_m,Yeniden_Planlama,Medyan_Planlama_ms\n")
                f.write(f"{self.run_id},{datetime.now().isoformat(timespec='seconds')},{self.algorithm},"
                        f"{self.target[0]},{self.target[1]},{int(success)},{total_mission_time:.2f},"
                        f"{self.gercek_gidilen_yol:.3f},{len(self.plan_times_ms)},{median_ms:.4f}\n")
            self.get_logger().info(f"Görev sonucu {self.mission_csv} dosyasına yazıldı (Basari={int(success)}).")
        except Exception as e:
            self.get_logger().error(f"Görev sonucu kaydedilemedi: {e}")

    def publish_path(self, pts):
        msg = Path()
        msg.header.frame_id = self.frame_id
        msg.header.stamp = self.get_clock().now().to_msg()
        for px, py in pts:
            p = PoseStamped()
            p.header = msg.header
            p.pose.position.x, p.pose.position.y = float(px), float(py)
            p.pose.orientation.w = 1.0
            msg.poses.append(p)
        self.path_pub.publish(msg)


def _interrupt(signum, frame):
    raise KeyboardInterrupt


def run(node_class):
    """Düğümü iki iş parçacıklı yürütücüyle çalıştırır.

    Ctrl+C (SIGINT) ve kill (SIGTERM) burada yakalanır; rclpy kendi sinyal işleyicisini kurmaz ki ROS
    bağlamı, iş parçacıkları durana kadar açık kalsın. Hedefe varılmadıysa Basari=0 satırı yazılır.
    """
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, _interrupt)
    signal.signal(signal.SIGTERM, _interrupt)
    node = node_class()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
        node.mission_over = True
        if not node.goal_reached and node.mission_start_time is not None:
            node.write_mission_row(False, node.last_time - node.mission_start_time)
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
