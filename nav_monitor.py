#!/usr/bin/env python3
"""
nav_monitor.py - monitor performa navigasi AGV (rear-steer tricycle) secara live.

Jalankan (terminal yang sudah di-source ROS 2, perlu matplotlib + numpy):
    python3 nav_monitor.py
    python3 nav_monitor.py --ros-args -p use_sim_time:=true -p min_turning_r:=3.6

Yang ditampilkan
  Peta XY : jalur Smac (biru = maju, oranye = mundur, titik balik/cusp ditandai X),
            jejak robot, footprint robot saat ini, goal.
  Grafik  : vx perintah vs terukur, wz perintah vs terukur (+ batas fisik vx/R_min),
            sudut kemudi, error lateral terhadap jalur & error heading.
  Panel   : jarak ke goal, sisa jalur, jumlah replan, jumlah pembalikan arah,
            % perintah yang MUSTAHIL secara kinematik, peringatan macet.
Tombol: [s] simpan PNG snapshot, [r] reset statistik. Saat ditutup, log CSV dan
ringkasan ditulis ke ~/nav_monitor_logs/.

Topik (bisa diganti lewat parameter): /odom /plan /cmd_vel /joint_states + TF map->base_footprint
"""
import argparse
import csv
import math
import os
import threading
import time
from collections import deque

import numpy as np

try:  # inti monitor bisa diimpor & dites tanpa ROS
    import rclpy
except ImportError:  # pragma: no cover
    rclpy = None


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


# footprint dari URDF (+padding 0.05 tidak digambar); x+ depan, base_footprint = poros roda beban
DEFAULT_FOOTPRINT = [(0.402, 0.5235), (0.402, -0.5235), (-2.073, -0.5235), (-2.073, 0.5235)]


class Monitor:
    """Menyimpan data + menghitung metrik + menggambar. Tidak tahu apa-apa soal ROS."""

    def __init__(self, footprint=None, r_min=3.6, steer_lim=0.453786, window=60.0):
        self.lock = threading.Lock()
        self.fp = np.array(footprint or DEFAULT_FOOTPRINT, float)
        self.r_min = r_min
        self.steer_lim = steer_lim
        self.window = window
        self.log = []  # baris untuk CSV
        self.reset()

    # ------------------------------------------------------------------ data
    def reset(self):
        self.t_nav0 = None
        self.trail = []                       # (x, y)
        self.pose = None                      # (x, y, yaw)
        self.plan = None                      # array (N,3)
        self.plan_dir = None                  # +1 / -1 per segmen
        self.plan_s = None                    # panjang kumulatif
        self.n_plans = 0
        self.cmd = deque(maxlen=40000)        # (t, vx, wz)
        self.odo = deque(maxlen=40000)
        self.steer = deque(maxlen=40000)
        self.err = deque(maxlen=40000)        # (t, cte, herr)
        self.flips = 0
        self._last_dir = 0
        self.n_cmd = 0
        self.n_infeasible = 0
        self.cte_sq = 0.0
        self.cte_n = 0
        self.cte_max = 0.0
        self.t_last = 0.0
        self.last_cte = 0.0
        self.last_herr = 0.0
        self.prog_i = 0                       # indeks progres di jalur (monoton)
        self.cusp_idx = []
        self.next_cusp = 0

    def on_plan(self, t, poses):
        """poses: list of (x, y, yaw)"""
        if len(poses) < 2:
            return
        P = np.array(poses, float)
        with self.lock:
            new_goal = self.plan is None or np.hypot(*(P[-1, :2] - self.plan[-1, :2])) > 0.3
            if new_goal:                       # goal baru -> mulai statistik baru
                keep = self.pose
                self.reset()
                self.pose = keep
                self.t_nav0 = t
            elif self.t_nav0 is None:
                self.t_nav0 = t
            d = np.diff(P[:, :2], axis=0)
            ds = np.hypot(d[:, 0], d[:, 1])
            along = d[:, 0] * np.cos(P[:-1, 2]) + d[:, 1] * np.sin(P[:-1, 2])
            dirs = np.where(along >= 0, 1, -1)
            dirs[ds < 1e-6] = 0
            self.plan, self.plan_dir = P, dirs
            self.plan_s = np.r_[0.0, np.cumsum(ds)]
            self.n_plans += 1
            # jalur baru (replan) -> progres dilacak ulang dari titik terdekat secara global
            self.cusp_idx = [int(k) + 1 for k in np.where(dirs[1:] * dirs[:-1] < 0)[0]]
            self.next_cusp = 0
            self.prog_i = 0
            if self.pose is not None and self.n_plans > 1:
                self.prog_i = self._nearest(self.pose[0], self.pose[1], 0, self._hi())[0]
                while self.next_cusp < len(self.cusp_idx) and self.cusp_idx[self.next_cusp] <= self.prog_i:
                    self.next_cusp += 1

    def on_pose(self, t, x, y, yaw):
        with self.lock:
            self.pose = (x, y, yaw)
            self.t_last = t
            if not self.trail or math.hypot(x - self.trail[-1][0], y - self.trail[-1][1]) > 0.03:
                self.trail.append((x, y))
            if self.plan is not None:
                # lewati titik balik bila robot sudah dekat dengannya
                if self.next_cusp < len(self.cusp_idx):
                    cp = self.plan[self.cusp_idx[self.next_cusp], :2]
                    if math.hypot(x - cp[0], y - cp[1]) < 0.6:
                        self.prog_i = max(self.prog_i, self.cusp_idx[self.next_cusp])
                        self.next_cusp += 1
                idx, cte = self._nearest(x, y, max(0, self.prog_i - 5), self._hi())
                self.prog_i = max(self.prog_i, idx)
                herr = wrap(yaw - self.plan[idx, 2])
                self.last_cte, self.last_herr = cte, herr
                self.err.append((t, cte, herr))
                self.cte_sq += cte * cte
                self.cte_n += 1
                self.cte_max = max(self.cte_max, abs(cte))
            self._log(t)

    def on_odom(self, t, vx, wz):
        with self.lock:
            self.odo.append((t, vx, wz))

    def on_cmd(self, t, vx, wz):
        with self.lock:
            self.cmd.append((t, vx, wz))
            if abs(vx) > 0.02:
                self.n_cmd += 1
                if abs(wz) > abs(vx) / self.r_min * 1.05:
                    self.n_infeasible += 1
                d = 1 if vx > 0 else -1
                if self._last_dir and d != self._last_dir:
                    self.flips += 1
                self._last_dir = d

    def on_steer(self, t, delta):
        with self.lock:
            self.steer.append((t, delta))

    def _hi(self):
        """batas atas jendela pencarian: titik balik berikutnya (atau ujung jalur)."""
        if self.next_cusp < len(self.cusp_idx):
            return self.cusp_idx[self.next_cusp]
        return len(self.plan) - 1

    def _nearest(self, x, y, lo, hi):
        """titik jalur terdekat di jendela [lo, hi] dan error lateral bertanda (+ = kiri arah jalur).
        Jendela dibatasi progres & titik balik supaya segmen yang saling menumpuk tidak tertukar."""
        hi = max(hi, lo + 1)
        P = self.plan[:, :2]
        a, b = P[lo:hi], P[lo + 1:hi + 1]
        ab = b - a
        L2 = np.maximum((ab ** 2).sum(1), 1e-9)
        u = np.clip(((np.array([x, y]) - a) * ab).sum(1) / L2, 0, 1)
        proj = a + ab * u[:, None]
        d = np.hypot(*(proj - [x, y]).T)
        k = int(d.argmin())
        cross = ab[k, 0] * (y - proj[k, 1]) - ab[k, 1] * (x - proj[k, 0])
        sgn = 1.0 if cross >= 0 else -1.0
        return lo + (k if u[k] < 0.5 else k + 1), sgn * float(d[k])

    def _log(self, t):
        c = self.cmd[-1] if self.cmd else (0, math.nan, math.nan)
        o = self.odo[-1] if self.odo else (0, math.nan, math.nan)
        s = self.steer[-1][1] if self.steer else math.nan
        x, y, yaw = self.pose
        self.log.append([round(t, 3), round(x, 4), round(y, 4), round(yaw, 4), o[1], o[2], c[1], c[2],
                         s, round(self.last_cte, 4), round(self.last_herr, 4)])

    # --------------------------------------------------------------- statistik
    def stats(self):
        s = {}
        if self.pose and self.plan is not None:
            x, y, yaw = self.pose
            gx, gy, gyaw = self.plan[-1]
            s['goal_dist'] = math.hypot(gx - x, gy - y)
            s['goal_yaw'] = math.degrees(wrap(yaw - gyaw))
            idx = min(self.prog_i, len(self.plan_s) - 1)
            s['remain'] = float(self.plan_s[-1] - self.plan_s[idx])
            s['total'] = float(self.plan_s[-1])
        s['elapsed'] = (self.t_last - self.t_nav0) if self.t_nav0 is not None else 0.0
        s['plans'] = self.n_plans
        s['flips'] = self.flips
        s['infeasible'] = 100.0 * self.n_infeasible / self.n_cmd if self.n_cmd else 0.0
        s['rms_cte'] = math.sqrt(self.cte_sq / self.cte_n) if self.cte_n else 0.0
        s['max_cte'] = self.cte_max
        s['cusps'] = int(np.sum(self.plan_dir[1:] * self.plan_dir[:-1] < 0)) if self.plan_dir is not None else 0
        # kecepatan rata-rata & macet: 20 dtk terakhir
        s['stuck'] = False
        s['avg_speed'] = 0.0
        recent = [c for c in self.cmd if c[0] >= self.t_last - 10.0]
        if recent:
            s['avg_speed'] = float(np.mean([abs(c[1]) for c in recent]))
        if len(self.trail) > 2 and self.t_last - (self.t_nav0 or 0) > 20 and 'goal_dist' in s:
            pts = []
            for e in reversed(self.log):
                if e[0] < self.t_last - 20.0:
                    break
                pts.append(e)
            pts.reverse()
            if len(pts) > 5:
                xs = np.array([[p[1], p[2]] for p in pts])
                net = math.hypot(*(xs[-1] - xs[0]))
                path_len = float(np.sum(np.hypot(*np.diff(xs, axis=0).T)))
                moving = any(abs(c[1]) > 0.02 for c in recent)
                s['stuck'] = moving and s['goal_dist'] > 0.5 and net < 0.5 and path_len > 1.0
        return s

    # ------------------------------------------------------------------ gambar
    def make_figure(self):
        import matplotlib.pyplot as plt
        from matplotlib.gridspec import GridSpec
        fig = plt.figure(figsize=(15, 8.5))
        gs = GridSpec(4, 3, figure=fig, width_ratios=[1.3, 1.3, 1.5], hspace=0.55, wspace=0.28,
                      left=0.05, right=0.98, top=0.95, bottom=0.07)
        self.ax = {
            'xy': fig.add_subplot(gs[0:3, 0:2]),
            'txt': fig.add_subplot(gs[3, 0:2]),
            'vx': fig.add_subplot(gs[0, 2]),
            'wz': fig.add_subplot(gs[1, 2]),
            'st': fig.add_subplot(gs[2, 2]),
            'er': fig.add_subplot(gs[3, 2]),
        }
        self.fig = fig
        return fig

    def _ts(self, dq, col, t_now):
        a = [e for e in dq if e[0] >= t_now - self.window]
        if not a:
            return np.array([]), np.array([])
        a = np.array(a)
        return a[:, 0] - t_now, a[:, col]

    def draw(self):
        ax = self.ax
        with self.lock:
            st = self.stats()
            tn = self.t_last
            plan, dirs = self.plan, self.plan_dir
            trail = np.array(self.trail) if self.trail else np.zeros((0, 2))
            pose = self.pose
            series = {k: getattr(self, k) for k in ('cmd', 'odo', 'steer', 'err')}
            series = {k: np.array([e for e in v if e[0] >= tn - self.window]) for k, v in series.items()}

        a = ax['xy']
        a.clear()
        a.set_aspect('equal', adjustable='datalim')
        a.grid(alpha=0.3)
        a.set_title('Jalur (biru = maju, oranye = mundur, X = titik balik)', fontsize=10)
        if plan is not None:
            for k in range(len(plan) - 1):
                if dirs[k] == 0:
                    continue
                a.plot(plan[k:k + 2, 0], plan[k:k + 2, 1], color='tab:blue' if dirs[k] > 0 else 'tab:orange',
                       lw=2, alpha=0.8, solid_capstyle='round')
            for k in np.where(dirs[1:] * dirs[:-1] < 0)[0]:
                a.plot(*plan[k + 1, :2], 'kx', ms=10, mew=2)
            gx, gy, gyaw = plan[-1]
            a.annotate('', xy=(gx + 0.6 * math.cos(gyaw), gy + 0.6 * math.sin(gyaw)), xytext=(gx, gy),
                       arrowprops=dict(arrowstyle='-|>', color='green', lw=2))
            a.plot(gx, gy, 'g*', ms=14, label='goal')
        if len(trail):
            a.plot(trail[:, 0], trail[:, 1], '-', color='tab:green', lw=1.2, alpha=0.9, label='jejak robot')
            a.plot(*trail[0], 'o', color='gray', ms=5)
        if pose:
            x, y, yaw = pose
            c, s = math.cos(yaw), math.sin(yaw)
            R = np.array([[c, -s], [s, c]])
            poly = (self.fp @ R.T) + [x, y]
            a.fill(poly[:, 0], poly[:, 1], facecolor='tab:red', alpha=0.25, edgecolor='tab:red')
            a.plot(x, y, 'k.', ms=8)
            a.annotate('', xy=(x + 0.8 * c, y + 0.8 * s), xytext=(x, y),
                       arrowprops=dict(arrowstyle='-|>', color='k'))
            # lingkaran R_min kemudi penuh (kiri/kanan) sebagai referensi
            for sg in (1, -1):
                cx, cy = x - sg * self.r_min * s, y + sg * self.r_min * c
                th = np.linspace(0, 2 * np.pi, 120)
                a.plot(cx + self.r_min * np.cos(th), cy + self.r_min * np.sin(th), ':', color='gray', lw=0.7)
        a.legend(loc='upper right', fontsize=8)

        t_axis = lambda ax_: ax_.set_xlim(-self.window, 0)

        # vx
        a = ax['vx']
        a.clear()
        a.set_title('Kecepatan linear vx [m/s]', fontsize=9)
        for key, lab, col in (('cmd', 'perintah', 'tab:blue'), ('odo', 'terukur', 'tab:red')):
            d = series[key]
            if len(d):
                a.plot(d[:, 0] - tn, d[:, 1], color=col, lw=1, label=lab)
        a.axhline(0, color='k', lw=0.5)
        a.grid(alpha=0.3); t_axis(a); a.legend(fontsize=7, loc='upper left')

        # wz
        a = ax['wz']
        a.clear()
        a.set_title('Kecepatan sudut wz [rad/s]  (garis putus = batas |vx|/R_min)', fontsize=9)
        for key, lab, col in (('cmd', 'perintah', 'tab:blue'), ('odo', 'terukur', 'tab:red')):
            d = series[key]
            if len(d):
                a.plot(d[:, 0] - tn, d[:, 2], color=col, lw=1, label=lab)
        d = series['cmd']
        if len(d):
            lim = np.abs(d[:, 1]) / self.r_min
            a.plot(d[:, 0] - tn, lim, '--', color='gray', lw=0.8)
            a.plot(d[:, 0] - tn, -lim, '--', color='gray', lw=0.8)
        a.axhline(0, color='k', lw=0.5)
        a.grid(alpha=0.3); t_axis(a)

        # kemudi
        a = ax['st']
        a.clear()
        a.set_title('Sudut kemudi [deg]  (batas fisik +/-%.0f)' % math.degrees(self.steer_lim), fontsize=9)
        d = series['steer']
        if len(d):
            a.plot(d[:, 0] - tn, np.degrees(d[:, 1]), color='tab:purple', lw=1)
        for sg in (1, -1):
            a.axhline(sg * math.degrees(self.steer_lim), color='r', ls='--', lw=0.7)
        a.grid(alpha=0.3); t_axis(a)

        # error
        a = ax['er']
        a.clear()
        a.set_title('Error terhadap jalur: lateral [m] (biru), heading [rad] (merah)', fontsize=9)
        d = series['err']
        if len(d):
            a.plot(d[:, 0] - tn, d[:, 1], color='tab:blue', lw=1)
            a.plot(d[:, 0] - tn, d[:, 2], color='tab:red', lw=1)
        a.axhline(0, color='k', lw=0.5)
        a.grid(alpha=0.3); t_axis(a); a.set_xlabel('detik terakhir')

        # panel teks
        a = ax['txt']
        a.clear()
        a.axis('off')
        lines = [
            ('Jarak ke goal', '%.2f m' % st['goal_dist'] if 'goal_dist' in st else '-'),
            ('Sisa jalur / total', '%.1f / %.1f m' % (st['remain'], st['total']) if 'remain' in st else '-'),
            ('Selisih yaw ke goal', '%.0f deg' % st['goal_yaw'] if 'goal_yaw' in st else '-'),
            ('Waktu navigasi', '%.0f s' % st['elapsed']),
            ('Kecepatan rata2 (10 s)', '%.2f m/s' % st['avg_speed']),
            ('Jumlah replan', '%d' % st['plans']),
            ('Titik balik di jalur', '%d' % st['cusps']),
            ('Pembalikan arah perintah', '%d' % st['flips']),
            ('Perintah mustahil (|wz|>vx/R)', '%.0f %%' % st['infeasible']),
            ('Error lateral RMS / maks', '%.2f / %.2f m' % (st['rms_cte'], st['max_cte'])),
        ]
        for i, (k, v) in enumerate(lines):
            col, row = divmod(i, 5)
            a.text(0.02 + col * 0.5, 0.92 - row * 0.19, k + ':', fontsize=10, transform=a.transAxes, va='top')
            a.text(0.30 + col * 0.5, 0.92 - row * 0.19, v, fontsize=10, weight='bold', transform=a.transAxes, va='top')
        if st['stuck']:
            a.text(0.5, 0.02, 'MACET? bergerak tapi hampir tidak berpindah (20 detik terakhir)', color='red',
                   fontsize=12, weight='bold', ha='center', transform=a.transAxes)

    # ---------------------------------------------------------------- simpan
    def save(self, outdir):
        os.makedirs(outdir, exist_ok=True)
        stamp = time.strftime('%Y%m%d_%H%M%S')
        path = os.path.join(outdir, 'nav_%s.csv' % stamp)
        with open(path, 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['t', 'x', 'y', 'yaw', 'vx_odom', 'wz_odom', 'vx_cmd', 'wz_cmd', 'steer_rad',
                        'lateral_err', 'heading_err'])
            w.writerows(self.log)
        with self.lock:
            st = self.stats()
        with open(os.path.join(outdir, 'nav_%s_summary.txt' % stamp), 'w') as f:
            for k, v in st.items():
                f.write('%s: %s\n' % (k, v))
        return path


# =============================================================================
def run_ros():
    import matplotlib.pyplot as plt
    from matplotlib.animation import FuncAnimation
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry, Path
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.node import Node
    from rclpy.time import Time
    from sensor_msgs.msg import JointState
    from tf2_ros import Buffer, TransformListener

    class MonitorNode(Node):
        def __init__(self, mon):
            super().__init__('nav_monitor')
            self.mon = mon
            for n, v in (('odom_topic', '/odom'), ('plan_topic', '/plan'), ('cmd_topic', '/cmd_vel'),
                         ('joint_topic', '/joint_states'), ('steer_joint', 'steering_joint'),
                         ('base_frame', 'base_footprint')):
                self.declare_parameter(n, v)
            g = lambda n: self.get_parameter(n).value
            self.base = g('base_frame')
            self.steer_joint = g('steer_joint')
            self.buf = Buffer()
            self.tfl = TransformListener(self.buf, self)
            self.plan_frame = 'map'
            self.create_subscription(Odometry, g('odom_topic'), self.on_odom, 20)
            self.create_subscription(Path, g('plan_topic'), self.on_plan, 5)
            self.create_subscription(Twist, g('cmd_topic'), self.on_cmd, 20)
            self.create_subscription(JointState, g('joint_topic'), self.on_joint, 50)
            self.create_timer(0.05, self.on_timer)

        def now(self):
            return self.get_clock().now().nanoseconds * 1e-9

        def on_odom(self, m):
            self.mon.on_odom(self.now(), m.twist.twist.linear.x, m.twist.twist.angular.z)

        def on_cmd(self, m):
            self.mon.on_cmd(self.now(), m.linear.x, m.angular.z)

        def on_plan(self, m):
            self.plan_frame = m.header.frame_id or 'map'
            self.mon.on_plan(self.now(), [(p.pose.position.x, p.pose.position.y, yaw_of(p.pose.orientation))
                                          for p in m.poses])

        def on_joint(self, m):
            if self.steer_joint in m.name:
                i = m.name.index(self.steer_joint)
                if i < len(m.position):
                    self.mon.on_steer(self.now(), m.position[i])

        def on_timer(self):
            try:
                tr = self.buf.lookup_transform(self.plan_frame, self.base, Time())
            except Exception as e:  # noqa
                self.get_logger().warn('TF %s->%s belum ada: %s' % (self.plan_frame, self.base, e),
                                       throttle_duration_sec=5.0)
                return
            t = tr.transform
            self.mon.on_pose(self.now(), t.translation.x, t.translation.y, yaw_of(t.rotation))

    rclpy.init()
    mon = Monitor()
    node = MonitorNode(mon)
    node.declare_parameter('min_turning_r', 3.6)
    mon.r_min = node.get_parameter('min_turning_r').value
    ex = MultiThreadedExecutor()
    ex.add_node(node)
    threading.Thread(target=ex.spin, daemon=True).start()

    outdir = os.path.expanduser('~/nav_monitor_logs')
    fig = mon.make_figure()

    def on_key(ev):
        if ev.key == 's':
            os.makedirs(outdir, exist_ok=True)
            p = os.path.join(outdir, 'snapshot_%s.png' % time.strftime('%H%M%S'))
            fig.savefig(p, dpi=120)
            print('tersimpan', p)
        elif ev.key == 'r':
            with mon.lock:
                mon.reset()
                mon.log.clear()

    fig.canvas.mpl_connect('key_press_event', on_key)
    anim = FuncAnimation(fig, lambda _: mon.draw(), interval=250, cache_frame_data=False)  # noqa: F841
    try:
        plt.show()
    finally:
        if mon.log:
            print('log:', mon.save(outdir))
        rclpy.shutdown()


if __name__ == '__main__':
    argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
                            ).parse_known_args()  # supaya --help menampilkan dokumentasi
    if rclpy is None:
        raise SystemExit('rclpy tidak ditemukan: source /opt/ros/<distro>/setup.bash dulu')
    run_ros()