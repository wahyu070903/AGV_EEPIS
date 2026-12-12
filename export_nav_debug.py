# #!/usr/bin/env python3
# """
# Ekspor data penting dari rosbag2 ke CSV kecil untuk analisa Nav2.

# Pakai (di terminal yang sudah `source /opt/ros/<distro>/setup.bash`):
#     python3 export_nav_debug.py <folder_bag> [--start 0] [--end 9999] [--plan-every 5]

# --start/--end : potong waktu (detik sejak awal bag) supaya hanya bagian yang bermasalah
# --plan-every  : ambil 1 dari N titik /plan (jalur bisa ribuan titik)

# Hasil: folder <folder_bag>_export/ dan file <folder_bag>_export.zip (kirim zip ini).
# """
# import argparse
# import csv
# import math
# import os
# import shutil
# import sys
# from collections import Counter, defaultdict

# import yaml
# import rosbag2_py
# from rclpy.serialization import deserialize_message
# from rosidl_runtime_py.utilities import get_message

# WANTED = [
#     '/cmd_vel', '/odom', '/plan', '/goal_pose', '/joint_states',
#     '/robot_model/steer_cmd_pos', '/robot_model/l_wheel_cmd_vel',
#     '/robot_model/r_wheel_cmd_vel', '/tf', '/behavior_tree_log', '/rosout',
#     '/cmd_vel_nav', '/cmd_vel_smoothed',
# ]
# STEER_JOINT = 'steering_joint'
# WHEEL_JOINTS = ('lr_wheel_joint', 'rr_wheel_joint')


# def yaw_of(q):
#     return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


# def stamp_s(st):
#     return st.sec + st.nanosec * 1e-9


# def open_reader(uri):
#     storage_id = ''
#     meta = os.path.join(uri, 'metadata.yaml')
#     if os.path.exists(meta):
#         with open(meta) as f:
#             info = yaml.safe_load(f)
#         storage_id = info.get('rosbag2_bagfile_information', {}).get('storage_identifier', '')
#     reader = rosbag2_py.SequentialReader()
#     reader.open(rosbag2_py.StorageOptions(uri=uri, storage_id=storage_id),
#                 rosbag2_py.ConverterOptions('', ''))
#     return reader


# def main():
#     ap = argparse.ArgumentParser()
#     ap.add_argument('bag')
#     ap.add_argument('--start', type=float, default=0.0)
#     ap.add_argument('--end', type=float, default=1e9)
#     ap.add_argument('--plan-every', type=int, default=5)
#     a = ap.parse_args()

#     bag = a.bag.rstrip('/')
#     out = bag + '_export'
#     os.makedirs(out, exist_ok=True)

#     reader = open_reader(bag)
#     all_types = {t.name: t.type for t in reader.get_all_topics_and_types()}
#     topics = [t for t in WANTED if t in all_types]
#     # topik trajektori MPPI (kalau visualize: true) - hanya dihitung, tidak diekspor
#     missing = [t for t in WANTED[:12] if t not in all_types]
#     reader.set_filter(rosbag2_py.StorageFilter(topics=topics))
#     msg_cls = {t: get_message(all_types[t]) for t in topics}

#     files, writers = {}, {}

#     def w(name, header):
#         if name not in writers:
#             f = open(os.path.join(out, name + '.csv'), 'w', newline='')
#             files[name] = f
#             writers[name] = csv.writer(f)
#             writers[name].writerow(header)
#         return writers[name]

#     counts = Counter()
#     t0 = None
#     plan_id = 0
#     tf_children = Counter()

#     while reader.has_next():
#         topic, data, t_ns = reader.read_next()
#         if t0 is None:
#             t0 = t_ns
#         t = (t_ns - t0) * 1e-9
#         if t < a.start or t > a.end:
#             continue
#         counts[topic] += 1
#         m = deserialize_message(data, msg_cls[topic])
#         r = lambda v: round(v, 5)

#         if topic in ('/cmd_vel', '/cmd_vel_nav', '/cmd_vel_smoothed'):
#             tw = m.twist if hasattr(m, 'twist') else m  # Twist atau TwistStamped
#             w(topic.strip('/'), ['t', 'vx', 'vy', 'wz']).writerow(
#                 [r(t), r(tw.linear.x), r(tw.linear.y), r(tw.angular.z)])

#         elif topic == '/odom':
#             p, tw = m.pose.pose, m.twist.twist
#             w('odom', ['t', 'stamp', 'x', 'y', 'yaw', 'vx', 'vy', 'wz']).writerow(
#                 [r(t), r(stamp_s(m.header.stamp)), r(p.position.x), r(p.position.y),
#                  r(yaw_of(p.orientation)), r(tw.linear.x), r(tw.linear.y), r(tw.angular.z)])

#         elif topic == '/plan':
#             wr = w('plan', ['plan_id', 't', 'frame', 'idx', 'x', 'y', 'yaw'])
#             n = len(m.poses)
#             for i, ps in enumerate(m.poses):
#                 if i % a.plan_every and i != n - 1:
#                     continue
#                 wr.writerow([plan_id, r(t), m.header.frame_id, i, r(ps.pose.position.x),
#                              r(ps.pose.position.y), r(yaw_of(ps.pose.orientation))])
#             w('plan_summary', ['plan_id', 't', 'n_poses']).writerow([plan_id, r(t), n])
#             plan_id += 1

#         elif topic == '/goal_pose':
#             p = m.pose
#             w('goal_pose', ['t', 'frame', 'x', 'y', 'yaw']).writerow(
#                 [r(t), m.header.frame_id, r(p.position.x), r(p.position.y), r(yaw_of(p.orientation))])

#         elif topic == '/joint_states':
#             idx = {n: i for i, n in enumerate(m.name)}
#             row = [r(t)]
#             si = idx.get(STEER_JOINT)
#             row.append(r(m.position[si]) if si is not None and si < len(m.position) else '')
#             row.append(r(m.velocity[si]) if si is not None and si < len(m.velocity) else '')
#             for j in WHEEL_JOINTS:
#                 k = idx.get(j)
#                 row.append(r(m.velocity[k]) if k is not None and k < len(m.velocity) else '')
#             w('joint_states', ['t', 'steer_pos', 'steer_vel', 'lr_wheel_vel', 'rr_wheel_vel']).writerow(row)

#         elif topic.startswith('/robot_model/'):
#             w(topic.split('/')[-1], ['t', 'value']).writerow([r(t), r(m.data)])

#         elif topic == '/tf':
#             for tr in m.transforms:
#                 tf_children[(tr.header.frame_id, tr.child_frame_id)] += 1
#                 if tr.child_frame_id in ('odom', 'base_footprint'):
#                     tt, q = tr.transform.translation, tr.transform.rotation
#                     w('tf', ['t', 'parent', 'child', 'x', 'y', 'yaw']).writerow(
#                         [r(t), tr.header.frame_id, tr.child_frame_id, r(tt.x), r(tt.y), r(yaw_of(q))])

#         elif topic == '/behavior_tree_log':
#             wr = w('bt_log', ['t', 'node', 'prev', 'current'])
#             for ev in m.event_log:
#                 wr.writerow([r(t), ev.node_name, ev.previous_status, ev.current_status])

#         elif topic == '/rosout':
#             if m.level >= 20:  # INFO ke atas
#                 w('rosout', ['t', 'level', 'node', 'msg']).writerow(
#                     [r(t), m.level, m.name, m.msg.replace('\n', ' ')[:500]])

#     for f in files.values():
#         f.close()

#     with open(os.path.join(out, 'summary.txt'), 'w') as f:
#         f.write(f'bag: {bag}\nwindow: {a.start}..{a.end} s\n\n')
#         f.write('Semua topik di bag:\n')
#         for name, typ in sorted(all_types.items()):
#             f.write(f'  {name}  [{typ}]\n')
#         f.write('\nTopik yang tidak ada di bag: ' + ', '.join(missing) + '\n')
#         f.write('\nJumlah pesan yang diekspor:\n')
#         for k, v in counts.most_common():
#             f.write(f'  {k}: {v}\n')
#         f.write('\nPasangan TF (parent -> child): jumlah\n')
#         for (p, c), v in tf_children.most_common():
#             f.write(f'  {p} -> {c}: {v}\n')

#     zip_path = shutil.make_archive(out, 'zip', out)
#     size = os.path.getsize(zip_path) / 1e6
#     print(f'Selesai: {zip_path} ({size:.1f} MB)')
#     if size > 25:
#         print('Masih besar: pakai --start/--end untuk memotong, atau --plan-every 10.')


# if __name__ == '__main__':
#     sys.exit(main())




#!/usr/bin/env python3
"""
Ekspor data penting dari rosbag2 ke CSV kecil untuk analisa Nav2.

Pakai (di terminal yang sudah `source /opt/ros/<distro>/setup.bash`):
    python3 export_nav_debug.py <folder_bag> [--start 0] [--end 9999] [--plan-every 5]

--start/--end : potong waktu (detik sejak awal bag) supaya hanya bagian yang bermasalah
--plan-every  : ambil 1 dari N titik /plan (jalur bisa ribuan titik)

Hasil: folder <folder_bag>_export/ dan file <folder_bag>_export.zip (kirim zip ini).
"""
import argparse
import csv
import math
import os
import shutil
import sys
from collections import Counter, defaultdict

import yaml
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

WANTED = [
    '/cmd_vel', '/odom', '/plan', '/goal_pose', '/joint_states',
    '/robot_model/steer_cmd_pos', '/robot_model/l_wheel_cmd_vel',
    '/robot_model/r_wheel_cmd_vel', '/tf', '/behavior_tree_log', '/rosout',
    '/cmd_vel_nav', '/cmd_vel_smoothed',
    '/global_costmap/costmap', '/local_costmap/costmap',
    '/local_costmap/published_footprint',
]
PLAN_FULL_HEAD = 80          # titik awal jalur disimpan tanpa decimation
LOCAL_COSTMAP_EVERY = 5.0    # detik


def save_grid(m, path):
    """OccupancyGrid -> PGM (0=bebas putih, 100=lethal hitam, -1=abu)."""
    w, h = m.info.width, m.info.height
    px = bytearray(w * h)
    data = m.data
    for row in range(h):
        src = (h - 1 - row) * w  # flip supaya y+ ke atas
        for col in range(w):
            v = data[src + col]
            px[row * w + col] = 128 if v < 0 else 255 - int(v * 255 / 100)
    with open(path, 'wb') as f:
        f.write(b'P5\n%d %d\n255\n' % (w, h))
        f.write(bytes(px))
STEER_JOINT = 'steering_joint'
WHEEL_JOINTS = ('lr_wheel_joint', 'rr_wheel_joint')


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def stamp_s(st):
    return st.sec + st.nanosec * 1e-9


def open_reader(uri):
    storage_id = ''
    meta = os.path.join(uri, 'metadata.yaml')
    if os.path.exists(meta):
        with open(meta) as f:
            info = yaml.safe_load(f)
        storage_id = info.get('rosbag2_bagfile_information', {}).get('storage_identifier', '')
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=uri, storage_id=storage_id),
                rosbag2_py.ConverterOptions('', ''))
    return reader


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('bag')
    ap.add_argument('--start', type=float, default=0.0)
    ap.add_argument('--end', type=float, default=1e9)
    ap.add_argument('--plan-every', type=int, default=5)
    a = ap.parse_args()

    bag = a.bag.rstrip('/')
    out = bag + '_export'
    os.makedirs(out, exist_ok=True)

    reader = open_reader(bag)
    all_types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    topics = [t for t in WANTED if t in all_types]
    # topik trajektori MPPI (kalau visualize: true) - hanya dihitung, tidak diekspor
    missing = [t for t in WANTED[:12] if t not in all_types]
    reader.set_filter(rosbag2_py.StorageFilter(topics=topics))
    msg_cls = {t: get_message(all_types[t]) for t in topics}

    files, writers = {}, {}

    def w(name, header):
        if name not in writers:
            f = open(os.path.join(out, name + '.csv'), 'w', newline='')
            files[name] = f
            writers[name] = csv.writer(f)
            writers[name].writerow(header)
        return writers[name]

    counts = Counter()
    t0 = None
    plan_id = 0
    tf_children = Counter()
    last_grid, pending_last = {}, {}

    while reader.has_next():
        topic, data, t_ns = reader.read_next()
        if t0 is None:
            t0 = t_ns
        t = (t_ns - t0) * 1e-9
        if t < a.start or t > a.end:
            continue
        counts[topic] += 1
        m = deserialize_message(data, msg_cls[topic])
        r = lambda v: round(v, 5)

        if topic in ('/cmd_vel', '/cmd_vel_nav', '/cmd_vel_smoothed'):
            tw = m.twist if hasattr(m, 'twist') else m  # Twist atau TwistStamped
            w(topic.strip('/'), ['t', 'vx', 'vy', 'wz']).writerow(
                [r(t), r(tw.linear.x), r(tw.linear.y), r(tw.angular.z)])

        elif topic == '/odom':
            p, tw = m.pose.pose, m.twist.twist
            w('odom', ['t', 'stamp', 'x', 'y', 'yaw', 'vx', 'vy', 'wz']).writerow(
                [r(t), r(stamp_s(m.header.stamp)), r(p.position.x), r(p.position.y),
                 r(yaw_of(p.orientation)), r(tw.linear.x), r(tw.linear.y), r(tw.angular.z)])

        elif topic == '/plan':
            wr = w('plan', ['plan_id', 't', 'frame', 'idx', 'x', 'y', 'yaw'])
            n = len(m.poses)
            for i, ps in enumerate(m.poses):
                if i >= PLAN_FULL_HEAD and i % a.plan_every and i != n - 1:
                    continue
                wr.writerow([plan_id, r(t), m.header.frame_id, i, r(ps.pose.position.x),
                             r(ps.pose.position.y), r(yaw_of(ps.pose.orientation))])
            w('plan_summary', ['plan_id', 't', 'n_poses']).writerow([plan_id, r(t), n])
            plan_id += 1

        elif topic.endswith('/costmap'):
            name = topic.strip('/').split('/')[0]  # global_costmap / local_costmap
            last = last_grid.get(name)
            every = LOCAL_COSTMAP_EVERY if name == 'local_costmap' else 1e9
            if last is None or t - last >= every:
                last_grid[name] = t
                fn = f'{name}_{t:07.2f}.pgm'
                save_grid(m, os.path.join(out, fn))
                o = m.info.origin
                w('costmaps', ['t', 'file', 'frame', 'resolution', 'width', 'height',
                               'origin_x', 'origin_y', 'origin_yaw']).writerow(
                    [r(t), fn, m.header.frame_id, m.info.resolution, m.info.width,
                     m.info.height, r(o.position.x), r(o.position.y), r(yaw_of(o.orientation))])
            pending_last[name] = m  # simpan juga snapshot terakhir

        elif topic == '/local_costmap/published_footprint':
            if counts[topic] % 10 == 1:
                pts = ';'.join(f'{p.x:.3f}:{p.y:.3f}' for p in m.polygon.points)
                w('footprint', ['t', 'frame', 'points']).writerow([r(t), m.header.frame_id, pts])

        elif topic == '/goal_pose':
            p = m.pose
            w('goal_pose', ['t', 'frame', 'x', 'y', 'yaw']).writerow(
                [r(t), m.header.frame_id, r(p.position.x), r(p.position.y), r(yaw_of(p.orientation))])

        elif topic == '/joint_states':
            idx = {n: i for i, n in enumerate(m.name)}
            row = [r(t)]
            si = idx.get(STEER_JOINT)
            row.append(r(m.position[si]) if si is not None and si < len(m.position) else '')
            row.append(r(m.velocity[si]) if si is not None and si < len(m.velocity) else '')
            for j in WHEEL_JOINTS:
                k = idx.get(j)
                row.append(r(m.velocity[k]) if k is not None and k < len(m.velocity) else '')
            w('joint_states', ['t', 'steer_pos', 'steer_vel', 'lr_wheel_vel', 'rr_wheel_vel']).writerow(row)

        elif topic.startswith('/robot_model/'):
            w(topic.split('/')[-1], ['t', 'value']).writerow([r(t), r(m.data)])

        elif topic == '/tf':
            for tr in m.transforms:
                tf_children[(tr.header.frame_id, tr.child_frame_id)] += 1
                if tr.child_frame_id in ('odom', 'base_footprint'):
                    tt, q = tr.transform.translation, tr.transform.rotation
                    w('tf', ['t', 'parent', 'child', 'x', 'y', 'yaw']).writerow(
                        [r(t), tr.header.frame_id, tr.child_frame_id, r(tt.x), r(tt.y), r(yaw_of(q))])

        elif topic == '/behavior_tree_log':
            wr = w('bt_log', ['t', 'node', 'prev', 'current'])
            for ev in m.event_log:
                wr.writerow([r(t), ev.node_name, ev.previous_status, ev.current_status])

        elif topic == '/rosout':
            if m.level >= 20:  # INFO ke atas
                w('rosout', ['t', 'level', 'node', 'msg']).writerow(
                    [r(t), m.level, m.name, m.msg.replace('\n', ' ')[:500]])

    for name, m in pending_last.items():
        save_grid(m, os.path.join(out, f'{name}_last.pgm'))
        o = m.info.origin
        w('costmaps', ['t', 'file', 'frame', 'resolution', 'width', 'height',
                       'origin_x', 'origin_y', 'origin_yaw']).writerow(
            ['last', f'{name}_last.pgm', m.header.frame_id, m.info.resolution, m.info.width,
             m.info.height, round(o.position.x, 5), round(o.position.y, 5),
             round(yaw_of(o.orientation), 5)])

    for f in files.values():
        f.close()

    with open(os.path.join(out, 'summary.txt'), 'w') as f:
        f.write(f'bag: {bag}\nwindow: {a.start}..{a.end} s\n\n')
        f.write('Semua topik di bag:\n')
        for name, typ in sorted(all_types.items()):
            f.write(f'  {name}  [{typ}]\n')
        f.write('\nTopik yang tidak ada di bag: ' + ', '.join(missing) + '\n')
        f.write('\nJumlah pesan yang diekspor:\n')
        for k, v in counts.most_common():
            f.write(f'  {k}: {v}\n')
        f.write('\nPasangan TF (parent -> child): jumlah\n')
        for (p, c), v in tf_children.most_common():
            f.write(f'  {p} -> {c}: {v}\n')

    zip_path = shutil.make_archive(out, 'zip', out)
    size = os.path.getsize(zip_path) / 1e6
    print(f'Selesai: {zip_path} ({size:.1f} MB)')
    if size > 25:
        print('Masih besar: pakai --start/--end untuk memotong, atau --plan-every 10.')


if __name__ == '__main__':
    sys.exit(main())