#!/usr/bin/env python3
"""从 TUM VI 的 ROS1 bag 提取 cam0 帧 + 真值，转成与 mav0 布局一致的目录。

为什么需要它
------------
官方 CDN（cdn2/cdn3.vision.in.tum.de）在本机不可达，改用 HuggingFace 镜像
`gladiator7737/tum-vi` 的 .bag。bag 里是原始 16bit 灰度图 + 120Hz mocap 真值，
提取后与本地已有的 `dataset-room1_512_16/mav0/` 同构，下游脚本无需改动。

用法
----
  python extract_bag.py --bag room2.bag --gt room2.txt --out dataset-room2_512_16
"""
import argparse
import os

import numpy as np


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--bag", required=True)
    ap.add_argument("--gt", default=None, help="<seq>.txt: ts tx ty tz qx qy qz qw")
    ap.add_argument("--out", required=True)
    ap.add_argument("--max-frames", type=int, default=0, help="0 = 全部")
    args = ap.parse_args()

    from rosbags.rosbag1 import Reader
    from rosbags.typesys import Stores, get_typestore

    ts = get_typestore(Stores.ROS1_NOETIC)

    with Reader(args.bag) as reader:
        conns = [c for c in reader.connections if c.msgcount > 0]
        print(f"[bag] {len(conns)} topics:")
        for c in conns[:12]:
            print(f"   {c.topic:40s} {c.msgtype:45s} n={c.msgcount}")

        # 找图像 topic（cam0 通常叫 /cam0/image_raw 或 /camera/image_raw）
        img_conns = [c for c in conns
                     if "Image" in c.msgtype and ("cam0" in c.topic or "image" in c.topic.lower())]
        imu_conns = [c for c in conns if "Imu" in c.msgtype]
        if not img_conns:
            print("[err] 找不到图像 topic")
            return
        # 优先 cam0
        cam0 = [c for c in img_conns if "cam0" in c.topic]
        img_conn = (cam0 or img_conns)[0]
        print(f"[bag] 使用图像 topic: {img_conn.topic}  ({img_conn.msgcount} 帧)")

        d = os.path.join(args.out, "mav0")
        camdir = os.path.join(d, "cam0", "data")
        os.makedirs(camdir, exist_ok=True)
        imudir = os.path.join(d, "imu0")
        os.makedirs(imudir, exist_ok=True)

        n = 0
        img_rows = []
        for conn, tns, raw in reader.messages(connections=[img_conn]):
            if args.max_frames and n >= args.max_frames:
                break
            msg = ts.deserialize_ros1(raw, conn.msgtype)
            h, w = msg.height, msg.width
            enc = msg.encoding
            buf = np.frombuffer(msg.data, dtype=np.uint8)
            if enc in ("16UC1", "mono16"):
                arr = buf.view(np.uint16).reshape(h, w)
            elif enc in ("mono8", "8UC1"):
                arr = buf.reshape(h, w)
            else:
                print(f"[warn] 未知编码 {enc}，按 8bit 处理")
                arr = buf.reshape(h, w)
            name = f"{int(msg.header.stamp.sec) * 10**9 + int(msg.header.stamp.nanosec)}.png"
            # 用 cv2 写 PNG 保留 16bit
            import cv2
            cv2.imwrite(os.path.join(camdir, name), arr)
            img_rows.append((int(msg.header.stamp.sec) * 10**9 + int(msg.header.stamp.nanosec),
                             msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9))
            n += 1
            if n % 200 == 0:
                print(f"   {n} frames...", end="\r", flush=True)

        print(f"\n[out] {n} frames -> {camdir}")

        # IMU
        imu_rows = []
        for conn in imu_conns:
            for c2, t2, raw in reader.messages(connections=[conn]):
                m = ts.deserialize_ros1(raw, c2.msgtype)
                tns = int(m.header.stamp.sec) * 10**9 + int(m.header.stamp.nanosec)
                imu_rows.append((tns, m.linear_acceleration.x, m.linear_acceleration.y,
                                 m.linear_acceleration.z, m.angular_velocity.x,
                                 m.angular_velocity.y, m.angular_velocity.z))
        if imu_rows:
            imu_rows.sort()
            with open(os.path.join(imudir, "data.csv"), "w") as f:
                f.write("#timestamp [ns],w_RS_S_x [rad s^-1],w_RS_S_y [rad s^-1],w_RS_S_z [rad s^-1],"
                        "a_RS_S_x [m s^-2],a_RS_S_y [m s^-2],a_RS_S_z [m s^-2]\n")
                for r in imu_rows:
                    f.write(f"{r[0]},{r[1]:.9f},{r[2]:.9f},{r[3]:.9f},"
                            f"{r[4]:.9f},{r[5]:.9f},{r[6]:.9f}\n")
            print(f"[out] {len(imu_rows)} imu samples")

    # 真值：镜像给的 .txt 是 ts(s) tx ty tz qx qy qz qw，转成 mocap0 的 mav0 格式
    if args.gt and os.path.exists(args.gt):
        rows = []
        with open(args.gt) as f:
            for ln in f:
                p = ln.split()
                if len(p) < 8:
                    continue
                try:
                    rows.append([float(x) for x in p[:8]])
                except ValueError:
                    continue
        rows.sort(key=lambda r: r[0])
        mdir = os.path.join(args.out, "mav0", "mocap0")
        os.makedirs(mdir, exist_ok=True)
        with open(os.path.join(mdir, "data.csv"), "w") as f:
            f.write("#timestamp [ns], p_RS_R_x [m], p_RS_R_y [m], p_RS_R_z [m], "
                    "q_RS_w [], q_RS_x [], q_RS_y [], q_RS_z []\n")
            for r in rows:
                ts_ns = int(round(r[0] * 1e9))
                f.write(f"{ts_ns},{r[1]:.10f},{r[2]:.10f},{r[3]:.10f},"
                        f"{r[7]:.10f},{r[4]:.10f},{r[5]:.10f},{r[6]:.10f}\n")
        print(f"[out] {len(rows)} gt poses -> {mdir}")

    # 标定：TUM VI 所有序列共用同一套 cam0 内参/外参（官方发布时统一标定）
    src_cfg = "/home/aaa/schoolwork/data/tumvi/dataset-room1_512_16"
    for sub in ("dso",):
        p = os.path.join(src_cfg, sub)
        if os.path.isdir(p):
            import shutil
            dst = os.path.join(args.out, sub)
            if not os.path.exists(dst):
                shutil.copytree(p, dst)
                print(f"[out] 复制标定 {sub}/（TUM VI 各序列共用同一标定）")
    print("[done]")


if __name__ == "__main__":
    main()
