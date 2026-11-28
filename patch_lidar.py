import shutil

def patch(text, old, new, label):
    if old not in text:
        raise SystemExit("PATCH FAILED: '" + label + "' not found. Nothing was written for this file.")
    return text.replace(old, new, 1)

XML = "model/excavator/excavator_flat.xml"
NODE = "excavator_ros2_node.py"
GUI = "operator_studio.py"
for f in (XML, NODE, GUI):
    shutil.copy(f, f + ".bak")

# ---------------------------------------------------------------- 1. LiDAR puck in the MuJoCo model
with open(XML) as f:
    xml = f.read()

lidar_xml = '''        <body name="roof_lidar" pos="0.45 0.0 2.08">
          <geom name="lidar_base" type="cylinder" size="0.075 0.045" rgba="0.15 0.18 0.22 1" contype="0" conaffinity="0" />
          <geom name="lidar_ring" type="cylinder" pos="0 0 0.015" size="0.078 0.015" rgba="0.10 0.65 0.95 1" contype="0" conaffinity="0" />
          <site name="lidar_site" pos="0 0 0.02" size="0.02" rgba="0.1 0.8 1.0 0.9" />
        </body>'''

if "lidar_site" not in xml:
    xml = patch(xml, '<camera name="cab_cam"', lidar_xml + '\n        <camera name="cab_cam"', "cab_cam in XML")
    with open(XML, "w") as f:
        f.write(xml)
    print("1/3 Mounted roof_lidar puck and lidar_site.")
else:
    print("1/3 XML already patched, skipped.")

# ---------------------------------------------------------------- 2. /lidar/points publisher
with open(NODE) as f:
    node_py = f.read()

if "/lidar/points" not in node_py:
    node_py = patch(node_py, "from sensor_msgs.msg import JointState, Image",
                    "from sensor_msgs.msg import JointState, Image, PointCloud2, PointField", "sensor_msgs import")
    node_py = patch(node_py,
        'self.bucket_site_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_SITE, "bucket_tip")',
        'self.bucket_site_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_SITE, "bucket_tip")\n'
        '        self.lidar_site_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_SITE, "lidar_site")',
        "bucket_site_id line")
    node_py = patch(node_py,
        'self.state_pub = self.create_publisher(String, "/autonomy_state", 10)',
        'self.state_pub = self.create_publisher(String, "/autonomy_state", 10)\n'
        '        self.lidar_pub = self.create_publisher(PointCloud2, "/lidar/points", 2)\n'
        '        az = np.linspace(-np.pi, np.pi, 180, endpoint=False)\n'
        '        el = np.deg2rad(np.array([-28.0, -20.0, -13.0, -7.0, -2.0, 4.0]))\n'
        '        AZ, EL = np.meshgrid(az, el)\n'
        '        self.lidar_dirs_local = np.stack([np.cos(EL)*np.cos(AZ), np.cos(EL)*np.sin(AZ), np.sin(EL)], axis=-1).reshape(-1, 3).astype(np.float64)\n'
        '        self.lidar_nray = self.lidar_dirs_local.shape[0]\n'
        '        self.lidar_geomid = np.zeros(self.lidar_nray, dtype=np.int32)\n'
        '        self.lidar_dist = np.zeros(self.lidar_nray, dtype=np.float64)',
        "state_pub line")
    node_py = patch(node_py, "self.create_timer(0.05, self.publish_cameras)",
        "self.create_timer(0.05, self.publish_cameras)\n        self.create_timer(0.10, self.publish_lidar)",
        "publish_cameras timer")

    lidar_method = '''    def publish_lidar(self):
        if self.lidar_site_id == -1:
            return
        pnt = self.data.site_xpos[self.lidar_site_id].astype(np.float64).copy()
        mat = self.data.site_xmat[self.lidar_site_id].reshape(3, 3).astype(np.float64)
        vec = np.ascontiguousarray(self.lidar_dirs_local @ mat.T)
        mujoco.mj_multiRay(self.model, self.data, pnt, vec.ravel(), None, 1, -1, self.lidar_geomid, self.lidar_dist, None, self.lidar_nray, 16.0)
        valid = (self.lidar_dist > 0.35) & (self.lidar_dist < 15.5)
        if not np.any(valid):
            return
        pts = (pnt[None, :] + vec[valid] * self.lidar_dist[valid, None]).astype(np.float32)
        msg = PointCloud2()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "world"
        msg.height = 1
        msg.width = pts.shape[0]
        msg.fields = [
            PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
        ]
        msg.is_bigendian = False
        msg.point_step = 12
        msg.row_step = 12 * pts.shape[0]
        msg.is_dense = True
        msg.data = pts.tobytes()
        self.lidar_pub.publish(msg)

    def publish_telemetry(self):'''
    node_py = patch(node_py, "    def publish_telemetry(self):", lidar_method, "publish_telemetry def")
    with open(NODE, "w") as f:
        f.write(node_py)
    print("2/3 Added 10 Hz /lidar/points publisher.")
else:
    print("2/3 Node already patched, skipped.")

# ---------------------------------------------------------------- 3. 2x2 GUI with LiDAR map
with open(GUI) as f:
    g = f.read()

if "/lidar/points" not in g:
    g = patch(g, "from PIL import Image as PILImage, ImageTk",
              "from collections import deque\nfrom PIL import Image as PILImage, ImageTk, ImageDraw", "PIL import")
    g = patch(g, "from sensor_msgs.msg import Image, JointState",
              "from sensor_msgs.msg import Image, JointState, PointCloud2", "sensor_msgs import")
    g = patch(g, '"/camera/site/image_raw",\n]',
              '"/camera/site/image_raw", "/lidar/points",\n]', "TOPICS list")
    g = patch(g, 'self.frames = {"cab": None, "boom": None, "site": None}',
        'self.frames = {"cab": None, "boom": None, "site": None}\n'
        '        self.global_map = {}\n'
        '        self.latest_lidar_pts = np.zeros((0, 3), dtype=np.float32)\n'
        '        self.bucket_trail = deque(maxlen=90)\n'
        '        self.exc_pose = [0.0, 0.0, 0.0]', "frames line")
    g = patch(g, 'self.create_subscription(Image, "/camera/site/image_raw", lambda m: self.on_img("site", m), 2)',
        'self.create_subscription(Image, "/camera/site/image_raw", lambda m: self.on_img("site", m), 2)\n'
        '        self.create_subscription(PointCloud2, "/lidar/points", self.on_lidar, 2)', "site subscription")

    lidar_cb = '''    def on_lidar(self, msg):
        if msg.width == 0:
            return
        pts = np.frombuffer(msg.data, dtype=np.float32).reshape((-1, 3))
        self.latest_lidar_pts = pts
        gx = np.floor(pts[:, 0] / 0.20).astype(np.int32)
        gy = np.floor(pts[:, 1] / 0.20).astype(np.int32)
        for ix, iy, z in zip(gx.tolist(), gy.tolist(), pts[:, 2].tolist()):
            if -45 <= ix <= 55 and -45 <= iy <= 45:
                key = (ix, iy)
                prev = self.global_map.get(key)
                if prev is None or z > prev:
                    self.global_map[key] = z

    def on_img(self, key, msg):'''
    g = patch(g, "    def on_img(self, key, msg):", lidar_cb, "on_img def")

    g = patch(g, "    def on_joints(self, msg):",
        '    def on_joints(self, msg):\n'
        '        d = dict(zip(msg.name, msg.position))\n'
        '        self.exc_pose = [d.get("drive_x", 0.0), d.get("drive_y", 0.0), d.get("drive_yaw", 0.0) + d.get("chassis", 0.0)]',
        "on_joints def")
    g = patch(g, "    def on_bucket(self, msg):",
        "    def on_bucket(self, msg):\n"
        "        self.bucket_trail.append((msg.pose.position.x, msg.pose.position.y, msg.pose.position.z))",
        "on_bucket def")
    g = patch(g, "        self.idle_sec, self.in_frame_count, self.total_frame_checks, self.hopper_delivered = 0.0, 0, 0, False",
        "        self.idle_sec, self.in_frame_count, self.total_frame_checks, self.hopper_delivered = 0.0, 0, 0, False\n"
        "        self.global_map.clear()\n"
        "        self.bucket_trail.clear()",
        "start_recording reset line")

    old_grid = '''        cam_frame = tk.Frame(self.root, bg="#F4F6F9")
        cam_frame.pack(padx=6, pady=4)
        self.cam_labels = {}
        for idx, (k, t) in enumerate([("cab", "CAB CAM"), ("boom", "BOOM CAM"), ("site", "SITE CAM")]):
            box = tk.LabelFrame(cam_frame, text=t, bg="#FFFFFF", fg="#1F2937", font=("Sans", 9, "bold"))
            box.grid(row=0, column=idx, padx=4)
            lbl = tk.Label(box, text="waiting for camera...", bg="#E5E7EB", width=55, height=20)
            lbl.pack(padx=2, pady=2)
            self.cam_labels[k] = lbl'''
    new_grid = '''        cam_frame = tk.Frame(self.root, bg="#F4F6F9")
        cam_frame.pack(padx=6, pady=3)
        self.cam_labels = {}
        panels = [
            ("cab",   "1. CAB CAM (OPERATOR VIEW)", 0, 0),
            ("boom",  "2. BOOM CAM (BUCKET CLOSE-UP)", 0, 1),
            ("site",  "3. SITE CAM (WORKSITE OVERVIEW)", 1, 0),
            ("lidar", "4. GLOBAL LIDAR MAP & TRAJECTORY PLANNER", 1, 1),
        ]
        for k, t, r, c in panels:
            box = tk.LabelFrame(cam_frame, text=t, bg="#FFFFFF", fg="#1F2937", font=("Sans", 9, "bold"))
            box.grid(row=r, column=c, padx=4, pady=3)
            lbl = tk.Label(box, text="waiting for sensor...", bg="#E5E7EB", width=58, height=15)
            lbl.pack(padx=2, pady=2)
            self.cam_labels[k] = lbl'''
    g = patch(g, old_grid, new_grid, "camera grid block")

    g = patch(g,
        '''im = ImageTk.PhotoImage(PILImage.fromarray(arr).resize((440, 330), PILImage.Resampling.BILINEAR))
                self.photo_refs[k] = im
                self.cam_labels[k].config(image=im, text="", width=440, height=330)''',
        '''im = ImageTk.PhotoImage(PILImage.fromarray(arr).resize((430, 255), PILImage.Resampling.BILINEAR))
                self.photo_refs[k] = im
                self.cam_labels[k].config(image=im, text="", width=430, height=255)''',
        "refresh image block")
    g = patch(g, "        fr = (self.node.in_frame_count / max(1, self.node.total_frame_checks)) * 100.0",
        '''        lidar_im = ImageTk.PhotoImage(self.render_lidar_map(430, 255))
        self.photo_refs["lidar"] = lidar_im
        self.cam_labels["lidar"].config(image=lidar_im, text="", width=430, height=255)
        fr = (self.node.in_frame_count / max(1, self.node.total_frame_checks)) * 100.0''',
        "refresh fr line")

    render_fn = '''    def render_lidar_map(self, W, H):
        img = PILImage.new("RGB", (W, H), (248, 250, 252))
        draw = ImageDraw.Draw(img)
        scale = 22.0
        ox, oy = 125, int(H * 0.58)

        def w2p(wx, wy):
            return int(ox + wx * scale), int(oy - wy * scale)

        for gx in range(-4, 11):
            px, _ = w2p(gx, 0)
            draw.line([(px, 0), (px, H)], fill=(226, 232, 240), width=1)
        for gy in range(-6, 8):
            _, py = w2p(0, gy)
            draw.line([(0, py), (W, py)], fill=(226, 232, 240), width=1)

        obs_in_swing = 0
        ex, ey, eyaw = self.exc_pose
        for (ix, iy), z in self.global_map.copy().items():
            wx, wy = (ix + 0.5) * 0.20, (iy + 0.5) * 0.20
            px, py = w2p(wx, wy)
            if not (0 <= px < W and 0 <= py < H):
                continue
            dist_exc = math.hypot(wx - ex, wy - ey)
            if z < 0.04:
                col = (203, 213, 225)
            elif z < 0.35:
                col = (217, 119, 6)
            else:
                col = (220, 38, 38) if dist_exc < 4.8 else (37, 99, 235)
                if 1.4 < dist_exc < 4.8 and wy < 2.4:
                    obs_in_swing += 1
            draw.rectangle([px - 2, py - 2, px + 2, py + 2], fill=col)

        pts = self.latest_lidar_pts
        if pts.shape[0] > 0:
            for wx, wy, wz in pts[::3]:
                px, py = w2p(float(wx), float(wy))
                if 0 <= px < W and 0 <= py < H:
                    draw.point((px, py), fill=(16, 185, 129))

        epx, epy = w2p(ex, ey)
        r_px = int(4.6 * scale)
        swing_col = (220, 38, 38) if obs_in_swing > 0 else (22, 163, 74)
        draw.ellipse([epx - r_px, epy - r_px, epx + r_px, epy + r_px], outline=swing_col, width=2)

        if len(self.bucket_trail) > 0:
            bx, by, _ = self.bucket_trail[-1]
            hopper_x, hopper_y = 0.4, 3.7
            arc_pts = []
            for t in np.linspace(0.0, 1.0, 14):
                ax = (1 - t) * bx + t * hopper_x + 0.8 * math.sin(math.pi * t)
                ay = (1 - t) * by + t * hopper_y
                arc_pts.append(w2p(ax, ay))
            draw.line(arc_pts, fill=(14, 165, 233), width=2)

        if len(self.bucket_trail) >= 2:
            trail_pts = [w2p(tx, ty) for tx, ty, _ in self.bucket_trail]
            draw.line(trail_pts, fill=(124, 58, 237), width=2)
            draw.ellipse([trail_pts[-1][0] - 4, trail_pts[-1][1] - 4, trail_pts[-1][0] + 4, trail_pts[-1][1] + 4], fill=(124, 58, 237))

        draw.rectangle([epx - 10, epy - 8, epx + 10, epy + 8], fill=(245, 158, 11), outline=(17, 24, 39), width=2)
        head_x = int(epx + 22 * math.cos(eyaw))
        head_y = int(epy - 22 * math.sin(eyaw))
        draw.line([(epx, epy), (head_x, head_y)], fill=(17, 24, 39), width=2)

        alert = "OBSTACLE ALERT" if obs_in_swing > 0 else "CLEAR"
        status_txt = f"MAP CELLS: {len(self.global_map)} | SWING PATH: {alert}"
        draw.rectangle([6, 6, W - 6, 24], fill=(255, 255, 255))
        draw.text((10, 9), status_txt, fill=swing_col)
        draw.text((10, H - 18), "Amber: Dig Pile | Blue/Red: Walls/Obstacles | Purple: Bucket Trail | Cyan: Planned Arc", fill=(71, 85, 105))
        return img

    def refresh(self):'''
    g = patch(g, "    def refresh(self):", render_fn, "refresh def")
    with open(GUI, "w") as f:
        f.write(g)
    print("3/3 Upgraded operator_studio.py to the 2x2 grid with LiDAR map.")
else:
    print("3/3 GUI already patched, skipped.")
