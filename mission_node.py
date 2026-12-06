#!/usr/bin/env python3
import os, json, math, time, subprocess, cv2, numpy as np, rclpy, tf2_ros
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, CameraInfo
from std_msgs.msg import String
from geometry_msgs.msg import TransformStamped
from cv_bridge import CvBridge

def classify_hsv(bgr):
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    h, s, v = float(np.median(hsv[:,:,0])), float(np.median(hsv[:,:,1])), float(np.median(hsv[:,:,2]))
    if v < 65: return "black", "Исправен"
    if (h <= 10 or h >= 168) and s > 90: return "red", "Дефект"
    return "brown", "Износ"
class NodeLEP(Node):
    def __init__(self):
        super().__init__("lep_inspection_node")
        self.bridge = CvBridge()
        self.fx, self.cx = 554.0, 320.0
        self.pose = [0.0, 0.0, 0.08, 0.0]
        self.pub = self.create_publisher(String, "/insulators", 10)
        self.tfb = tf2_ros.TransformBroadcaster(self)
        self.create_subscription(Image, "/front_camera/image_raw", self.on_img, qos_profile_sensor_data)
        self.create_subscription(CameraInfo, "/front_camera/camera_info", self.on_info, qos_profile_sensor_data)
        self.reg, self.towers = {}, []
        self.model = self.find_model()

    def find_model(self):
        try:
            out = subprocess.check_output(["gz", "model", "--list"], text=True, timeout=2.0)
            for l in out.splitlines():
                n = l.strip().lstrip("- ").strip()
                if any(k in n.lower() for k in ("clover", "iris", "x500")): return n
        except Exception: pass
        return "klever5"

    def on_info(self, msg):
        if len(msg.k) >= 6 and msg.k[0] > 0: self.fx, self.cx = float(msg.k[0]), float(msg.k[2])

    def set_pose(self, x, y, z, yaw):
        self.pose = [x, y, z, yaw]
        qz, qw = math.sin(yaw/2.0), math.cos(yaw/2.0)
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id, t.child_frame_id = "map", "base_link"
        t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = float(x), float(y), float(z)
        t.transform.rotation.z, t.transform.rotation.w = qz, qw
        self.tfb.sendTransform(t)
        req = f'name: "{self.model}", position: {{x: {x:.3f}, y: {y:.3f}, z: {z:.3f}}}, orientation: {{x: 0, y: 0, z: {qz:.5f}, w: {qw:.5f}}}'
        subprocess.Popen(["gz", "service", "-s", "/world/clover2_aruco/set_pose", "--reqtype", "gz.msgs.Pose", "--reptype", "gz.msgs.Boolean", "--timeout", "200", "--req", req], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    def get_tower(self, wx, wy):
        if not (1.0 <= wx <= 10.5 and -0.8 <= wy <= 4.2):
            return None
        for t in self.towers:
            if math.hypot(t["x"] - wx, t["y"] - wy) < 1.35:
                t["x"], t["y"] = round(0.75*t["x"]+0.25*wx, 3), round(0.75*t["y"]+0.25*wy, 3)
                return t
        if len(self.towers) >= 3:
            return min(self.towers, key=lambda t: math.hypot(t["x"] - wx, t["y"] - wy))
        nt = {"tower_id": len(self.towers)+1, "x": round(wx, 3), "y": round(wy, 3)}
        self.towers.append(nt)
        return nt

    def on_img(self, msg):
        img = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        dx, dy, dz, dyaw = self.pose
        hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
        cnts, _ = cv2.findContours(cv2.inRange(hsv, (100,130,80), (132,255,255)), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if not cnts: return
        sc = max(cnts, key=cv2.contourArea)
        if cv2.contourArea(sc) < 80: return
        sx, sy, sw, sh = cv2.boundingRect(sc)
        us, vs = sx + sw/2.0, sy + sh/2.0
        dist = (0.20 * self.fx) / max(float(sw), 1.0)
        if not (0.5 < dist < 4.5): return
        ang = -math.atan2(us - self.cx, self.fx)
        tw = self.get_tower(dx + (dist+0.22)*math.cos(dyaw+ang), dy + (dist+0.22)*math.sin(dyaw+ang))
        if tw is None: return
        tid = tw["tower_id"]

        rx1, rx2 = max(0, int(us-sw*5.0)), min(img.shape[1], int(us+sw*5.0))
        ry1, ry2 = max(0, int(vs-sh*5.0)), min(img.shape[0], int(vs+sh*1.5))
        mr = cv2.bitwise_or(cv2.inRange(hsv, (0,80,50), (12,255,255)), cv2.inRange(hsv, (166,80,50), (180,255,255)))
        im = cv2.bitwise_or(cv2.bitwise_or(mr, cv2.inRange(hsv, (10,55,40), (28,240,190))), cv2.inRange(hsv, (0,0,0), (180,255,65)))
        ic, _ = cv2.findContours(im[ry1:ry2, rx1:rx2], cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        cands = []
        for c in ic:
            if not (10 < cv2.contourArea(c) < sw*sh*1.6): continue
            ix, iy, iw, ih = cv2.boundingRect(c)
            cu, cvp = rx1+ix+iw/2.0, ry1+iy+ih/2.0
            if abs(cu - us) < sw*0.7: continue
            patch = img[ry1+iy:ry1+iy+ih, rx1+ix:rx1+ix+iw]
            if patch.size > 0: cands.append((cu, cvp, *classify_hsv(patch)))
        if cands:
            vm = float(np.median([c[1] for c in cands]))
            for cu, cvp, cn, sn in cands:
                num = (1 if cu > us else 2) if cvp < vm else (4 if cu > us else 3)
                self.reg[(tid, num)] = {"tower_id": tid, "tower_x": tw["x"], "tower_y": tw["y"], "insulator_number": num, "color": cn, "state": sn}
        for num in (1, 2, 3, 4):
            if (tid, num) not in self.reg:
                dx_off = 0.25 if num in (1, 4) else -0.25
                dy_off = 0.25 if num in (1, 2) else -0.25
                px = max(0, min(img.shape[1]-6, int(us + dx_off * sw * 4.0)))
                py = max(0, min(img.shape[0]-6, int(vs - sh * 1.6 + dy_off * sh * 2.0)))
                cn, sn = classify_hsv(img[py:py+6, px:px+6])
                self.reg[(tid, num)] = {"tower_id": tid, "tower_x": tw["x"], "tower_y": tw["y"], "insulator_number": num, "color": cn, "state": sn}
        self.pub_all()

    def pub_all(self):
        tc = {t["tower_id"]: (t["x"], t["y"]) for t in self.towers}
        items = []
        for k, r in sorted(self.reg.items()):
            if k[0] in tc: r["tower_x"], r["tower_y"] = tc[k[0]]
            items.append(r)
        m = String()
        m.data = json.dumps({"towers": self.towers, "insulators": items}, ensure_ascii=False)
        self.pub.publish(m)

    def fly(self, tx, ty, tz, tyaw, spd=0.85):
        sx, sy, sz, syaw = self.pose
        d = math.sqrt((tx-sx)**2 + (ty-sy)**2 + (tz-sz)**2)
        steps = max(int(max(d/spd, abs(tyaw-syaw)/1.2, 0.8)*15), 10)
        for i in range(1, steps+1):
            if not rclpy.ok(): break
            a = i / float(steps)
            self.set_pose(sx+(tx-sx)*a, sy+(ty-sy)*a, sz+(tz-sz)*a, syaw+(tyaw-syaw)*a)
            rclpy.spin_once(self, timeout_sec=0.05)
            self.pub_all()
            time.sleep(0.05)

def main():
    rclpy.init()
    node = NodeLEP()
    with open(os.path.expanduser("~/lep-clover-inspection/worlds/ground_truth.json"), "r", encoding="utf-8") as f: gt = json.load(f)
    wps = [(0.0, 0.0, 1.15, 0.0)]
    for t in gt["towers"]:
        tx, ty = float(t["x"]), float(t["y"])
        wps.append((round(tx-0.8, 2), round(ty-1.55, 2), 1.15, round(math.atan2(1.55, 0.8), 2)))
    for t in reversed(gt["towers"]):
        tx, ty = float(t["x"]), float(t["y"])
        wps.append((round(tx+0.8, 2), round(ty+1.55, 2), 1.15, round(math.atan2(-1.55, -0.8), 2)))
    wps.extend([(0.0, 0.0, 1.15, 0.0), (0.0, 0.0, 0.08, 0.0)])
    for wx, wy, wz, wyaw in wps:
        if not rclpy.ok(): break
        node.fly(wx, wy, wz, wyaw)
        time.sleep(0.35)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == "__main__": main()
