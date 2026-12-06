#!/usr/bin/env python3
import json
import math
import os
import random

PROJECT_DIR = os.path.expanduser("~/lep-clover-inspection")
TILES_DIR = os.path.join(PROJECT_DIR, "models/aruco_tiles")
WORLD_OUT = os.path.join(PROJECT_DIR, "worlds/lep_world.sdf")
GT_OUT = os.path.join(PROJECT_DIR, "worlds/ground_truth.json")
MAP_YAML = os.path.join(PROJECT_DIR, "worlds/aruco_map.yaml")

INSULATOR_TYPES = [
    {"color": "black", "state": "Исправен", "rgba": "0.05 0.05 0.06 1"},
    {"color": "brown", "state": "Износ",    "rgba": "0.42 0.20 0.06 1"},
    {"color": "red",   "state": "Дефект",   "rgba": "0.85 0.08 0.08 1"},
]

INSULATOR_OFFSETS = {
    1: (0.0, -0.60, 1.20),
    2: (0.0,  0.60, 1.20),
    3: (0.0,  0.60, 0.90),
    4: (0.0, -0.60, 0.90),
}
INSULATOR_LEN = 0.15
INSULATOR_RAD = 0.05

def strut_box_xml(name, p1, p2, thickness=0.016, rgba="0.45 0.46 0.49 1"):
    dx, dy, dz = p2[0] - p1[0], p2[1] - p1[1], p2[2] - p1[2]
    length = math.sqrt(dx * dx + dy * dy + dz * dz)
    mx, my, mz = (p1[0] + p2[0]) / 2.0, (p1[1] + p2[1]) / 2.0, (p1[2] + p2[2]) / 2.0
    yaw = math.atan2(dy, dx)
    pitch = -math.atan2(dz, math.sqrt(dx * dx + dy * dy))
    return (
        f'<visual name="{name}_v"><pose>{mx:.4f} {my:.4f} {mz:.4f} 0 {pitch:.5f} {yaw:.5f}</pose>'
        f'<geometry><box><size>{length:.4f} {thickness:.4f} {thickness:.4f}</size></box></geometry>'
        f'<material><ambient>{rgba}</ambient><diffuse>{rgba}</diffuse></material></visual>'
        f'<collision name="{name}_c"><pose>{mx:.4f} {my:.4f} {mz:.4f} 0 {pitch:.5f} {yaw:.5f}</pose>'
        f'<geometry><box><size>{length:.4f} {thickness:.4f} {thickness:.4f}</size></box></geometry></collision>'
    )

def build_tower_xml(name, tx, ty, tyaw):
    parts = []
    idx = 0
    hw = lambda z: 0.30 - 0.20 * (z / 1.50)

    for sx in (-1, 1):
        for sy in (-1, 1):
            parts.append(
                f'<visual name="fp_{sx}_{sy}"><pose>{sx*0.30:.3f} {sy*0.30:.3f} 0.005 0 0 0</pose>'
                f'<geometry><box><size>0.08 0.08 0.01</size></box></geometry>'
                f'<material><ambient>0.35 0.36 0.38 1</ambient><diffuse>0.35 0.36 0.38 1</diffuse></material></visual>'
            )
            idx += 1
            parts.append(strut_box_xml(f"leg_{idx}", (sx * 0.30, sy * 0.30, 0.01), (sx * 0.10, sy * 0.10, 1.50), 0.020))

    z_lvls = [0.02, 0.38, 0.75, 1.12, 1.50]
    for i in range(len(z_lvls) - 1):
        z1, z2 = z_lvls[i], z_lvls[i + 1]
        w1, w2 = hw(z1), hw(z2)
        c1 = [(-w1, -w1, z1), (w1, -w1, z1), (w1, w1, z1), (-w1, w1, z1)]
        c2 = [(-w2, -w2, z2), (w2, -w2, z2), (w2, w2, z2), (-w2, w2, z2)]
        for s in range(4):
            n = (s + 1) % 4
            idx += 3
            parts.append(strut_box_xml(f"h_{idx}", c2[s], c2[n], 0.014))
            parts.append(strut_box_xml(f"da_{idx}", c1[s], c2[n], 0.012))
            parts.append(strut_box_xml(f"db_{idx}", c1[n], c2[s], 0.012))

    for zt in (0.90, 1.20):
        wt, wtl = hw(zt), hw(zt - 0.16)
        idx += 1
        parts.append(strut_box_xml(f"tr_{idx}", (0.0, -0.60, zt), (0.0, 0.60, zt), 0.020))
        for sy in (-1, 1):
            parts.append(
                f'<visual name="gs_{zt}_{sy}"><pose>0.0 {sy*wt:.4f} {zt:.4f} 0 0 0</pose>'
                f'<geometry><box><size>{wt*2.1:.4f} 0.03 0.05</size></box></geometry>'
                f'<material><ambient>0.38 0.39 0.42 1</ambient><diffuse>0.38 0.39 0.42 1</diffuse></material></visual>'
            )
            idx += 1
            parts.append(strut_box_xml(f"br_{idx}", (0.0, sy * wtl, zt - 0.16), (0.0, sy * 0.48, zt), 0.014))

    xs = hw(0.60)
    tp = -math.atan2(0.20, 1.50)
    parts.append(
        f'<visual name="sign_b"><pose>{xs+0.004:.4f} 0 0.60 0 {tp:.5f} 0</pose>'
        f'<geometry><box><size>0.008 0.20 0.20</size></box></geometry>'
        f'<material><ambient>0.42 0.43 0.45 1</ambient><diffuse>0.42 0.43 0.45 1</diffuse></material></visual>'
    )
    parts.append(
        f'<visual name="sign_f"><pose>{xs+0.009:.4f} 0 0.60 0 {tp:.5f} 0</pose>'
        f'<geometry><box><size>0.002 0.196 0.196</size></box></geometry>'
        f'<material><ambient>0.04 0.22 0.92 1</ambient><diffuse>0.05 0.28 0.98 1</diffuse></material></visual>'
    )
    return f'<model name="{name}"><static>true</static><pose>{tx:.4f} {ty:.4f} 0 0 0 {tyaw:.5f}</pose><link name="link">{"".join(parts)}</link></model>'

def generate():
    ang = random.uniform(-0.35, 0.45)
    d12, d23 = random.uniform(2.6, 4.2), random.uniform(2.6, 4.2)
    x1, y1 = 1.6, 1.2
    x2, y2 = x1 + d12 * math.cos(ang), y1 + d12 * math.sin(ang)
    x3, y3 = x2 + d23 * math.cos(ang), y2 + d23 * math.sin(ang)
    flip = random.choice([0.0, math.pi])
    towers = [(1, x1, y1, ang + flip), (2, x2, y2, ang + flip), (3, x3, y3, ang + flip)]

    types = list(INSULATOR_TYPES)
    while len(types) < 12:
        types.append(random.choice(INSULATOR_TYPES))
    random.shuffle(types)

    models, gt, bp, ci = [], {"towers": [], "wires": []}, {}, 0

    if os.path.exists(MAP_YAML):
        cid, cx, cy, cyaw = None, 0.0, 0.0, 1.5708
        with open(MAP_YAML, "r", encoding="utf-8") as mf:
            for raw in mf:
                s = raw.strip()
                if s.startswith("- id:"):
                    if cid is not None:
                        tp = os.path.join(TILES_DIR, f"aruco_{cid}.png")
                        models.append(
                            f'<model name="aruco_{cid}"><static>true</static><pose>{cx:.3f} {cy:.3f} 0.001 0 0 {cyaw:.6f}</pose>'
                            f'<link name="link"><visual name="v"><geometry><box><size>0.44 0.44 0.001</size></box></geometry>'
                            f'<material><ambient>1 1 1 1</ambient><diffuse>1 1 1 1</diffuse>'
                            f'<pbr><metal><albedo_map>file://{tp}</albedo_map><roughness>0.9</roughness></metal></pbr></material></visual></link></model>'
                        )
                    cid = int(s.split(":")[1].strip())
                elif s.startswith("x:"):
                    cx = float(s.split(":")[1].strip())
                elif s.startswith("y:"):
                    cy = float(s.split(":")[1].strip())
                elif s.startswith("yaw:"):
                    cyaw = float(s.split(":")[1].strip())
        if cid is not None:
            tp = os.path.join(TILES_DIR, f"aruco_{cid}.png")
            models.append(
                f'<model name="aruco_{cid}"><static>true</static><pose>{cx:.3f} {cy:.3f} 0.001 0 0 {cyaw:.6f}</pose>'
                f'<link name="link"><visual name="v"><geometry><box><size>0.44 0.44 0.001</size></box></geometry>'
                f'<material><ambient>1 1 1 1</ambient><diffuse>1 1 1 1</diffuse>'
                f'<pbr><metal><albedo_map>file://{tp}</albedo_map><roughness>0.9</roughness></metal></pbr></material></visual></link></model>'
            )

    for tid, tx, ty, tyaw in towers:
        models.append(build_tower_xml(f"lep_tower_{tid}", tx, ty, tyaw))
        tr = {"tower_id": tid, "x": round(tx, 4), "y": round(ty, 4), "front_yaw": round(tyaw, 4), "insulators": []}
        for num in (1, 2, 3, 4):
            lx, ly, lzt = INSULATOR_OFFSETS[num]
            wx = tx + lx * math.cos(tyaw) - ly * math.sin(tyaw)
            wy = ty + lx * math.sin(tyaw) + ly * math.cos(tyaw)
            ii = types[ci]
            ci += 1
            models.append(
                f'<model name="ins_{tid}_{num}"><static>true</static><pose>{wx:.4f} {wy:.4f} {lzt - INSULATOR_LEN/2:.4f} 0 0 0</pose>'
                f'<link name="link"><visual name="v"><geometry><cylinder><radius>{INSULATOR_RAD}</radius><length>{INSULATOR_LEN}</length></cylinder></geometry>'
                f'<material><ambient>{ii["rgba"]}</ambient><diffuse>{ii["rgba"]}</diffuse></material></visual></link></model>'
            )
            bp[(tid, num)] = (wx, wy, lzt - INSULATOR_LEN)
            tr["insulators"].append({"number": num, "color": ii["color"], "state": ii["state"], "x": round(wx, 4), "y": round(wy, 4)})
        gt["towers"].append(tr)

    for si, (ta, tb) in enumerate([(1, 2), (2, 3)], 1):
        for num in (1, 2, 3, 4):
            p1, p2 = bp[(ta, num)], bp[(tb, num)]
            dx, dy, dz = p2[0] - p1[0], p2[1] - p1[1], p2[2] - p1[2]
            ln = math.sqrt(dx * dx + dy * dy + dz * dz)
            mx, my, mz = (p1[0] + p2[0]) / 2.0, (p1[1] + p2[1]) / 2.0, (p1[2] + p2[2]) / 2.0
            yw, pt = math.atan2(dy, dx), -math.atan2(dz, math.sqrt(dx * dx + dy * dy))
            models.append(
                f'<model name="wire_{si}_{num}"><static>true</static><pose>{mx:.4f} {my:.4f} {mz:.4f} 0 {pt:.5f} {yw:.5f}</pose>'
                f'<link name="link"><visual name="v"><geometry><box><size>{ln:.4f} 0.008 0.008</size></box></geometry>'
                f'<material><ambient>0.12 0.12 0.14 1</ambient><diffuse>0.15 0.15 0.18 1</diffuse></material></visual></link></model>'
            )
            gt["wires"].append({"span": si, "position": num, "from": [round(p1[0], 4), round(p1[1], 4)], "to": [round(p2[0], 4), round(p2[1], 4)]})

    header = '<?xml version="1.0" encoding="UTF-8" ?>\n<sdf version="1.9">\n  <world name="clover2_aruco">\n\n  <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics" />\n  <plugin\n            filename="gz-sim-user-commands-system"\n            name="gz::sim::systems::UserCommands"\n        />\n  <plugin\n            filename="gz-sim-scene-broadcaster-system"\n            name="gz::sim::systems::SceneBroadcaster"\n        />\n  <plugin filename="gz-sim-contact-system" name="gz::sim::systems::Contact" />\n  <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu" />\n  <plugin\n            filename="gz-sim-air-pressure-system"\n            name="gz::sim::systems::AirPressure"\n        />\n  <plugin\n            filename="gz-sim-air-speed-system"\n            name="gz::sim::systems::AirSpeed"\n        />\n  <plugin\n            filename="gz-sim-apply-link-wrench-system"\n            name="gz::sim::systems::ApplyLinkWrench"\n        />\n  <plugin filename="gz-sim-navsat-system" name="gz::sim::systems::NavSat" />\n  <plugin\n            filename="gz-sim-magnetometer-system"\n            name="gz::sim::systems::Magnetometer"\n        />\n  <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">\n    <render_engine>ogre2</render_engine>\n  </plugin>\n\n    <physics type="ignored">\n      <max_step_size>0.004</max_step_size>\n      <real_time_factor>1.0</real_time_factor>\n      <real_time_update_rate>250</real_time_update_rate>\n      <dart>\n        <!-- RaycastData requires DART\'s Bullet collision detector. -->\n        <collision_detector>bullet</collision_detector>\n      </dart>\n    </physics>\n    <gravity>0 0 -9.8</gravity>\n    <magnetic_field>6e-06 2.3e-05 -4.2e-05</magnetic_field>\n    <atmosphere type="adiabatic" />\n    <scene>\n      <grid>false</grid>\n      <ambient>0.4 0.4 0.4 1</ambient>\n      <background>0.7 0.7 0.7 1</background>\n      <shadows>true</shadows>\n    </scene>\n    ' + (
        '<model name="ground_plane"><static>true</static><link name="link">'
        '<collision name="c"><pose>0 0 -0.05 0 0 0</pose><geometry><box><size>100 100 0.1</size></box></geometry></collision>'
        '<visual name="v"><pose>0 0 -0.002 0 0 0</pose><geometry><box><size>40 40 0.002</size></box></geometry>'
        '<material><ambient>0.22 0.45 0.22 1</ambient><diffuse>0.25 0.50 0.25 1</diffuse></material></visual></link></model>'
    )
    sdf = header + "\n".join(models) + "</world></sdf>"

    with open(WORLD_OUT, "w", encoding="utf-8") as wf:
        wf.write(sdf)
    with open(GT_OUT, "w", encoding="utf-8") as gf:
        json.dump(gt, gf, ensure_ascii=False, indent=2)
    print("EXACT_CLOVER5_WORLD_BUILT_OK")

if __name__ == "__main__":
    generate()
