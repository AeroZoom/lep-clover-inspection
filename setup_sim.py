#!/usr/bin/env python3
import math
import os
import shutil
import cv2
import numpy as np

PROJECT_DIR = os.path.expanduser("~/lep-clover-inspection")
CLOVER_DEV = os.path.expanduser("~/clover2-dev")

MAP_YAML_TARGETS = [
    os.path.join(CLOVER_DEV, "src/clover2/clover2_loc/clover2_map/map/simulation.yaml"),
    os.path.join(CLOVER_DEV, "install/clover2_map/share/clover2_map/map/simulation.yaml"),
]

# Сетка 14x14 маркеров: x, y от -2.0 до 11.0 с шагом 1.0 м (покрывает старт и зону ЛЭП)
GRID_X = list(range(-2, 12))
GRID_Y = list(range(-2, 12))
MARKER_SIZE = 0.36
YAW = math.pi / 2.0

def generate_aruco_textures():
    tiles_dir = os.path.join(PROJECT_DIR, "models/aruco_tiles")
    os.makedirs(tiles_dir, exist_ok=True)
    aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_1000)

    markers = []
    marker_id = 0
    for gx in GRID_X:
        for gy in GRID_Y:
            markers.append({"id": marker_id, "x": float(gx), "y": float(gy), "size": MARKER_SIZE, "yaw": YAW})
            img = cv2.aruco.drawMarker(aruco_dict, marker_id, 256)
            # Белая рамка вокруг маркера (как на стандартном поле Клевера)
            bordered = np.full((320, 320), 255, dtype=np.uint8)
            bordered[32:288, 32:288] = img
            cv2.imwrite(os.path.join(tiles_dir, f"aruco_{marker_id}.png"), bordered)
            marker_id += 1
    return markers

def write_simulation_yaml(markers):
    lines = [
        "name: simulation",
        "frame_id: map",
        "dict: 4X4_1000",
        f"default_size: {MARKER_SIZE}",
        "markers:",
    ]
    for m in markers:
        lines.extend([
            f"  - id: {m['id']}",
            "    pose:",
            f"      x: {m['x']}",
            f"      y: {m['y']}",
            "      rot:",
            f"        yaw: {m['yaw']}",
            f"    frame_id: map_aruco_{m['id']}",
        ])
    yaml_text = "\n".join(lines) + "\n"

    local_map = os.path.join(PROJECT_DIR, "worlds/aruco_map.yaml")
    with open(local_map, "w", encoding="utf-8") as f:
        f.write(yaml_text)

    for target in MAP_YAML_TARGETS:
        if os.path.exists(os.path.dirname(target)):
            with open(target, "w", encoding="utf-8") as f:
                f.write(yaml_text)
            print(f"[OK] Обновлена карта навигации: {target}")

def main():
    print("Генерация расширенной карты ArUco-маркеров...")
    markers = generate_aruco_textures()
    write_simulation_yaml(markers)
    print(f"[OK] Сгенерировано {len(markers)} маркеров (сетка {len(GRID_X)}x{len(GRID_Y)} м).")

if __name__ == "__main__":
    main()
