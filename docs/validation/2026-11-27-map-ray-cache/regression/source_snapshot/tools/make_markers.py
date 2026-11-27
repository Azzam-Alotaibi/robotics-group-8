"""Generate ArUco textures and print Solid nodes to paste into a .wbt file.

Usage:
    python tools/make_markers.py --out worlds/textures
    python tools/make_markers.py --node 1 2.0 3.5 0.12 1.5708
"""
import argparse
import os
import sys

import cv2

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, ROOT)
from perception.aruco_rooms import ARUCO_DICT, ROOM_TABLE  # noqa: E402

PX = 384      # pixels for the black part, 6 cells of 64 px for a 4x4 marker
BORDER = 64   # white margin, detection is unreliable without it
# PX + 2 * BORDER = 512, Webots wants power-of-two textures
SIZE = 0.15   # side length of the black part in the world, keep it equal to marker_size


def write_textures(out_dir, ids=None):
    os.makedirs(out_dir, exist_ok=True)
    d = cv2.aruco.getPredefinedDictionary(ARUCO_DICT)
    for mid in (ROOM_TABLE if ids is None else ids):
        img = cv2.aruco.generateImageMarker(d, mid, PX)
        img = cv2.copyMakeBorder(img, BORDER, BORDER, BORDER, BORDER,
                                 cv2.BORDER_CONSTANT, value=255)
        path = os.path.join(out_dir, f"aruco_{mid}.png")
        cv2.imwrite(path, img)
        print("wrote", path)


def marker_node(mid, x, y, z, yaw, size=SIZE):
    # the texture includes the white margin, so scale the board up
    # so the black part ends up exactly `size`
    board = size * (PX + 2 * BORDER) / PX
    return f"""Solid {{
  translation {x} {y} {z}
  rotation 0 0 1 {yaw}
  name "aruco_{mid}"
  children [
    Shape {{
      appearance PBRAppearance {{
        baseColorMap ImageTexture {{
          url [ "textures/aruco_{mid}.png" ]
        }}
        roughness 1
        metalness 0
      }}
      geometry Box {{
        size 0.002 {board:.4f} {board:.4f}
      }}
    }}
  ]
}}"""


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("--out", default="worlds/textures")
    p.add_argument("--node", nargs=5, metavar=("ID", "X", "Y", "Z", "YAW"))
    args = p.parse_args()

    if args.node:
        mid, x, y, z, yaw = args.node
        print(marker_node(int(mid), float(x), float(y), float(z), float(yaw)))
    else:
        write_textures(args.out)
