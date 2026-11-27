"""Generate a small known-map Webots test. Never reads the factory metadata."""

import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from localisation.demo import BOXES, make_map


def main():
    maps = ROOT / "maps"
    config = ROOT / "config"
    maps.mkdir(exist_ok=True)
    config.mkdir(exist_ok=True)
    make_map().save(maps / "localisation_demo.json")
    (config / "localisation_demo.json").write_text(json.dumps({
        "map": "maps/localisation_demo.json", "known_map_test_only": True,
        "initial_pose_map": [1.1, 1.1, 0], "lidar_pose_robot": [0, 0, 0],
        "initial_uncertainty": {"position_sigma_m": .3, "heading_sigma_rad": .2},
        "filter": {"heading_bins": 36, "sensor_sigma_m": .2, "max_beams": 24},
    }, indent=2) + "\n")
    text = '''#VRML_SIM R2025a utf8
EXTERNPROTO "https://raw.githubusercontent.com/cyberbotics/webots/R2025a/projects/robots/adept/pioneer3/protos/Pioneer3dx.proto"
WorldInfo { basicTimeStep 32 }
Viewpoint { orientation 0 0 1 0 position 3 2.5 12 }
Background { skyColor [0.3 0.35 0.4] }
DirectionalLight { direction -0.2 -0.3 -1 intensity 1 }
Solid {
  translation 3 2.5 -0.05
  children [ Shape { appearance PBRAppearance { baseColor 0.65 0.65 0.65 roughness 1 metalness 0 } geometry Box { size 7 6 0.1 } } ]
  boundingObject Box { size 7 6 0.1 }
}
'''
    for i, (xmin, xmax, ymin, ymax) in enumerate(BOXES):
        text += f'''Solid {{
  name "test_obstacle_{i}"
  translation {(xmin+xmax)/2} {(ymin+ymax)/2} 0.5
  children [ Shape {{ appearance PBRAppearance {{ baseColor 0.3 0.5 0.7 roughness 1 metalness 0 }} geometry Box {{ size {xmax-xmin} {ymax-ymin} 1 }} }} ]
  boundingObject Box {{ size {xmax-xmin} {ymax-ymin} 1 }}
}}
'''
    text += '''DEF LOCALISATION_TEST_ROBOT Pioneer3dx {
  translation 1.1 1.1 0.0975
  rotation 0 0 1 0
  controller "grid_localisation"
  controllerArgs [ "config/localisation_demo.json" ]
  extensionSlot [
    Lidar { name "lidar" translation 0 0 0.3 horizontalResolution 667 fieldOfView 4.18879 numberOfLayers 1 minRange 0.06 maxRange 4.096 }
    Camera { name "camera" translation 0.15 0 0.25 width 640 height 480 fieldOfView 1.0472 }
    Emitter { name "localisation telemetry" channel 17 }
  ]
}
Robot {
  name "test evaluator"
  supervisor TRUE
  controller "localisation_evaluator"
  children [ Receiver { name "telemetry receiver" channel 17 } ]
}
'''
    (ROOT / "worlds" / "localisation_test.wbt").write_text(text)
    print("Created maps/localisation_demo.json and worlds/localisation_test.wbt")


if __name__ == "__main__":
    main()
