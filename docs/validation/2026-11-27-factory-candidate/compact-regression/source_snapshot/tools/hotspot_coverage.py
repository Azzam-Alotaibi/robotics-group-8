# find the maximum grid spacing that ensures there is a sampling point in each hotspot region

import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from simulated_sensors import TemperatureField

def hot_radius(base_c, threshold_c, peak_rise_c, radius_m):
    needed_rise = threshold_c - base_c
    if peak_rise_c <= needed_rise:
        return 0.0
    return radius_m * math.sqrt(2 * math.log(peak_rise_c / needed_rise))

def main():
    field = TemperatureField.from_config(ROOT / "config" / "temperature_field.json")
    base = field.base_temperature_c
    threshold = field.threshold_c
    print(f"Hotspot seed: {field.hotspot_seed}")

    radii = []
    for i, spot in enumerate(field.hotspots, start=1):
        r_hot = hot_radius(base, threshold, spot["peak_rise_c"], spot["radius_m"])
        print(f"Hotspot {i} at ({spot['x_m']}, {spot['y_m']}): above {threshold} C within {r_hot:.2f} m")
        if r_hot == 0.0:
            print("  WARNING: this hotspot never reaches the threshold")
        else:
            radii.append(r_hot)
    # the maximum spacing is sqrt(2) * the smallest hot radius
    max_spacing = math.sqrt(2) * min(radii)
    print(f"Maximum safe grid spacing: {max_spacing:.2f} m")

if __name__ == "__main__":
    main()