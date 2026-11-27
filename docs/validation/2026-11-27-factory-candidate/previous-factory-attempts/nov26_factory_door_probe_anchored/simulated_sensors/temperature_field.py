import json
import math
from pathlib import Path
from .hotspot_generator import generate_hotspots

class TemperatureField:
    def __init__(self, base_temperature_c, hotspots, threshold_c=25.0,
                 sensor_noise_c=0.0, seed=0, hotspot_seed=None):
        self.base_temperature_c = base_temperature_c
        self.hotspots = hotspots               # each: x_m, y_m, peak_rise_c, radius_m
        self.threshold_c = threshold_c        
        self.sensor_noise_c = sensor_noise_c  
        self.seed = seed
        self.hotspot_seed = hotspot_seed

    @classmethod
    def from_config(cls, path):
        """Read the field from a JSON file such as config/temperature_field.json."""
        config = json.loads(Path(path).read_text(encoding="utf-8"))
        hotspot_seed = config.get("hotspot_seed")
        if hotspot_seed is None:
            hotspots = config["hotspots"]
        else:
            hotspots = generate_hotspots(config["random_hotspots"], hotspot_seed)
        return cls(config["base_temperature_c"], hotspots,
                   config.get("threshold_c", 25.0), config.get("sensor_noise_c", 0.0),
                   config.get("seed", 0), hotspot_seed)

    def temperature_at(self, x, y):
        """True (noise-free) temperature in degrees Celsius at world position (x, y)."""
        temperature = self.base_temperature_c
        for spot in self.hotspots:
            d2 = (x - spot["x_m"]) ** 2 + (y - spot["y_m"]) ** 2
            temperature += spot["peak_rise_c"] * math.exp(-d2 / (2 * spot["radius_m"] ** 2))
        return temperature