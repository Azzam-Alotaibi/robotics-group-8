"""Recheck map equality on all 8,163 retained factory keyframes, then time reuse."""
from pathlib import Path
from types import SimpleNamespace
import gzip
import importlib.util
import json
import os
import sys
import time

sys.dont_write_bytecode=True
for name in ('OPENBLAS_NUM_THREADS','OMP_NUM_THREADS','MKL_NUM_THREADS'):
    os.environ[name]='1'
folder=Path(__file__).resolve().parent
sys.path.insert(0,str(folder/'regression/source_snapshot'))
import numpy as np
from slam.mapping import build_map,RasterCache
from slam.pipeline import LidarModel
spec=importlib.util.spec_from_file_location('slam.qualification_reference',folder/'reference_mapping.py')
reference=importlib.util.module_from_spec(spec);spec.loader.exec_module(reference)
metadata=json.loads((folder/'map-fixture/metadata.json').read_text())
arrays=np.load(folder/'map-fixture/keyframes.npz',allow_pickle=False)
frames=[SimpleNamespace(mapped=bool(m),ranges=r,safety_ranges=s)
        for m,r,s in zip(arrays['mapped'],arrays['ranges'],arrays['safety'])]
slam=SimpleNamespace(lidar=LidarModel.from_metadata(metadata),
    safety_lidar=LidarModel.from_metadata({**metadata,'lidar':metadata['safety_lidar']}),
    allow_odometry_mapping=True,keyframes=frames,graph=SimpleNamespace(poses=list(arrays['poses'])))
with gzip.open(folder/'map-fixture/expected-map.json.gz','rt') as handle:expected=json.load(handle)
cache=RasterCache();times={}
for name in ('original','cold_cache','warm_cache_1','warm_cache_2'):
    started=time.perf_counter()
    value=reference.build_map(slam,.2) if name=='original' else build_map(slam,.2,cache=cache)
    elapsed=time.perf_counter()-started
    assert value==expected,(name,'map differs from retained original')
    times[name]=elapsed
    print(json.dumps({'stage':name,'elapsed_s':elapsed,'all_map_values_identical':True}),flush=True)
assert cache.hits>0
print(json.dumps({'keyframes':len(frames),'all_map_values_identical':True,
                  'coordinate_array_bytes':cache.bytes,'timings_s':times,
                  'scope':'Offline map-only timings; hardware/load dependent, not physical mission acceptance'}),flush=True)
