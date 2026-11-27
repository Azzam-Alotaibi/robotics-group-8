# Exact map-ray cache qualification

The candidate reuses unchanged integer scan rasters during exploration map
refreshes. Every refresh still accumulates all scan evidence in its original
order, including clipping and the independent low-obstacle layer. Updated scan
cells, hit flags or mapped status invalidate an entry. Cache misses recompute
the original rays. The cache is opt-in and bounds coordinate arrays to 256 MiB;
dictionary/fingerprint overhead and other SLAM memory are additional.

## Completed checks

- 202 component checks passed: the existing 172, eight cache checks against the
  separately retained original map builder, and 22 factory audit/runner checks.
- The original and cached builders produced identical map values on a retained
  8,163-keyframe factory fixture. Seventy evolving-map scenarios also checked
  pose corrections, mutable scans, invalid returns, changed map origins and
  resolution, mapped/unmapped scans, layer selection and cache eviction.
- Six compact physical policies passed independently: three layouts, seed 0,
  uniform/adaptive, low noise and the central moving cart. All mandatory samples
  had three readings, both mapping and inspection recorded zero body contacts,
  and the largest true return error was **0.145888439 m**. Mapping summaries
  confirm the cache was actually used, with nonzero hits in all three layouts.

Initial map-only timings on the same Windows host were about 12.7 s per original
rebuild versus 1.5–1.7 s with a warm cache. Timings depend on hardware and load;
they are not a vehicle-speed or whole-mission speedup measurement. Velocity,
safety radius, unknown-space rules, sampling lattice, return tolerance and
mission budgets were preserved. The publication recheck measured 9.97 s for the
original, 13.71 s with a cold cache and 1.70–1.72 s after reuse; see
`publication-recheck.json`. Both sets of timings are retained, including the
slower cold-cache measurement.

## Recompute on Windows or macOS

From the repository root with the Python requirements installed:

```text
python scripts/verify_map_cache_qualification.py
```

This checks file inventories and source pins, recomputes the six physical
verdicts, confirms cache activation, and rebuilds the large fixture with both
algorithms. The benchmark imports frozen code with bytecode output disabled.
`--skip-benchmark` performs only the inventory/physical-result recheck. Offline
verification on macOS is separate from native Mac simulation validation.

`regression/source_snapshot/` preserves the exact physical-trial candidate code
and inputs. `map-fixture/` contains the derived LiDAR keyframes, final estimated
SLAM poses and sensor metadata from the saved 7,000-second prefix, plus its
original expected map. No true pose was used to form that occupancy map. The
fixture inventory was recorded after extraction; it is not a pre-launch raw
sensor pin. Full raw regression sensor chunks remain in the separate local
archive identified in provenance; physical traces and all audit inputs are
included here.

The original uncached full-factory attempt and the separate gated cached-source
attempt retain independent outcomes. This qualification establishes exact-map
offline equality and six compact regressions. The complete factory workflow
still requires its own observed mapping, identification, sampling and physical
return verdict. Deployment of the candidate awaits that separate full-world
result; its reviewed source is retained in this evidence snapshot.
