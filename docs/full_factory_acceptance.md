# Whole-factory acceptance

Whole-factory acceptance remains pending. The successful compact-layout dynamic
study is separate evidence. A launcher exit, completed unit tests, a short camera
probe or an interrupted factory recording cannot establish a completed factory
mission.

The [candidate regression and retained factory outcomes](validation/2026-11-27-factory-candidate/README.md)
contain six independently accepted compact policy runs and nine separate earlier
factory attempts/camera probes. They remain separate from the pending continuous
whole-factory verdict and can be rechecked offline on Windows or macOS.

The [map-ray cache qualification](validation/2026-11-27-map-ray-cache/README.md)
adds exact-map offline comparisons and six separately accepted compact policies
for an opt-in computation cache. Its candidate source is retained with the
evidence. A fresh cached full-factory attempt has its own unchanged completion
gates; compact regression and map-only timings do not establish factory success.

## Reproduce one continuous attempt

Use the Python interpreter with `requirements.txt` installed. From the checkout
root, choose a new output directory and the local Webots executable:

```text
python scripts/run_factory_acceptance.py --webots "D:/Webots/msys64/mingw64/bin/webots.exe" --output logs/full_factory_attempt_01
```

The runner copies the actual autonomous factory world, textures, selected
factory configuration, temperature field and noise settings into an isolated
project. It adds an evaluation observer; the observer supplies no navigation
targets or pose measurements to the robot. `source-manifest.json` records the
copied inputs. The original manual world is preserved.
New attempts also pin `evaluation/plant_layout.json` for the offline evaluator;
the robot does not read that file. Older attempts without it use an explicitly
supplied evaluation layout, or the checkout's layout for legacy compatibility.
Do not describe a layout saved after launch as a pre-launch pin.

This is one uniform-policy attempt with the selected field and noise. It is not
a paired uniform/adaptive experiment, a noise sweep or native Mac validation.
The default launcher allowance is 43,200 wall-clock seconds. Mapping and
inspection retain their own simulation-time budgets; increasing the launcher's
allowance does not increase either mission budget. The runner returns a failure
status unless the independent physical audit passes.
Explicit handoff errors and inspection-start refusals terminate a trial instead
of leaving the stopped robot idle until the full observation budget expires.
Missing or empty controller/physical recordings produce a structured failed
result, with unknown contacts and return error. These failed launches can also
be archived; a missing recording is never replaced by a zero-contact result.

## Independent verdict

```text
python scripts/audit_factory_run.py logs/full_factory_attempt_01 --output logs/full_factory_attempt_01/rechecked.json --require-pass
```

The verdict requires:

- Completed exploration and a stopped learned-map handoff, with at least 0.4 s
  of stationary physical observations in the preceding 0.5 s window. Translation
  must remain below 0.01 m and heading span below 0.02 rad.
- All installed room signs confirmed at handoff; all marked rooms observed,
  physically entered and correctly labelled during inspection. Evaluation
  excludes a 0.35 m boundary band and allows one second after a room transition.
  Nested room truth uses the innermost contained marked room.
- Physical visits to the interiors of all 62 layout spaces. A visit does not
  prove every square metre was mapped or every hotspot was detected.
- A completed sampling mission, no missing mandatory candidate identities,
  zero remaining points and three finite readings per recorded sample.
- Complete physical observations, zero body contacts and a final physical
  distance strictly below 0.35 m from the actual mapping start. The controller's
  estimated return tolerance remains 0.08 m.
- Unchanged pinned project inputs and a normal observed simulator exit.

Layout and ground truth are read by the offline evaluator only. Missing contact
data is unknown, not zero. Interrupted runs and earlier failed configurations
must remain separate outcomes. A successful workflow verdict is not a
hotspot-recall, all-area-coverage or pharmaceutical-facility certification.

## Retain a terminated attempt

```text
python scripts/archive_factory_run.py logs/full_factory_attempt_01 --output logs/sealed_factory_attempt_01 --retain-full
```

The archive preserves the exact copied source and inputs, physical truth,
mission results, termination records and projected controller events. With
`--retain-full`, it also retains every byte of the available sensor recording
in bounded compressed chunks, with per-chunk and whole-stream hashes. A killed
process may not have flushed its last buffered samples; retaining available
bytes does not make that interrupted trace complete.

The archive refuses an attempt without a recorded termination outcome. For
unexpected process loss, record an explicit interruption and the observed facts;
do not invent a normal simulator result. Old probes inventoried after execution
must disclose that their source inventory was recorded after the probe.

`scripts/test_factory_acceptance.py` exercises missing measurements and contact
data, incorrect room labels, stopped handoff, incomplete traces, changed source,
partial error events, archive corruption and JSON report serialization. These
checks validate the audit machinery; physical completion still requires a run.


## 27 November continuous factory outcomes and localisation integration

The uncached and exact-ray-cache attempts both stopped normally with
`exploration_timeout` at the unchanged 14,400-second mapping budget. Each visited
58/62 layout interiors with zero physical contacts. Neither froze a map or
started sampling. These are retained failures, not factory acceptance.
[Portable evidence and the separately frozen repair candidate](validation/2026-11-27-factory-timeouts/README.md)
include a verifier that recomputes both outcomes and a failed-map PAL7 viewpoint
reproduction. The separate latest-main candidate passed 296 component checks;
its paired physical regression and whole-factory result remain separate gates.
The top-level exploration runtime is not promoted by this evidence publication.

After upstream `e44f1d9`, automatic inspection waits stationary for fresh stable
localisation corrections, using the guard's existing uncertainty limits,
correction count, stability duration and finite recovery timeout. A startup
timeout is an explicit failure. Saved `paused_localisation` checkpoints do not
end a simulation while recovery remains possible. Failed recovery and actual
terminal missions still end it. Checkpoint millisecond suffixes are sorted
numerically; compact archives keep all pause checkpoints and select the latest
mission as their canonical result.
