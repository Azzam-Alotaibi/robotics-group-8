# Factory candidate: regression and retained non-acceptances

This publication does **not** establish whole-factory completion. A fresh
continuous factory attempt was still exploring when this evidence was prepared.
Its partial trace is not included as a successful result. The candidate runtime
is retained in the source snapshots; publishing those snapshots does not deploy
the candidate into the shared controller.

## Completed compact regression

`compact-regression/` contains three compact layouts, seed 0, both uniform and
adaptive sampling, low odometry/lidar noise and a central moving cart. All six
policy runs independently passed: every mandatory candidate was sampled, three
readings were taken per sample, no physical body contacts were recorded, and the
largest true return error was **0.1458884393 m**. Cart motion was physically
checked. The paired policies share their learned map, candidate identities,
configuration, field and noise settings.

This is six regression runs, not another 30-run study and not a whole-factory
result. The exact pre-launch runtime/input manifests, copied source and assets,
maps, mission records and physical traces are retained. Full raw sensor streams
remain in a separate local archive; this portable publication contains the
physical-audit projection. Provenance records identify that distinction.

## Previous factory outcomes

`previous-factory-attempts/` retains nine separate records:

- The original baseline stopped at its mapping capacity limit before handoff or
  inspection. Its mapping position RMSE was approximately 3.097 m.
- Three unselected prototype runs were deliberately stopped; their control-stop
  records state why. They are not completed or timed-out navigation missions.
- The earlier signed candidate lost its process without a terminal result. Its
  cause is unknown and its outcome remains `interrupted_unknown`.
- Four bounded camera probes tested marker visibility, including the added RCV
  external sign pair. They did not attempt or pass the whole workflow.

Every record fails the whole-factory gate, including probes with a normal
simulator exit. Interrupted traces cannot certify a zero-contact complete
mission. Post-run source/asset inventories are explicitly identified where the
original probe or baseline did not pin those inputs before launch. No inventory
has been backdated.

`evaluation-layout.json` preserves the 62 room bounds for future offline
rechecks. It was extracted after these runs and after the initial evidence
publication; it is not a pre-launch pin. Its provenance file records that timing
and its hash. The verifier supplies these saved bounds explicitly, so later
changes to the checkout's factory layout cannot silently change the verdict.

## Offline large-map handoff diagnostic

`handoff-prefix-7000/` retains an additional diagnostic using the first 7,000
simulation seconds of the fresh run: 54,680 controller samples and 8,163
keyframes. Replaying those sensors with the frozen candidate reproduced every
logged online pose exactly. Freezing the derived map and initialising inspection
succeeded; 1,174 candidates were generated and a known-free entrance route existed
(322 route cells in this check). No pose relocation or map clearing was used.

This was an offline prefix, not the robot's actual stopped handoff, completed
exploration, sampling or physical return. The derived maps, graph, configuration,
original replay script and result are retained with an after-diagnostic inventory.
The provenance identifies the exact raw sensor prefix by byte count and SHA-256;
the raw stream remains with the ongoing physical run and is not included here.
The historical replay script records the original local workspace arrangement.
To recheck only the saved map's planner result from this checkout, run:

```text
python scripts/verify_factory_handoff_prefix.py
```

That command checks the retained artifact hashes, candidate count and entrance
path. It does not rerun the full sensor replay or certify physical completion.

## Recompute on Windows or macOS

From the checkout root, using Python with `requirements.txt` installed:

```text
python scripts/verify_factory_candidate_evidence.py
```

This verifies immutable file inventories and recomputes the six physical
regression verdicts and all nine factory non-acceptances. It needs no Webots
installation and does not modify the evidence. Running it on macOS is an offline
recheck, not native Mac simulation validation. `publication-verification.json`
records the publication-time recheck; embedded absolute paths describe the
original Windows runs and are not prerequisites for this verification command.

The [whole-factory procedure](../../full_factory_acceptance.md) defines the
separate completion gates, including all 62 spaces, all installed signs, room
identification, sampling and physical return below 0.35 m.
