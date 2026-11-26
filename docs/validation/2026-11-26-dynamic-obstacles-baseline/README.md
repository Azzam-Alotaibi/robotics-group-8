# Central moving-cart baseline, 26 November 2026

Runtime: main `c4451b4`, before the stricter estimated return tolerance.
Windows Webots R2025a, Python 3.13.9. Three compact layouts, seed 0,
low noise, 0.1 m union-height maps, 0.25 m/s speed limit and 1.2 m sampling
spacing. The physical cart remains in the central y = -1.5 m lane.

Five of six policy runs passed the physical acceptance criteria. All six
completed every mandatory candidate with zero mapping and inspection contacts,
but layout 2 / adaptive stopped 0.3575770947 m from the true entrance, beyond
the unchanged 0.35 m limit. Its reported estimated return error was
0.1191056266 m, inside the former 0.12 m controller stopping tolerance.
Controller completion is therefore insufficient to pass this case.

The other physical return errors were 0.159972 m (layout 0 uniform),
0.168358 m (layout 0 adaptive), 0.138694 m (layout 1 uniform),
0.072102 m (layout 1 adaptive), and 0.109757 m (layout 2 uniform).
All cart patrol and displacement-versus-command checks passed; these were
real moving-obstacle trials, including intentional yielding and resumption.

The subsequent change tightens only the estimated-pose stop to 0.08 m,
leaving room for localisation error. It does not relax the physical threshold,
change walls or cart routing, shorten sampling requirements, or expose truth
to the robot controller. The follow-up campaign is retained separately.

`truth.jsonl.gz` files contain complete original observer recordings.
`navigation.jsonl.gz` files project the original controller recordings onto
navigation, encoder and command fields; range arrays are omitted. Original
controller recording paths, sizes and SHA-256 digests are retained alongside
the projections; the complete original recordings remain in local run folders.
The original source manifests, paired worlds/configs, maps, physical checkpoint
transforms and all successful and unsuccessful outcomes are retained.

Audit this historical failure without claiming current-runtime equivalence:

```text
python scripts/verify_dynamic_acceptance.py --evidence docs/validation/2026-11-26-dynamic-obstacles-baseline --historical
```

This must report 5/6 accepted. Adding `--require-pass` must exit unsuccessfully.
These targeted compact-layout runs do not certify the whole factory, other
random seeds, native macOS, or obstacles deliberately driving into the robot.
