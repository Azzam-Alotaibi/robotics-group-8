# Delivery scope and evidence

This checklist is based on the project proposal supplied in the conversation.
It is not an official marking rubric; no official rubric is included here.

| Proposal element | Delivery |
| --- | --- |
| Webots and Python | Portable launcher, Pioneer3dx, explicit dependency setup |
| Storage rooms and corridor | Three rooms, shared corridor, wide doors, three-level shelves |
| Noisy odometry and sensing | Low encoder/LiDAR noise; noisy temperature measurements |
| SLAM | Actual online scan matching, pose graph and learned occupancy grid |
| Frozen-map localisation | Grid Markov after a stopped SLAM handoff |
| Navigation and static avoidance | Automatic frontier and inspection navigation with live guarding |
| ArUco and room identity | Six signs and three room labels, independently checked |
| Uniform/adaptive sampling | Both implemented; separate automatic demo commands |
| Repeated hotspot detection | Three readings at each sampling point; recorded detections |
| Return to entrance | Actual physical error checked against 0.35 m |
| Dynamic avoidance | `--dynamic-cart`: an unmapped cart patrols the corridor from 200 s; seed 1 passed with both policies, 0 contacts (`evidence/dynamic_cart/`); the earlier six-case campaign is retained separately |
| Different layouts | Three geometry assets supplied; primary acceptance applies to layout 0 only |
| Three layouts, five paired seeds | Five paired noise seeds completed for layout 0 (10/10 accepted, `evidence/seed_study/`); other layouts not repeated with the current template |
| Accuracy and efficiency comparison | Paired five-seed comparison for layout 0 (README table); plant and cart results are one seed per policy and are not statistical comparisons |

The three-room demo remains the primary demonstration. A 17-region version of
the plant (`--scene factory`) was run with three noise seeds per policy on
the final code: 5 of 6 missions passed every gate, all six with zero contacts
and every mandatory point sampled (the failure is a 0.26 s doorway labelling
lag, recorded as a failure); earlier factory attempts and failures remain
recorded with notes.

Do not claim perfect SLAM, complete factory coverage, adversarial dynamic
avoidance, or guaranteed success on changed layouts from the retained evidence.
Use the measured outcomes and exact tested conditions in the presentation.
