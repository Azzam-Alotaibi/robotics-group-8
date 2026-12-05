PHARMACEUTICAL PLANT (17 REGIONS) - PINNED FACTORY TEMPLATE

Run it with the shared launcher from the submission_demo folder:

  python run_demo.py --scene factory            (route order, default)
  python run_demo.py --scene factory --strategy adaptive

Each launch copies this folder to runs/ and checks every pinned file first.
The full mission (exploration, map freeze, Grid Markov inspection, return) is
long: 6793 simulated seconds (route) and 8232 s (adaptive) in the accepted
runs, 3.5 to 4.5 wall hours on 2 cores. The default wall timeout is 6 hours.

Scene (derived from the screenshot-selected plant, see scene-change.json):
- Five production rooms P01-P05, each entered through a material airlock
  MAL1-5; three storage rooms W01-W03 with three-level racks; sampling room
  SAM; receiving, returns and rejection RCV/RTN/REJ; one shared corridor.
- Six marked rooms (RCV, REJ, RTN, W01, W02, W03), 12 ArUco signs.
- Changes from the original selection, all geometry only:
  * the ten airlock doors and the sampling door are 1.2 m wide (were 0.75 m,
    narrower than the 0.64 m planning diameter plus margins);
  * the five dead-end 1.5 x 1.0 m personnel closets were removed;
  * four 0.24 m equipment plinths were raised to 0.36 m so the 0.26 m safety
    lidar can see them;
  * leftovers removed: closet floor labels and a rack of the former W04 that
    stood outside the sealed building (the closet floor is now room floor).

Runtime profile (config/inspection_reduced_factory.json):
- single-reference scan tracking (submap_keyframes 1), up to 12000 keyframes;
- exploration keeps the inflated safety margin (body_routes false): gaps
  narrower than the margin get at most a few one-off body-route attempts and
  are then reported as margin_limited_frontiers, never entered repeatedly;
- inspection orders points by drivable route length (route_distance true).

Simulator truth is used only by the environment supervisor (temperature and
contact logging) and by the offline audit, never by the robot controller.
