# Saved maps

`arena.{pgm,yaml}` is the occupancy grid built on the reference car with slam_toolbox
(2026-12-14, 405 × 328 cells at 0.05 m/cell). `navigation.launch.py` loads `maps/arena.yaml`
by default, and `setup.py` installs everything in this directory into the package share.

To build a map on your car:

```bash
ros2 launch omnicar_bringup mapping.launch.py
ros2 run omnicar_bringup save_map --install     # writes arena.{pgm,yaml} into the package share
```

To version a map in this repository, copy the saved `arena.pgm` and `arena.yaml` into this
directory.
