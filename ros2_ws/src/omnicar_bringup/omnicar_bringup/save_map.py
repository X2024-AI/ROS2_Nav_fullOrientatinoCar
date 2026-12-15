#!/usr/bin/env python3
"""save_map: store the current /map (slam_toolbox or map_server) to disk.

    ros2 run omnicar_bringup save_map                   # ~/maps/<date>_arena.{pgm,yaml}
    ros2 run omnicar_bringup save_map -o ~/maps/arena
    ros2 run omnicar_bringup save_map --install          # additionally: maps/arena.* of the package

Wrapper around nav2_map_server's map_saver_cli. The map origin is written with
yaw = 0: Nav2 costmaps are axis-aligned and ignore a rotated map origin
(this cost WarehouseRunner three days of "tilted map" confusion).
"""

import argparse
import datetime
import os
import shutil
import subprocess


def main(args=None) -> int:
    cli = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    cli.add_argument("-o", "--output", default="", help="map name without extension (default ~/maps/<date>_arena)")
    cli.add_argument("--free", type=float, default=0.25, help="free threshold (default 0.25)")
    cli.add_argument("--occ", type=float, default=0.65, help="occupied threshold (default 0.65)")
    cli.add_argument("--install", action="store_true",
                     help="also copy the map to maps/arena.* of the omnicar_bringup package")
    a = cli.parse_args(args if args is not None else None)

    name = os.path.expanduser(a.output)
    if not name:
        name = os.path.expanduser("~/maps/%s_arena" % datetime.datetime.now().strftime("%Y%m%d_%H%M"))
    out_dir = os.path.dirname(name) or "."
    os.makedirs(out_dir, exist_ok=True)

    cmd = ["ros2", "run", "nav2_map_server", "map_saver_cli", "-f", name,
           "--occ", str(a.occ), "--free", str(a.free),
           "--ros-args", "-p", "save_map_timeout:=10.0"]
    print(" ".join(cmd))
    try:
        code = subprocess.call(cmd)
    except FileNotFoundError:
        print("'ros2' not found: source /opt/ros/humble/setup.bash first")
        return 2
    if code != 0:
        print("map_saver_cli failed with exit code %d (is slam_toolbox or map_server running?)" % code)
        return code

    if a.install:
        try:
            from ament_index_python.packages import get_package_share_directory
            pkg_maps = os.path.join(get_package_share_directory("omnicar_bringup"), "maps")
        except Exception as exc:  # noqa: BLE001 - ament index not available
            print("cannot locate the package maps directory: %s" % exc)
            return 0
        os.makedirs(pkg_maps, exist_ok=True)
        for ext in (".pgm", ".yaml"):
            src = name + ext
            if not os.path.isfile(src):
                continue
            dst = os.path.join(pkg_maps, "arena" + ext)
            if ext == ".yaml":
                # The copied files are renamed arena.*; the yaml must point at
                # arena.pgm, not at the original -o name.
                with open(src) as fh:
                    lines = fh.read().splitlines()
                lines = [("image: arena.pgm" if ln.strip().startswith("image:") else ln)
                         for ln in lines]
                with open(dst, "w") as fh:
                    fh.write("\n".join(lines) + "\n")
            else:
                shutil.copy2(src, dst)
        print("installed as maps/arena.{pgm,yaml}: navigation.launch.py uses it by default")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
