#!/usr/bin/env python3
"""Check that every parameter name in a Nav2 parameter file really exists.

Nav2 nodes declare "automatically_declare_parameters_from_overrides", which
means an unknown key in the YAML is accepted AND silently ignored: a typo never
produces an error, the node just runs with its default. This script extracts
the parameter names from the installed Nav2 binaries and compares them with the
keys of the YAML file.

    python3 scripts/check_nav2_params.py ros2_ws/src/omnicar_bringup/config/nav2_params.yaml

How keys are matched
--------------------
* Parameter names are collected from every Nav2-related binary (plugins live in
  many small libraries), so a key is accepted when it exists anywhere in Nav2.
* A key may be namespaced, e.g. ``RotateToGoal.scale`` or ``initial_pose.x``:
  the leaf and the last two joined path segments are tried.
* Compilers merge string tails, so ``tolerance`` may only exist as the end of
  ``xy_goal_tolerance``: a key also matches when it is the tail of a known
  string that is preceded by ``_``, ``.`` or ``/``.

Exit code 0 when every key is known, 1 otherwise.
"""

import argparse
import os
import re

import yaml

ROS_LIB = os.path.join("/opt/ros", os.environ.get("ROS_DISTRO", "humble"), "lib")

# Nav2's plugins live in many small libraries (liblayers.so,
# libsimple_progress_checker.so, libnav2_spin_behavior.so, ...). Every binary
# whose path matches one of these patterns contributes parameter names; the
# check is therefore "the key exists somewhere in the installed Nav2", which is
# what is needed to catch typos.
NAV2_FILE_PATTERNS = [
    r"nav2", r"libamcl", r"nav2_amcl/", r"mppi", r"dwb", r"liblayers", r"costmap_2d", r"behavior",
    r"smoother", r"planner", r"controller_server", r"libnav2_controller", r"map_server", r"map_saver",
    r"waypoint", r"velocity_smoother", r"twist_mux", r"robot_state_publisher", r"bt_navigator",
    r"goal_checker", r"progress_checker", r"traj_generator", r"trajectory_generation_common", r"critic",
    r"libpath_ops", r"librclcpp", r"librcl\.", r"libpluginlib", r"libclass_loader",
]
NOT_A_PARAMETER = {"ros__parameters"}


def lib_names(root: str) -> set:
    """Names of the behaviour-tree plugin libraries installed in the ROS lib dir."""
    libs = set()
    try:
        for name in os.listdir(root):
            if name.startswith("lib") and name.endswith(".so"):
                libs.add(name[3:-3])
    except OSError:
        pass
    return libs


def collect_strings(root: str) -> dict:
    """Map library path (relative to root) -> set of printable strings (len >= 3)."""
    out = {}
    if not os.path.isdir(root):
        raise SystemExit("ROS library directory not found: %s (source your ROS setup)" % root)
    pattern = re.compile(rb"[\x20-\x7e]{3,}")
    skip_ext = (".py", ".pyc", ".h", ".hpp", ".yaml", ".xml", ".rviz", ".txt", ".json", ".md", ".cfg", ".msg", ".srv")
    for dirpath, dirnames, filenames in os.walk(root):
        for name in filenames:
            if name.endswith(skip_ext):
                continue
            path = os.path.join(dirpath, name)
            rel = os.path.relpath(path, root)
            try:
                if os.path.islink(path) or not os.path.isfile(path):
                    continue
                if os.path.getsize(path) > 200_000_000:
                    continue
                with open(path, "rb") as fh:
                    data = fh.read()
            except OSError:
                continue
            # An ELF file starts with \x7fELF; anything else is not a binary.
            if data[:4] != b"\x7fELF":
                continue
            out[rel] = set(m.group().decode("ascii") for m in pattern.finditer(data))
        dirnames[:] = [d for d in dirnames]
    return out


def all_nav2_strings(strings: dict) -> set:
    pats = [re.compile(p) for p in NAV2_FILE_PATTERNS]
    found = set()
    for rel, strs in strings.items():
        if any(p.search(rel) for p in pats):
            found |= strs
    return found


def param_blocks(cfg: dict):
    """Yield (node_name, ros__parameters_dict), handling the nested costmap form
    ``local_costmap: {local_costmap: {ros__parameters: {...}}}``."""
    for node, body in cfg.items():
        if not isinstance(body, dict):
            continue
        if "ros__parameters" in body:
            yield node, body["ros__parameters"]
        elif len(body) == 1:
            inner = next(iter(body.values()))
            if isinstance(inner, dict) and "ros__parameters" in inner:
                yield node, inner["ros__parameters"]


def leaf_paths(mapping, prefix=(), with_values=False):
    for key, value in mapping.items():
        path = prefix + (str(key),)
        if isinstance(value, dict):
            yield from leaf_paths(value, path, with_values)
        else:
            yield (path, value) if with_values else path


def key_is_known(known: set, path: tuple) -> bool:
    """Try the leaf and the namespaced forms of a key path."""
    candidates = [".".join(path[i:]) for i in range(max(0, len(path) - 3), len(path))]
    # A key may itself be dotted, e.g. "PathAlign.scale" or "initial_pose.x":
    # DWB stores only the suffix (".scale").
    leaf_parts = path[-1].split(".")
    for i in range(1, len(leaf_parts)):
        candidates.append(".".join(leaf_parts[i:]))
    for cand in candidates:
        if cand in known:
            return True
        # tail-merged string: "tolerance" stored only as the end of "xy_goal_tolerance"
        for s in known:
            if len(s) > len(cand) and s.endswith(cand) and s[-len(cand) - 1] in "._/":
                return True
    return False


def main() -> int:
    cli = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    cli.add_argument("params_yaml")
    cli.add_argument("--ros-lib", default=ROS_LIB, help="ROS library directory (default /opt/ros/$ROS_DISTRO/lib)")
    a = cli.parse_args()

    with open(a.params_yaml) as fh:
        cfg = yaml.safe_load(fh)
    strings = all_nav2_strings(collect_strings(a.ros_lib))
    libs = lib_names(a.ros_lib)

    unknown = 0
    total = 0
    for node, params in param_blocks(cfg):
        known = strings
        missing = []
        for path, value in leaf_paths(params, with_values=True):
            if path[0] in NOT_A_PARAMETER:
                continue
            total += 1
            if key_is_known(known, path):
                # A list of plugin names must point to libraries that exist
                # (bt_navigator fails to configure on a single wrong name).
                if path[-1] in ("plugin_lib_names",) and isinstance(value, list):
                    missing += ["%s: %s (no lib%s.so installed)" % (".".join(path), v, v)
                                for v in value if str(v) not in libs]
            else:
                missing.append(".".join(path))
        print("%-52s %s" % (node, "ok" if not missing else "UNKNOWN KEYS"))
        for m in missing:
            print("    - %s" % m)
        unknown += len(missing)
    print("%d parameter keys checked, %d unknown" % (total, unknown))
    return 1 if unknown else 0


if __name__ == "__main__":
    raise SystemExit(main())
