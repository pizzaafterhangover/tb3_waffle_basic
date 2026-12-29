# patches

Changes Cartographer needs to build and run with ROS 2 Lyrical on Ubuntu 26.04 (the Pi).
Neither one is about the abseil mutex deadlock check: that one is handled at run time by
`src/cartographer/src/absl_deadlock_off.cpp` (see the end of this file).

Both patches are against these upstream commits:

| Patch | Repository | Branch | Commit |
|---|---|---|---|
| `cartographer.patch` | https://github.com/ros2/cartographer | `ros2` | `1489fc9` |
| `cartographer_ros.patch` | https://github.com/ros2/cartographer_ros | `ros2` | `7433452` |

## cartographer.patch: build error with the newer abseil

**Problem:** Ubuntu 26.04 ships abseil 20260107, which dropped the old unprefixed
thread-safety macros (`GUARDED_BY`, `EXCLUSIVE_LOCKS_REQUIRED`, `LOCKS_EXCLUDED`).
Cartographer still uses them in its public headers, so it does not compile.

**Change:**

- adds `cartographer/common/absl_compat.h`, which maps each old macro to its `ABSL_`
  version (only if not already defined);
- `CMakeLists.txt`: force-includes that header (`-include`) as a PUBLIC compile option,
  so `cartographer_ros` and anything else that includes Cartographer headers gets it too.

## cartographer_ros.patch: node aborts at start

**Problem:** `cartographer_node` stopped right away with gflags' "flag defined more than
once". `node_main.cpp` and `assets_writer_main.cpp` define flags such as
`configuration_directory` that `offline_node.cpp` in the shared `cartographer_ros`
library already defines, and both copies are loaded.

**Change:** in those two files, the flags the library already has are declared
(`DECLARE_*`) instead of defined (`DEFINE_*`): `configuration_directory`,
`collect_metrics`, `load_state_filename`, `load_frozen_state`, `save_state_filename`,
`bag_filenames`, `use_bag_transforms`. The flags only these programs use stay defined.

## Applying them

```bash
mkdir -p ~/carto_ws/src && cd ~/carto_ws/src
git clone -b ros2 https://github.com/ros2/cartographer.git
git clone -b ros2 https://github.com/ros2/cartographer_ros.git
git -C cartographer checkout 1489fc9
git -C cartographer_ros checkout 7433452

# check first, then apply
git -C cartographer apply --check ~/workspaces/ros_ws/patches/cartographer.patch
git -C cartographer_ros apply --check ~/workspaces/ros_ws/patches/cartographer_ros.patch
git -C cartographer apply ~/workspaces/ros_ws/patches/cartographer.patch
git -C cartographer_ros apply ~/workspaces/ros_ws/patches/cartographer_ros.patch
git -C cartographer status --short       # M CMakeLists.txt, ?? cartographer/common/absl_compat.h
git -C cartographer_ros status --short   # M .../assets_writer_main.cpp, M .../node_main.cpp
```

Then build as in step 2 of the top `README.md`. To undo: `git -C <repo> checkout .` and
delete `cartographer/common/absl_compat.h`.

On a newer upstream commit `apply --check` may fail; then make the same changes by hand.
Both patches were checked to apply cleanly to the commits above on 2026-12-29.

## Not a patch: the abseil deadlock check

On the Pi, abseil's mutex deadlock detector killed `cartographer_node` after about 30 s on
what looks like a false alarm. Instead of patching Cartographer, `tb3_cartographer` builds
`libabsl_deadlock_off.so`, which turns that check off when loaded, and
`cartographer.launch.py` preloads it (`LD_PRELOAD`) into both Cartographer nodes.
The trade-off: a real deadlock would now hang silently instead of aborting.
