# tb3_waffle_basic

ROS 2 Lyrical workspace for a TurtleBot3 Waffle Pi with OpenManipulator-X.

| Package | What it does |
|---|---|
| `src/bringup` | our drive (OpenCR, wheels + arm) and teleop nodes, URDF, launch |
| `src/coin_d4_driver` | ROBOTIS COIN D4 (LDS-03) LiDAR driver |
| `src/cartographer` | mapping with Cartographer |
| `src/nav2` (`tb3_nav2`) | Nav2 on a saved map: AMCL, NavFn A*, MPPI behind a rotation shim |
| `maps/` | saved maps |
| `nav2waypoints/` | waypoints for checking Nav2 |

Start with `src/bringup/README.md`, then `src/nav2/README.md`.

```bash
colcon build --symlink-install
```
