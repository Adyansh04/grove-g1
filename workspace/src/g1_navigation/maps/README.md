# maps

One occupancy grid per world that has a map. `localization.launch.py` picks the one for `world:=`:

- `facility` for `navigation`.
- `apartment`, `home`, `studio`, `warehouse` and `house_<number>` for the worlds of those names.
- `facility` for anything else.

`facility` is the `navigation` world (`g1_navigation_scene.xml`), mapped with `mode:=mapping`. It is
361 by 359 cells at 5 cm, origin `[-9.05, -8.96]`. It covers the 18 by 18 m facility with all four
rooms, the doorways, the shelving, the workbench and the pillars.

The others are rasterized from their scenes by `g1_bringup`'s `tools/build_world.py` instead of
mapped, as a scan would show them: the outlines of walls and furniture occupied, what is behind them
unknown. Furniture drawn solid would let AMCL drift into it (0.12 m off in the studio against 0.05 m).
See [worlds/README.md](../../g1_bringup/worlds/README.md).

| Map | Cells at 5 cm | Origin |
|---|---|---|
| `apartment` | 420 by 260 | `[-5.5, -6.5]` |
| `home` | 300 by 220 | `[-6.5, -5.5]` |
| `studio` | 212 by 148 | `[-5.1, -3.7]` |
| `warehouse` | 500 by 430 | `[-4.5, -8.0]` |

## Only the occupancy grid is committed

`map_saver_cli` writes `facility.pgm` and `facility.yaml`. slam_toolbox's serialized pose graph,
which its `localization` mode needs, comes out at 33 MB for this map against 130 KB for the grid.
So localization runs on `nav2_map_server` and AMCL instead.

## Regenerating the facility map

```bash
ros2 launch g1_bringup bringup.launch.py mode:=mapping
# drive the robot through all four rooms, then:
ros2 run nav2_map_server map_saver_cli -f /root/workspace/src/g1_navigation/maps/facility
```

Re-map whenever `g1_bringup`'s `g1_navigation_scene.xml` changes. Nothing checks that a map still
matches its scene. A stale map shows up as Nav2 planning through walls that moved.
