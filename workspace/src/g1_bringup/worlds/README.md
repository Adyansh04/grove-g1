# worlds

Floor plans that `tools/build_world.py` turns into simulator worlds, for the semantic map and
camera-coverage exploration:

| World | Size | What it tests |
|---|---|---|
| `studio` | 9.6 by 6.4 m, three rooms | A small flat for quick runs, explored in about five minutes: a living room and a kitchen in one open space, a bedroom through a door, a laden table with free floor to move it to, twin mugs, chairs and nightstands, and a box behind the wardrobe. |
| `apartment` | 20 by 12 m, six rooms | Five furnished rooms off a hallway, all of them rectangles. |
| `home` | 14 by 10 m, seven rooms, about 130 m² | An irregular flat: an L-shaped living room with its kitchen in the arm, a 45° bay wall, a corridor bent round a cut corner, a study alcove behind a 2 m opening, a bathroom seen from its door and an L-shaped office. |
| `warehouse` | 24 by 19 m and 5 m high, three rooms | A hall of shelving and pallet racks with 2.2 to 4 m aisles, pallets of boxes, a forklift, a pallet jack, columns, a loading dock, and a walled office and break room. Many objects look alike, the hall's zones have no walls between them, and the top shelves are above the cameras. |
| `house_097`, `house_185`, `house_186`, `house_187`, `house_189` | 44 to 62 m², two or three rooms | Homes and a practice from SceneSmith's example scenes: 38 to 54 things in each that nobody here chose or placed, pictures and mirrors on the walls among them. |

```bash
./scripts/setup-world-assets.sh    # on the host, once
ros2 launch g1_bringup bringup.launch.py world:=home mode:=localization nav:=true
```

## Files

| File | |
|---|---|
| `<world>.yaml` | The floor plan: rooms, walls, doorways, lights, and each prop's asset and pose. The one file to edit. |
| `<world>.truth.yaml` | Ground truth for scoring: room polygons and types, doorways, and for each object its label, synonyms, room, bounding box, support, and whether one of the standing robot's cameras (head and chest, from `g1_description`'s `cameras.yaml`) can see it from anywhere it can reach. |
| `../mjcf/g1_<world>_scene.xml` | The scene. Asset paths start with `@GROVE_ASSETS@/`, which `sim.launch.py` replaces with `$GROVE_ASSETS_DIR` (default `/root/workspace/assets`) when it stages the scene. |
| `../config/sim_sensors_<world>.yaml` | `sim_sensors.yaml` with every prop in `object_bodies`. `sim.launch.py` takes `sim_sensors_<world>.yaml` when one exists. |
| `../../g1_navigation/maps/<world>.{pgm,yaml}` | The occupancy grid, which localization picks for `world:=<world>`. |

`actors/<name>.yaml` says who walks through a world while it runs, and where;
`../mjcf/actors/<name>.xml` is generated from it, and `actors:=<name>` adds it to the scene. See
[Somebody walking](#somebody-walking).

All but the plans are generated. The meshes and textures are not committed. `setup-world-assets.sh`
fetches them into `workspace/assets/` (115 MB, plus a 361 MB download cache that can be deleted)
through `tools/world_assets.py`. It runs that in a host venv at `~/ref/grove-worldgen`, which it
creates if missing.

The models come from Poly Haven, Google Scanned Objects, NVIDIA's kitchen set and, for the
warehouse's racks, pallets and vehicles and the home's toilet and sinks, OpenRobotics' models on
Gazebo Fuel. The houses' furniture is SceneSmith's, and is fetched only with
`setup-world-assets.sh --houses`: 0.9 GB, read straight out of the houses' archives of 6 GB. Every
model becomes one OBJ per material and 1K diffuse PNGs:

- In metres, Z up.
- Origin at the centre of its footprint on the floor.
- Front facing -y.
- At most 20k triangles per mesh.

`workspace/assets/manifest.yaml` records each one's source, licence and bounding box.

## Somebody walking

An actor is a body the simulator moves along a path: a model from the manifest (`asset`), or a
person of simple shapes (`figure: person`, `top` for the colour of their clothes). Each point of the
path has the place (x, y), how long they wait there (s) and how fast they go on (m/s); `round: true`
starts over at the end. They walk facing the way they go, the cameras and the LiDAR see them, and
they push what they walk into: keep the path out of the robot's.

```bash
~/ref/grove-worldgen/.venv/bin/python workspace/src/g1_bringup/tools/build_world.py --actors workspace/src/g1_bringup/worlds/actors/apartment_person.yaml
ros2 launch g1_bringup bringup.launch.py world:=apartment actors:=apartment_person mode:=localization nav:=true
```

The builder refuses a path that touches a wall or a thing. In MuJoCo an actor is a
[mocap body](https://mujoco.readthedocs.io/en/stable/modeling.html#cmocap), which nothing moves but
the simulator: `simulate/src/scripted_motion.cc` in our fork of `unitree_mujoco` sets its place from
the `path_<body>` numbers in the scene.

## Floor plans to try the map editor on

`tools/build_world.py --draw` draws a world as an architect might have, with each room's name in it,
for the [map editor](../../canopy/editor/doc/guide.md)'s **Floor plan…**. With `--wall-shift` each
wall is 5 cm up to that far from where it stands, as buildings differ from their plans:

```bash
~/ref/grove-worldgen/.venv/bin/python workspace/src/g1_bringup/tools/build_world.py \
    --plan workspace/src/g1_bringup/worlds/home.yaml --draw home.svg --wall-shift 0.3
```

## Regenerating

After editing a plan or an asset, for the apartment (the default plan) and the others:

```bash
~/ref/grove-worldgen/.venv/bin/python workspace/src/g1_bringup/tools/build_world.py
~/ref/grove-worldgen/.venv/bin/python workspace/src/g1_bringup/tools/build_world.py --plan workspace/src/g1_bringup/worlds/home.yaml
~/ref/grove-worldgen/.venv/bin/python workspace/src/g1_bringup/tools/build_world.py --plan workspace/src/g1_bringup/worlds/warehouse.yaml
```

A house's plan is itself generated, by `tools/import_house.py` from the house's archive
(`House/scene_<number>.tar` of the
[example scenes](https://huggingface.co/datasets/nepfaff/scenesmith-example-scenes)). It keeps the
furniture as it stands, enlarges the rooms so that the robot can walk between it, and leaves the
walls and doors to the builder:

```bash
python3 workspace/src/g1_bringup/tools/import_house.py scene_185.tar --name house_185
```

The output is deterministic, so an unchanged plan gives byte-identical files. Commit a world's five
files together. The builder also prints, for each room, the share of its free floor the standing
robot reaches from the spawn point, 0.45 m clear of anything in the scan: a room it can only look
into, such as the home's study alcove, shows 0%, and a low share flags furniture in its way. The map is rasterised from the scene, so a stale map would be a map of another world.

## How the scene is built

- Walls are centrelines at any angle: one along x or y is a plain box, any other a box turned to
  its line. The outline is a `[[x0, y0], [x1, y1]]` rectangle or a polygon of its corners, and
  adds its edges as outer walls. A room is a `rect` or a `polygon`, which the truth file keeps.
- `pillars` are columns of the building, drawn like walls and left out of the ground truth.
- The LiDAR sweep sees geom group 2 only. The camera draws groups 0 to 2.
- Each prop is a static body with its textured meshes in group 1 and one bounding box in group 2. The box is what the LiDAR hits, the robot collides with and the simulator sizes ground truth from.
- The box is never drawn. `mj_ray` checks its material's alpha, which is 1, while the renderer skips a geom whose own rgba alpha is 0.
- A 360x32 sweep, timed on the host with a stand-in for the robot's geoms, takes 11 to 12 ms this way. It takes 22 to 32 ms with the meshes in group 2, and 9 to 11 ms in the facility.
- MuJoCo 3.3.6 smears a 2D texture across the vertical faces of a box. So walls are plain group 2 boxes dressed with textured group 1 planes, and the counter's carcass is untextured.
- Poses are quaternions. `g1_29dof.xml` sets `angle="radian"` for the whole model, so an `euler` in degrees would be read as radians.
- The renderer honours eight lights and the headlight takes one, so a plan has seven.
- Doors are at least 1.2 m. The robot is 0.9 m across, and Nav2 would not plan through a 1.0 m door.

## The apartment

- `book_2` sits on a tier at 1.66 m, above the head camera's view. Only the chest camera, whose view rises 9° above the horizon, sees it, from 4.0 to 4.5 m away. So a head-only run cannot map it.
- `crate_2`, 0.25 m tall, is below the 2D scan band, so it is missing from the map.
- Six props move, each `free:` in the plan: `mug_4`, the small mug on the dining table's east end, and five things the robot is meant to find by asking SAM 3.1 for them, none of them in the kept map: `box_1` on the kitchen counter, `toy_elephant_1` on the TV cabinet, `action_figure_1` on the bedroom nightstand, `toy_dinosaur_1` on the second nightstand (`nightstand_2`, the bed's other side) and `toy_robot_1` on the office desk, 0.4 m in from its east end so a push cannot tip it off. On the simulator's renders SAM 3.1 found each at 0.74 to 0.95 by a plain phrase (small box, toy elephant, action figure, green toy, toy robot). Each gets:
  - A free joint and one group 2 collision box instead of the proxy.
  - `contype 3` so the fingers touch it (every other prop is `contype 1`, which they pass through).
  - Its mass, 60 to 124 g.
  - Two carry welds, one per palm, which `grasp_weld` engages while the thumb and a finger touch it.
- The mug's mesh is `mug_1`'s at `scale: 0.6`, 55 mm across so the hand closes round it. The box under it is square because a cylinder on a box rocks in MuJoCo.
- `tray_1`, a scanned wooden desk organizer, sits on the office desk to put things in. Its floor and walls are boxes with `hidden: true`, which collide and reach the LiDAR like a proxy but are never drawn, so an object placed in it rests inside the mesh the camera sees. SAM 3.1 finds it as "wooden tray" (0.92 to 0.94).
- `dining_table_1` has `proxy_height: 0.706`. Its proxy would otherwise reach the cloth's relief at 0.76 m, and the mug would rest above the top it is drawn on.
- `missions/pick_and_place_apartment.xml` in g1_orchestration carries the mug from the table to the tray.

## The home

- The living room is one L-shaped room in the ground truth: its kitchen arm has a tiled floor but
  no wall, and the dining table stands where the two halves meet.
- The study alcove opens onto the living room through a 2 m gap, the corridor and the hall through
  1.4 and 1.6 m ones. A segmenter that splits rooms at narrowings has to find the alcove; one that
  splits at doors alone may merge it.
- The bathroom is 1.9 by 2.7 m inside, with a toilet and a vanity: little room for the robot,
  which can map it from the corridor through its door.
- The vanity is built in the plan: a painted cabinet of boxes with Fuel's wall basin on it.

## The warehouse

- Walls are 0.2 m thick and 5 m high. The pallet racks have one beam level, at 3.0 m, above both
  cameras' views, so their pallets stand on the floor under the beams.
- `cardboard_box_11` is on a shelving unit's top shelf, 2.3 m up: the world's unobservable object.
- Poly Haven's roller door is an open frame, so each dock door closes it with a grey panel, a box
  that the LiDAR sees as the door.
- `pallet_8` stands on `pallet_7`, an empty stack.

## Credits

Poly Haven assets are CC0. NVIDIA's kitchen set, Google Scanned Objects and OpenRobotics' Gazebo
Fuel models are CC BY 4.0. The houses are houses 97, 185, 186, 187 and 189 of
[SceneSmith](https://scenesmith.github.io/)'s
[example scenes](https://huggingface.co/datasets/nepfaff/scenesmith-example-scenes) by Nicholas
Pfaff et al., Apache 2.0.

| Asset | Author | Source | Licence |
|---|---|---|---|
| `ph_armchair_01` Arm Chair 01 | Kirill Sannikov | [Poly Haven](https://polyhaven.com/a/ArmChair_01) | CC0 1.0 |
| `ph_cardboard_box_01` Cardboard Box 01 | Rahul Chaudhary | [Poly Haven](https://polyhaven.com/a/cardboard_box_01) | CC0 1.0 |
| `ph_classic_nightstand_01` Classic Nightstand 01 | Kirill Sannikov | [Poly Haven](https://polyhaven.com/a/ClassicNightstand_01) | CC0 1.0 |
| `ph_dining_chair_02` Dining Chair 02 | James Ray Cock | [Poly Haven](https://polyhaven.com/a/dining_chair_02) | CC0 1.0 |
| `ph_dining_table` Dining Table | Aron Łyczek | [Poly Haven](https://polyhaven.com/a/dining_table) | CC0 1.0 |
| `ph_gothic_bed_01` Gothic Bed 01 | Kirill Sannikov | [Poly Haven](https://polyhaven.com/a/GothicBed_01) | CC0 1.0 |
| `ph_gothic_cabinet_01` Gothic Cabinet 01 | Kirill Sannikov | [Poly Haven](https://polyhaven.com/a/GothicCabinet_01) | CC0 1.0 |
| `ph_metal_office_desk` Metal Office Desk | Ulan Cabanilla | [Poly Haven](https://polyhaven.com/a/metal_office_desk) | CC0 1.0 |
| `ph_modern_arm_chair_01` Modern Arm Chair 01 | Vibrant Nordic | [Poly Haven](https://polyhaven.com/a/modern_arm_chair_01) | CC0 1.0 |
| `ph_modern_coffee_table_01` Modern Coffee Table 01 | Amin | [Poly Haven](https://polyhaven.com/a/modern_coffee_table_01) | CC0 1.0 |
| `ph_modern_wooden_cabinet` Modern Wooden Cabinet | Patrik Pangerl | [Poly Haven](https://polyhaven.com/a/modern_wooden_cabinet) | CC0 1.0 |
| `ph_plastic_crate_02` Plastic Crate 02 | Fabi_G | [Poly Haven](https://polyhaven.com/a/plastic_crate_02) | CC0 1.0 |
| `ph_potted_plant_01` Potted Plant 01 | Rico Cilliers | [Poly Haven](https://polyhaven.com/a/potted_plant_01) | CC0 1.0 |
| `ph_potted_plant_02` Potted Plant 02 | Rico Cilliers | [Poly Haven](https://polyhaven.com/a/potted_plant_02) | CC0 1.0 |
| `ph_school_chair_01` School Chair 01 | Ethan Place | [Poly Haven](https://polyhaven.com/a/SchoolChair_01) | CC0 1.0 |
| `ph_sofa_02` Sofa 02 | Kirill Sannikov | [Poly Haven](https://polyhaven.com/a/sofa_02) | CC0 1.0 |
| `ph_steel_frame_shelves_01` Steel Frame Shelves 01 | James Ray Cock | [Poly Haven](https://polyhaven.com/a/steel_frame_shelves_01) | CC0 1.0 |
| `ph_steel_frame_shelves_03` Steel Frame Shelves 03 | Ulan Cabanilla | [Poly Haven](https://polyhaven.com/a/steel_frame_shelves_03) | CC0 1.0 |
| `ph_television_01` Television 01 | Gabriel Radić | [Poly Haven](https://polyhaven.com/a/Television_01) | CC0 1.0 |
| `ph_vintage_day_bed` Vintage Day Bed | Aron Łyczek | [Poly Haven](https://polyhaven.com/a/vintage_day_bed) | CC0 1.0 |
| `ph_wooden_bookshelf_worn` Wooden Bookshelf Worn | Ulan Cabanilla | [Poly Haven](https://polyhaven.com/a/wooden_bookshelf_worn) | CC0 1.0 |
| `ph_wooden_crate_02` Wooden Crate 02 | James Ray Cock, Jurita Burger | [Poly Haven](https://polyhaven.com/a/wooden_crate_02) | CC0 1.0 |
| `ph_wooden_display_shelves_01` Wooden Display Shelves 01 | James Ray Cock | [Poly Haven](https://polyhaven.com/a/wooden_display_shelves_01) | CC0 1.0 |
| `tex_concrete_floor` Concrete Floor Worn 001 | Dimitrios Savva, Rico Cilliers | [Poly Haven](https://polyhaven.com/a/concrete_floor_worn_001) | CC0 1.0 |
| `tex_floor_tiles` Floor Tiles 06 | Rob Tuytel | [Poly Haven](https://polyhaven.com/a/floor_tiles_06) | CC0 1.0 |
| `tex_laminate_floor` Laminate Floor 02 | Charlotte Baglioni, Dario Barresi | [Poly Haven](https://polyhaven.com/a/laminate_floor_02) | CC0 1.0 |
| `tex_marble` Marble 01 | Rob Tuytel | [Poly Haven](https://polyhaven.com/a/marble_01) | CC0 1.0 |
| `tex_plaster_wall` Plastered Wall | Amal Kumar | [Poly Haven](https://polyhaven.com/a/plastered_wall) | CC0 1.0 |
| `nv_cabinet_door_002` CabinetDoorPanel002 | NVIDIA | [NVIDIA Kitchen MJCF](https://huggingface.co/datasets/nvidia/PhysicalAI-Robotics-Manipulation-Objects-Kitchen-MJCF/blob/main/fixtures_lightwheel/cabinets.zip) | CC BY 4.0 |
| `nv_kettle_005` ElectricKettle005 | NVIDIA | [NVIDIA Kitchen MJCF](https://huggingface.co/datasets/nvidia/PhysicalAI-Robotics-Manipulation-Objects-Kitchen-MJCF/blob/main/fixtures_lightwheel/electric_kettles.zip) | CC BY 4.0 |
| `nv_microwave_043` Microwave043 | NVIDIA | [NVIDIA Kitchen MJCF](https://huggingface.co/datasets/nvidia/PhysicalAI-Robotics-Manipulation-Objects-Kitchen-MJCF/blob/main/fixtures_lightwheel/microwaves.zip) | CC BY 4.0 |
| `nv_refrigerator_040` Refrigerator040 | NVIDIA | [NVIDIA Kitchen MJCF](https://huggingface.co/datasets/nvidia/PhysicalAI-Robotics-Manipulation-Objects-Kitchen-MJCF/blob/main/fixtures_lightwheel/fridges.zip) | CC BY 4.0 |
| `nv_stove_066` Stove066 | NVIDIA | [NVIDIA Kitchen MJCF](https://huggingface.co/datasets/nvidia/PhysicalAI-Robotics-Manipulation-Objects-Kitchen-MJCF/blob/main/fixtures_lightwheel/stoves.zip) | CC BY 4.0 |
| `gso_alarm_clock` Crosley Alarm Clock Vintage Metal | Google Research | [GSO, MJCF by Kevin Zakka](https://github.com/kevinzakka/mujoco_scanned_objects/tree/main/models/Crosley_Alarm_Clock_Vintage_Metal) | CC BY 4.0 |
| `gso_book` Eat to Live The Amazing NutrientRich... | Google Research | [GSO, MJCF by Kevin Zakka](https://github.com/kevinzakka/mujoco_scanned_objects/tree/main/models/Eat_to_Live_The_Amazing_NutrientRich_Program_for_Fast_and_Sustained_Weight_Loss_Revised_Edition_Book) | CC BY 4.0 |
| `gso_bowl_room_essentials` Room Essentials Bowl Turquiose | Google Research | [GSO, MJCF by Kevin Zakka](https://github.com/kevinzakka/mujoco_scanned_objects/tree/main/models/Room_Essentials_Bowl_Turquiose) | CC BY 4.0 |
| `gso_bowl_threshold` Threshold Bead Cereal Bowl White | Google Research | [GSO, MJCF by Kevin Zakka](https://github.com/kevinzakka/mujoco_scanned_objects/tree/main/models/Threshold_Bead_Cereal_Bowl_White) | CC BY 4.0 |
| `gso_laptop` Travel Mate P series Notebook | Google Research | [GSO, MJCF by Kevin Zakka](https://github.com/kevinzakka/mujoco_scanned_objects/tree/main/models/Travel_Mate_P_series_Notebook) | CC BY 4.0 |
| `gso_mug_ace` ACE Coffee Mug Kristen 16 oz cup | Google Research | [GSO, MJCF by Kevin Zakka](https://github.com/kevinzakka/mujoco_scanned_objects/tree/main/models/ACE_Coffee_Mug_Kristen_16_oz_cup) | CC BY 4.0 |
| `gso_mug_cole` Cole Hardware Mug Classic Blue | Google Research | [GSO, MJCF by Kevin Zakka](https://github.com/kevinzakka/mujoco_scanned_objects/tree/main/models/Cole_Hardware_Mug_Classic_Blue) | CC BY 4.0 |
| `gso_mug_room_essentials` Room Essentials Mug White Yellow | Google Research | [GSO, MJCF by Kevin Zakka](https://github.com/kevinzakka/mujoco_scanned_objects/tree/main/models/Room_Essentials_Mug_White_Yellow) | CC BY 4.0 |
| `gso_wastebasket` Hefty Waste Basket Decorative Bronze... | Google Research | [GSO, MJCF by Kevin Zakka](https://github.com/kevinzakka/mujoco_scanned_objects/tree/main/models/Hefty_Waste_Basket_Decorative_Bronze_85_liter) | CC BY 4.0 |
| `gso_toy_robot` Android Figure Orange | Google Research | [GSO, MJCF by Kevin Zakka](https://github.com/kevinzakka/mujoco_scanned_objects/tree/main/models/Android_Figure_Orange) | CC BY 4.0 |
| `gso_action_figure` Nintendo Mario Action Figure | Google Research | [GSO, MJCF by Kevin Zakka](https://github.com/kevinzakka/mujoco_scanned_objects/tree/main/models/Nintendo_Mario_Action_Figure) | CC BY 4.0 |
| `gso_toy_dinosaur` Nintendo Yoshi Action Figure | Google Research | [GSO, MJCF by Kevin Zakka](https://github.com/kevinzakka/mujoco_scanned_objects/tree/main/models/Nintendo_Yoshi_Action_Figure) | CC BY 4.0 |
| `gso_serum_box` Perricone MD Vitamin C Ester Serum | Google Research | [GSO, MJCF by Kevin Zakka](https://github.com/kevinzakka/mujoco_scanned_objects/tree/main/models/Perricone_MD_Vitamin_C_Ester_Serum) | CC BY 4.0 |
| `gso_toy_elephant` Elephant | Google Research | [GSO, MJCF by Kevin Zakka](https://github.com/kevinzakka/mujoco_scanned_objects/tree/main/models/Elephant) | CC BY 4.0 |
| `gso_organizer_tray` Design Ideas Drawer Store Organizer | Google Research | [GSO, MJCF by Kevin Zakka](https://github.com/kevinzakka/mujoco_scanned_objects/tree/main/models/Design_Ideas_Drawer_Store_Organizer) | CC BY 4.0 |
| `fuel_bathroom_sink` BathroomSink | OpenRobotics | [Gazebo Fuel](https://app.gazebosim.org/OpenRobotics/fuel/models/BathroomSink) | CC BY 4.0 |
| `fuel_forklift` Forklift | OpenRobotics | [Gazebo Fuel](https://app.gazebosim.org/OpenRobotics/fuel/models/Forklift) | CC BY 4.0 |
| `fuel_kitchen_sink` KitchenSink | OpenRobotics | [Gazebo Fuel](https://app.gazebosim.org/OpenRobotics/fuel/models/KitchenSink) | CC BY 4.0 |
| `fuel_pallet` Pallet_Standard | OpenRobotics | [Gazebo Fuel](https://app.gazebosim.org/OpenRobotics/fuel/models/Pallet_Standard) | CC BY 4.0 |
| `fuel_pallet_jack` Pallet_Jack | OpenRobotics | [Gazebo Fuel](https://app.gazebosim.org/OpenRobotics/fuel/models/Pallet_Jack) | CC BY 4.0 |
| `fuel_pallet_rack` Pallet_Rack | OpenRobotics | [Gazebo Fuel](https://app.gazebosim.org/OpenRobotics/fuel/models/Pallet_Rack) | CC BY 4.0 |
| `fuel_storage_rack` StorageRack | OpenRobotics | [Gazebo Fuel](https://app.gazebosim.org/OpenRobotics/fuel/models/StorageRack) | CC BY 4.0 |
| `fuel_toilet` Toilet | OpenRobotics | [Gazebo Fuel](https://app.gazebosim.org/OpenRobotics/fuel/models/Toilet) | CC BY 4.0 |
| `ph_coffee_table_round_01` Coffee Table Round 01 | Ulan Cabanilla | [Poly Haven](https://polyhaven.com/a/coffee_table_round_01) | CC0 1.0 |
| `ph_drawer_cabinet` Drawer Cabinet | Ulan Cabanilla | [Poly Haven](https://polyhaven.com/a/drawer_cabinet) | CC0 1.0 |
| `ph_fire_extinguisher_01` Korean Fire Extinguisher 01 | UM JOORIN | [Poly Haven](https://polyhaven.com/a/korean_fire_extinguisher_01) | CC0 1.0 |
| `ph_industrial_storage_cart` Industrial Storage Cart | Jule Bielitz | [Poly Haven](https://polyhaven.com/a/industrial_storage_cart) | CC0 1.0 |
| `ph_mid_century_lounge_chair` Mid Century Lounge Chair | Kuutti Siitonen | [Poly Haven](https://polyhaven.com/a/mid_century_lounge_chair) | CC0 1.0 |
| `ph_painted_wooden_nightstand` Painted Wooden Nightstand | Kirill Sannikov | [Poly Haven](https://polyhaven.com/a/painted_wooden_nightstand) | CC0 1.0 |
| `ph_plastic_crate_01` Plastic Crate 01 | PierreB3D | [Poly Haven](https://polyhaven.com/a/plastic_crate_01) | CC0 1.0 |
| `ph_plastic_monobloc_chair_01` Plastic Monobloc Chair 01 | Kuutti Siitonen | [Poly Haven](https://polyhaven.com/a/plastic_monobloc_chair_01) | CC0 1.0 |
| `ph_rollershutter_door` Rollershutter Door | MP | [Poly Haven](https://polyhaven.com/a/rollershutter_door) | CC0 1.0 |
| `ph_round_wooden_table_01` Round Wooden Table 01 | Ulan Cabanilla | [Poly Haven](https://polyhaven.com/a/round_wooden_table_01) | CC0 1.0 |
| `ph_side_table_01` Side Table 01 | James Ray Cock | [Poly Haven](https://polyhaven.com/a/side_table_01) | CC0 1.0 |
| `ph_sofa_03` Sofa 03 | Fran Calvente | [Poly Haven](https://polyhaven.com/a/sofa_03) | CC0 1.0 |
| `ph_steel_frame_shelves_02` Steel Frame Shelves 02 | James Ray Cock | [Poly Haven](https://polyhaven.com/a/steel_frame_shelves_02) | CC0 1.0 |
| `ph_wicker_basket_01` Wicker Basket 01 | Kuutti Siitonen | [Poly Haven](https://polyhaven.com/a/wicker_basket_01) | CC0 1.0 |
| `ph_wooden_crate_01` Wooden Crate 01 | James Ray Cock | [Poly Haven](https://polyhaven.com/a/wooden_crate_01) | CC0 1.0 |
| `ph_wooden_table_01` Wooden Table 01 | Ethan Place | [Poly Haven](https://polyhaven.com/a/WoodenTable_01) | CC0 1.0 |
| `tex_hangar_concrete_floor` Hangar Concrete Floor | Dimitrios Savva | [Poly Haven](https://polyhaven.com/a/hangar_concrete_floor) | CC0 1.0 |
| `tex_interior_tiles` Interior Tiles | Charlotte Baglioni | [Poly Haven](https://polyhaven.com/a/interior_tiles) | CC0 1.0 |
| `tex_painted_plaster_wall` Painted Plaster Wall | Amal Kumar | [Poly Haven](https://polyhaven.com/a/painted_plaster_wall) | CC0 1.0 |
| `tex_precast_concrete_wall` Precast Concrete Wall | Dimitrios Savva | [Poly Haven](https://polyhaven.com/a/precast_concrete_wall) | CC0 1.0 |
| `tex_wood_floor_worn` Wood Floor Worn | Dimitrios Savva | [Poly Haven](https://polyhaven.com/a/wood_floor_worn) | CC0 1.0 |
