# Exploring a building and asking what is where

The world model builds on the SLAM map: rooms and doorways, the objects in each room, and how much
of every room the cameras have seen. It is canopy (`workspace/src/canopy`, its own repository),
which `g1_bringup/launch/world_model.launch.py` wires to the G1's topics. An exploration tree walks
the robot through the building until the camera has seen what it can. Missions then name their
targets ("the dustbin in the office") instead of carrying coordinates.

`./scripts/demos/world-model.sh <mock|real|search|patrol|editor>` tears down any stack left running,
then opens a section's commands at once, in split panes of tilix (a window each in another
terminal). `world:=home`, or any world of the table below, picks another building than the
apartment; each keeps its world in `data/worlds/<world>`, which the next run resumes (a world an
older canopy saved is refused with the command that upgrades it). `stop` ends it, and `--print`
lists the commands instead. Other arguments after the section, such as `rviz:=false` or
`strategy:=two_pass`, go to both launches.

https://github.com/user-attachments/assets/ea1e355c-df28-4d11-b519-77a570908792

*A home nobody has mapped, explored with SAM 3.1 on the head and chest cameras.*

## In simulation, with ground-truth masks

These worlds come with a ground-truth file for scoring, `g1_bringup/worlds/<world>.truth.yaml`:

| World | Rooms | Objects | What it tests |
|---|---|---|---|
| `studio` | 3 | 31 | a small flat for quick runs, explored in six minutes: a living room and kitchen in one open space, a laden table with room to move it, twins, things that hide others |
| `apartment` | 6 | 52 | rooms off one hallway, furnished |
| `home` | 7 | 57 | an irregular flat: L-shaped and angled rooms, an open kitchen, a bent corridor |
| `warehouse` | 3 | 83 | a hall of racks and pallets with a loading dock, a break room and an office |
| `house_097`, `house_185`, `house_186`, `house_187`, `house_189` | 2 or 3 | 38 to 54 | homes and a practice from SceneSmith's example scenes, which nobody here furnished |

Fetch their assets once on the host (about 0.4 GB, and 0.9 GB more with `--houses`; nothing is
committed):

```bash
./scripts/setup-world-assets.sh --houses
```

Then, inside the container:

```bash
ros2 launch g1_bringup bringup.launch.py mode:=mapping nav:=true world:=apartment headless:=true \
  arms_at_sides:=true cameras:=head,chest
ros2 launch g1_bringup world_model.launch.py world_dir:=/root/data/worlds/apartment detector:=mock \
  rviz:=true cameras:=head,chest
ros2 run g1_orchestration g1_bt_executor --ros-args \
  -p tree_file:=$(ros2 pkg prefix g1_orchestration)/share/g1_orchestration/trees/explore.xml
```

- `detector:=mock` starts a mock detector per camera, which cuts masks from simulator ground
  truth. A run then scores the mapping rather than a detector on renders, and needs no GPU or model
  server. It looks for every label in `g1_bringup/worlds/apartment.truth.yaml`, each matching every
  numbered body of that class: "chair" finds `chair_1` to `chair_5`, while `armchair_1` is an
  armchair.
- `arms_at_sides:=true` hangs the arms beside the thighs. At zero the forearms point forward into
  both cameras' views, and a real detector maps the hands.

With `mode:=mapping` there is no map to start from. `explore.xml` asks canopy for one viewpoint
after another, in the order of canopy's default strategy, `room_by_room`:

1. It walks to frontiers while slam_toolbox builds a map. With `mode:=localization`, which uses
   the committed map, this pass ends at once.
2. It takes the rooms one at a time: a look around on entering, then viewpoints until the camera
   has seen the room, then on to the room behind the nearest doorway. A room SLAM grows by more
   than a fifth after it was done is taken again.
3. It looks into the pockets of unknown left inside the building, such as the corner behind a
   wardrobe, from the few spots that see them, so the floor plan's walls close there too.
4. It saves the world.

`world_model.launch.py strategy:=two_pass` sees the whole building in one camera pass instead of
room by room.

`ask_world.py` scores the map by what it is for: up to 50 questions made from the world's truth (is
there a mug, how many chairs, which room is the sofa in, where is it, what stands on the table),
answered through canopy's services and counted by kind. It needs a run on the world's committed map
(`mode:=localization`), which shares the truth's frame:

```bash
ros2 run g1_bringup ask_world.py studio
ros2 run g1_bringup ask_world.py studio --moved 'coffee_table_1:1.5,0'   # a run with move_bodies
```

With `--moved` it also asks where the moved things are, and whether they are still known as the same
ones.

To look for one thing rather than map everything, the `SearchFor` skill uses canopy's
`target_search`: it looks at each likely match up close, then searches the rooms the thing is
likeliest in, and reports a find once a close look sees it again. NervROS sends it as a mission;
the demo runs it on its own:

```bash
./scripts/demos/world-model.sh search world:=warehouse target:=forklift
```

It starts from the world `mock` saved for that building, if there is one, and the masks are the
mock's, so the target is a label of the world's truth file. `world_dir:=` searches a building
canopy has never seen.

When furniture moves between runs, a patrol finds it again under its old id. `patrol` moves pieces
before the simulator starts (`move_bodies:=coffee_table_1:2.5,2.45;...`, in metres; the apartment
moves its coffee table and an armchair when none are given), resumes the world `mock` saved and
walks every room with canopy's `reverify` strategy:

```bash
./scripts/demos/world-model.sh mock                # once: explore and save the apartment
./scripts/demos/world-model.sh patrol
```

NervROS sends the robot on the same patrol when asked whether anything changed
([Exploring](nervros.md#exploring-watching-the-map-fill-in)).

A pane prints canopy's `/canopy/object_events`: a piece seen at its new place, once two looks at
its old place have found it gone, is reported `moved` and keeps its id.

Before each walk and each turn the tree runs `StepClear`. Nav2 will not move a robot with furniture
inside its 0.45 m circle, and the gait's drift can leave it there, so `g1_base_approach` first steps
it a few centimetres clear. When the robot is already clear it does nothing.

`rviz:=true` opens the world model's own view:

- each room tinted and named with how much of it the camera has seen, and the doorways;
- object boxes in their room's colour;
- what the camera still has to see (red) and what it has written off (cyan);
- the robot's trail, and every viewpoint in order, with the one it is walking to and the headings
  it will face;
- where each camera looks on the floor.

When the tree finishes, `world_dir` holds:

- the map to localize on, walls and furniture as a scan shows them (`map.pgm`, `map.yaml`), and
  beside it the floor plan, each room closed and the furniture solid (`floor_plan.pgm`,
  `floor_plan.yaml`);
- the lanes of that floor plan for Nav2's route server (`route_graph.geojson`), which gets each new
  graph at once while it runs;
- a picture of it with the rooms and objects drawn in (`semantic_map.png`);
- `world.yaml`, with every room and object in plain text;
- `scene_graph.json`, the building as a scene graph for tools outside ROS: rooms with their
  doorways and neighbours, and the objects in them with what each rests on.

## Checking the map by hand

The models get some of it wrong. Before the world is saved, `explore.xml`'s `CleanUpWorld` has
canopy take out what it can tell is no object: the floor mapped as a table, or a piece of a sofa
seen as a chair inside it. The rest is for a person.

canopy's map editor lists what deserves a second look, with the camera's view of each object: a
weakly seen phantom, a label the describer disagrees with, a room typed with little confidence.
Each fix is a click or two, and what the clean-up took out is listed with the reason, so you can
restore it. Run it on the host once the run is over:

```bash
python3 workspace/src/canopy/editor/canopy_editor.py data/worlds/apartment   # http://127.0.0.1:8765/
ros2 service call /canopy/reload std_srvs/srv/Trigger   # in the container, if canopy is still up
```

With a drawing of the building, **Floor plan…** takes all rooms and their names at once: click three
corners on the drawing and on the map, and check the rooms it lists.

`world-model.sh editor world:=home` opens another building's world. What you fix stays fixed in
later runs on that world. Until it reloads, canopy refuses to save over your edits. The
[editor's guide](../../workspace/src/canopy/editor/doc/guide.md) shows each feature and what to
check, with screenshots.

## Asking the world model

```bash
ros2 service call /canopy/find_objects canopy_msgs/srv/FindObjects "{query: dustbin, room: office}"
ros2 service call /canopy/get_approach_pose canopy_msgs/srv/GetApproachPose "{target: 'dining table'}"
ros2 topic echo --qos-durability transient_local /canopy/rooms
```

A room can be named by its id (`R3`), its name (`room C`) or its type (`office`), and an object by
the detector's word or a synonym from canopy's room table ("dustbin" finds a trash can). A search
that finds nothing reports how much of the searched area the cameras saw in the last 24 hours, so
"not found" means "not in the 96 % of the office they saw", not "absent".

A thing that is gone from its place has other places it may be at (`expected` in the answer), and a
search looks there first:

https://github.com/user-attachments/assets/69fcb143-ec3d-49c4-a9ea-edb6ea48c27c

*The toy robot is no longer on the desk. The search starts at the TV cabinet, where it stood
before.*

In a tree, `ResolveTarget` turns a target into a pose facing it, for `NavigateToPose`:

- The pose is 0.72 m from the target, out of the steep part of Nav2's inflation.
- It is square to one of the target's sides, and as near that side's middle as a short walk
  allows: each metre off the middle counts as 3 m of walking.
- It takes a corner only when no side is clear, and stands further off only when nothing at
  0.72 m is.

Nav2 stops up to 0.5 m and 0.5 rad off, so a `TurnTo` squares the robot up once it arrives:

```xml
<ResolveTarget target="dustbin" room="office" goal="{goal}" yaw="{yaw}"/>
<NavigateToPose goal="{goal}"/>
<TurnTo yaw="{yaw}"/>
```

A NervROS mission gets this sequence as one skill, `GoToTarget`: it takes an id or plain words
("red mug", for the nearest match) and hands on the id it walked to, `target_id`, for a later step.

## Keeping the map true while the robot works

canopy is meant to run all the time, not only while the robot explores. It picks how often it looks:

| | While the robot explores | While it works |
|---|---|---|
| A new view | a frame for the detector | the same, at most one every 10 s per camera |
| The same view | every 5 s | every 60 s |
| Something new or gone in view | as any view | looked at again at once, until it is settled |
| LiDAR: what is gone | every second | every 5 s |

The robot explores from the first viewpoint a tree asks for until the exploration is done, or 3
minutes pass without one. `pace:=explore` or `pace:=routine` on `world_model.launch.py` holds one
pace instead, as for mapping with a joystick.

When a task knows that something has changed, it asks for a look from where the robot stands:

```bash
ros2 service call /canopy/look_now canopy_msgs/srv/LookNow "{}"
ros2 service call /canopy/look_now canopy_msgs/srv/LookNow "{also: ['toy robot']}"
```

- canopy waits for the robot to stand still, has every camera's view segmented twice, a second
  apart, and more often while something in it is new or gone. It answers once the topics and the
  files in `world_dir` have the result, with what changed and the objects it saw.
- `also` names what the detector has no word for yet. What a word finds is remembered with the
  world.
- In a tree that is `LookNow`, and for a NervROS mission the skill `NoteWhatIsHere`. `PickObject`,
  `PlaceInto` and `PlaceOn` need neither: they tell canopy what they picked up and where they put it
  (see [Pick and place](pick-and-place.md#from-one-room-to-another-on-the-map)).
- `WithPace` around part of a tree holds a pace for that part.

A mug that someone else takes off a table the robot stands at is noticed within a minute, sooner
after a look. One taken while the robot is elsewhere is noticed the next time it passes, or on a
patrol (`world-model.sh patrol`), which goes first where a change is likeliest:

https://github.com/user-attachments/assets/007d0ea6-ef87-49ac-98a2-713f37eed6a5

*The dining table was moved overnight, with a mug, a bowl, a book and a laptop on it.*

People are no change: canopy shows somebody while a camera sees them, and keeps nothing of them.

https://github.com/user-attachments/assets/4e53a86f-3a6a-487b-9891-8407f54521fe

*Somebody walks through the flat while the robot explores it.*

## With real models

Detection is SAM 3.1 in TensorRT, which the launch starts beside the world model; the host
semantic server serves image embeddings (SigLIP 2) and object and room descriptions (Gemini on its
free tier):

```bash
./workspace/src/canopy/servers/setup.sh   # once
./scripts/serve.sh canopy --describer gemini
```

- SAM 3.1 needs its ONNX graphs in `data/models/sam3`, exported once from its gated checkpoint
  ([sam3_inference's README](../../workspace/src/sam3_inference/sam3_inference/README.md)).
- Gemini needs a free API key in `~/.config/canopy/gemini.env`. The free tier limits each model
  separately, so the server spreads the calls over several, each under its own caps (canopy's
  `servers/README.md` lists them).

Then launch the world model with `detector:=true describe:=true` in place of the mock. A detector
per camera asks SAM 3.1 about the frames the robot took standing still and the server for their
embeddings, each object gets a name and a caption, and a room whose objects do not settle its type
is typed from those frames.

SAM 3.1's engines and SigLIP 2 take about 3.6 GB of VRAM, the simulator 1.3 GB. The offline
describer (Qwen3.5-4B in llama.cpp) takes 4 GB more: `--describer gemini,openai` starts it and has
it answer past Gemini's daily limits. Without it, an object then keeps its detector's word. YOLOE-26
needs about 1.7 GB with SigLIP 2: serve with `./scripts/serve.sh canopy --detector yoloe`, which
starts the offline VLM first, and launch with
`detector_params:=/root/workspace/src/canopy/canopy_perception/config/detector_yoloe.yaml sam3:=false`.

The acceptance test (`g1_bringup`'s `test_explore_apartment`) runs this way with
`G1_EXPLORE_TEST_DETECTOR=semantic`, and `G1_EXPLORE_TEST_DETECTOR_PARAMS` for YOLOE's list. These
runs scored the world's first 46 props, before the small things to fetch were added:

| Detector | Objects found | Not in the flat | Boxes (median IoU) | Time |
|---|---|---|---|---|
| SAM 3.1, 34 words (two runs) | 40 and 43 of 46 | 4 and 3 | 0.72 and 0.68 | 31 min |
| YOLOE-26, 128 words | 39 of 46 | 22 | 0.67 | 34 min |

SAM 3.1's misses are mostly names: the wardrobe came back as a cabinet and a crate as a cardboard
box, and an object seen only once is dropped unconfirmed. YOLOE confuses furniture of one material
(desk, cabinet, TV stand) and misses mugs and bowls on tables. A run makes 100 to 250 describe
calls; Gemini's free tier covers several a day.

## What the camera cannot see

The D435i is pitched 47.6° down on a head that cannot turn. Standing, it sees floor only 0.3 to
3.6 m ahead, a table top only within about 1.4 m, and nothing above camera height. The world model
writes off what no standing pose can see, and each room reports those cells as
`unobservable_cells`, so a shelf's top tier is listed as unseen rather than silently missing.

In simulation a second D435i sits on the chest, 1.03 m up and 20° down (`g1_description`'s
`config/cameras.yaml`), and sees walls, counters and shelves from the side.

- The commands above, the demo and the acceptance test pass `cameras:=head,chest` to both
  `bringup.launch.py` and `world_model.launch.py`, and `detector:=mock` starts a mock for each.
  Without it, only the head camera is used.
- `cameras:=chest` alone saves the head camera's render and detector, but the chest camera sees
  little floor near the robot, so the camera pass takes longer.
