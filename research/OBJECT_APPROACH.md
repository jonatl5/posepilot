# Object approach flight

Status, December 3, 2026: built and simulated, not flown. Nothing here has been measured on a real object yet; the section [First flights](#first-flights) lists what the first hour with the aircraft should settle.

`objectpilot.object_approach` flies the aircraft to a real object (a bottle on a table, a backpack on a chair) instead of a print on a wall. The planner is `objectpilot.objectwise.ObjectPlanner`, its test world `objectpilot.objectsim`. The flight layer is the guarded `FlightSession` of [STEP_FLIGHT.md](STEP_FLIGHT.md), unchanged: allowlist, pre-flight checks, typed `fly`, takeoff, climb, abort-and-land. The control style is the same stop-and-go: hover, look (6 frames, 6 forward-ToF replies, state), one SDK command, look again.

All of it is in new files. `stepwise.py`, `step_flight.py` and `step_approach.py` are imported and not edited.

## What changes when the wall goes away

| | Wall print ([STEP_APPROACH.md](STEP_APPROACH.md)) | Real object |
|---|---|---|
| Range | forward ToF on the wall, valid under 1.2 m | box height; the ToF beam (about 25 degrees) may pass a small object and read what stands behind it |
| Size | one print, `size_k` 0.246 measured | unknown: a class height to start with, then measured in flight |
| Direction | ToF sweep finds the wall normal; square up, strafe to the print | no normal: yaw-center and fly straight in |
| What is under the path | floor | floor, then a table edge: the aircraft must stop in front of it |
| Height | print center 50-180 cm | table and stool tops; search levels 130 and 90 cm instead of 170 and 110 |

The search (levels, 30 degree views to both sides first, glimpses, weak candidates), the yaw-centering, the height alignment on the box and the three-hover arrival hold are `StepPlanner`'s and are reused.

## Method

### Range from the box, size measured in flight

`range = k / box height`, with k the box height x range of this one object (0.246 for the cup print). k starts from a typical height of the class (`OBJECT_HEIGHT_M`: bottle 22 cm, cup 10 cm, backpack 45 cm, with 35% uncertainty) and is replaced by measurements as the flight goes on. No extra manoeuvre is needed for most of them:

- **Vertical parallax.** Every vertical move between two hovers that see the whole object measures the range without knowing the size: the downward ToF gives the height change dz (1-2 cm scatter in the November flights), the box row gives the change of the vertical angle, and `range = dz / (tan a2 - tan a1)`. The height alignment at first sight is such a move. If the object is already level, the planner makes one deliberate move of 20-40 cm (`measure_range`). Of the two hovers the smaller box is used: the steeper view also shows the object's top.
- **Forward steps.** The box grows from h1 to h2 over a step of d metres: `k = d h1 h2 / (h2 - h1)`, with d taken as 0.91 of the command (November 13: moves fall 9% short, scatter 11%).

Each sample carries its own uncertainty from the measured scatter; they are averaged in log space, and samples that disagree widen the result. Forward steps aim at the goal as if the object were 1.5 standard deviations nearer than estimated, and are at most 60 cm.

### Two checks on that range

- **Forward ToF.** Used when the object is yaw-centered. A reading nearer than the box range, or up to 12% beyond it, replaces it: the beam is on the object, or something is nearer than the box says. A farther reading is the background and is ignored. Under 0.45 m the planner backs off; under 0.35 m the flight layer backs off and lands.
- **The floor.** The object's foot cannot be below the floor, so from lens height H a foot seen at angle a below the horizon is at most H / tan a away. For an object on a table this says nothing. For an object on the floor it is the range, and it is needed there: seen from above the box is taller than the size says.

### Where it stops

The goal is 0.60 m (`--stand-off-m`), 10 cm more than for the prints because the range is an estimate. Two kinds of object stop farther away:

- **Large.** The stop is where the box fills 60% of the frame height: about 1.0 m for a 45 cm backpack. At 0.60 m it would not fit in the frame.
- **Low.** An object whose middle is under about 48 cm cannot be centered from the lowest flight height (60 cm). The aircraft goes down to that height and stops where the object's foot is still inside the frame: about 1.1-1.2 m for anything standing on the floor.

Arrival: yaw-centered within 6% of the frame width, level within 5 cm (or at a height limit), range within 8 cm of the goal for three hovers.

Outcomes besides `arrived`, `not_found` and `timeout`: `target_out_of_reach` (it cannot be kept in frame from any height the aircraft may fly at; an object above about 1.9 m) and `target_lost` (found and lost three times, typically a cup at the edge of the detector's range).

## Safety layers

`FlightSession`'s rules apply as in the print flights: battery (takeoff from 50%, land at 25%), time limit (300 s), height limits (40-220 cm), stale state, command errors and timeouts, forward ToF under 0.35 m, a forward step that a valid ToF reading says would end inside that, Ctrl+C, and the aircraft's own landing 15 s after its last command.

One rule is new. **`surface_below`:** the forward ToF may not see a small object, so nothing stops a step that carries the aircraft over the table edge. The flight layer watches the takeoff-relative height minus the downward-ToF height across every horizontal move. Over open floor that difference changed by -3 to +5 cm per move or turn in the November 14 - December 3 logs. Over a table it rises by the table's height, whether the TT keeps its height above the floor (the ToF reading falls) or above the table (the aircraft climbs). A rise of 25 cm or more: fly the same step back, land. Without the rule the simulated flight ended as `aircraft_descending_on_its_own` and landed on the table.

What is not protected:

- **A small object in front of the aircraft when the size estimate is wrong.** The camera range is the only range for an object the ToF does not see. In simulation the closest approach in 1200 flights was 0.39 m with the ToF never on the object. Use a light object that may fall over.
- **A second object beside the target.** The planner sees only its target. With a neighbour 40-55 cm to the side and an oblique start, one simulated flight in 1200 passed it at 0.33 m.
- **The table edge when the object stands far back on the table.** `surface_below` then ends the flight; it does not find a way around.

## Setup

1. Object: light, upright, within 20 cm of the front edge of a table or stool, on a plain surface, its middle 50-175 cm above the floor. Nothing else within 60 cm to the sides or in front. No second object of the same class in view from the start.
2. Aircraft on the floor in front of the table, within about 30 degrees of straight ahead, any heading: 1.5-2.6 m away for a bottle or larger, 1.2 m for a cup. Open, lit, textured floor from there to the table.
3. Tape-measure the height of the object's middle, the object's own height and the start distance; they go into the log and are never used for control.

```powershell
python -m objectpilot.object_approach fly --class-name bottle --taped-height-cm 85 --taped-distance-cm 180 --out runs/object-2026-12-03/01-bottle-table-1.8m
```

The far model (`models/yolo11m.pt` at 960 px together with `models/yolo11s.pt` while the target is unseen or small) is on by default; `--far-weights none` flies with the first model and its crops. `--object-height-cm` gives the planner a taped height instead of the class height; in simulation it changed nothing, because the flight measures the size anyway. After the flight the summary prints the size samples, the first and the final range, and every hover's box range next to its forward ToF reading:

```powershell
python -m objectpilot.object_approach summary runs/object-2026-12-03/01-bottle-table-1.8m/flight.jsonl
```

### Before flying: `look`

`look` never starts the motors. Hold the aircraft level by hand (or stand it on a box) at a taped distance from the object and type that distance; each look prints in how many of 6 frames the detector found the object, the confidence, the box height, the forward ToF reading and `k = box height x distance`:

```powershell
python -m objectpilot.object_approach look --class-name bottle --out runs/object-2026-12-03/look-bottle
```

Ten minutes of looks answer the two questions the simulation has to assume: from how far the detector finds each object, and whether the forward ToF sees it at 0.6-1.0 m.

## Simulation

`objectpilot.objectsim` is a geometric test world, not a flight model. Objects are upright cylinders (cup 8.5 x 10 cm, bottle 7 x 22, teddy bear 22 x 28, backpack 30 x 45, each scaled 0.75-1.30 so the class height is wrong by up to 30%) on a support 45-110 cm high or, in 15% of scenes, on the floor, 5-20 cm behind the support's front edge. A second object of another class stands 75-105 cm to the side. A wall may stand 0.35-1.5 m behind. Starts: 1.5-2.6 m (cups 1.2-1.7 m), up to 35 degrees to the side, 40% of them facing any direction. Assumptions that the first flights replace:

- **Detection** follows the print's curve: nothing under a box height of 0.065, reliable from 0.085, nothing beyond 3.6 m. That puts a 10 cm cup's limit at about 1.5 m.
- **Forward ToF** returns an object's range only if it fills 6% of a 25 degree square beam (a cup to about 0.9 m, a bottle to about 1.1 m), otherwise the wall or nothing.
- **Box**: the bounding box of the cylinder's two rims, so a view from above is taller than the object's height.

Full flight loop (`ObjectFlight` on `ObjectSimAircraft`), noise from the November flights (`configs/tt_step_noise_measured.json`), seeds 62000-63199. Success: arrived within 12 cm of the goal (15% for a goal beyond the stand-off), facing the object within 6 degrees, the object on the image center within 15% of the frame height (inside the frame where a height limit binds), never nearer than 35 cm to any object and never over the support.

| 1200 flights each | Success | Arrived | Not found | Range error, 5th to 95th percentile | Closest to any object | Median commands |
|---|---|---|---|---|---|---|
| As modelled | 97.8% | 1175 | 25 | -5 to +7 cm | 0.40 m | 11 |
| Forward ToF never on the object | 97.2% | 1175 | 25 | -8 to +6 cm | 0.39 m | 11 |
| Forward ToF on anything in its beam | 95.5% | 1171 | 29 | -5 to +8 cm | 0.49 m | 11 |
| Object height taped | 97.2% | 1168 | 32 | -6 to +8 cm | 0.46 m | 10 |
| Neighbour 40-55 cm beside the object | 97.2% | 1168 | 32 | -5 to +7 cm | 0.33 m | 11 |
| Every object on the floor | 87.4% | 1049 | 151 | -5 to +7 cm | 0.77 m | 16 |
| stepsim's default noise (assumed) | 98.2% | 1179 | 21 | -6 to +7 cm | 0.46 m | 9 |

By class, as modelled: bottle, teddy bear and backpack 100%, cup 91.5%. Every flight that did not arrive ended `not_found`, almost all of them cups: a cup smaller than the class at 1.5 m or more, or a cup on the floor under the view of both search levels (floor: bottle, teddy bear and backpack 100%, cup 51%). No flight in any row flew over the support. The median flight takes 11 planner commands; the December 3 print flight took 23.

With the ToF on anything in its beam the misses are flights that stop 0.6 m from the neighbouring object instead of the target when it stands in the line of an oblique approach: the safe side.

```powershell
python -m objectpilot.object_approach simulate --out runs/object-sim-measured --episodes 300 --noise configs/tt_step_noise_measured.json
```

`--tof-cover 9` and `--tof-cover 0` are the two ToF rows of the table.

## First flights

In this order; stop and read the summary after each.

0. **`look`, no flight.** Bottle, then the other objects, at 1.0, 1.5, 2.0 and 2.5 m; the bottle also at 0.6, 0.8 and 1.0 m for the forward ToF. Gives the detection range of each real object and whether the ToF sees it.
1. **Bottle on a table edge, 1.8 m, straight ahead, facing it.** Expected: one or two vertical moves (level, measure), two or three forward steps, arrival near 0.6 m. Measure the distance from the landing spot to the bottle.
2. **Same bottle, 2.3 m, 25 degrees to the side, turned 60 degrees away.** Adds the search.
3. **A large object (backpack or plush toy) on a chair.** Tests the far stop: about 1 m.
4. **Cup, 1.2 m, straight ahead.** The detector's limit; `not_found` here is a detection result, not a planner one.
5. **Bottle on the floor, 2 m.** Optional. Tests the floor range and the low stop.

What the logs settle:

- **Detection**: share of frames with the object and confidence against range, for real objects seen level and from above. If a real cup is found only inside 1 m, the next step is fine-tuning the detector on these frames, not the planner.
- **Size**: each parallax and forward sample against k from the taped distances. The planner assumes 1.2% scatter in the tangent of the vertical angle and 1.5% in the box height of one hover; both come from prints.
- **Forward ToF on objects**: the `[box range, ToF, used]` list of every flight. If the ToF reads small objects reliably at 0.6-0.9 m, the final range can lean on it more.
- **Final range**: estimated against taped. The simulation says within about 8 cm; an object whose box changes with the viewing angle (a mug with a handle, a backpack seen from the side) will be worse.
- **`surface_below`**: the height difference across every horizontal move should stay inside 10 cm over open floor. A false alarm ends a flight early and shows in the outcome.

## Limitations

- Not flown. The detection range of real objects, the ToF's view of them and the box scatter are assumptions taken from wall prints.
- The stop is about 0.6 m from the object's outline as the camera sees it. For a round object that is nearer its middle than its front, so the front of a 25 cm wide plush toy can be 10 cm nearer.
- One object of the class in view. A second one is as good a target as the first.
- The approach is a straight line from where the object was found. An object behind another, or far back on a table, is not reached.
- Objects on the floor are approached to about 1.1 m only, and a cup on the floor is mostly not found from the two search levels.
- No spoken target and no second target yet: `--listen` and the tour of `step_approach` are not connected to this flight.
