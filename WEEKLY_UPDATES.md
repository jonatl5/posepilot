# Weekly updates

objectPilot, RoboMaster TT capstone, 2026. Weeks 1–2 were planning and research; the build ran from week 3. Final update December 15, 2026 (week 12). The same content is on the [project site](https://jonatl5.github.io/posepilot/weekly.html).

## Where the code is

Work that was only on the laptop until December 3 is now on GitHub, one branch per direction. The commits carry the date they were made; each message says when the work was done.

| Branch | Contents | Status |
|---|---|---|
| [`main`](https://github.com/jonatl5/posepilot/tree/main) | Website, documents, the final report and every flown version up to the December 10 demonstration: two spoken targets, two approaches, then tracking. | Flown |
| [`feat/two-target-tour`](https://github.com/jonatl5/posepilot/tree/feat/two-target-tour) | Two prints in one flight and close-in on the first print (December 3). The tour is in main since December 10. | Flown, 1 of 3 reached both prints |
| [`feat/fast-approach`](https://github.com/jonatl5/posepilot/tree/feat/fast-approach) | Faster far approach: one long forward step, quick looks, focus crop (December 3). | Simulated, not flown |
| [`feat/object-approach`](https://github.com/jonatl5/posepilot/tree/feat/object-approach) | Approach to real objects instead of wall prints (December 3). | Simulated, not flown |
| [`feat/control-v3-prototype`](https://github.com/jonatl5/posepilot/tree/feat/control-v3-prototype) | Control-v3 prototype for the three October 31 simulator findings (October 31). | Simulated; replaced by the step planner |

## Week 1 · Sep 28 – Oct 4 · Initial project plan

**Status:** Complete  
**Plan:** Decide what the project is and how to approach it.

**Done**

- Agreed on the first concept: a drone that follows one person using MediaPipe Pose, with a PPO policy turning pose into motion.
- Split the work into planning, component research and a ten-week build sequence.

**Results**

- A written project idea and a first list of open questions about platform and sensors.

**Problems**

- The platform, the sensors and where the computing runs were still open.

**Next:** Research the platform, cameras and other components.

## Week 2 · Oct 5 – 11 · Component research and the project site

**Status:** Complete  
**Plan:** Work out which hardware and components the project needs, and publish the plan.

**Done**

- Researched flight platforms, cameras and onboard versus laptop computing.
- Created the project website and converted it and the documentation to English.
- Wrote up the PPO training pipeline on the site.

**Results**

- Public project site with the concept, components and training plan.

**Problems**

- Onboard compute and night vision made the build heavy for a ten-week course.

**Next:** Choose the platform and fix the build sequence.

**Code:** [`f9e974c`](https://github.com/jonatl5/posepilot/commit/f9e974c), [`99ce934`](https://github.com/jonatl5/posepilot/commit/99ce934), [`b0e5735`](https://github.com/jonatl5/posepilot/commit/b0e5735), [`5009df8`](https://github.com/jonatl5/posepilot/commit/5009df8)

## Week 3 · Oct 12 – 18 · Platform: DJI RoboMaster TT

**Status:** Complete  
**Plan:** Choose the aircraft and plan weeks 3–12.

**Done**

- Switched the platform to the DJI RoboMaster TT with perception and policy on a ground laptop over Wi-Fi; the X500 / Pi 5 / PX4 build is kept as a later option.
- Planned an added IR camera for low light.
- Added the weekly progress page and moved the build sequence to weeks 3–12.
- October 15 plan: course dates fixed, aircraft expected around November 4.

**Results**

- Platform chosen; roadmap with an exit gate for every two-week stage.

**Problems**

- The aircraft would only arrive in week 6, so all control work before then has to run in simulation.

**Next:** Narrow the task to something the TT can show reliably in a demo.

**Code:** [`60c7fb1`](https://github.com/jonatl5/posepilot/commit/60c7fb1), [`03fc4f6`](https://github.com/jonatl5/posepilot/commit/03fc4f6), [`0dc9f80`](https://github.com/jonatl5/posepilot/commit/0dc9f80), [`d2fe4b6`](https://github.com/jonatl5/posepilot/commit/d2fe4b6)

## Week 4 · Oct 19 – 25 · From people to objects

**Status:** Complete  
**Plan:** Settle the scope in the requirements (PRD).

**Done**

- October 22 PRD: detect a stationary object from a few classes, fly up to it and hover in front of it; compare PPO with PID.
- Dropped person following, night operation and the IR camera; the IR camera comparison is kept as a shelved document.
- Task list added; website cut to the essentials and the demo switched to an object approach.
- Fixed the site demo not drawing when the navigation links to another page.

**Results**

- One measurable goal: approach a printed object on a wall and stop in front of it.

**Problems**

- No detector, simulator or controller existed yet.

**Next:** Build the full pipeline and a simulator before the aircraft arrives.

**Code:** [`d2ac80c`](https://github.com/jonatl5/posepilot/commit/d2ac80c), [`0e6a309`](https://github.com/jonatl5/posepilot/commit/0e6a309), [`db41756`](https://github.com/jonatl5/posepilot/commit/db41756), [`7e771d9`](https://github.com/jonatl5/posepilot/commit/7e771d9), [`a2a04e5`](https://github.com/jonatl5/posepilot/commit/a2a04e5)

## Week 5 · Oct 26 – Nov 1 · Rapid prototypes and controller tuning

**Status:** Complete  
**Plan:** A runnable pipeline from video to commands, PID and PPO in simulation.

**Done**

- Python package: YOLO inference, video and webcam dry runs, target confirmation, a shared 64-value observation, PID and PPO interfaces and an independent supervisor; ESP32 range firmware prepared.
- Team alignment of bench tools, the English PRD and the TT control contract with the SDK (October 29).
- October 31: PID gains tuned on separate tuning and validation seeds; three PPO seeds trained to 1M transitions; final test seeds 50000–50099 locked.
- Prototyped control-v3 for the three simulator findings (pushed on December 3 as feat/control-v3-prototype).

**Results**

- Tuned PID 92/100 against 87/100 for the starting gains on 100 validation scenarios; best PPO seed 85/100.
- CI passes on Windows and Linux (56 tests).

**Problems**

- Detection dropout resets the arrival hold, the near-entry latch fires beyond ToF range, and the supervisor lets a policy creep to the minimum clearance; gains cannot fix these.

**Next:** Measure the real aircraft as soon as it arrives.

**Code:** [`8407cb1`](https://github.com/jonatl5/posepilot/commit/8407cb1), [`50d18b8`](https://github.com/jonatl5/posepilot/commit/50d18b8), [`f88abed`](https://github.com/jonatl5/posepilot/commit/f88abed), [`2b0bfe3`](https://github.com/jonatl5/posepilot/commit/2b0bfe3), [`c31b413`](https://github.com/jonatl5/posepilot/commit/c31b413), [`e70a59c`](https://github.com/jonatl5/posepilot/commit/e70a59c), [`84ad255`](https://github.com/jonatl5/posepilot/commit/84ad255), [`17deac1`](https://github.com/jonatl5/posepilot/commit/17deac1), [`feat/control-v3-prototype`](https://github.com/jonatl5/posepilot/tree/feat/control-v3-prototype)

## Week 6 · Nov 2 – 8 · The TT arrives; new direction

**Status:** Complete  
**Plan:** Qualify the delivered aircraft: camera, ToF, first hovers.

**Done**

- Camera stand tests November 5–7 with YOLO11n/s/m on letter-size wall prints.
- ToF bench test; handheld and first manual flight checks recorded.
- November 7–8: replaced streaming control with a stop-and-go planner: hover, look, send one SDK step, repeat; a ToF yaw sweep finds the wall normal.
- Built the step planner (stepwise) and its geometric test world (stepsim).

**Results**

- YOLO11s detects the cup print from 0.5 to 3 m (96–100% of frames, 43 ms per frame); visual scale k = 0.343.
- ToF reads about 2 cm long and gives no reply beyond 1.2 m.
- Test world: squaring up arrives 95% of the time, against 15% for yaw-only.

**Problems**

- The backpack print failed with every pretrained model and was dropped.
- Streaming rc control would need a latency and dynamics model the team cannot calibrate.

**Next:** A guarded flight layer, then a calibration flight.

**Code:** [`de4cb49`](https://github.com/jonatl5/posepilot/commit/de4cb49) (committed November 13)

## Week 7 · Nov 9 – 15 · Calibration and the first planner flights

**Status:** Complete  
**Plan:** Fly the step planner on the real aircraft.

**Done**

- Guarded flight layer (step_flight): command allowlist, typed confirmation, abort-and-land rules, rehearsal against the test world.
- November 13: calibration flight, then four planner approaches; over-correction and the missed search fixed the same day.
- Site redesigned around the step planner; merged into main November 14.
- November 15: changed planner flown among distractor prints; spoken target added and moved from Whisper to Vosk keywords.

**Results**

- Calibration: 72 of 72 commands; moves about 10% short, turns 2° short.
- Approaches: 2 of 4 arrived on November 13; simulation with flight noise 71.0% to 96.3%, median corrections 19 to 7.
- November 15: two arrivals from a start facing away, 14–15 commands each.

**Problems**

- One flight at 45% battery landed itself; Whisper heard 'Up!' for 'cup' through Windows noise suppression.

**Next:** Make the voice step work in flight and extend the search beyond 2 m.

**Code:** [`de4cb49`](https://github.com/jonatl5/posepilot/commit/de4cb49), [`2a439be`](https://github.com/jonatl5/posepilot/commit/2a439be), [`d385196`](https://github.com/jonatl5/posepilot/commit/d385196), [`f43bf91`](https://github.com/jonatl5/posepilot/commit/f43bf91)

## Week 8 · Nov 16 – 22 · First voice flight

**Status:** Complete  
**Plan:** A flight where the operator names the target.

**Done**

- Diagnosed three voice failures from saved clips: the Enter click ended the recording; exclusive-mode blocking reads dropped a third of the samples.
- Callback capture, voiced-only endpointing and low-pass resampling.
- Longer-range search: four overlapping crops at 640 px while the target is unseen or small.
- Designed the next direction: palm takeoff, voice wake-up and real objects instead of prints.

**Results**

- approach-voice-07: 'cup' recognized at confidence 1.0, then an 11-turn search and arrival in 32 commands.
- 136 tests pass.

**Problems**

- At 2.5 m the cup print scored only 0.04–0.07 with YOLO11s; the pretrained range is about 2.5 m.

**Next:** Let the print hang at any height before moving to real objects.

**Code:** [`e9216f6`](https://github.com/jonatl5/posepilot/commit/e9216f6)

## Week 9 · Nov 23 – 29 · Free target height

**Status:** Complete  
**Plan:** Find a print at an unknown height with a fixed search pattern.

**Done**

- --free-height: search on two height levels (170 and 110 cm), align the height on the box, then the approach as before; vertical limits in the planner and the flight layer.
- Measured from the November 13–16 logs: the SDK stream has a 41.8° vertical field of view and k = 0.246 (the earlier 0.343 came from Tello-app recordings).
- November 24: first free-height flight, then a frame-by-frame diagnosis of the miss.
- Far detector (YOLO11m at 960 px while the target is small), second looks at weak sightings, and a search that looks to both sides first.

**Results**

- First flight: not_found after two search turns, battery 77% to 50%.
- On the same 18 frames: YOLO11s found the cup in 2, YOLO11m in 17.

**Problems**

- The detector, not the search pattern, missed a 58 × 76 px print; 40° search steps were simulated and rejected.

**Next:** Fly the same start again with the far detector.

**Code:** [`9bb0aa7`](https://github.com/jonatl5/posepilot/commit/9bb0aa7) (committed December 3)

## Week 10 · Nov 30 – Dec 6 · Free-height arrival, two prints, three new directions

**Status:** Complete  
**Plan:** Arrive with free height, then pick the demo configuration (feature freeze December 3).

**Done**

- December 3: the free-height flight with the far detector arrived.
- Two-print tour: survey both prints from the start, approach the first, cross along the wall to the second; optional close-in on the first print (--close-m).
- --fast: one long forward step and quicker looks while far.
- Real-object approach: range from box size learned in flight, table-edge guard, motors-off look mode.

**Results**

- Free height: found in the second view, arrived in 23 commands, 90 s, battery 58% to 46%.
- Tour: 3 flights, the start facing the wall reached both prints; simulated 93–95%.
- --fast simulated 97.2% (est. median 70 s vs 80 s); real objects simulated 97.8%.

**Problems**

- Two tour starts not facing the wall went for a low 'handbag' box that was not the print.
- --fast and the real-object approach are not flown yet.

**Next:** Count survey sightings under 0.45 as weak, refly the tour, choose one branch for the demo.

**Code:** [`9bb0aa7`](https://github.com/jonatl5/posepilot/commit/9bb0aa7), [`feat/two-target-tour`](https://github.com/jonatl5/posepilot/tree/feat/two-target-tour), [`feat/fast-approach`](https://github.com/jonatl5/posepilot/tree/feat/fast-approach), [`feat/object-approach`](https://github.com/jonatl5/posepilot/tree/feat/object-approach)

## Week 11 · Dec 7 – 13 · Tracking, the fine-tuned detector and the final demo

**Status:** Complete  
**Plan:** Rehearse with the frozen configuration; final presentation and demonstration on December 10.

**Done**

- December 7–9: five flights with tracking after the arrival. The tracker was rebuilt around the measured rc response, holds the heading of the wall normal, and starts without the probe.
- December 10: YOLO11s fine-tuned on the twelve A4 prints; one pass per frame replaces the two stock models.
- Two spoken targets, two approaches and tracking joined in one flight; shorter looks and a height limit of its own for tracking after the first demonstration flights.
- Final presentation slides; the final report rewritten as a technical report with the December 10 results; everything merged into main.

**Results**

- December 10: three of four demonstration flights completed the whole sequence without a command error; the fourth was stopped during the search.
- Fine-tuned detector on frames kept out of training: 94% of the backpack prints, 94% of the bottle prints and 98% of the cup prints in one pass, against 14%, 70% and 93% for the two stock models.
- From the end of the climb to tracking: 94 s, then 80 s with the shorter looks. With a limit of 220 cm the aircraft followed a raised print to a height reading of 224 cm. 223 tests pass.

**Problems**

- At the 190 cm limit of the approach the aircraft could not follow a raised print (December 7 and 10).
- rc commands of 5 units or less barely move the aircraft; from a far start the survey ended without the cup print.

**Next:** Submit the final report and Peer Review 2.

**Code:** [`0be5c5d`](https://github.com/jonatl5/posepilot/commit/0be5c5d), [`5867796`](https://github.com/jonatl5/posepilot/commit/5867796), [`7878926`](https://github.com/jonatl5/posepilot/commit/7878926) (slides), [`04c1fa5`](https://github.com/jonatl5/posepilot/commit/04c1fa5) (report), [`bb318c1`](https://github.com/jonatl5/posepilot/commit/bb318c1) (report appendix)

## Week 12 · Dec 14 – 15 · Final presentation, final report and wrap-up

**Status:** Complete  
**Plan:** Answer the demo feedback in the final report, submit it with Peer Review 2 by December 15 at noon Pacific, and close out the project.

**Done**

- December 10: gave the final presentation (`presentation/Final.pptx`) and the live demonstration: four launches of the full sequence, “bag cup” spoken before each.
- Revised the final report after the staff feedback on the demo. Free target height was dropped as a distinction and replaced by recovering an out-of-view second target. New sections cover the voice pipeline and its evaluation, the tracking algorithm in detail, the range sensor subsystem, real objects, colours and several cups, a verification table for every subsystem, and the division of work.
- Wrote ESP32 firmware for the expansion controller: a non-blocking VL53L0X driver at about 45 readings a second and an onboard guard that requests braking over UART without the laptop. Tested it on the board and with recorded flight inputs.
- Ran live voice trials (four speakers at 0.5, 1 and 2 m) and benchmarks on public speech recordings, with confusion matrices; added tools to record and score voice clips and a detector confusion matrix.
- Final website update: the home page now presents the finished system and its results from the final report.

**Results**

- Final report submitted: 21 pages, 31 flights, 239/239 Python and 24/24 ESP32 tests passing.
- Voice: 79 of 96 live trials correct (single words 34/36, ordered pairs 40/48); 569 of 590 public single-word clips (96.4%).
- Range sensor: 4,257 of 4,272 queries answered within 0.5 s over 31 flights; the ESP32 guard braked in 300 of 300 obstacle trials and none of 300 wall-only trials, median 32 ms.
- Tracking, over eight flights: two or more channels active in 61% of control ticks, all four in 11%; median sideways error 3.7 cm with the print still.

**Problems**

- The ESP32 guard has only been tested on the board; the drone's travel after a brake request has not been measured in flight.
- The print-tuned detector finds real cups in only 5.3% of phone-video frames (stock model 89.6%), so real objects would need the stock model or new data.
- Only 5 of 12 spoken distractor words were rejected; the selected names are shown before takeoff to catch this.

**Next:** The project is complete. Future work: fly the brake guard, test prints that never share a view, real objects on tables, and voice with more speakers and noise.

**Code:** [`af5beca`](https://github.com/jonatl5/posepilot/commit/af5beca) (voice evaluation), [`40bec52`](https://github.com/jonatl5/posepilot/commit/40bec52) (ESP32 range guard), [`0dfe3a9`](https://github.com/jonatl5/posepilot/commit/0dfe3a9) (final report), [`7878926`](https://github.com/jonatl5/posepilot/commit/7878926) (presentation)
