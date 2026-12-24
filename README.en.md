# Indoor Wall Slot-Cutting Robot: a Simulation Study

English | [简体中文](README.md) · [two-page summary (PDF)](docs/report/summary_en.pdf) · [technical overview](docs/OVERVIEW.en.md)

[![CI](https://github.com/Aemeath-BonVoage/indoor-wall-slot-cutting-robot-path-planning/actions/workflows/ci.yml/badge.svg)](https://github.com/Aemeath-BonVoage/indoor-wall-slot-cutting-robot-path-planning/actions/workflows/ci.yml)

A simulation (ROS 2, Gazebo) of a mobile robot that cuts slots for electrical conduits into masonry walls. The base has mecanum wheels and can drive sideways. The arm has three linear axes and a blade that turns between horizontal and vertical cuts. It reaches only 12 cm along the wall, so the robot moves sideways through a row of parked positions, called stations, and cuts a piece of the slots from each.

Three things make this hard. In front of a flat wall a laser scanner tells how far away the wall is, but not where along it the robot stands. The cutting force pushes the light base away. And every slot must obey building rules.

**All results come from Gazebo simulation and offline computation; there is no hardware. The blade never enters the wall: its tip follows the slot 10 mm in front of it (a “dry cut”). Where a cutting force is applied, a model computes it and it acts on the base.**

<p align="center"><img src="docs/experiments/demo/slot_demo.gif" width="800" alt="Multi-station slot cutting in Gazebo"></p>
<p align="center"><sub>One complete dry cut: navigate to the wall, align with the tag, then move sideways, hold and cut at 11 stations. Shown at 4–20 times real speed. The lower panel is the wall seen from the front, with the planned slots in white and the true tool-tip path in orange. The tags in this recording hang within reach of the arm, and the upper slot runs across two of them, which a real cut would destroy; with the tags raised to 0.95 m, out of the arm's reach, the tool-tip error was at most 0.8 mm in two repeat runs on this wall. Recorded before the disturbance observer and the estimated tag positions became the default. <a href="docs/experiments/demo/slot_demo.mp4">MP4</a></sub></p>

## Main work

The building blocks (Kalman filter, disturbance observer, A\* search, dynamic programming) are known methods, and the [overview](docs/OVERVIEW.en.md#related-work) lists precedents for each part. This project combines them for slot cutting, implements the result and tests it.

1. **Knowing where the base is along a flat wall.** An extended Kalman filter combines AprilTags (printed square markers on the wall), a 2D laser scanner and wheel odometry. During the work it also estimates where the tags really are and by how much the odometry misjudges sideways motion, so only the reference tag, which defines the origin, has to be placed accurately. With three tags 0.6 m apart and 5 mm off their recorded positions, the tool-tip error is 5.3–5.6 mm if the record is trusted (2 runs) and 0.6–1.1 mm if the positions are estimated (4 runs). ([overview](docs/OVERVIEW.en.md#4-multi-station-execution-and-along-wall-accuracy))
2. **Planning slot routes and stations together, and saying how good the plan is.** Slotting rules (the Chinese codes GB 50203 and GB 50303 plus trade practice) are hard constraints. The execution time is predicted by a model calibrated in Gazebo, and every wall gets a lower bound on it; when no plan is found, the planner tries to prove that none exists. In an offline study of 400 random walls, 320 have a plan that keeps the rules, 25 are proven to have none within the height the arm can reach, and 55 are undecided (the box from which each new socket is wired was chosen at random; with the nearest box 365 have a plan). The proofs assume slots on the planner's 1 cm grid; 24 of the 25 also hold for any slot position. ([overview](docs/OVERVIEW.en.md#3-task-level-joint-planning-with-lower-bound-certificates))
3. **Holding still against the cutting force, and finding what limits the feed.** The modelled force (about 16 N along the wall in brick at 5.5 mm/s) turns the simulated base by about 6° if only a proportional controller holds it, which moves the tool tip about 8 cm along the slot. A disturbance observer with feedforward keeps the peak deviation during the cut to 4.3–5.5 mm. The force in turn depends on the motion of the base, which closes a second loop; in a linear model it lowers the phase margin from 52° with the blade outside the wall to 29° in the cut. By a static estimate (assumed friction coefficient 0.3, safety factor 1.5, 67 % of the spindle power), wheel–floor friction and not spindle power limits the feed of horizontal slots in brick; above a coefficient of about 0.47 it is the spindle. This sets the [next direction](docs/ROADMAP.md) (in Chinese). ([overview](docs/OVERVIEW.en.md#8-cutting-force-in-gazebo-and-a-force-limited-feed))
4. **Writing down predictions before the runs, and checking the simulator and the software when they fail.** The whole-wall runs under cutting force and on six new wall tasks were predicted beforehand. On the new tasks the stations took 2.3–4.8 % longer than predicted, which misses the criterion of ±2 %, mainly because the software had changed since the time model was calibrated; after recalibration the 6 runs that were not used for it (the same six tasks with other random seeds for the wheel slip) differ by −1.1 to +2.0 %, 5 of them within ±2 %. The largest error of the along-wall position estimate in every run stayed within its predicted range, but the ranges are wide (a factor of 4 to 10), so this only means that the error model was not refuted. The search for discrepancies also uncovered faults that were then fixed: the base turned at only 18–37 % of the commanded rate (an early measurement; raw data not kept); on a busy computer, sensor data were processed more than 1 s late; and two rules in the force plugin were unphysical, which shook the base during the plunge and looked like a loss of hold. The whole-wall runs under load were repeated after that fix. ([simulation](docs/OVERVIEW.en.md#6-simulation-fidelity), [execution](docs/OVERVIEW.en.md#10-execution-layer-issues-and-tag-map-estimation))

<p align="center"><img src="docs/report/fig_front.png" width="900" alt="Along-wall accuracy, tool-tip deviation under cutting force, error on new wall tasks against the distance to a tag"></p>
<p align="center"><sub>(a) Largest tool-tip error along the wall over the 11 stations of each run (dry cut; bars are medians; open circles in the last column: tags 5 mm off their recorded positions). (b) Peak tool-tip deviation in horizontal cuts under the modelled cutting force (brick, 5.5 mm/s), one point per cut; bars and numbers are medians over the cuts, while the text and the table give the largest cut. (c) Tool-tip error along the wall at every station of the six new wall tasks against the distance to the nearest tag; the dotted line is the 3 mm tolerance.</sub></p>

## Results

| Question | Compared with | Result | Runs and source |
|---|---|---|---|
| Parking error in front of the tag (mean ± standard deviation) | 4.2 ± 0.9 mm (first version, which reports arrival below 1 cm; 3.0 mm one second later; error-free odometry) | 0.53 ± 0.21 mm under the same conditions; with odometry errors 1.14 ± 0.75 mm in separate trials and 1.66 ± 0.75 mm at the start of whole-wall runs (largest 3.7 mm) | 8 + 8 trials from the same starts, 24, 120 (only 3 random seeds for the wheel slip); Gazebo |
| Tool-tip error along the wall, worst of 11 stations | 24.6 mm, 71 % of the line cut (one tag, odometry between stations; most of it is the sideways error, assumed to be a constant 3 %: estimating that scale online already brings one tag to 1.6–1.7 mm, 2 runs) | 0.8 mm, whole line cut (three tags 0.6 m apart; tag positions and sideways odometry scale estimated online) | medians of 4 + 4 runs on the example wall (two slip seeds, two runs each); Gazebo, dry cut |
| Tool-tip error along the wall, worst over all stations of six new wall tasks | 8.6 mm, 22–100 % of the line cut (three tags; at most 1.4 mm at stations with a tag in view on arrival) | 2.2 mm, whole line cut (six tags 0.6 m apart, hung at 0.95 m, out of the arm's reach, which takes 2.5–5.4 % more station time than at 0.70 m; 6.5 mm with three tags on the same tasks and seeds) | 12 and 6 runs; Gazebo, dry cut |
| Peak tool-tip deviation in horizontal slots under the modelled cutting force (brick, 5.5 mm/s): during the cut; within 3 s after it | proportional hold 79 mm; 69 mm (53 % of the line cut). PID 8.6–12.7 mm; 19.0–23.3 mm, whole line cut | observer with feedforward 4.3–5.5 mm; 6.1–8.8 mm (13.6–13.8 mm after the cut when the force acts at the blade), whole line cut. Without feedforward 6.2–6.4 mm; 9.8–19.2 mm | 1 run with proportional hold, 2 with each of the others; Gazebo |
| Walls for which the planner returns a route that breaks a slotting rule | 27 of 140 (first version, which only avoids obstacles); 106 if the trade practice “no horizontal run over 50 cm” is counted | 0 of 140 (133 compliant routes, 7 walls reported as having none) | random walls whose slots start more than 1.5 m above the floor, beyond this arm's reach (tests the rules only); offline |
| Plans proven to be the fastest under the time model, on the planner's 1 cm grid | – | 137 of the 201 non-load-bearing walls that have a plan | 400 random walls; offline |
| Predicted time saved by choosing routes and stations together | rule-based slot routes first, then the fewest stations that cover them (formulation of Nguyen et al. 2023, re-implemented here) | 1.8 % in a dry cut (3.4 s per wall); 3.5 % at 5.5 mm/s (35 s) | 154 random non-load-bearing walls; offline |
| Measured minus predicted station time on the six new wall tasks | criterion fixed before the runs: within ±2 % | +2.3 to +4.8 %, not met; after recalibration −1.1 to +2.0 % on the 6 runs not used for it (the same tasks with other slip seeds; 5 within ±2 %) | 2 runs per task; Gazebo |

Except in the row on time saved, the comparisons are earlier versions of this project or simpler settings. The savings are model predictions, and a plan with the fewest stations was never executed; only the saving over rule-based routes on the example wall was measured: 3.2 % in a dry cut (2.4 % predicted), 4.3 % under cutting force (runs before the force rule was corrected), and 7.3 % with the earlier point-to-point arm motion (6.6 % predicted). The error of the time model grows mainly with the number of stations, which is the same for both methods on all 154 walls (on 151 at 5.5 mm/s), so it hardly affects the saving: with the recalibrated model the saving of 1.8 % in a dry cut becomes 1.7 %. The “new wall tasks” are randomly generated slot layouts, all executed at the same flat simulated wall; doors, columns and beams exist only in the planner. “Line cut” is the share of the planned slot line that the tool tip passes within 3 mm (a threshold chosen for this project: a 35 mm slot leaves 7.5 mm on each side of a 20 mm conduit). Station time covers moving between stations, settling and cutting, without navigation and the first alignment. The example wall (two slots, 2.76 m) takes 160 s in a dry cut (163 s in each of two runs with the current software; 168 s in two runs with the tags at 0.95 m) and about 980 s at 5.5 mm/s; no comparison with manual work was made.

Arm trajectories, navigation controllers, localisation fusion, visual-servoing methods and room-level planning are covered in the [technical overview](docs/OVERVIEW.en.md).

## Limitations

- **No hardware.** No wall has been cut and no force measured.
- **A simplified base.** The simulated base is moved by a force and has no static friction at the wheels. A real robot should lock its wheels before cutting: in an offline model locked wheels hold better than each of the feedback controllers tried here if they are stiff enough (assumed stiffness of at least about 3×10⁴ N/m per wheel); at 1×10⁴ N/m the peaks per cut equal those of the observer with feedforward ([comparison](docs/experiments/cutting_force/README.md#142-锁住轮子), in Chinese). Feedback is needed when the drive has no brake or the base moves while cutting.
- **Slip that wheel odometry does not see.** In another offline model the wheels also stand still, but the contact has no static friction and creeps under any force: the tool tip drifts by 75 mm (at 5 mm/s) and 102 mm (at 2 mm/s) on average within one 60 mm cut; whether locked wheels creep like this on a real floor has to be measured first. One whole-wall run under cutting force was tried in Gazebo on a base driven by such a wheel–floor contact: the laser check found it slipping in the first plunge and stopped the cut, stopped it again on the retry, and none of the 11 stations was finished.
- **Assumed forces and odometry errors.** How hard the brick is to cut and the direction of the force were not measured; a real force twice as large would not be surprising, yet in the linear model the hold in the cut is already close to its stability limit if the brick is 50 % harder than assumed ([section 12.5](docs/experiments/cutting_force/README.md#125-限幅时的稳定性), in Chinese). The feedforward is 70 % of the force from the same model that produces it. The peak deviations count the motion of the base, not the error of the arm: in 3 runs with the force applied at the blade, the tip went up to 4.6 mm too deep at the end of the plunge.
- **Low slots only.** The arm reaches from 0.27 to 0.80 m above the floor: sockets, but not switches or boxes near the ceiling.
- **Not yet considered in planning.** The blade is treated as a point: at every corner the cut in the surface runs about 6 cm further, so a horizontal run of 48 cm is about 61 cm long at the wall face and exceeds the 50 cm limit. On 104 of the 320 walls with a plan at least one station must stand closer than 0.45 m to the end of the wall, where the base does not fit into an inner corner. The number of bends is not limited: non-load-bearing walls with one slot have 3.1 on average and up to 7, and many bends need pull boxes.
- **Partly assumed rules.** Horizontal slots in non-load-bearing walls are taken as approved by the building's designer, whose consent the code requires for every wall. Some of the clearances to boxes, openings and beams are borrowed from other clauses or assumed.
- **Ideal perception.** The camera has no lens distortion, motion blur or exposure changes, the tags are flat and the wall is a perfect plane. With 5 px of noise on the tag corners and 5 cm on the laser ranges the parking error is 3.2 ± 2.0 mm, close to the first version; a 1° camera mounting error adds about 10 mm unless it is measured once at a known position and subtracted (both with error-free odometry). With odometry errors the filter is overconfident: its heading error is about three times the standard deviation it reports.
- **Cutting only.** The force model assumes two blades that cut the two edges of a slot 35 mm deep and 35 mm wide. Breaking out the brick between them, dust, vibration and cables hidden in the wall are not covered.
- **Given wall geometry.** Sockets, openings and the wall itself come from a task file. The robot needs tags on the wall to know where it is along it.
- **Small samples, no success rate.** Most conditions have 2 to 10 Gazebo runs, a few only one, and most whole-wall runs use the same example wall and two or three random seeds. Accuracy and times count only runs that finished; the experiment reports list the discarded ones.

## Built here and reused

| Built in this repository | Used from others |
|---|---|
| C++ slot planner, joint route and station planner, lower bound, infeasibility proof | – |
| Wall EKF with tag map and sideways odometry scale, parking controller, disturbance-observer hold, cutting-force model | OpenCV (AprilTag detection, PnP), `robot_localization` for navigation odometry |
| Mecanum controller and simulated base hardware with an encoder error model | ros2_control, `joint_trajectory_controller`, `gazebo_ros2_control` |
| Behaviour trees, skill action servers | BehaviorTree.CPP v3, Nav2 (AMCL, Smac 2D, MPPI), SLAM Toolbox |
| Gazebo plugins for the base drive force and the cutting force, experiment scripts | Gazebo Classic 11, ROS 2 Humble, NumPy, Matplotlib |

## Architecture

<p align="center"><img src="docs/report/fig_pipeline.png" width="900" alt="From a wall task to the executed cuts"></p>

An offline planner reads the wall task (boxes, openings, load-bearing or not) and writes slots, stations and the arm points of each station. A behaviour tree then calls Nav2 and the skill actions. Nav2 brings the base to the wall; fine alignment parks it in front of the reference tag, whose estimated position becomes the origin of the wall coordinates. At each station the base moves sideways and holds, the arm path is shifted by the measured parking error, and the slot piece is cut. Walls in the simulation are rigid, so the tool tip stops 10 mm in front of them (dry cut).

| Package | Contents |
|---|---|
| [`scr_bringup`](src/scr_bringup/README.md) | One launch file for simulation, Nav2 and the task layer, with headless and accelerated modes |
| [`scr_description`](src/scr_description/README.md) | URDF, Gazebo worlds, controller configuration, planar-motion and cutting-force plugins |
| [`scr_navigation`](src/scr_navigation/README.md) | SLAM Toolbox and Nav2 configuration, maps |
| [`scr_arm_controller`](src/scr_arm_controller/README.md) | Wall EKF, fine alignment, station hold, arm trajectories, skill action servers |
| [`scr_task`](src/scr_task/README.md) | BehaviorTree.CPP task executor for multi-station and single-station tasks |
| [`scr_interfaces`](src/scr_interfaces/README.md) | Action and message definitions |
| [`scr_base_control`](src/scr_base_control/README.md) | ros2_control mecanum controller, encoder error model, simulated hardware interface |
| [`scr_planner`](src/scr_planner/README.md) | C++ slot planner, slotting rules, joint planning of routes and stations, room-level planning, execution recorder |
| [`scr_viz`](src/scr_viz/README.md) | Slot visualisation in RViz, wall fixtures in Gazebo, demo recording |
| [`path_planning`](src/path_planning/README.md) | First-version planner (Python prototype) |

<table>
<tr>
<td width="50%"><img src="docs/images/gazebo_world.png" alt="Gazebo world"></td>
<td width="50%"><img src="docs/experiments/demo/rviz_plan_viz.png" alt="Slot plan in RViz"></td>
</tr>
<tr>
<td align="center">Gazebo world</td>
<td align="center">Slot plan in RViz: slots, stations and arm reach windows</td>
</tr>
</table>

## Quick start

Requirements: Ubuntu 22.04, ROS 2 Humble, Gazebo 11.

```bash
git clone https://github.com/Aemeath-BonVoage/indoor-wall-slot-cutting-robot-path-planning.git ~/colcon_ws
cd ~/colcon_ws
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install
source install/setup.bash
```

Start the simulation and navigation (Nav2 is ready after about 20–30 s):

```bash
ros2 launch scr_bringup sim_nav.launch.py                         # with the Gazebo window and RViz
ros2 launch scr_bringup sim_nav.launch.py gui:=false rviz:=false  # headless
```

On a machine without a display the camera cannot render; put `xvfb-run -a` in front of the command.

Multi-station slot cutting (offline planning, then a dry cut station by station) and visualisation:

```bash
python3 src/scr_planner/scripts/plan_wall_slots.py src/scr_planner/config/wall_task_room3_south.yaml /tmp/plan.yaml --routes=joint
ros2 run scr_arm_controller navigation_cutting_task /tmp/plan.yaml --dry-run-gap=0.01
ros2 launch scr_viz plan_viz.launch.py plan_file:=/tmp/plan.yaml use_sim_time:=true
```

Single-station task (navigate, align, scan, cut):

```bash
ros2 run scr_arm_controller navigation_cutting_task task_at_target.yaml
```

Tests:

```bash
colcon test && colcon test-result --verbose
```

The results in the table on this page (not settings such as the number of runs) are recomputed from the data files and compared, and links and anchors are checked too (Python standard library only; `--numbers` lists the source file of each number):

```bash
python3 docs/check_docs.py --numbers
```

With Docker instead of a local ROS 2 installation (the image contains the built workspace, and the entry point starts a virtual display):

```bash
docker compose -f docker/docker-compose.yml build
docker compose -f docker/docker-compose.yml up -d sim
docker compose -f docker/docker-compose.yml exec sim bash   # then run the task commands above
```

The [user guide](docs/USER_GUIDE.md) (Chinese) covers mapping, navigation, task files, visualisation, Docker and troubleshooting.

## Documentation

The detailed reports are written in Chinese. In English:

- [Two-page summary](docs/report/summary_en.pdf)
- [Technical overview](docs/OVERVIEW.en.md): problem, method, result and lessons for each part, related work, limitations
- [Abstract of the technical report](docs/report/abstract_en.md)
- [Figure gallery](docs/FIGURES.md): all data figures carry English labels; the page ends with an English–Chinese glossary

In Chinese: [technical report](docs/report/README.md) ([PDF](docs/report/report.pdf)), [project evolution](docs/EVOLUTION.md), [roadmap](docs/ROADMAP.md), and one report per experiment:

- **Estimation and hold**: [fine alignment](docs/experiments/fine_alignment/README.md), [alignment robustness](docs/experiments/alignment_robustness/README.md), [visual-servoing comparison](docs/experiments/ibvs_vs_pbvs/README.md), [along-wall accuracy](docs/experiments/along_wall_accuracy/README.md), [tag-map estimation](docs/experiments/tag_map_estimation/README.md), [cutting force and station hold](docs/experiments/cutting_force/README.md)
- **Planning**: [slot planner and slotting rules](docs/experiments/cpp_planner/README.md), [stations and their order](docs/experiments/slot_execution/README.md), [joint planning, bounds and infeasibility proofs](docs/experiments/task_planning/README.md), [plan validation in Gazebo](docs/experiments/plan_validation/README.md), [six new walls](docs/experiments/other_walls/README.md), [room-level planning](docs/experiments/room_planning/README.md)
- **System and execution**: [behaviour trees, Nav2, localisation, ros2_control](docs/experiments/system_modernization/README.md), [arm trajectories](docs/experiments/arm_trajectory/README.md), [execution issues](docs/experiments/execution_issues/README.md), [simulator migration](docs/experiments/gazebo_migration/README.md), [demo recording](docs/experiments/demo/README.md)

## About

The project started as an undergraduate graduation project on autonomous path planning for a robot that cuts conduit slots in indoor walls, and has been developed continuously since: ground-truth evaluation and reproducible experiments were added, fine alignment was rebuilt on visual servoing and state estimation, simulation-fidelity problems were corrected, and slot planning was extended into a complete pipeline that satisfies the slotting rules and is optimised and executed jointly over multiple stations.

Released under the [MIT licence](LICENSE).
