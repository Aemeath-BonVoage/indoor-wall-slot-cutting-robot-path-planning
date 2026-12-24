# Indoor Wall Slot-Cutting Robot: a Simulation Study

A two-page summary. Code, data and full report: [github.com/Aemeath-BonVoage/indoor-wall-slot-cutting-robot-path-planning](https://github.com/Aemeath-BonVoage/indoor-wall-slot-cutting-robot-path-planning). All results are simulated (ROS 2 Humble, Gazebo Classic 11) or computed offline; no real wall has been cut.

## Problem

Electrical conduits in masonry walls run in slots that are cut by hand. A mobile robot that takes over the job faces three difficulties. A flat wall tells a laser scanner how far away it is, but not where along it the robot stands. The cutting force pushes a light base away. And a slot must obey rules: no horizontal slot in a load-bearing wall, a minimum bending radius for the conduit, clearance to boxes and openings.

The simulated robot has a mecanum base, which can drive sideways, and an arm with three linear axes and a turning blade (Figure 1). The arm reaches 12 cm along the wall, so the robot works from a row of parked positions, called stations (Figure 2). In a dry cut the tool tip follows the slot 10 mm in front of the wall and removes nothing. Where a cutting force is applied, a model computes it and it acts on the base.

![Robot at the wall](../experiments/demo/demo_cut.png)

*Figure 1: A dry cut in Gazebo. Top: the robot at station 9 of 11. Bottom: the wall from the front, planned slots white, true tool-tip path orange, one coloured band per station. The upper slot crosses two tags, which a real cut would destroy; later runs hang them at 0.95 m, out of reach.*

![Pipeline](fig_pipeline.png)

*Figure 2: From a wall task to the executed cuts. The planner runs offline; a behaviour tree executes the plan.*

## 1. Knowing where the base is along the wall

An extended Kalman filter fuses AprilTags on the wall, a 2D LiDAR and wheel odometry. It estimates the base pose, the true tag positions and the sideways scale error of the odometry. On the example wall, with three tags 0.6 m apart and an assumed encoder error model, the largest tool-tip error along the wall at 11 stations is 0.8 mm (median of 4 runs). With one tag and odometry between stations it is 24.6 mm, and 29 % of the slot line is missed (Figure 3a); mostly from the constant 3 % sideways error assumed in simulation; estimating that scale alone brings one tag to 1.6–1.7 mm. With all tags but the reference 5 mm off their recorded positions the error is 5.3–5.6 mm if the record is trusted, 0.6–1.1 mm if they are estimated.

## 2. Holding still in the cut, and what limits the feed

A modelled brick cut at 5.5 mm/s pushes the base with about 16 N and 11 N·m. The simulated base has no static friction, so a proportional hold lets the tool tip move 79 mm along the slot and a PID hold 8.6–12.7 mm. A disturbance observer keeps the peak during the cut to 6.2–6.4 mm, and with feedforward from the force model to 4.3–5.5 mm (Figure 3b); just after the cut, when the force vanishes, the tip moves up to 6.1–8.8 mm (19.0–23.3 mm with PID; 13.6–13.8 mm with the observer if the force acts at the blade). The force grows with the speed of the blade and so closes a second loop: in a linear model the phase margin drops from 52° to 29°, and a slow oscillation appears whose period (6.6 s) is 8 % shorter than in the simulation (both use the same assumed force law). With brick 50 % harder than assumed the linear loop is close to its stability limit.

In an offline model locked wheels, if stiff enough, hold better than all these controllers, so a real robot should lock them first. Friction then sets the limit of horizontal slots: by a static estimate (assumed friction coefficient 0.3, safety factor 1.5) it allows 5.5 mm/s in brick, 67 % of the spindle power 9.1 mm/s; above a coefficient of about 0.47 the spindle is the limit.

## 3. Planning slots and stations together, with proofs

Slot routes come from an A\* search in which every step is one whole straight segment, so limits on segment length are checked exactly for the centre line of the slot. Routes and stations are then searched together for a short predicted station time (moving, settling and cutting); the search is heuristic, and every wall gets a lower bound on that time. On 400 random walls (offline, feeding boxes assigned at random), 320 have a plan that keeps all encoded rules, 25 are proven to have none within the height the arm reaches, and 55 are undecided. Of the 201 non-load-bearing walls with a plan, 137 reach the bound, so no faster plan exists for them under the time model. Both proofs assume slots on the planner's 1 cm grid; 24 of the 25 proofs of infeasibility also hold for any slot position. Compared with rule-based routes and the fewest stations that cover them (the formulation of Nguyen et al. 2023), joint planning saves 1.8 % of the predicted time in a dry cut and 3.5 % at 5.5 mm/s on the 154 non-load-bearing walls where both find a plan, and nothing on load-bearing walls. The example wall (two slots, 2.76 m) takes about 160 s in a dry cut and 980 s at 5.5 mm/s. The search method, covering with the fewest stations and the parity argument behind the proofs are known; what the literature search did not find is choosing slot routes by the time of the stations they need, with a bound for every wall.

## 4. Checking the simulation and the software, then testing predictions

Several results first looked wrong because the simulator, or the project's own software, was wrong. The base turned at only 18–37 % of the commanded rate (early measurement, raw data not kept). On a busy computer, sensor data were processed more than 1 s late. The modelled cutting force flipped with every small reversal of the feed, which shook the base at 11–15 Hz during most plunges, and it kept pushing after the blade had left the material; the whole-wall runs under load were then repeated.

Station times and position errors were predicted before the runs for six new wall tasks: random slot layouts, all executed at the same flat simulated wall. All 12 runs (dry cut) reached every station. The largest error of the position estimate in each run lay inside its predicted range, which is wide (a factor of 4 to 10). The stations took 2.3–4.8 % longer than predicted (criterion: 2 %), mainly because the software had changed since the calibration; a recalibrated model is within −1.1 to +2.0 % on the 6 runs not used for it (same tasks, other slip seeds; 5 within 2 %). The tool-tip error is at most 1.4 mm at stations with a tag in view on arrival and reaches 8.6 mm at the others, where up to 78 % of the slot line is missed; with six tags 0.6 m apart, hung out of the arm's reach, the largest error in the same tasks is 2.2 mm (Figure 3c).

![Results](fig_front.png)

*Figure 3: (a) Largest tool-tip error along the wall over the 11 stations of a run, dry cut; bars: medians; open circles: tags 5 mm off. (b) Peak tool-tip deviation per horizontal cut under the modelled cutting force; numbers are medians, the text gives the largest cut. (c) Tool-tip error at every station of the six new wall tasks against the distance to the nearest tag; dotted: 3 mm.*

## Limitations and next step

- **No hardware**, an ideal camera; cutting force, floor friction, wheel slip and encoder errors are assumed, not measured. The feedforward is 70 % of the force from the same model that produces it. The hold relies on wheel odometry, which does not see slipping wheels: with a contact model that has no static friction, so that the wheels creep under any force, the tip drifts 75–102 mm on average within one 60 mm cut (offline), and in the one Gazebo run on such a base the first cut was stopped twice for slip. Peak deviations count the base only; with the force at the blade (3 runs) the tip went up to 4.6 mm too deep. The filter is overconfident in heading (threefold).
- **Low slots only, given geometry.** The arm reaches 0.27–0.80 m above the floor: sockets, but not switches. The wall, its boxes and openings come from a task file; the designer's consent to horizontal slots, which the code requires, is assumed. Breaking out the core between the two cuts is not covered. The planner treats the blade as a point, although the cut in the surface runs about 6 cm past every corner (so a 48 cm run exceeds the 50 cm limit), and it does not check whether the base fits beside a wall corner (104 of the 320 solved walls have a station that close).
- **Small samples, no success rate.** Most conditions have 2–10 runs, a few only one, mostly on one wall; only finished runs are counted. Time savings are predictions; measured against rule-based routes on the example wall: 3.2 % (2.4 % predicted), and 4.3 % under load (before the force faults were fixed).
- **Next step.** The friction limit on the feed depends on the direction of the cut and the height of the tool. It should enter the choice of routes and stations, and the feed should slow down before the wheels slip. Both need measured forces.

**Written for this project:** slot and joint planners, bounds and infeasibility proofs; wall EKF, parking controller, observer hold; mecanum controller, simulated base, force plugin; behaviour-tree nodes and skill servers. **Reused:** Nav2, SLAM Toolbox, robot_localization, ros2_control, BehaviorTree.CPP, OpenCV, Gazebo.
