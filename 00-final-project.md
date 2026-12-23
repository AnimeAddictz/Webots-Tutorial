---
layout: default
title: "Autonomous Delivery Rover (PROJECT)"
---

# Autonomous Delivery Rover

Up to this point, you have learned how to use sensors, build roads, process camera frames, and write state machines in isolation. In real-world robotics, the hardest challenge is **integration**—making multiple systems work together without fighting each other for control of the robot.

In this capstone project, you will build **The Autonomous Delivery Rover** from scratch. Your robot must navigate a custom road course, stay inside its lane using computer vision, detect and swerve around unexpected roadblocks using LiDAR, and stop precisely on a colored delivery pad.

---

## Project Architecture

Before writing any code, look at how all eight previous lessons connect into a single control loop:

```text
[ Camera ] ──► Lane Detection (06, 07) ──┐
                                         ├──► [ State Machine (08) ] ──► [ Wrapper Class (04) ] ──► Motors
[ LiDAR  ] ──► Obstacle Vectors (02, 03) ┘
```

To keep your code manageable and easy to debug, you will build this project in **four progressive parts**. Do not move on to the next part until your robot reliably passes the **Checkpoint** for the current part.

---

## Part 1: World & Robot Setup
**Skills Used:** `01-setup`, `04-wrapper-class`, `05-road-building`

### Engineering Goal
Create a clean simulation environment and a reusable robot controller interface before adding any autonomous logic.

### Tasks
1. **Build the Track:** Create a new Webots world (`delivery_course.wbt`). Using the road-building techniques from Lesson 05, construct a closed or point-to-point road track that includes:
   * A straight starting section.
   * At least one gentle curve and one sharp turn.
   * A distinct **Delivery Zone** at the end (e.g., a bright red or green flat box/mat placed across the lane).
2. **Configure the Rover:** Place your robot at the start of the road. Ensure it has:
   * Differential drive wheels (or Ackerman steering, matching your wrapper class).
   * A forward-facing **Camera** angled slightly downward to see the road lines.
   * A 2D **LiDAR** mounted flat on top with an unobstructed forward view.
3. **Set Up the Wrapper:** Import your robot wrapper class from Lesson 04 into a new controller named `delivery_rover`. Verify that you can cleanly call methods like `set_speed()`, `get_camera_image()`, and `get_lidar_ranges()`.

### ✅ Checkpoint 1
Write a quick 10-line test loop that drives the rover forward for 2 seconds while printing the camera resolution and the front-most LiDAR distance reading to the console without errors.

---

## Part 2: Vision-Based Lane Following
**Skills Used:** `06-camera-basics`, `07-lane-keeping`

### Engineering Goal
Enable the rover to autonomously drive from the start of the course to the Delivery Zone by tracking road markings, and stop when it arrives.

### Tasks
1. **Lane Tracking:** Implement your image-processing pipeline from Lesson 07 to calculate the lane center error and steer the rover smoothly along both straightaways and curves.
2. **Destination Detection:** Add a second color filter to your camera processing function that looks for the color of your **Delivery Zone** pad.
3. **Arrival Logic:** Count how many pixels in the bottom third of the camera frame match the Delivery Zone color. Once that count crosses a threshold (meaning the rover is directly on top of the pad), bring the motors to a complete stop.

### 💡 Engineering Hint
> Tune your steering gain (`Kp`) on the sharpest curve first. If your robot oscillates (wobbles) on straightaways, slightly lower your forward base speed or add a small derivative (`Kd`) damping term.

### ✅ Checkpoint 2
With no obstacles on the road, your rover drives the entire course smoothly, handles every turn without leaving the lane, and comes to a dead stop on the Delivery Zone pad.

---

## Part 3: LiDAR Obstacle Detection
**Skills Used:** `02-first-sensor-distance`, `03-lidar-and-vectors`

### Engineering Goal
Give the rover spatial awareness so it can detect roadblocks without getting distracted by off-road scenery.

### Tasks
1. **Place Roadblocks:** Add 2 or 3 static obstacles (such as wooden crates or traffic cones) directly in the rover's lane on straight sections of the road.
2. **Define a Safety Cone:** Using your vector math from Lesson 03, filter the raw LiDAR point cloud so you only inspect points within a narrow forward field of view (e.g., `-25°` to `+25°` straight ahead) and within a trigger distance (e.g., `< 0.8 meters`).
3. **Calculate Closest Threat:** Write a helper function `check_obstacle()` that returns two values:
   * `obstacle_detected` (`True` or `False`)
   * `closest_angle` (the angle of the nearest point, so the robot knows whether the box is slightly to its left or right).

### 💡 Engineering Hint
> Do **not** trigger obstacle avoidance on a single noisy LiDAR ray. Require at least 3–5 adjacent rays to fall below your distance threshold before setting `obstacle_detected = True`.

### ✅ Checkpoint 3
Drive the rover using your Part 2 lane-following code, but print `"OBSTACLE AHEAD at [angle]"` to the console whenever it approaches a crate—without reacting to walls or trees far off the side of the road.

---

## Part 4: The Master State Machine
**Skills Used:** `08-state-machines` (and everything else!)

### Engineering Goal
Combine lane following and obstacle detection into a unified decision-making brain that can swerve around roadblocks and seamlessly find the road again.

### Tasks
Design a Finite State Machine (FSM) with the following four states:

| State | Active Behavior | Transition Trigger |
| :--- | :--- | :--- |
| **`LANE_FOLLOW`** | Camera steers the rover along the lane. | • LiDAR detects obstacle → **`AVOID_OBSTACLE`**<br>• Camera sees Delivery Pad → **`DELIVERED`** |
| **`AVOID_OBSTACLE`** | Camera steering is ignored. Execute a timed or distance-based swerve around the box. | • Swerve maneuver completes → **`REJOIN_LANE`** |
| **`REJOIN_LANE`** | Steer gently back toward the original lane while scanning the camera for road lines. | • Camera reliably sees lane markings again → **`LANE_FOLLOW`** |
| **`DELIVERED`** | Set motor speeds to `0.0`. Mission complete. | • None (Terminal State) |

### 💡 Engineering Hint
> The trickiest transition is **`AVOID_OBSTACLE` → `REJOIN_LANE`**. During the swerve, your camera will temporarily lose sight of the lane. Do not switch back to `LANE_FOLLOW` immediately—use a `REJOIN_LANE` state that angles the robot back toward the road until the lane lines re-enter the center of the camera's view.

### ✅ Final Verification
Run the simulation from start to finish. Your rover must:
1. Follow the lane through curves.
2. Detect every crate blocking the road.
3. Smoothly swerve around each crate without clipping it.
4. Re-acquire the lane after passing each obstacle.
5. Stop automatically on the Delivery Zone pad.

---

## Stretch Challenges (Optional)
Once your rover completes the core mission, try upgrading your controller with one of these real-world robotics features:
* **Dynamic Obstacles:** Make one of the crates move slowly across the road, forcing your rover to stop and wait (`WAIT_FOR_CLEAR`) instead of swerving.
* **Two-Lane Passing:** Build a two-lane road with a dashed center line so your rover explicitly shifts into the oncoming lane to pass, then merges back.
