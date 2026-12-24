---
title: "Chapter 8: State Machines"
nav_order: 8
---

# Chapter 8: Putting It All Together — State Machines

You now have a car that can detect obstacles with **LiDAR** (Chapter 3), spot road markings with a **Camera** (Chapter 6), and steer smoothly around curves using **Proportional Control** (Chapter 7).

When you combine all three behaviors into one program, writing deeply nested `if / else` statements quickly becomes buggy—for example, if your car stops on a red line and never starts moving again because the camera still sees red underneath the bumper. Real autonomous vehicles solve this using a **Finite State Machine (FSM)** built with a C++ **`enum class`**.

In this final chapter, you will combine all of your sensors into one cohesive self-driving controller that obeys a red stop line, navigates a curve, and brakes for obstacles ahead.

---

## Part 1: Set Up the Full Test Course in Webots

Let's combine the road elements from Chapters 5, 6, and 7 into a single obstacle course:

1. **Keep your road from Chapter 5:**
   * **`StraightRoadSegment`** (`length = 100`, `width = 7`, `translation = 0 0 0`).
   * **`CurvedRoadSegment`** (`translation = 100 0 0`, `curvatureRadius = 30`, `angle = 1.5708`).
2. **Place the red stop line partway down the straightaway:**
   * Add (or move) your flat red `Solid` stripe from Chapter 6 to **`translation = 35 -1.75 0.01`** (`size = 0.6 3.5 0.02`, `baseColor = 1 0 0`).
3. **Place a `WoodenBox` obstacle further ahead in your lane:**
   * Move your **`WoodenBox`** to **`translation = 75 -1.75 0.5`** (40 meters past the red stop line).
4. **Reset your car to the starting line:**
   * Click **Reset (`|◀`)**, verify your car is at **`translation = 2 -1.75 0.4`**, and press **`Ctrl + S`** to save the world.

---

## Part 2: Designing a Clean `enum class` State Machine

A **Finite State Machine** ensures your car is always in exactly *one* well-defined mode at any instant, with clear rules for switching modes:

```cpp
enum class DriveState 
{
  CRUISING,       // Following the lane normally
  STOP_LINE_HOLD, // Pausing at a red stop line for 3 seconds
  OBSTACLE_BRAKE  // Emergency stop for a physical object in the lane
};
```

### Priority & Transition Rules
1. **Safety always overrides everything:** If LiDAR sees an object within `5.0` meters, switch immediately to `OBSTACLE_BRAKE` regardless of what the camera sees.
2. **Timed Stop-Line Hold (`3.0` seconds):** When the camera sees red paint—and we aren't in a short "cooldown" window from the stop line we just crossed—switch to `STOP_LINE_HOLD`, record the timestamp, and wait 3 seconds before resuming `CRUISING`.
3. **Default (`CRUISING`):** Run our Chapter 7 proportional lane-keeping algorithm at `25.0` km/h.

---

## Part 3: Final Code (`AutonomousCar` & `car_controller.cpp`)

We just need to add one tiny `getTime()` helper method to `AutonomousCar` so `main()` can time the 3-second stop without touching `driver_` directly.

### 1. Final `AutonomousCar.hpp`
```cpp
#pragma once

#include <memory>
#include <optional>
#include <webots/Camera.hpp>
#include <webots/Lidar.hpp>
#include <webots/vehicle/Driver.hpp>

struct RGB 
{
  int r = 0;
  int g = 0;
  int b = 0;
};

class AutonomousCar 
{
public:
  AutonomousCar();

  bool step();
  double getTime() const;

  // Sensor queries
  float getFrontObstacleDistance() const;
  RGB getRoadPixelColor() const;
  std::optional<int> findLeftLaneLineX() const;

  // Driving commands
  void drive(double speedKmh, double steeringAngle);
  void emergencyBrake();

private:
  std::unique_ptr<webots::Driver> driver_;
  webots::Lidar *lidar_ = nullptr;
  webots::Camera *camera_ = nullptr;
  int timeStep_ = 0;
  int numRays_ = 0;
  int camWidth_ = 0;
  int camHeight_ = 0;
};
```

### 2. Final `AutonomousCar.cpp`
```cpp
#include "AutonomousCar.hpp"
#include <algorithm>
#include <stdexcept>
#include <vector>

AutonomousCar::AutonomousCar() 
{
  driver_ = std::make_unique<webots::Driver>();
  timeStep_ = static_cast<int>(driver_->getBasicTimeStep());

  lidar_ = driver_->getLidar("lidar");
  
  if (lidar_ == nullptr)
    throw std::runtime_error("Error: Could not find 'lidar'!");
    
  lidar_->enable(timeStep_);
  numRays_ = lidar_->getHorizontalResolution();
  camera_ = driver_->getCamera("camera");
  
  if (camera_ == nullptr)
    throw std::runtime_error("Error: Could not find 'camera'!");
  
  camera_->enable(timeStep_);
  camWidth_ = camera_->getWidth();
  camHeight_ = camera_->getHeight();
}

bool AutonomousCar::step() 
{
  return driver_->step() != -1;
}

double AutonomousCar::getTime() const 
{
  return driver_->getTime();
}

float AutonomousCar::getFrontObstacleDistance() const 
{
  const float *rawRanges = lidar_->getRangeImage();
  std::vector<float> ranges(rawRanges, rawRanges + numRays_);

  int margin = static_cast<int>(ranges.size()) / 3;
  return *std::min_element(ranges.begin() + margin, ranges.end() - margin);
}

RGB AutonomousCar::getRoadPixelColor() const 
{
  const unsigned char *image = camera_->getImage();
  
  if (image == nullptr)
    return RGB{0, 0, 0};

  int x = camWidth_ / 2;
  int y = camHeight_ - 10;

  RGB color;
  
  color.r = webots::Camera::imageGetRed(image, camWidth_, x, y);
  color.g = webots::Camera::imageGetGreen(image, camWidth_, x, y);
  color.b = webots::Camera::imageGetBlue(image, camWidth_, x, y);
  
  return color;
}

std::optional<int> AutonomousCar::findLeftLaneLineX() const 
{
  const unsigned char *image = camera_->getImage();
  
  if (image == nullptr)
    return std::nullopt;

  int scanY = camHeight_ - 12;
  int sumX = 0;
  int whitePixelCount = 0;

  for (int x = 0; x < camWidth_ / 2; ++x) 
  {
    int r = webots::Camera::imageGetRed(image, camWidth_, x, scanY);
    int g = webots::Camera::imageGetGreen(image, camWidth_, x, scanY);
    int b = webots::Camera::imageGetBlue(image, camWidth_, x, scanY);

    if (r > 200 && g > 200 && b > 200) 
    {
      sumX += x;
      ++whitePixelCount;
    }
  }

  if (whitePixelCount == 0)
    return std::nullopt;

  return sumX / whitePixelCount;
}

void AutonomousCar::drive(double speedKmh, double steeringAngle) 
{
  driver_->setBrakeIntensity(0.0);
  driver_->setSteeringAngle(steeringAngle);
  driver_->setCruisingSpeed(speedKmh);
}

void AutonomousCar::emergencyBrake() 
{
  driver_->setCruisingSpeed(0.0);
  driver_->setBrakeIntensity(1.0);
}
```

### 3. Final `car_controller.cpp`
Build with **`Ctrl + Shift + B`** and hit **Play (`▶`)** in Webots. Watch the console as your car transitions states:
1. Cruises down the lane (`CRUISING`).
2. Stops at the red line for 3 seconds (`STOP_LINE_HOLD`), then automatically resumes driving.
3. Detects the wooden box ahead (`OBSTACLE_BRAKE`) and comes to a safe stop—and if you hold **`Shift`** and drag the box out of the way, the car immediately resumes lane-keeping into the 90-degree curve!

```cpp
#include "AutonomousCar.hpp"
#include <algorithm>
#include <iostream>

enum class DriveState 
{
  CRUISING,
  STOP_LINE_HOLD,
  OBSTACLE_BRAKE
};

int main() 
{
  try 
  {
    AutonomousCar car;

    DriveState state = DriveState::CRUISING;
    double stopStartTime = 0.0;
    double lastStopCompletedTime = -10.0; // Cooldown so we don't re-trigger on the same line

    const int targetX = 25;
    const double kP = 0.008;
    double lastSteering = 0.0;

    while (car.step()) 
    {
      double now = car.getTime();

      // 1. SENSE: Gather all sensor data
      float obstacleDist = car.getFrontObstacleDistance();
      RGB roadColor = car.getRoadPixelColor();
      std::optional<int> lineX = car.findLeftLaneLineX();

      bool obstacleAhead = (obstacleDist < 5.0f);
      bool seesRedLine = (roadColor.r > 180 && roadColor.g < 80 && roadColor.b < 80);
      bool cooldownFinished = (now - lastStopCompletedTime) > 4.0;

      // 2. THINK: Update the Finite State Machine
      if (obstacleAhead) 
      {
        if (state != DriveState::OBSTACLE_BRAKE) 
        {
          std::cout << "[STATE] Obstacle detected! Switching to OBSTACLE_BRAKE\n";
          state = DriveState::OBSTACLE_BRAKE;
        }
      } 
      else if (state == DriveState::OBSTACLE_BRAKE) 
      {
        // Obstacle was cleared
        std::cout << "[STATE] Path clear! Resuming CRUISING\n";
        state = DriveState::CRUISING;
      } 
      else if (state == DriveState::CRUISING && seesRedLine && cooldownFinished) 
      {
        std::cout << "[STATE] Red stop line detected! Holding for 3 seconds...\n";
        state = DriveState::STOP_LINE_HOLD;
        stopStartTime = now;
      } 
      else if (state == DriveState::STOP_LINE_HOLD && (now - stopStartTime) >= 3.0) 
      {
        std::cout << "[STATE] Stop complete! Resuming CRUISING\n";
        state = DriveState::CRUISING;
        lastStopCompletedTime = now;
      }

      // 3. ACT: Execute the behavior for the current state
      switch (state) 
      {
        case DriveState::OBSTACLE_BRAKE:
        case DriveState::STOP_LINE_HOLD:
          car.emergencyBrake();
          break;

        case DriveState::CRUISING:
          if (lineX.has_value()) 
          {
            int error = lineX.value() - targetX;
            lastSteering = std::clamp(kP * error, -0.4, 0.4);
          }
          
          car.drive(25.0, lastSteering);
          break;
      }
    }
  } 
  catch (const std::exception &e) 
  {
    std::cerr << e.what() << "\n";
    return 1;
  }

  return 0;
}
```

---

## Final Capstone Challenge

You now have a complete, modular self-driving vehicle codebase built from scratch in modern C++.

* **Your Task:** Expand your road in Webots into a **closed oval track** using two `StraightRoadSegment` pieces and two 180-degree `CurvedRoadSegment` pieces (`angle = 3.1416`), place a red stop line on one straightaway, and let your car run continuous autonomous laps!
