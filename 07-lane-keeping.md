---
title: "Chapter 7: Lane Keeping"
nav_order: 7
---

# Chapter 7: Lane Keeping — Following the Road

In Chapter 6, we checked a single pixel on the road to detect a red stop line. To keep a car centered in its lane—especially around curves—checking one pixel isn't enough. We need to know **where** the lane line is horizontally across the camera's field of view and steer proportionally to keep it in the right spot.

In this chapter, you will scan a horizontal row of camera pixels to locate the white centerline on the left side of your lane, use **`std::optional`** (from C++17) to handle gaps between dashed lines, and write a **Proportional Controller (P-Control)** to steer smoothly around the curved road.

---

## Part 1: Prepare Your Road World in Webots

1. **Clear the red stop line:**
   * If you still have the red `Solid` stop line from Chapter 6 blocking your lane, either delete it or drag it off the asphalt so the car can drive continuously.
2. **Verify your road layout (from Chapter 5):**
   * Make sure you have your **`StraightRoadSegment`** (`length = 100`) connected to your **`CurvedRoadSegment`** (`translation = 100 0 0`, `curvatureRadius = 30`, `angle = 1.5708`).
   * Make sure your car is placed in the right-hand lane (`translation = 2 -1.75 0.4`, `rotation = 0 0 1 0`) and your `Camera` has `width = 128`, `height = 64`, and `rotation = 0 1 0 0.25`.
3. **Check your dashcam preview:**
   * When your car sits in the right-hand lane, the road's white centerline appears on the **left side** of your dashcam window (roughly around pixel `x = 25` out of `128`).

---

## Part 2: Scanning a Pixel Row & Proportional Steering

### 1. Finding the Line (`std::optional<int>`)
Instead of checking one pixel, we loop horizontally across the left half of a row near the bottom of the camera frame (`y = camHeight_ - 12`, `x = 0` to `camWidth_ / 2`).
* Any pixel with high Red, Green, and Blue (`r > 200 && g > 200 && b > 200`) belongs to the white road line.
* Because the centerline is **dashed**, there will be moments when the camera looks at empty asphalt between dashes. Returning **`std::optional<int>`** lets our function cleanly return either the line's average `x` coordinate or `std::nullopt` when looking at a gap.

### 2. Proportional Steering (P-Control)
Rather than jerky `if/else` steering ("turn hard left" / "turn hard right"), real self-driving cars steer smoothly in proportion to how far off-center they are:

\[\text{error} = \text{lineX} - \text{targetX}\]

\[\text{steeringAngle} = k_P \times \text{error}\]

* **`targetX` (`25`):** Where the white centerline sits in the camera image when the car is perfectly centered in the right lane.
* **When the road curves left:** The white line shifts toward the left edge of the camera (`lineX = 10`). `error` is negative (`10 - 25 = -15`), producing a **negative** steering angle that turns the car **left** to follow the curve.
* **When the car drifts too close to the center line:** The white line shifts toward the middle of the camera (`lineX = 45`). `error` is positive (`45 - 25 = +20`), producing a **positive** steering angle that steers the car **right** back into its lane.
* **`kP` (`0.008`):** A small tuning constant that converts pixel error into gentle radians, wrapped in `std::clamp` so the wheels never over-turn.

---

## Part 3: Update `AutonomousCar` & `car_controller.cpp`

We will keep all of our existing LiDAR and color methods intact so we can combine everything in Chapter 8.

### 1. Updated `AutonomousCar.hpp`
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
  float getFrontObstacleDistance() const;
  RGB getRoadPixelColor() const;

  // Scans a bottom row of the camera and returns the X coordinate of the left lane line
  std::optional<int> findLeftLaneLineX() const;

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

### 2. Updated `AutonomousCar.cpp`
Add the `findLeftLaneLineX()` method to **`AutonomousCar.cpp`**:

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

  // Scan the left half of the image for white lane paint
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
    return std::nullopt; // Currently passing over a gap in a dashed line

  return sumX / whitePixelCount; // Return the center X of the painted stripe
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

### 3. Updated `car_controller.cpp`
Build with **`Ctrl + Shift + B`** and hit **Play (`▶`)**—your car will cruise down the straightaway and smoothly steer around the 90-degree curve!

```cpp
#include "AutonomousCar.hpp"
#include <algorithm>
#include <iostream>

int main() 
{
  try
    AutonomousCar car;

    const int targetX = 25;      // Desired pixel position of the left lane line
    const double kP = 0.008;     // Proportional steering gain
    double lastSteering = 0.0;   // Holds steering steady across dashed-line gaps

    while (car.step()) 
    {
      std::optional<int> lineX = car.findLeftLaneLineX();

      if (lineX.has_value()) 
      {
        int error = lineX.value() - targetX;
        double rawSteering = kP * error;
        lastSteering = std::clamp(rawSteering, -0.4, 0.4);
      }

      car.drive(25.0, lastSteering);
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

## Lab Challenge (Try This Next!)

Notice how `kP = 0.008` works smoothly at `25.0` km/h, but if you double the car's speed to `50.0` km/h, the car may swing wide on the curve or wobble back and forth (oscillate).

* **Your Task:** Increase the cruising speed to **`45.0` km/h** and tune `kP` and `targetX` in `car_controller.cpp` until the car takes the 90-degree curve cleanly without crossing the white line or wobbling on the straightaway.
