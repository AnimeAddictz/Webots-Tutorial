---
title: "Chapter 6: Camera Basics"
nav_order: 6
---

# Chapter 6: Camera Basics — Seeing Colors

LiDAR is great at measuring distance to physical obstacles, but it cannot see flat paint on the road—like lane lines, crosswalks, or red stop bars. For that, self-driving cars rely on cameras.

In this chapter, you will mount a front dashcam onto your car, view the live camera feed inside Webots, read the **RGB (Red, Green, Blue)** color values of a single pixel on the asphalt ahead, and program your car to stop at a red stop line.

---

## Part 1: Mount a `Camera` & Add a Red Stop Line in Webots

1. **Attach a `Camera` to your car:**
   * In the left **Scene Tree**, expand your car (`TeslaModel3` or `SimpleVehicle`).
   * Click on **`sensorsSlotTop`** (the windshield/roof sensor slot—if your car model only has `sensorsSlotFront`, use that instead).
   * Click the **`+` (Add a node)** button, search for **`Camera`**, and double-click it.
2. **Configure the camera resolution and angle:**
   * Expand the new **`Camera`** node in the Scene Tree and adjust these fields:
     * **`name`:** Verify it is set to `"camera"`.
     * **`width`:** Set to **`128`** *(keeps image processing fast and easy to inspect)*.
     * **`height`:** Set to **`64`**.
     * **`rotation`:** Set to **`0 1 0 0.25`** *(tilts the camera slightly downward so the bottom half of the image looks directly at the road ahead instead of mostly sky)*.
3. **Create a flat red stop line on your road:**
   * Remove or move your `WoodenBox` off the road so the LiDAR doesn't trigger early.
   * Click the **`+`** button at the top of the Scene Tree, search for **`Solid`**, and double-click it.
   * Set the `Solid` node's **`translation`** to **`20 -1.75 0.01`** (20 meters ahead in your right lane, sitting flat on the asphalt).
   * Expand the `Solid` node → click **`children`** → click **`+`** → search **`Shape`** and add it.
   * Inside `Shape`:
     * Click **`appearance`** → **`+`** → add **`PBRAppearance`**, then set its **`baseColor`** to **`1 0 0`** (bright red).
     * Click **`geometry`** → **`+`** → add **`Box`**, then set its **`size`** to **`0.6 3.5 0.02`** (a flat red stripe across your lane).
4. **Save (`Ctrl + S`) and preview the dashcam:**
   * Press **Play (`▶`)** briefly—as soon as C++ enables the camera, Webots automatically opens a live dashcam overlay window in the top-left corner of your 3D view!

---

## Part 2: How Webots `Camera` & RGB Pixels Work in C++

According to the [Webots Camera Reference](https://cyberbotics.com/doc/reference/camera "Webots Camera documentation"), a camera image is a 2D grid of pixels where **`(0, 0)` is the top-left corner** and **`(width - 1, height - 1)` is the bottom-right corner**.

1. **Grab the raw image buffer (inside the loop):**
   ```cpp
   const unsigned char *image = camera_->getImage();
   ```
2. **Extract Red, Green, and Blue (`0` to `255`) for any `(x, y)` pixel:**
   Webots provides three static helper functions on `webots::Camera`:
   ```cpp
   int r = webots::Camera::imageGetRed(image, width, x, y);
   int g = webots::Camera::imageGetGreen(image, width, x, y);
   int b = webots::Camera::imageGetBlue(image, width, x, y);
   ```
3. **How to recognize "Red" without getting fooled by white paint:**
   * Dark asphalt has low values across all three channels (around `R: 60, G: 60, B: 60`).
   * White lane paint has *high* values across all three channels (`R: 230, G: 230, B: 230`).
   * Red paint has **high Red** *and* **low Green/Blue** (`r > 180 && g < 80 && b < 80`). Checking all three channels stops your car from slamming the brakes on white lines!

---

## Part 3: Update `AutonomousCar` & `car_controller.cpp`

Let's add a simple `RGB` struct and a `getRoadPixelColor()` method to our `AutonomousCar` class from Chapter 4 so `main()` stays clean.

### 1. Updated `AutonomousCar.hpp`
```cpp
#pragma once

#include <memory>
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

  // Inspect a pixel centered horizontally and near the bottom of the frame (just ahead of the bumper)
  int x = camWidth_ / 2;
  int y = camHeight_ - 10;

  RGB color;
  
  color.r = webots::Camera::imageGetRed(image, camWidth_, x, y);
  color.g = webots::Camera::imageGetGreen(image, camWidth_, x, y);
  color.b = webots::Camera::imageGetBlue(image, camWidth_, x, y);
  
  return color;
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
Build with **`Ctrl + Shift + B`** and hit **Play (`▶`)**—your car will cruise down the lane and stop right on the red stripe!

```cpp
#include "AutonomousCar.hpp"
#include <iostream>

int main() 
{
  try 
  {
    AutonomousCar car;

    while (car.step()) 
    {
      RGB roadColor = car.getRoadPixelColor();
      std::cout << "Road RGB: (" << roadColor.r << ", " << roadColor.g << ", " << roadColor.b << ")\n";

      bool seesRedStopLine = (roadColor.r > 180 && roadColor.g < 80 && roadColor.b < 80);

      if (seesRedStopLine)
        car.emergencyBrake();
      else
        car.drive(25.0, 0.0);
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

Before we build full lane-keeping in Chapter 7, you need to know what RGB values your camera sees for **asphalt** versus **white lane lines**.

* **Your Task:** Add a second helper method `RGB getLeftPixelColor() const` that checks a pixel near the left edge of your lane (`x = 15, y = camHeight_ - 10`) and print its `(R, G, B)` values to the Webots console while driving down the straight road from Chapter 5. Notice how the values jump whenever a white dash passes underneath!
