---
title: "Chapter 3: Lidar and Vectors"
nav_order: 3
---

# Chapter 3: Scanning Wide — 2D LiDAR & `std::vector`

In Chapter 2, our single-beam `DistanceSensor` worked great—as long as the obstacle was dead-center in front of the car. If a box sits slightly to the left or right of the car's centerline, a single laser shoots right past it and the car crashes.

In this chapter, you will upgrade to a **2D LiDAR** sensor, which sweeps a wide fan of laser beams across the front of the car. Instead of wrestling with raw C-style pointer arithmetic, we will copy the LiDAR's readings into a familiar **`std::vector<float>`** and use the C++ Standard Template Library (`<algorithm>`) to find the closest obstacle in one line of code.

---

## Part 1: Mount a 2D `Lidar` in Webots

1. **Clean up or keep your old sensor:**
   * In the left **Scene Tree**, expand your car (`TeslaModel3` or `SimpleVehicle`) and find **`sensorsSlotFront`**.
   * *(Optional)* You can delete `front_sensor` from Chapter 2 or leave it there—Webots lets you mount multiple sensors at once.
2. **Attach the LiDAR:**
   * Click on **`sensorsSlotFront`**, click the **`+` (Add a node)** button, search for **`Lidar`**, and double-click it.
3. **Configure the LiDAR properties:**
   * Expand the new **`Lidar`** node in the Scene Tree and set these fields:
     * **`numberOfLayers`:** Set to `1` *(makes it a flat 2D horizontal fan instead of a 3D point cloud)*.
     * **`maxRange`:** Set to `20.0` *(sets maximum detection distance to 20 meters)*.
     * **`name`:** Verify it is set to `"lidar"` *(exact string C++ will look for)*.
   * *(Note: Leave `fieldOfView` at its default `1.5708` radians, which gives you a 90-degree wide scanning fan across the front of your bumper.)*
4. **Make the laser fan visible:**
   * At the top menu of Webots, click **View → Optional Rendering → Show Lidar Ray Paths**. You will now see a wide fan of laser rays shooting out from the front of your car.
5. **Offset your obstacle:**
   * Hold **`Shift`** and drag your **`WoodenBox`** about **12 meters ahead**, shifted slightly to the **left or right** of the car's center (a spot where Chapter 2's single laser beam would have completely missed it).
   * Press **`Ctrl + S`** to save your world.

---

## Part 2: Turning Raw LiDAR Pointers into a `std::vector`

Under the hood, Webots' [Lidar C++ API](https://cyberbotics.com "Webots Lidar documentation") hands you a raw C-style pointer (`const float *`) pointing to an array of distances measured from left (`index 0`) to right (`index width - 1`):

```cpp
const float *rawRanges = lidar->getRangeImage();
int numRays = lidar->getHorizontalResolution();
```

Working directly with raw pointers makes it easy to accidentally read out of bounds. Instead, we can copy that raw array straight into a **`std::vector<float>`** using its two-pointer constructor:

```cpp
std::vector<float> ranges(rawRanges, rawRanges + numRays);
```

### Why `std::vector` Makes This Easy
* **Automatic bounds awareness:** `ranges.size()` always knows how many laser beams exist.
* **Built-in STL algorithms:** Instead of writing a manual `for` loop with `if (rawRanges[i] < min)`, you can include `<algorithm>` and find the closest obstacle across the entire 90-degree fan in one line:
  ```cpp
  float closestObstacle = *std::min_element(ranges.begin(), ranges.end());
  ```
* **Handles empty space automatically:** Whenever a LiDAR beam hits nothing within `20.0` meters, Webots sets that beam's value to `INFINITY`. Because any real obstacle distance (like `8.4` meters) is smaller than `INFINITY`, `std::min_element` naturally ignores clear space and picks out the closest real object.

---

## Part 3: Complete C++ Code (`car_controller.cpp`)

Open **`car_controller.cpp`** in Visual Studio 2022, replace everything with the code below, press **`Ctrl + Shift + B`** to build, and click **Play (`▶`)** in Webots:

```cpp
#include <algorithm>
#include <iostream>
#include <vector>
#include <webots/Lidar.hpp>
#include <webots/vehicle/Driver.hpp>

using namespace webots;

int main() 
{
  Driver driver;
  int timeStep = (int)driver.getBasicTimeStep();

  // 1. Grab the LiDAR pointer and enable it
  Lidar *lidar = driver.getLidar("lidar");
  if (lidar == nullptr) 
  {
    std::cerr << "Error: Could not find 'lidar' in sensorsSlotFront!\n";
    return 1;
  }
  
  lidar->enable(timeStep);
  int numRays = lidar->getHorizontalResolution();

  // Drive straight ahead at 30 km/h
  driver.setSteeringAngle(0.0);
  driver.setCruisingSpeed(30.0);

  while (driver.step() != -1) 
  {
    // 2. SENSE: Copy raw LiDAR pointer array into a safe std::vector
    const float *rawRanges = lidar->getRangeImage();
    std::vector<float> ranges(rawRanges, rawRanges + numRays);

    // Find the closest object across the entire 90-degree laser fan
    float closestDistance = *std::min_element(ranges.begin(), ranges.end());
    std::cout << "Closest object in fan: " << closestDistance << " m\n";

    // 3. THINK & ACT: Brake if ANY ray in the fan sees an object within 5 meters
    if (closestDistance < 5.0f) 
    {
      driver.setCruisingSpeed(0.0);
      driver.setBrakeIntensity(1.0);
    } 
    else 
    {
      driver.setBrakeIntensity(0.0);
      driver.setCruisingSpeed(30.0);
    }
  }

  return 0;
}
```

---

## Lab Challenge (Try This Next!)

Checking the *entire* 90-degree fan (`ranges.begin()` to `ranges.end()`) has one real-world flaw: if you later drive down a road with parked cars or trees off to the far left or right, the outer edges of the LiDAR fan will see them and slam the brakes even though your lane is completely clear!

* **Your Task:** Use `std::vector` iterator math to narrow your search cone to just the **middle third** of the rays:
  ```cpp
  int margin = ranges.size() / 3;
  float centerClosest = *std::min_element(ranges.begin() + margin, ranges.end() - margin);
  ```
  Test this by placing the `WoodenBox` far off to the side of the car—your car should ignore it and keep driving!
