# Chapter 2: Sensing the World — LiDAR & Automatic Emergency Braking

In Chapter 1, our car drove blindly in a circle. To make it autonomous, every robotics program follows a continuous **Sense → Think → Act** loop inside `while (driver.step() != -1)`.

In this lesson, you will mount a **LiDAR** (Light Detection and Ranging) sensor to the front bumper of your car, read distance measurements in C++, and program **Automatic Emergency Braking (AEB)** to stop before hitting an obstacle.

---

## Part 1: Hardware Setup in Webots

Before writing any C++, you must physically attach the sensor to your car in the simulation. If C++ asks for a sensor that doesn't exist on the car, Webots returns `nullptr` and your program will crash.

1. **Add a LiDAR to your car:**
   * In the left **Scene Tree**, expand your car (`TeslaModel3` or `SimpleVehicle`).
   * Find the **`sensorsSlotFront`** field, click it, and click the **`+` (Add a node)** button.
   * Search for **`Lidar`** and double-click it to attach it to the front bumper.
2. **Configure the LiDAR properties:**
   * Expand the new **`Lidar`** node in the Scene Tree and adjust these three fields so it acts like a long-range car sensor:
     * **`numberOfLayers`:** Set to `1` *(creates a flat 2D laser scan instead of a 3D grid)*.
     * **`maxRange`:** Set to `20.0` *(extends detection from 1 meter out to 20 meters)*.
     * **`name`:** Verify it is set to `"lidar"` *(this exact string is how C++ finds it)*.
3. **Turn on visible laser beams (Optional, but helpful):**
   * At the top menu of Webots, click **View → Optional Rendering → Show Lidar Ray Paths**. You will now see red/blue laser lines shooting out of your bumper.
4. **Place an obstacle in front of the car:**
   * Click the **`+`** button at the top of the Scene Tree, search for **`WoodenBox`**, and add it.
   * Hold **`Shift`** and drag the box roughly **10 to 15 meters** directly in front of your car's bumper.
   * Press **`Ctrl + S`** to save your world.

---

## Part 2: How the C++ `Lidar` Class Works

Webots exposes hardware sensors as C++ pointers. According to the [Webots Lidar Reference](https://cyberbotics.com/doc/reference/lidar), reading a 1-layer LiDAR takes three steps:

1. **Retrieve and enable the sensor** (before the `while` loop):
   ```cpp
   int timeStep = (int)driver.getBasicTimeStep();
   Lidar *lidar = driver.getLidar("lidar");
   if (lidar != nullptr) {
     lidar->enable(timeStep);
   }
   ```
2. **Grab the distance array** (inside the `while` loop):
   ```cpp
   const float *ranges = lidar->getRangeImage();
   int width = lidar->getHorizontalResolution();
   ```
   `ranges` is a 1D array of `float` values representing distances in meters from left (`index 0`) to right (`index width - 1`). The ray pointing straight ahead sits right in the middle at `ranges[width / 2]`.

---

## Part 3: Complete C++ Code (`car_controller.cpp`)

Replace your code in Visual Studio 2022 with the following program, press **`Ctrl + Shift + B`** to build, and hit **Play** in Webots:

```cpp
#include <iostream>
#include <webots/Lidar.hpp>
#include <webots/vehicle/Driver.hpp>

using namespace webots;

int main() {
  Driver driver;
  int timeStep = (int)driver.getBasicTimeStep();

  // 1. Grab the LiDAR pointer and turn it on
  Lidar *lidar = driver.getLidar("lidar");
  if (lidar == nullptr) {
    std::cerr << "Error: Could not find 'lidar' in sensorsSlotFront!\n";
    return 1;
  }
  lidar->enable(timeStep);

  int resolution = lidar->getHorizontalResolution();

  // Start driving straight forward at 30 km/h
  driver.setSteeringAngle(0.0);
  driver.setCruisingSpeed(30.0);

  while (driver.step() != -1) {
    // 2. SENSE: Read the array of laser distances (in meters)
    const float *ranges = lidar->getRangeImage();
    float frontDistance = ranges[resolution / 2];

    std::cout << "Distance ahead: " << frontDistance << " m\n";

    // 3. THINK & ACT: Slam the brakes if an object is closer than 5 meters
    if (frontDistance < 5.0f) {
      driver.setCruisingSpeed(0.0);
      driver.setBrakeIntensity(1.0); // 1.0 = 100% braking force
    } else {
      driver.setBrakeIntensity(0.0);
      driver.setCruisingSpeed(30.0);
    }
  }

  return 0;
}
```

---

## Lab Challenge (Try This Next!)
Right now, the code only checks the **single center laser ray** (`ranges[resolution / 2]`). If you shift the wooden box slightly to the left or right of the car's centerline, the car will clip the corner of the box without braking!

* **Your Task:** Write a `for` loop in C++ that checks the **middle 30% of all rays** in `ranges`, finds the *minimum* distance among them, and triggers the brakes if any ray in that cone drops below `5.0` meters.
