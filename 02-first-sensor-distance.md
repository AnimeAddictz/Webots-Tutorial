---
title: "Chapter 2: First Sensor"
nav_order: 2
---

# Chapter 2: Your First Sensor — Single-Beam Distance

In Chapter 1, our car drove blindly without knowing anything about its surroundings. Before jumping into multi-beam LiDAR grids or camera pixel arrays, we will start with the simplest possible sensor: a single laser beam that returns **one `double` number** representing how many meters away an obstacle is.

In this chapter, you will learn the core **Sense → Think → Act** loop used in almost every autonomous robot and program your car to stop automatically before hitting a box.

---

## Part 1: Mount a `DistanceSensor` in Webots

Before writing C++, you must attach the sensor to your car in the 3D world. If C++ asks for a sensor name that doesn't exist on your car, Webots returns `nullptr`, and your program will crash.

1. **Attach the sensor to your car:**
   * In the left **Scene Tree**, expand your car (`TeslaModel3` or `SimpleVehicle`).
   * Click on **`sensorsSlotFront`**, then click the **`+` (Add a node)** button at the top of the Scene Tree.
   * Search for **`DistanceSensor`** and double-click it to mount it on the front bumper.
2. **Name the sensor:**
   * Expand the new **`DistanceSensor`** node in the Scene Tree.
   * Click its **`name`** field and change it to **`front_sensor`** (C++ will look for this exact string).
3. **Set the range to real meters (`lookupTable`):**
   * By default, a Webots `DistanceSensor` only reaches `0.1` meters (10 cm) and outputs raw numbers from `0` to `1000`.
   * Expand **`lookupTable`** inside your `DistanceSensor` node—you will see two rows: `0 0 0` and `0.1 1000 0`.
   * Click the second row (`0.1 1000 0`) and change it to **`20 20 0`** *(this tells Webots: at `20` meters away, return the number `20.0`, with `0` sensor noise)*.
4. **Make the laser beam visible:**
   * At the top menu of Webots, click **View → Optional Rendering → Show DistanceSensor Rays**. You should see a thin line shooting straight out from the front of your car.
5. **Place an obstacle ahead of the car:**
   * Click the **`+`** button at the top of the Scene Tree, search for **`WoodenBox`**, and double-click to spawn it.
   * Hold **`Shift`** and drag the box roughly **10 to 15 meters** directly in front of your car so the sensor's laser line hits it.
   * Press **`Ctrl + S`** to save your world.

---

## Part 2: How `DistanceSensor` Works in C++

According to the [Webots DistanceSensor Reference](https://cyberbotics.com/doc/reference/distancesensor "Webots DistanceSensor documentation"), reading a distance sensor in C++ takes three steps:

1. **Include the header:**
   ```cpp
   #include <webots/DistanceSensor.hpp>
   ```
2. **Grab the sensor pointer and turn it on (before the `while` loop):**
   Webots hands you a raw pointer (`*`) to the hardware device. Always check for `nullptr` so you get a helpful error message if you ever mistype the sensor's name:
   ```cpp
   int timeStep = (int)driver.getBasicTimeStep();
   DistanceSensor *frontSensor = driver.getDistanceSensor("front_sensor");
   
   if (frontSensor == nullptr) 
   {
     std::cerr << "Error: Could not find 'front_sensor'!\n";
     return 1;
   }
   
   frontSensor->enable(timeStep);
   ```
3. **Read the distance on every tick (inside the `while` loop):**
   ```cpp
   double distance = frontSensor->getValue();
   ```
   Because we configured `lookupTable` to `20 20 0`, `getValue()` returns `20.0` when the road is clear and drops toward `0.0` as the car approaches the box.

---

## Part 3: Complete C++ Code (`car_controller.cpp`)

Open **`car_controller.cpp`** in Visual Studio 2022, replace everything with the code below, press **`Ctrl + Shift + B`** to build, and click **Play (`▶`)** in Webots:

```cpp
#include <iostream>
#include <webots/DistanceSensor.hpp>
#include <webots/vehicle/Driver.hpp>

using namespace webots;

int main() {
  Driver driver;
  int timeStep = (int)driver.getBasicTimeStep();

  // 1. Grab the sensor pointer and enable it
  DistanceSensor *frontSensor = driver.getDistanceSensor("front_sensor");
  
  if (frontSensor == nullptr) 
  {
    std::cerr << "Error: Could not find 'front_sensor' in sensorsSlotFront!\n";
    return 1;
  }
  
  frontSensor->enable(timeStep);

  // Drive straight ahead at 30 km/h
  driver.setSteeringAngle(0.0);
  driver.setCruisingSpeed(30.0);

  while (driver.step() != -1) 
  {
    // 2. SENSE: Read the distance in meters
    double distance = frontSensor->getValue();
    std::cout << "Distance ahead: " << distance << " m\n";

    // 3. THINK & ACT: Stop if an obstacle is closer than 5 meters
    if (distance < 5.0) 
    {
      driver.setCruisingSpeed(0.0);
      driver.setBrakeIntensity(1.0); // 1.0 = 100% braking force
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

*(Note: Webots prints `std::cout` messages into the black **Console** panel at the bottom of the Webots window—make sure to end print statements with `\n` or `std::endl` so Webots flushes the text to the screen immediately.)*

---

## Lab Challenge (Try This Next!)

Right now, your car drives at full speed until `4.99` meters and then slams the brakes at `100%` intensity.

* **Your Task:** Modify the `if / else` block to create **gradual slowing** before stopping:
  * If `distance > 12.0`: Cruise at `30.0` km/h.
  * If `distance` is between `5.0` and `12.0`: Slow down to `10.0` km/h.
  * If `distance < 5.0`: Set speed to `0.0` and apply full brakes (`1.0`).
