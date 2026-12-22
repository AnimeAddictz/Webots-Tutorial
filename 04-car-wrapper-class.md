---
title: "Chapter 4: Car Wrapper Class"
nav_order: 4
---

# Chapter 4: Keeping Code Clean — A `Car` Wrapper Class

Right now, all of our sensor initialization, `std::vector` math, and driving logic live inside `main()`. That works for a single LiDAR sensor, but once we add cameras, lane-keeping, and traffic rules in upcoming chapters, `main()` will turn into an unreadable wall of code.

In this chapter, you will refactor your Chapter 3 code into a clean **`AutonomousCar`** C++ class using a header file (`.hpp`), a source file (`.cpp`), and **`std::unique_ptr`**. No changes are needed in Webots—we will use the exact same car and `"lidar"` setup from Chapter 3.

---

## Part 1: Add `.hpp` and `.cpp` Files in Visual Studio 2022

Up until now, we have only edited `car_controller.cpp`. To organize our project properly, let's create two new files for our class:

1. **Create the header file (`AutonomousCar.hpp`):**
   * In Visual Studio's **Solution Explorer**, right-click **`car_controller`** → **Add → New Item...**.
   * Select **Header File (.h)**, change the name at the bottom to **`AutonomousCar.hpp`**, and click **Add**.
2. **Create the implementation file (`AutonomousCar.cpp`):**
   * Right-click **`car_controller`** → **Add → New Item...** again.
   * Select **C++ File (.cpp)**, name it **`AutonomousCar.cpp`**, and click **Add**.

*(Note: Visual Studio will automatically save both files into your `controllers\car_controller\` folder alongside `car_controller.cpp`.)*

---

## Part 2: Smart Pointers vs. Observer Pointers in Webots

When wrapping Webots hardware inside a C++ class, there is one important memory-ownership rule to follow:

* **Use `std::unique_ptr` for objects *you* create:** Our class creates and owns the `Driver` object, so storing `std::unique_ptr<webots::Driver> driver_;` (initialized with `std::make_unique`) guarantees clean, automatic memory management without ever touching `new` or `delete`.
* **Keep raw pointers (`*`) for sensors *Webots* creates:** When you call `driver_->getLidar("lidar")`, Webots owns that `Lidar` object in memory and automatically deletes it when `Driver` shuts down. If you wrapped `lidar_` in a `std::unique_ptr`, both your class and Webots would try to delete it at the end of the program, causing a crash. In modern C++, a raw pointer that doesn't own memory is called a **non-owning observer pointer**.

---

## Part 3: Write the `AutonomousCar` Class

### 1. `AutonomousCar.hpp`
Paste the class blueprint into **`AutonomousCar.hpp`**:

```cpp
#pragma once

#include <memory>
#include <webots/Lidar.hpp>
#include <webots/vehicle/Driver.hpp>

class AutonomousCar {
public:
  AutonomousCar();

  // Advances the simulation by one physics step (returns false when stopped)
  bool step();

  // Returns the closest obstacle distance (in meters) inside the front cone
  float getFrontObstacleDistance() const;

  // High-level driving commands
  void drive(double speedKmh, double steeringAngle);
  void emergencyBrake();

private:
  std::unique_ptr<webots::Driver> driver_;
  webots::Lidar *lidar_ = nullptr; // Non-owning pointer managed by Webots
  int timeStep_ = 0;
  int numRays_ = 0;
};
```

### 2. `AutonomousCar.cpp`
Paste the method definitions into **`AutonomousCar.cpp`**:

```cpp
#include "AutonomousCar.hpp"
#include <algorithm>
#include <iostream>
#include <stdexcept>
#include <vector>

AutonomousCar::AutonomousCar() {
  driver_ = std::make_unique<webots::Driver>();
  timeStep_ = static_cast<int>(driver_->getBasicTimeStep());

  lidar_ = driver_->getLidar("lidar");
  if (lidar_ == nullptr) {
    throw std::runtime_error("Error: Could not find 'lidar' in sensorsSlotFront!");
  }

  lidar_->enable(timeStep_);
  numRays_ = lidar_->getHorizontalResolution();
}

bool AutonomousCar::step() {
  return driver_->step() != -1;
}

float AutonomousCar::getFrontObstacleDistance() const {
  const float *rawRanges = lidar_->getRangeImage();
  std::vector<float> ranges(rawRanges, rawRanges + numRays_);

  // Scan the middle third of the LiDAR fan so side objects don't trigger false stops
  int margin = static_cast<int>(ranges.size()) / 3;
  return *std::min_element(ranges.begin() + margin, ranges.end() - margin);
}

void AutonomousCar::drive(double speedKmh, double steeringAngle) {
  driver_->setBrakeIntensity(0.0);
  driver_->setSteeringAngle(steeringAngle);
  driver_->setCruisingSpeed(speedKmh);
}

void AutonomousCar::emergencyBrake() {
  driver_->setCruisingSpeed(0.0);
  driver_->setBrakeIntensity(1.0);
}
```

---

## Part 4: Clean `main()` (`car_controller.cpp`)

Now open **`car_controller.cpp`** and replace everything with this clean, readable loop. Press **`Ctrl + Shift + B`** to build and click **Play (`▶`)** in Webots to verify it works identically to Chapter 3:

```cpp
#include "AutonomousCar.hpp"
#include <iostream>

int main() {
  try {
    AutonomousCar car;

    while (car.step()) {
      float distance = car.getFrontObstacleDistance();
      std::cout << "Front clearance: " << distance << " m\n";

      if (distance < 5.0f) {
        car.emergencyBrake();
      } else {
        car.drive(30.0, 0.0);
      }
    }
  } catch (const std::exception &e) {
    std::cerr << e.what() << "\n";
    return 1;
  }

  return 0;
}
```

---

## Lab Challenge (Try This Next!)

Notice how `main()` still has to manually check `if (distance < 5.0f)` on every loop.

* **Your Task:** Add a `bool isPathClear(float safeDistanceMeters) const` method to `AutonomousCar` so `main()` becomes even cleaner:
  ```cpp
  if (car.isPathClear(5.0f)) {
    car.drive(30.0, 0.0);
  } else {
    car.emergencyBrake();
  }
  ```
