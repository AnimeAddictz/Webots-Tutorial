---
title: "Chapter 1: Setup & First Drive"
nav_order: 1
---

# Chapter 1: Environment Setup & Your First Autonomous Drive

Before writing self-driving algorithms, you need a reliable C++ development workflow. In this chapter, you will connect **Webots** to **Visual Studio 2022**, fix a few default template quirks on Windows, link Webots' self-driving `Driver` library, and get your first virtual car moving.

---

## Part 1: Create the Webots Project & Controller

1. Create a blank project folder on your computer (for example, `Desktop\Robotics and AI`).
2. Open **Webots** and go to **File → New → New Project Directory...**.
3. Select your new folder, **uncheck** *"Add a rectangle arena"* (so your car isn't trapped in a small box), and finish the wizard.
4. Go to **File → New → New Robot Controller...**, choose **C++**, select **Visual Studio**, name it `car_controller` (one word, no spaces), and click **Finish**. Visual Studio 2022 will launch automatically.

---

## Part 2: Fix the Visual Studio Template (`x64` & Missing `Proto.cpp`)

Webots' default Visual Studio template targets 32-bit Windows and omits one required source file. Fix both before writing any code:

1. **Switch to 64-bit:** On the top toolbar of Visual Studio (next to `Debug`), change the platform dropdown from **`x86`** (or `Win32`) to **`x64`**.
2. **Add the missing `Proto.cpp` file:**
   * In **Solution Explorer**, right-click **`car_controller`** → **Add → Existing Item...**.
   * Navigate to `C:\Program Files\Webots\src\controller\cpp`, select **`Proto.cpp`**, and click **Add**.
3. **Verify the base build:** Press **`Ctrl + Shift + B`** to confirm Visual Studio outputs `Build succeeded`.

---

## Part 3: Enable the Self-Driving `Driver` Library

Instead of manually controlling four separate wheel motors and steering axles, Webots provides the high-level `Driver` class for vehicles.

1. **Add the vehicle `.cpp` wrapper files:**
   * Right-click **`car_controller`** → **Add → Existing Item...** → navigate to `C:\Program Files\Webots\projects\default\libraries\vehicle\cpp\car\src` → add **`Car.cpp`**.
   * Right-click **`car_controller`** → **Add → Existing Item...** → navigate to `C:\Program Files\Webots\projects\default\libraries\vehicle\cpp\driver\src` → add **`Driver.cpp`**.
2. **Link the `.lib` files:**
   * Right-click **`car_controller`** → **Properties**.
   * At the very top of the Properties window, set **Configuration** to **`Debug`** (or `All Configurations`) and verify **Platform** is **`x64`**.
   * Go to **Linker → General → Additional Library Directories** → **Edit...** → verify `C:\Program Files\Webots\lib\controller` is listed.
   * Go to **Linker → Input → Additional Dependencies** → **Edit...** → make sure these three libraries are listed on separate lines:
     ```text
     Controller.lib
     driver.lib
     car.lib
     ```
   * Click **Apply** and **OK**.

---

## Part 4: Starter C++ Driving Code (`car_controller.cpp`)

Open **`car_controller.cpp`** in Solution Explorer, delete the pre-filled template comments, paste the following code, and press **`Ctrl + Shift + B`** to build `car_controller.exe`:

```cpp
#include <webots/vehicle/Driver.hpp>

using namespace webots;

int main() {
  Driver driver;

  // Speed in km/h, steering angle in radians (0 = straight, + = right, - = left)
  driver.setCruisingSpeed(30.0);
  driver.setSteeringAngle(0.15);

  // Main simulation loop: runs once every physics step until you stop/reset Webots
  while (driver.step() != -1) {
  }

  return 0;
}
```

---

## Part 5: Set Up the World & Car in Webots

1. **Add ground:** In the left **Scene Tree**, click the **`+` (Add a node)** button → search **`Floor`** → double-click to add. *(Optional: Expand `Floor` → `size` → change to `200 200` for a large test area.)*
2. **Add a car:** Click **`+`** → search **`TeslaModel3`** (or **`SimpleVehicle`**) → double-click to add. *(If the car spawns underground or falls into empty space, click Reset `|◀`, expand the car in the Scene Tree, and set `translation` to `0 0 0.4`.)*
3. **Link your C++ controller:** Expand the car in the Scene Tree → click **`controller`** → click **Select...** at the bottom → choose **`car_controller`**.
4. **Save & Run:** Press **`Ctrl + S`** to save your world inside your project's `worlds` folder, then click **Play (`▶`)** to watch your car drive in a circle.

---

## Quick Controls & Debugging Cheat Sheet

* **Camera Pivot:** Click and drag directly on a solid object (the car or floor) to orbit around that exact spot; dragging on empty sky rotates the camera in place.
* **Auto-Follow Camera:** Click your car in the Scene Tree → top menu **View → Follow Object → Tracking Shot** (chase camera) or **Mounted Shot** (hood dashcam).
* **Move Objects:** Hold **`Shift`** while dragging an object in the 3D viewport.
* **Visual Studio Breakpoints:** While Webots is paused, go to Visual Studio → **Debug → Attach to Process...** → select `car_controller.exe` → press **Play** in Webots.

---

## Lab Challenge (Try This Next!)

Right now, your car drives in a constant circle because `setSteeringAngle(0.15)` never changes.

* **Your Task:** Include `<cmath>`, use `driver.getTime()` (which returns elapsed simulation time in seconds) inside the `while` loop, and pass `0.25 * std::sin(driver.getTime())` into `driver.setSteeringAngle(...)` to make the car weave smoothly in an S-curve.
