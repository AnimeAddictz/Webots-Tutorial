---
title: "Chapter 5: World Building"
nav_order: 5
---

# Chapter 5: World Building — Adding a Real Road

Before we turn on a camera in Chapter 6, our car needs actual lane lines to look at. Trying to learn camera image processing while simultaneously building a 3D road is a recipe for frustration—if the car drives off course, you won't know whether your C++ math is wrong or your road tiles have a gap.

In this chapter, you will take a break from writing new C++ code and build a clean asphalt test track in **Webots** using built-in [Webots Road PROTO](https://www.cyberbotics.com/doc/guide/object-road?version=R2021a "Webots Road PROTO documentation") segments, complete with dashed and solid lane markings.

---

## Part 1: Keep the Floor as a Safety Net

Do not delete your `Floor` node from Chapter 1. Instead, turn it into a safety net underneath your road so your car never falls into empty space if it accidentally steers off the asphalt.

1. **Lower the floor slightly (prevents texture flickering):**
   * In the left **Scene Tree**, expand **`Floor`**.
   * Click **`translation`** and set it to **`0 0 -0.05`** *(moving the floor 5 cm below `z = 0` stops the chessboard and asphalt textures from flickering against each other)*.
2. **Optional — Make it look like grass instead of a chessboard:**
   * Inside **`Floor`**, expand **`appearance`** (or replace it with **`Grass`** via the `+` button) if you want a realistic roadside look.

---

## Part 2: Build a Straight Asphalt Road

Webots includes modular road pieces that automatically generate physics collision surfaces and painted lane lines.

1. **Spawn a straight road segment:**
   * Click the **`+` (Add a node)** button at the top of the Scene Tree.
   * Search for **`StraightRoadSegment`** and double-click it to add it to your world.
2. **Make it a long test highway:**
   * Expand **`StraightRoadSegment`** in the Scene Tree and adjust these fields:
     * **`length`:** Set to **`100`** *(gives you a 100-meter straightaway)*.
     * **`width`:** Leave at **`7`** *(3.5 meters per lane—standard highway width)*.
     * **`numberOfLanes`:** Leave at **`2`**.
     * **`rightBorder` / `leftBorder`:** Set to **`TRUE`** if you want concrete curbs along the edges of the road.
3. **Inspect the lane lines (`lines`):**
   * Expand the **`lines`** field inside `StraightRoadSegment`. By default, Webots puts a dashed white centerline (`RoadLine`) right down the middle (`x`-axis).
   * In Chapters 6 and 7, our camera will look at either this center line or the solid outer edge of the road to keep the car centered in the right-hand lane (`y = -1.75`).

---

## Part 3: Line Up Your Car & Obstacle on the Road

Now place your car cleanly inside the right lane and test your Chapter 4 C++ code on real asphalt.

1. **Position your car in the right lane:**
   * Click the **Reset (`|◀`)** button on the top toolbar so everything is paused at `t = 0`.
   * Expand your car (`TeslaModel3` or `SimpleVehicle`) in the Scene Tree and click **`translation`**.
   * Set **`translation`** to **`2 -1.75 0.4`** *(2 meters from the start of the road, centered in the right-hand lane at `y = -1.75`, and `0.4` meters above the ground)*.
   * Click **`rotation`** and verify it is **`0 0 1 0`** so the car points straight down the road along the positive `+X` axis.
2. **Move your `WoodenBox` onto the road:**
   * Expand **`WoodenBox`** in the Scene Tree and set its **`translation`** to **`25 -1.75 0.5`** *(25 meters straight ahead in your lane)*.
3. **Save and test your Chapter 4 code:**
   * Press **`Ctrl + S`** to save your world.
   * Click **Play (`▶`)**—your car should drive smoothly down the right lane of the asphalt road and come to a clean stop 5 meters in front of the wooden box!

---

## Lab Challenge (Try This Next!)

A 100-meter straightaway is great for testing brakes, but real self-driving cars have to handle turns.

* **Your Task:** Add a curve to the end of your straight road:
  1. Click **`+` (Add a node)**, search for **`CurvedRoadSegment`**, and add it to the Scene Tree.
  2. Set its **`translation`** to **`100 0 0`** so it snaps right onto the end of your 100-meter `StraightRoadSegment`.
  3. Set **`curvatureRadius`** to **`30`** and **`angle`** to **`1.5708`** (90 degrees in radians) to create a smooth left turn, then press **`Ctrl + S`** to save.
