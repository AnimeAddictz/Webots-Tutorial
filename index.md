---
title: "Home"
nav_order: 0
---

# Webots C++ Self-Driving Guide

A hands-on, step-by-step guide to building autonomous vehicle algorithms in **Webots** using **Visual Studio 2022** and modern **C++**.

---

## Course Syllabus

| Chapter | Topic | Key Concepts |
| :--- | :--- | :--- |
| **Ch. 1** | Setup & First Drive | Webots + VS 2022 setup, `Driver` class, simulation `while` loop |
| **Ch. 2** | First Sensor: Single-Beam Distance | `DistanceSensor`, raw pointers, `Sense → Think → Act` loop |
| **Ch. 3** | Scanning Wide: 2D LiDAR & Vectors | `Lidar`, `std::vector<float>`, `std::min_element` |
| **Ch. 4** | Keeping Code Clean: `Car` Wrapper Class | `.hpp` / `.cpp` separation, `std::unique_ptr`, observer pointers |
| **Ch. 5** | World Building: Adding a Real Road | `StraightRoadSegment`, `CurvedRoadSegment`, lane coordinates |
| **Ch. 6** | Camera Basics: Seeing Colors | `Camera` sensor, live dashcam preview, reading RGB pixels |
| **Ch. 7** | Lane Keeping: Following the Road | Scanning horizontal pixel rows, proportional steering |
| **Ch. 8** | Putting It All Together: State Machines | Combining Camera + LiDAR with an `enum class` state machine |
