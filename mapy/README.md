# ROS 2 Nav2 Map to RMF Site Editor Origin Conversion Guide

This guide explains how to accurately convert a ROS 2 Nav2 Occupancy Grid map (`.yaml` + `.pgm`) into RMF Site Editor drawing coordinates so that your RMF navigation graph waypoints align to the millimeter with your live ROS 2 Nav2 map.

---

## 1. Why Conversion is Required

ROS 2 `map_server` (Nav2) and RMF Site Editor reference raster images from **opposite corners**:

* **ROS 2 Nav2 `origin`**: Defines the world-frame pose of the image's **bottom-left** pixel (`(0,0)` cell of `nav_msgs/OccupancyGrid`, where Y increases upward in standard Cartesian space).
* **RMF Site Editor Drawing Pose**: Defines the world-frame pose of the image's **top-left** pixel (standard image raster convention, where Y increases downward inside image files).

If you copy the ROS 2 `origin_x` and `origin_y` directly into RMF Site Editor, the drawing will be shifted down by exactly the physical height of the image.

---

## 2. Conversion Formulas

### A. General Formulas (With Yaw Rotation)

$$\text{Image Height in Meters } (H_m) = H_{px} \times \text{resolution}$$

$$top\_left\_x = origin\_x - \left( H_m \times \sin(yaw) \right)$$

$$top\_left\_y = origin\_y + \left( H_m \times \cos(yaw) \right)$$

### B. Standard Aligned Maps ($yaw = 0$)

When $yaw = 0$ (true for standard ROS maps where $\sin(0) = 0$ and $\cos(0) = 1$):

$$top\_left\_x = origin\_x$$

$$top\_left\_y = origin\_y + (H_{px} \times \text{resolution})$$

### C. Scale / Resolution Conversion (Pixels Per Meter)

RMF Site Editor defaults to **Pixels Per Meter (PPM)**, whereas ROS 2 map YAML files define **Meters Per Pixel (resolution)**:

$$\text{Pixels Per Meter (PPM)} = \frac{1}{\text{resolution}}$$

* **Example:** A ROS 2 resolution of `0.05` m/px becomes $\frac{1}{0.05} = \mathbf{20\text{ PPM}}$ in RMF Site Editor.

---

## 3. Worked Examples

### Example 1: `caarlab_hall` Map

#### **Input Metadata (from `caarlab_hall.yaml` & `caarlab_hall.pgm`)**
* **Resolution:** `0.05` m/px
* **ROS 2 Origin:** `[-13.2, -23.2, 0.0]` ($origin\_x = -13.2$, $origin\_y = -23.2$, $yaw = 0.0$)
* **Image Height ($H_{px}$):** `609` pixels

#### **Calculation**
1. Physical Height: $H_m = 609 \times 0.05 = 30.45\text{ meters}$
2. $top\_left\_x = -13.2\text{ m}$
3. $top\_left\_y = -23.2 + 30.45 = \mathbf{7.25\text{ m}}$
4. $\text{PPM} = \frac{1}{0.05} = \mathbf{20\text{ px/m}}$

#### **RMF Site Editor Inputs**
* **Drawing X Offset:** `-13.2`
* **Drawing Y Offset:** `7.25`
* **Yaw:** `0.0`
* **Pixels Per Meter:** `20`

---

### Example 2: Standard CAAR Lab Map

#### **Input Metadata**
* **Resolution:** `0.05` m/px
* **ROS 2 Origin:** `[-15.7, -13.6, 0.0]`
* **Image Height ($H_{px}$):** `746` pixels

#### **Calculation**
1. Physical Height: $H_m = 746 \times 0.05 = 37.3\text{ meters}$
2. $top\_left\_x = -15.7\text{ m}$
3. $top\_left\_y = -13.6 + 37.3 = \mathbf{23.7\text{ m}}$
4. $\text{PPM} = \mathbf{20\text{ px/m}}$

#### **RMF Site Editor Inputs**
* **Drawing X Offset:** `-15.7`
* **Drawing Y Offset:** `23.7`
* **Yaw:** `0.0`
* **Pixels Per Meter:** `20`

---

## 4. Step-by-Step Cheat Sheet for Any Nav2 Map

1. Open your ROS 2 map `.yaml` file and note `resolution` and `origin` `[x, y, yaw]`.
2. Inspect the `.pgm` image to get its pixel height ($H_{px}$).
3. Calculate physical height: $H_m = H_{px} \times \text{resolution}$.
4. Compute $top\_left\_y = origin\_y + H_m$ (for $yaw = 0$).
5. Compute $\text{PPM} = 1 / \text{resolution}$.
6. Enter `[top_left_x, top_left_y, yaw, PPM]` into RMF Site Editor!
