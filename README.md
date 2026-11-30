<div align="center">

<img src="https://raw.githubusercontent.com/KuldeepYadav099/robotic-manipulator-simulation/main/.github/assets/robot-banner.svg" width="100%" alt="3-DOF RRR Robotic Manipulator" />

# 🤖 3-DOF RRR Robotic Manipulator

**Forward & Inverse Kinematics • Cubic Trajectory Planning • Autonomous Pick-and-Place**

<p>
  <a href="https://github.com/KuldeepYadav099/robotic-manipulator-simulation/blob/main/pick_and_place.py"><img src="https://img.shields.io/badge/Python-3.10+-3776AB?style=for-the-badge&logo=python&logoColor=white" alt="Python" /></a>
  <a href="https://github.com/KuldeepYadav099/robotic-manipulator-simulation/blob/main/urdf/manipulator_3dof.urdf"><img src="https://img.shields.io/badge/URDF-ROS2-22314E?style=for-the-badge&logo=ros&logoColor=white" alt="URDF" /></a>
  <a href="https://github.com/KuldeepYadav099/robotic-manipulator-simulation/blob/main/requirements.txt"><img src="https://img.shields.io/badge/NumPy-Matplotlib-013243?style=for-the-badge&logo=numpy&logoColor=white" alt="Scientific Python" /></a>
  <img src="https://img.shields.io/badge/License-Educational-lightgrey?style=for-the-badge" alt="License" />
</p>

[🎬 View Demo](#-simulation-demo) • [⚙️ Run Locally](#-quick-start) • [🧮 Kinematics](#-kinematics-engine) • [🔧 URDF](#-ros-2--urdf) • [📊 Results](#-generated-results)

</div>

---

## 🚀 Interactive Working Animation

<div align="center">

```mermaid
%%{init: {'theme': 'base', 'themeVariables': { 'primaryColor': '#0969da', 'primaryTextColor': '#fff', 'primaryBorderColor': '#0969da', 'lineColor': '#58a6ff', 'tertiaryColor': '#161b22'}}}%%
flowchart LR
    A([🏠 Home]) -->|Move 9 s| B([☝️ Above Pick])
    B -->|Descend 6 s| C([📦 Grasp])
    C -->|Lift 6 s| D([⬆️ Lift Object])
    D -->|Transfer 11 s| E([🎯 Above Place])
    E -->|Lower 6 s| F([📤 Release])
    F -->|Retreat 6 s| G([🏠 Return Home])

    style A fill:#0d1117,stroke:#58a6ff,color:#fff
    style B fill:#0969da,stroke:#58a6ff,color:#fff
    style C fill:#238636,stroke:#3fb950,color:#fff
    style D fill:#0969da,stroke:#58a6ff,color:#fff
    style E fill:#0969da,stroke:#58a6ff,color:#fff
    style F fill:#bf8700,stroke:#d29922,color:#fff
    style G fill:#8250df,stroke:#a371f7,color:#fff
```

</div>

> **Cycle flow:** The manipulator computes IK for every waypoint, creates smooth cubic joint-space trajectories, and continuously updates the end-effector position and gripper state.

---

## 🎬 Simulation Demo

Run the simulation to generate the complete animated demonstration:

```bash
python pick_and_place.py
``>

<div align="center">

### Generated animation

<a href="https://github.com/KuldeepYadav099/robotic-manipulator-simulation/raw/main/results/pick_and_place_demo.mp4">
  <img src="https://raw.githubusercontent.com/KuldeepYadav099/robotic-manipulator-simulation/main/results/ee_path_3d.png" width="74%" alt="3D end-effector path preview" />
</a>

**▶️ [Open the 60-second MP4 simulation](https://github.com/KuldeepYadav099/robotic-manipulator-simulation/raw/main/results/pick_and_place_demo.mp4)**

</div>

<details>
<summary><b>📊 View trajectory plots</b></summary>

<div align="center">

<a href="https://github.com/KuldeepYadav099/robotic-manipulator-simulation/blob/main/results/trajectory_plots.png">
  <img src="https://raw.githubusercontent.com/KuldeepYadav099/robotic-manipulator-simulation/main/results/trajectory_plots.png" width="90%" alt="Joint and end-effector trajectories" />
</a>

</div>

</details>

---

## 🧭 Project Overview

A complete simulation of a **three-degree-of-freedom RRR serial manipulator** for designing and validating a robotic pick-and-place operation.

| Feature | Implementation |
|:--|:--|
| Manipulator | 3-DOF RRR serial arm |
| Workspace | 3D Cartesian space |
| Forward kinematics | Standard distal Denavit–Hartenberg transforms |
| Inverse kinematics | Analytical two-link planar solution |
| Trajectory planning | Cubic joint-space interpolation |
| Pick and place | Closed sequence with grasp / release states |
| Robot description | URDF for ROS 2, Gazebo, and RViz |
| Validation | 10,000 randomized IK round-trip samples |

---

## 🧮 Kinematics Engine

### Mechanism parameters

| Parameter | Symbol | Value |
|:--|:--:|--:|
| Base height | `D1` | 0.30 m |
| Upper arm | `A2` | 0.40 m |
| Forearm | `A3` | 0.30 m |

### Denavit–Hartenberg table

| Link | θ | d | a | α |
|:--:|:--:|:--:|:--:|:--:|
| 1 | θ₁ | 0.30 | 0 | 90° |
| 2 | θ₂ | 0 | 0.40 | 0° |
| 3 | θ₃ | 0 | 0.30 | 0° |

```mermaid
%%{init: {'theme': 'base', 'themeVariables': { 'primaryColor': '#21262d', 'primaryTextColor': '#c9d1d9', 'primaryBorderColor': '#30363d', 'lineColor': '#58a6ff'}}}%%
flowchart LR
    Q["Joint Angles<br/>q = θ₁, θ₂, θ₃"] --> FK[Forward Kinematics]
    FK --> P["End Effector<br/>p = x, y, z"]
    P --> IK[Inverse Kinematics]
    IK --> Q

    style Q fill:#8250df,stroke:#a371f7,color:#fff
    style FK fill:#0969da,stroke:#58a6ff,color:#fff
    style P fill:#238636,stroke:#3fb950,color:#fff
    style IK fill:#bf8700,stroke:#d29922,color:#fff
```

---

## ⚙️ Quick Start

### 1. Clone the repository

```bash
git clone https://github.com/KuldeepYadav099/robotic-manipulator-simulation.git
cd robotic-manipulator-simulation
```

### 2. Create an environment

```bash
python -m venv .venv

# Linux / macOS
source .venv/bin/activate

# Windows
.venv\Scripts\activate
```

### 3. Install dependencies

```bash
pip install -r requirements.txt
``>

### 4. Run the algorithms

```bash
# Analytical FK / IK and 10,000-sample accuracy test
python kinematics.py

# Generate trajectory plots, CSV data and MP4 animation
python pick_and_place.py
```

> **Tip:** FFmpeg is required to export the MP4 animation. The plots and trajectory CSV are still generated without video output.

---

## 🔧 ROS 2 / URDF

The manipulator is described in [`urdf/manipulator_3dof.urdf`](https://github.com/KuldeepYadav099/robotic-manipulator-simulation/blob/main/urdf/manipulator_3dof.urdf).

```bash
# Example: display with a ROS 2 URDF visualisation package
ros2 launch urdf_tutorial display.launch.py model:=urdf/manipulator_3dof.urdf
```

```mermaid
%%{init: {'theme': 'base', 'themeVariables': { 'primaryColor': '#21262d', 'primaryTextColor': '#c9d1d9', 'primaryBorderColor': '#30363d', 'lineColor': '#58a6ff'}}}%%
flowchart TD
    A[URDF Model] --> B[RViz Visualisation]
    A --> C[Gazebo Simulation]
    A --> D[ROS 2 Control]

    style A fill:#0969da,stroke:#58a6ff,color:#fff
    style B fill:#8250df,stroke:#a371f7,color:#fff
    style C fill:#238636,stroke:#3fb950,color:#fff
    style D fill:#bf8700,stroke:#d29922,color:#fff
```

---

## 📁 Repository Structure

```text
robotic-manipulator-simulation/
├── kinematics.py                    # DH model, FK, analytical IK
���── pick_and_place.py                # Trajectory planning and animation
├── requirements.txt                 # Python dependencies
├── urdf/
│   └── manipulator_3dof.urdf        # ROS 2 robot description
└── results/                         # Generated outputs
    ├── pick_and_place_demo.mp4      # 60-second animation
    ├── trajectory_plots.png         # Angles, velocities and positions
    ├── ee_path_3d.png               # 3D end-effector trajectory
    └── trajectory.csv               # Time-series simulation data
```

---

## 📊 Generated Results

| Output | Description |
|:--|:--|
| [`trajectory.csv`](https://github.com/KuldeepYadav099/robotic-manipulator-simulation/blob/main/results/trajectory.csv) | Time, three joint angles and end-effector coordinates |
| [`trajectory_plots.png`](https://github.com/KuldeepYadav099/robotic-manipulator-simulation/blob/main/results/trajectory_plots.png) | Cubic joint position, velocity and end-effector plots |
| [`ee_path_3d.png`](https://github.com/KuldeepYadav099/robotic-manipulator-simulation/blob/main/results/ee_path_3d.png) | Spatial pick-and-place path |
| [`pick_and_place_demo.mp4`](https://github.com/KuldeepYadav099/robotic-manipulator-simulation/raw/main/results/pick_and_place_demo.mp4) | Animated 3-DOF manipulator demonstration |

<details>
<summary><b>Joint configuration limits</b></summary>

| Joint | Minimum | Maximum |
|:--|--:|--:|
| θ₁ — Base yaw | −π rad | +π rad |
| θ₂ — Shoulder | −0.1 rad | π − 0.1 rad |
| θ₃ — Elbow | −2.6 rad | +2.6 rad |

</details>

---

## 🧪 Validation

The kinematics module automatically evaluates **10,000 random poses** against:

- Forward kinematics accuracy
- Analytical inverse kinematics round trips
- Maximum and mean Cartesian error

The pick-and-place module reports:

- End-effector error at every waypoint
- Total simulation duration
- Maximum joint velocity
- Maximum joint acceleration
- Frame-to-frame velocity changes

---

## 🎯 Applications

- Robotics and mechatronics education
- Kinematics and trajectory planning demonstrations
- URDF / ROS 2 robot prototyping
- MATLAB or Python migration reference
- Manipulator control algorithm testing
- Undergraduate robotics projects

---

<div align="center">

**Built with Python, NumPy, SciPy, Matplotlib and URDF**

<a href="https://github.com/KuldeepYadav099/robotic-manipulator-simulation/stargazers">⭐ Star this repository</a> •
<a href="https://github.com/KuldeepYadav099/robotic-manipulator-simulation/issues">🐛 Report an issue</a> •
<a href="https://github.com/KuldeepYadav099/robotic-manipulator-simulation/fork">🍴 Fork the project</a>

</div>
