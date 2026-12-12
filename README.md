<div align="center">

# 🦾 Robotic Manipulator Simulation

[![Typing SVG](https://readme-typing-svg.demolab.com?font=Fira+Code&weight=600&size=20&duration=3000&pause=800&color=22D3EE&center=true&vCenter=true&width=640&lines=3-DOF+RRR+Robotic+Arm;Forward+%26+Inverse+Kinematics;Cubic+Trajectory+Planning;Autonomous+Pick-and-Place)](https://github.com/YOUR_USERNAME/robotic-manipulator-simulation)

![Python](https://img.shields.io/badge/Python-3.10+-3776AB?logo=python&logoColor=white)
![NumPy](https://img.shields.io/badge/NumPy-Kinematics-013243?logo=numpy&logoColor=white)
![ROS 2](https://img.shields.io/badge/ROS%202-URDF%20model-22314E?logo=ros&logoColor=white)
![IK error](https://img.shields.io/badge/IK%20error-%3C%201e--12%20mm-4ade80)
![Status](https://img.shields.io/badge/status-complete-22d3ee)

### [▶ **Open the Live Interactive Demo**](https://kuldeepyadav099.github.io/robotic-manipulator-simulation/)

<img src="assets/demo.gif" alt="3-DOF manipulator autonomous pick and place demo" width="720">

<sub>Autonomous pick-and-place: the arm picks the box, carries it and places it at the target, then returns home.</sub>

</div>

---

## ✨ Highlights

| | |
|---|---|
| 🧮 **Kinematics** | Denavit-Hartenberg model with forward kinematics and closed-form inverse kinematics |
| 🎯 **Accuracy** | End-effector error below **1 mm** (measured ~1e-13 mm over 10,000 random poses) |
| 📈 **Smooth motion** | Cubic joint-space trajectories, zero velocity at every waypoint, no jitter |
| 🤖 **Autonomous** | Complete pick-and-place cycle with no manual input |
| 🧩 **ROS ready** | URDF model for RViz and Gazebo with collision and inertial data |
| 🌐 **Interactive** | Browser demo: drag the scene, move joints, or set a target and watch the IK solve |

---

## 🎬 Live Demo

The animation above plays automatically. For the full interactive version, open the **[Live Demo](https://kuldeepyadav099.github.io/robotic-manipulator-simulation/)**:

- **Rotate** the scene by dragging (mouse or touch)
- **Forward kinematics:** move the three joint sliders and see the end-effector position
- **Inverse kinematics:** set an (x, y, z) target and the arm solves for the joint angles
- **Pick-and-place:** pause, restart, or change the playback speed

---

## 🧠 How It Works

```mermaid
flowchart LR
    A[Waypoints<br/>home, pick, place] --> B[Inverse Kinematics<br/>target to joint angles]
    B --> C[Cubic Trajectory<br/>smooth joint motion]
    C --> D[Forward Kinematics<br/>joint angles to EE pose]
    D --> E[Simulation and Video]
    C --> F[URDF / ROS 2]
```

### 1. Robot model (DH parameters)

| Joint | θᵢ | dᵢ [m] | aᵢ [m] | αᵢ |
|:-----:|:--:|:------:|:------:|:--:|
| 1 (base yaw) | q₁ | 0.30 | 0 | 90° |
| 2 (shoulder) | q₂ | 0 | 0.40 | 0 |
| 3 (elbow) | q₃ | 0 | 0.30 | 0 |

Each link uses the standard transform

$$
{}^{i-1}T_i=\begin{bmatrix}
c\theta_i & -s\theta_i c\alpha_i & s\theta_i s\alpha_i & a_i c\theta_i\\
s\theta_i & c\theta_i c\alpha_i & -c\theta_i s\alpha_i & a_i s\theta_i\\
0 & s\alpha_i & c\alpha_i & d_i\\
0 & 0 & 0 & 1
\end{bmatrix},\qquad T = T_1T_2T_3
$$


### 2. Inverse kinematics (analytical)

For a target \((x,y,z)\) with \(r=\sqrt{x^2+y^2}\) and \(s=z-d_1\):

The inverse kinematics equations are:

$$
q_1=\mathrm{atan2}(y,x)
$$

$$
\cos q_3=\frac{r^2+s^2-a_2^2-a_3^2}{2a_2a_3}
$$

$$
q_2=\mathrm{atan2}(s,r)-\mathrm{atan2}(a_3\sin q_3,\;a_2+a_3\cos q_3)
$$

If \(|\cos q_3|>1\), the target is outside the workspace (maximum reach \(a_2+a_3=0.70\text{ m}\) from the shoulder).


### 3. Trajectory planning

Each segment between waypoints is a cubic polynomial with zero start and end velocity:

$$
q(t)=q_0+(q_1-q_0)\,(3u^2-2u^3),\qquad u=\frac{t}{T}
$$

The task sequence: **home → above pick → descend → grasp → lift → above place → lower → release → retreat → home**.

---

## 📊 Results

| Metric | Result | Requirement |
|---|---|---|
| End-effector error | < 1e-12 mm | < 1 mm |
| Task duration | 60.9 s | 60 s demo |
| Max joint velocity | 0.21 rad/s | smooth |
| Max joint acceleration | 0.09 rad/s² | bounded |
| Max velocity jump per frame | 0.006 rad/s | no jitter |

<p align="center">
  <img src="assets/trajectory_plots.png" width="48%" alt="Joint trajectories">
  <img src="assets/ee_path_3d.png" width="48%" alt="3D end-effector path">
</p>

---

## 🚀 Quick Start

```bash
git clone https://github.com/kuldeepyadav099/robotic-manipulator-simulation.git
cd robotic-manipulator-simulation
pip install -r requirements.txt

python kinematics.py        # IK accuracy test on 10,000 random poses
python pick_and_place.py    # plots + 60 s demo video (needs FFmpeg)
```

**View the robot in ROS 2:**

```bash
ros2 launch urdf_tutorial display.launch.py model:=urdf/manipulator_3dof.urdf
```

---

## 📁 Repository Structure

```text
├── index.html              # interactive live demo (GitHub Pages)
├── kinematics.py           # DH model, FK, analytical IK + accuracy test
├── pick_and_place.py       # trajectory planning, plots, video
├── urdf/
│   └── manipulator_3dof.urdf   # robot model for ROS 2 / Gazebo
├── assets/                 # demo GIF and figures
├── requirements.txt
└── README.md
```

---

## ⚠️ Limitations and Future Work

- 3-DOF arm: controls position only. A 6-DOF arm (PUMA / Stanford) would also control orientation.
- Joint-space planning without obstacle avoidance. Hover points keep the arm clear of the box.
- Planned: quintic / minimum-jerk profiles, numerical IK with the Jacobian, MoveIt 2 integration, Gazebo physics simulation.

---

## 🙋 Author

**Kuldeep Yadav**, Robotics Internship Project
Project code: `ROBOT-P1`

⭐ If you found this useful, consider starring the repo.
