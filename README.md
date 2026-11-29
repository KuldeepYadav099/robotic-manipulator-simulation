# Design & Simulation of a Robotic Manipulator (3-DOF RRR)

Files
- `kinematics.py`     - DH table, forward kinematics, analytical inverse kinematics + accuracy test
- `pick_and_place.py` - autonomous pick-and-place with cubic joint trajectories; makes plots + 60 s video
- `urdf/manipulator_3dof.urdf` - robot model for ROS 2 / Gazebo / RViz
- `results/`          - trajectory plots, 3D path, trajectory.csv, pick_and_place_demo.mp4

Run
    pip install -r requirements.txt
    python kinematics.py        # IK accuracy test
    python pick_and_place.py    # needs ffmpeg for the video

View URDF in ROS 2
    ros2 launch urdf_tutorial display.launch.py model:=urdf/manipulator_3dof.urdf
