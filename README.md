# Motion Lab ROS 2 Bridge

ROS 2 Jazzy interface for the UiA Motion Lab: a C++ bridge between the Main PLC (Beckhoff TwinCAT 3, over ADS) and ROS 2, and an Xbox controller teleop for the EM8000, EM1500, the Comau robot and the winch, and an RViz view of the lab, also as a web page (`http://192.168.90.101:6080/vnc.html`).

The full documentation is a Sphinx project in this repository. On every push to `main` it is built by GitHub Actions and published with GitHub Pages:
**https://tobiasbrandkulmbach-afk.github.io/MotionLab-ROS2-Bridge/**

The documentation layout follows the MAS418 Sphinx template ([mas418-s24/sphinx-rtd](https://gitlab.com/mas418-s24/sphinx-rtd)).

## Content

| Path | Content |
|---|---|
| `index.rst`, `conf.py`, `src/` | Sphinx documentation (Read the Docs theme), figures in `src/fig/` |
| `ros2_ws/src/motionlab_ads_bridge/` | C++ bridge node (`ament_cmake`, Beckhoff `AdsLib`) |
| `ros2_ws/src/motionlab_teleop/` | Xbox teleop node and launch file (`ament_python`) |
| `ros2_ws/src/motionlab_description/` | URDF and meshes of EM8000, EM1500 and Comau, leg node and RViz launch file |
| `deploy/` | systemd services, ROS environment, Fast DDS profile, start script of the RViz web page |
| `.github/workflows/docs.yml` | builds the documentation and publishes it with GitHub Pages |

## Build the documentation

```
pip install -r requirements.txt
sphinx-autobuild . _build/html      # live preview
make html                           # static build in _build/html
```

## Quick start (lab server)

```
systemctl status motionlab-ros2-bridge motionlab-xbox motionlab-visualization motionlab-rviz-web
ros2 topic list
ros2 topic echo /motionlab/robot/joint_states
```

Installation on `motionlabserver`: documentation page *Installation*.
