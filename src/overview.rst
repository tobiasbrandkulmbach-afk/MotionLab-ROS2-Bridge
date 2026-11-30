Overview
========

What was done
-------------

The Motion Lab is controlled by one central Beckhoff PLC (the *Main PLC*). Every machine in the
lab (EM8000 and EM1500 Stewart platforms, Comau robot, winch) takes its set values from a
*source* that is chosen per device in the HMI: the internal wave or path generators, the
joystick, or one of four remote ways (ADS, EtherCAT, UDP and **ROS 2**).

This project implements the **ROS 2 way**:

* **ADS bridge** (``motionlab_ads_bridge``, C++): a ROS 2 node that reads the full state of the
  lab from the PLC 100 times per second and publishes it as standard ROS 2 messages, and that
  writes set values from ROS 2 topics back into the PLC.
* **Xbox teleoperation** (``motionlab_teleop``, Python): a ROS 2 node that moves any of the four
  machines with an Xbox controller, with a dead man switch, acceleration limits and software
  limits. The controller is plugged into the lab server or into a computer in the lab network.
* **Visualization** (``motionlab_description``): URDF and meshes of the EM8000 with the Comau and
  of the EM1500, moved live by the state topics, in RViz on a client or as a web page served by
  the lab server.
* **Deployment**: everything runs as hardened ``systemd`` services on the lab server
  ``motionlabserver`` (Ubuntu Server 24.04, ROS 2 Jazzy) and starts automatically at boot.

The PLC side was not changed for ROS 2: the bridge uses the remote interface that the PLC already
offers for all remote ways (``GVL_Remote.stOut`` and ``GVL_Remote.stInRos2``). All topics use
standard message types (``sensor_msgs``, ``std_msgs``, ``diagnostic_msgs``), so ``ros2 topic echo``,
``rqt_plot`` and ``ros2 bag`` work without a custom interface package.

The bridge follows the ADS example of the MAS418 course
(`kristianmk/ros2-examples-ads <https://github.com/kristianmk/ros2-examples-ads>`_):
Beckhoff ``AdsLib``, ``AdsDevice`` and ``AdsVariable<T>`` by symbol name.

Results
-------

The bridge has been running as a service on the lab server since 27.11.2026, reading and
writing. The PLC reports the ROS 2 way as connected with a valid layout.

.. figure:: fig/hmi_remote.png
   :width: 100%

   HMI tab *Remote* with the bridge running: the row *ROS2 (ADS)* shows the way as connected,
   the layout check as ok and the watchdog counter written by the bridge. The last remote stop
   was a remote emergency stop request for the winch sent over ROS 2.

On 30.11.2026 the Comau was moved with the Xbox controller over the ROS 2 way. The controller
was plugged into a laptop in the lab network, which ran only the ``joy`` node; the teleop and the
bridge ran on the server. The laptop shows the robot in RViz, driven by the joint angles the PLC
reports.

.. raw:: html

   <video controls muted playsinline preload="metadata" style="display:block; margin:1em auto; max-height:600px; max-width:100%;">
     <source src="../_static/rviz_xbox_teleop.mp4" type="video/mp4">
   </video>
   <p style="text-align:center; font-style:italic;">The Comau moved with the Xbox controller, RViz on a laptop in the Motion Lab network.</p>

Repository content
------------------

.. code-block:: text

   MotionLab-ROS2-Bridge/
   ├── index.rst, conf.py, src/       this documentation (Sphinx, Read the Docs theme)
   ├── requirements.txt, Makefile     documentation build
   ├── .github/workflows/docs.yml     builds the documentation and publishes it with GitHub Pages
   ├── ros2_ws/src/
   │   ├── motionlab_ads_bridge/      C++ bridge node (ament_cmake)
   │   ├── motionlab_teleop/          Xbox teleop node and launch file (ament_python)
   │   └── motionlab_description/     URDF, meshes, leg node, RViz launch file (ament_cmake)
   ├── _static/                       video shown on this page
   └── deploy/                        systemd services, ROS environment, Fast DDS profile,
                                      start script of the RViz web page

Building the documentation
--------------------------

.. code-block:: bash

   pip install -r requirements.txt
   sphinx-autobuild . _build/html     # live preview on http://127.0.0.1:8000
   make html                          # static build in _build/html

On every push to ``main`` the GitHub Actions workflow ``.github/workflows/docs.yml`` builds the
HTML pages and publishes them with GitHub Pages.
