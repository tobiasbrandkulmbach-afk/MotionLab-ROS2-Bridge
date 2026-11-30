Visualization in RViz
=====================

The package ``motionlab_description`` shows the lab in RViz: the EM8000 with the Comau on top
and the EM1500, moved by the state topics of the bridge. It only reads, nothing goes to the PLC.

Nodes
-----

``ros2 launch motionlab_description display.launch.py`` starts:

.. list-table::
   :header-rows: 1
   :widths: 30 25 45

   * - Node
     - Input
     - Output
   * - ``/motionlab/em8000/state_publisher``
     - ``/motionlab/em8000/state``
     - TF ``world`` → ``em8000`` → ``comau_base_link``, ``/motionlab/em8000/robot_description``
   * - ``/motionlab/em1500/state_publisher``
     - ``/motionlab/em1500/state``
     - TF ``world`` → ``em1500``, ``/motionlab/em1500/robot_description``
   * - ``/motionlab/robot/state_publisher``
     - ``/motionlab/robot/joint_states``
     - TF ``comau_base_link`` → ``comau_flange``, ``/motionlab/robot/robot_description``
   * - ``/motionlab/em8000/em8000_legs``, ``/motionlab/em1500/em1500_legs``
     - ``/motionlab/<em>/state``, ``/tf_static``
     - Actuators as ``MarkerArray`` on ``/motionlab/<em>/legs``, 20 Hz
   * - ``rviz2``
     - all of the above
     - configuration ``rviz/motionlab.rviz``, fixed frame ``world``

The three ``state_publisher`` nodes are ``robot_state_publisher``. The legs come from a node of
their own (``stewart_legs.py``) because a leg depends on base and top of the platform at once. It
computes the pose of the top from ``aEta`` with the same chain as the URDF and takes only the fixed
transforms from ``/tf_static``.

Arguments: ``rsp:=false`` starts only RViz, ``rviz:=false`` only the publishers, ``gui:=true``
replaces the bridge topics by sliders (``<ns>/joint_states_gui``) for working without the lab.

In the browser
--------------

Any computer in the Motion Lab network opens RViz as a web page, nothing has to be installed:

   http://192.168.90.101:6080/vnc.html?autoconnect=true&resize=scale

The camera can be turned and zoomed with the mouse as in RViz. The page has no password: everyone
in the lab network can open it and change the view, nobody can move the plant with it, RViz only
reads. It is only served on the lab address of the server, not in the university network.

How it works: the server has no monitor and no desktop, so RViz draws on a virtual display, and
VNC (Virtual Network Computing) sends the picture of that display over the network. The browser
cannot speak VNC itself; websockify translates it to WebSockets and noVNC is the VNC client as a
web page.

.. code-block:: text

   RViz ──draws on──► Xvfb (virtual display :99, only in memory)
                         │
                      x11vnc        VNC server, reads the picture, localhost:5999 only
                         │
                 websockify + noVNC  VNC for the browser, 192.168.90.101:6080
                         │
                  browser in the lab network (picture, mouse)

The picture is drawn on the server and only the finished image goes over the network. With RViz on
a client (below) it is the other way round: the client draws, only models and TF go over the
network.

On the server two services run it:

.. list-table::
   :header-rows: 1
   :widths: 30 70

   * - Service
     - Content
   * - ``motionlab-visualization``
     - ``display.launch.py rviz:=false``: the three publishers and the two leg nodes
   * - ``motionlab-rviz-web``
     - ``/opt/motionlab-ros2/rviz_web.sh`` (``deploy/rviz_web.sh``): RViz on a virtual display
       (Xvfb, 1280 × 720, software OpenGL), ``x11vnc`` on ``localhost:5999``, noVNC/websockify on
       ``192.168.90.101:6080``

The server has no 3D graphics, RViz renders on the CPU at 10 frames per second. The service is
limited to 1.5 cores and runs with ``Nice=10``, so the bridge keeps its 100 Hz.

.. code-block:: bash

   systemctl status motionlab-visualization motionlab-rviz-web
   journalctl -u motionlab-rviz-web -f

RViz on a client
----------------

With a graphics card the view is smoother in a local RViz. The package has to be built on the
client as well, RViz loads the meshes from ``package://motionlab_description``:

.. code-block:: bash

   export ROS_DOMAIN_ID=0 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
   ros2 launch motionlab_description display.launch.py rsp:=false

Frames
------

``world`` is the frame WORLD of the calibration (z up). All poses of the platforms and of the
robot foot come from ``plant/calibration.json`` in ``Motion_Lab_Control/04_Modelling/MotionLab_Sim``.

.. list-table::
   :header-rows: 1
   :widths: 25 75

   * - Frame
     - Meaning
   * - ``em8000_neutral``, ``em1500_neutral``
     - Platform frame in the neutral pose (calibration): x forward, y starboard, z down
   * - ``em8000``, ``em1500``
     - Frame of the reported pose ``aEta``. Chain x, y, z, yaw, pitch, roll, so
       ``R = Rz(yaw) Ry(pitch) Rx(roll)`` as in the PLC
   * - ``em8000_base``, ``em1500_base``
     - CAD frame of the fixed base, z up
   * - ``em8000_top``
     - Deck frame of the Simscape plant: 0.2 m behind and 0.1601 m above the EM8000 point
   * - ``em1500_top``
     - CAD frame of the platform, 0.058 m below the upper joint plane
   * - ``comau_base_link``
     - Frame COMAU of the calibration, base of the controller kinematics
   * - ``comau_link1`` … ``comau_link6``, ``comau_flange``
     - Robot links, all parallel to ``comau_base_link`` at q = (0, 0, −90°, 0, 0, 0)

Robot
-----

The joints ``a1`` … ``a6`` take the values of the PLC directly. The kinematics is that of the
controller (``Abgabe/Doku/Coordinate_Systems``, section 4): ``a3`` is the absolute angle of the
forearm. The parallelogram (crank and rod) and the absolute ``a3`` are mimic joints, which
``robot_state_publisher`` computes from ``a2`` and ``a3``. Over 200 random poses the flange of
the URDF and the forward kinematics of the controller agree to below 0.1 mm.

The axes ``a4`` … ``a6`` turn about −x, +y, −x of their link; their direction was set from the
kinematics and has not been compared with the moving robot. The joint limits in the URDF are
±360° and only there because the format needs them; the real limits are those of the PLC
(``GVL_Limits.stRobot``).

Platforms
---------

.. list-table::
   :header-rows: 1
   :widths: 20 40 40

   * -
     - EM8000
     - EM1500
   * - Base and top
     - Lower joints and foot plates; upper joints, wedges and dummy-load triangle
     - Base frame; platform
   * - Joint points
     - Centres of the joint housings in the CAD
     - Centres of the joint bores in the CAD (pairs at 60°/180°/−60° ± 3.8°, r = 1.372 m;
       platform 0°/±120° ± 5.8°, r = 0.877 m)
   * - Leg length
     - 2.80 m retracted, 3.43 m neutral
     - 1.55 m parked, 1.91 m neutral
   * - Height
     - CAD floor 12 mm below WORLD z = 0, deck 2.82 m in the neutral pose
     - Base on WORLD z = 0, upper joints 1.69 m in the neutral pose (calibration)

The joint points are in ``config/legs.yaml``, the lengths and diameters of cylinder and piston
rod as well.

Meshes
------

The STL files in ``meshes/`` are made from the STEP files of the Simscape plant with the two
scripts in ``tools/`` (Python with ``trimesh``, ``cascadio``, ``gmsh``, ``fast-simplification``):

.. code-block:: bash

   python tools/make_meshes.py "<MotionLab_Sim>/CAD_Comau/SMART-5 NJ-110-3.0 (3D-STEP).STEP" meshes
   python tools/make_platform_meshes.py <MotionLab_Sim> meshes

``make_meshes.py`` uses the Comau assembly, which stands in the home position, and moves each
part into the frame of its link. ``make_platform_meshes.py`` tessellates with a tolerance of
1 mm and moves the upper parts of the EM8000 from the retracted position of the CAD into the
deck frame.
