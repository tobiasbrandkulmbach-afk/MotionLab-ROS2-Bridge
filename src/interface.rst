ROS 2 Interface
===============

All topics are in the namespace ``/motionlab``. Units are SI: metres, radians, seconds.
``ROS_DOMAIN_ID`` is ``0``, the middleware is Fast DDS (``rmw_fastrtps_cpp``).

State topics (published by the bridge)
--------------------------------------

Published every cycle (100 Hz) with sensor data QoS (best effort, depth 1).

.. list-table::
   :header-rows: 1
   :widths: 28 22 50

   * - Topic
     - Type
     - Content
   * - ``em8000/state``, ``em1500/state``
     - ``sensor_msgs/JointState``
     - Names ``x y z roll pitch yaw``. ``position`` = pose ``aEta`` [m, rad],
       ``velocity`` = ``aEta_t`` [m/s, rad/s]
   * - ``em8000/setpoint``, ``em1500/setpoint``
     - ``JointState``
     - Set point that the PLC sends to the platform: ``aSp``, ``aSp_t``
   * - ``robot/joint_states``
     - ``JointState``
     - Names ``a1`` … ``a6``. ``position`` = ``aQ`` [rad], ``velocity`` = ``aQ_t`` [rad/s]
   * - ``robot/setpoint``
     - ``JointState``
     - Joint set point ``aQSet`` [rad]
   * - ``winch/state``
     - ``JointState``
     - Name ``winch``. ``position`` = ``fPos`` [m, 0 = top], ``velocity`` = ``fVel``
       [m/s, positive = up]
   * - ``mru1/state``, ``mru2/state``
     - ``JointState``
     - MRU on the EM8000 and standalone MRU: ``aEta`` and ``aV``
   * - ``joystick``
     - ``sensor_msgs/Joy``
     - Hand joystick at the HMI. ``axes`` = ``fX, fY, fSlider``;
       ``buttons`` = ``1, 2, 3, rear, hand``
   * - ``out/raw``
     - ``std_msgs/UInt8MultiArray``
     - ``stOut`` as raw bytes (736 B), for fields that have no topic of their own

Published at 10 Hz (reliable, depth 10):

.. list-table::
   :header-rows: 1
   :widths: 28 22 50

   * - Topic
     - Type
     - Content
   * - ``status``
     - ``diagnostic_msgs/DiagnosticArray``
     - One ``DiagnosticStatus`` per group: ``plc``, ``machine``, ``link_ads``, ``link_ecat``,
       ``link_udp``, ``link_ros2``, ``em8000``, ``em1500``, ``robot``, ``winch``, ``mru1``,
       ``mru2``. Values are the PLC fields by name (for example ``bRunning``, ``eSource``).
       Level ``WARN`` if a device is active but not connected.
   * - ``bridge/status``
     - ``DiagnosticArray``
     - Bridge itself: ``watchdog``, ``write_enabled`` and per device ``<dev>_mode`` =
       ``ros_cmd`` or ``hold_actual``. Level ``ERROR`` while the watchdog is stopped.

Command topics (subscribed by the bridge)
-----------------------------------------

.. list-table::
   :header-rows: 1
   :widths: 28 22 50

   * - Topic
     - Type
     - Meaning
   * - ``em8000/cmd``, ``em1500/cmd``
     - ``JointState``
     - Absolute set pose: 6 values in ``position`` [m, rad] in the order
       ``x y z roll pitch yaw``. Optional 6 values in ``velocity`` (feed forward, also used by
       the PLC to bridge gaps), otherwise 0.
   * - ``robot/cmd``
     - ``JointState``
     - Absolute joint angles ``a1`` … ``a6`` in ``position`` [rad].
   * - ``winch/cmd``
     - ``std_msgs/Float64``
     - Winch velocity [m/s], positive = up.
   * - ``<dev>/stop_req``
     - ``std_msgs/Bool``
     - Remote stop request (stop reason ``REMOTE_STOP``) for ``em8000``, ``em1500``,
       ``robot``, ``winch``.
   * - ``<dev>/em_stop_req``
     - ``std_msgs/Bool``
     - Remote emergency stop request (``REMOTE_EM``). **Not a safe emergency stop**, see
       :doc:`safety`.

**Release:** an empty ``JointState`` on ``*/cmd`` (no positions) or ``NaN`` on ``winch/cmd``
puts the device back to "hold actual" without a watchdog fault. Use it when your client stops
controlling a device.

Rules for clients
-----------------

* Commands are **absolute** set values. Always start from the current actual value
  (``*/state``, ``robot/joint_states``) and move from there. Never send fixed numbers: the
  first message would be a jump.
* Send at a **steady rate** of 50 Hz or more while you control a device. A gap of more than
  0.2 s stops the watchdog and the PLC stops the machine (see :doc:`safety`).
* ``JointState`` must contain exactly 6 positions. Other lengths are ignored with a warning.
* The PLC only uses the values if **ROS2** is the selected source of the device in the HMI.
  Check ``status`` → ``<dev>`` → ``eSource`` = ``13`` and ``machine`` → ``bRunning`` = ``1``.
* The PLC checks all set values against its software limits (``GVL_Limits.stEm8000``,
  ``stEm1500``, ``stRobot``) and its velocity and acceleration limits. Stay well inside them.
  The values below are the start values in the PLC project; the limits can be changed in the
  HMI (configurations), so check the current values there:

  .. list-table::
     :header-rows: 1

     * - Device
       - x, y [m]
       - z [m]
       - roll, pitch [°]
       - yaw [°]
     * - EM8000
       - ±0.20
       - ±0.80
       - ±10
       - −10 … +15
     * - EM1500
       - ±0.15
       - ±0.30
       - ±10
       - ±10

  Robot joint limits [°]: A1 −150 … 55, A2 −30 … 90, A3 −200 … −80, A4 ±280,
  A5 −100 … 110, A6 −90 … 280.

PLC structures
--------------

``GVL_Remote.stInRos2`` (``ST_RemoteIn``, 274 B, written by the bridge):

.. list-table::
   :header-rows: 1
   :widths: 25 20 55

   * - Block
     - Size
     - Fields
   * - ``stHeader``
     - 8 B
     - ``nSize`` (UDINT, must be 274), ``nWatchdog`` (UDINT, +1 per cycle)
   * - ``stEm8000``, ``stEm1500``
     - 98 B each
     - ``aPos[6]``, ``aVel[6]`` (LREAL), ``bStopReq``, ``bEmStopReq``
   * - ``stRobot``
     - 50 B
     - ``aQSet[6]`` (LREAL), ``bStopReq``, ``bEmStopReq``
   * - ``stWinch``
     - 20 B
     - ``eCmdType`` (INT, 0 = velocity), ``fVel``, ``fPos`` (LREAL, position not used),
       ``bStopReq``, ``bEmStopReq``

``GVL_Remote.stOut`` (``ST_RemoteOut``, 736 B, read by the bridge):

.. list-table::
   :header-rows: 1
   :widths: 25 12 63

   * - Block
     - Offset
     - Content
   * - ``stHeader``
     - 0
     - ``nSize`` = 736, ``nCycle`` (PLC cycle counter), ``nTimeMs``
   * - ``stMachine``
     - 12
     - Machine state, run mode, stop reason, device and way of the last stop, ready flags
   * - ``aLink[4]``
     - 34
     - Per remote way (ADS, EtherCAT, UDP, ROS 2): ``bEnabled``, ``bConnected``,
       ``bInUse``, ``bLayoutOk``, ``nRxWatchdog``
   * - ``stJoystick``
     - 66
     - Hand joystick axes and buttons
   * - ``stEm8000``, ``stEm1500``
     - 87, 226
     - State, mode, error, source; ``aEta``, ``aEta_t``, ``aEta_tt``, ``aSp``, ``aSp_t``
       (REAL[6])
   * - ``stRobot``
     - 365
     - State, source, limits valid, at home; ``aQ``, ``aQ_t``, ``aQSet``
   * - ``stWinch``
     - 447
     - State, source; ``fPos``, ``fVel``, ``fSetVel``
   * - ``stMru1``, ``stMruStandalone``
     - 466, 524
     - State, largest data gap; ``aEta``, ``aV``
   * - ``stQtm``, ``stLeica``
     - 582, 684
     - Qualisys motion capture and Leica tracker (only in ``out/raw``)

The full field list is in ``ros2_ws/src/motionlab_ads_bridge/include/motionlab_ads_bridge/remote_structs.hpp``.
If the PLC structures change, adapt this file. The build fails on a size mismatch, and the
bridge refuses to connect if ``nSize`` does not match.
