Xbox Teleoperation
==================

An Xbox controller is plugged in by USB at ``motionlabserver`` (kernel driver ``xpad``).
The service ``motionlab-xbox`` starts two nodes from ``motionlab_teleop/launch/xbox.launch.py``:

* ``game_controller_node`` (package ``joy``): reads the controller through SDL and publishes
  ``/joy`` at 50 Hz with the standard SDL game controller layout (the same for every Xbox
  pad), dead zone 0.10. Plugging the controller in and out during operation works.
* ``xbox_teleop`` (package ``motionlab_teleop``): turns ``/joy`` into commands for the bridge.

The controller can also be plugged into a computer in the lab network that runs only the
``game_controller_node``. ``/joy`` then reaches the teleop on the server over DDS; the computer
needs ROS 2 Jazzy and the package ``joy``. Only one controller may publish ``/joy`` at a time.

.. code-block:: bash

   export ROS_DOMAIN_ID=0 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
   ros2 run joy game_controller_node --ros-args -r __node:=laptop_joy \
       -p device_id:=0 -p deadzone:=0.10 -p autorepeat_rate:=50.0

Start the node after the network connection to the lab is up: Fast DDS reads the network
interfaces once at start and does not use one that comes later.

Precondition in the HMI
-----------------------

The machine runs, the device is active and its source is **ROS2**. Otherwise the controller
moves nothing: the teleop releases the device and the bridge holds the actual values.

Buttons
-------

.. list-table::
   :header-rows: 1
   :widths: 35 65

   * - Button
     - Function
   * - **LT + RT, both fully pressed**
     - **Dead man.** Only then the selected device moves. Letting go: the device brakes
       (3 × faster than it accelerates) and holds its position.
   * - D-pad ↑ / → / ↓ / ←
     - Select the device: EM8000 / EM1500 / robot / winch. Only with the dead man released.
   * - Y
     - Speed 10 % → 30 % → 100 % → 10 % (start: 10 %)
   * - X
     - Switch the stick set: Stewart translation ↔ rotation, robot A1–A3 ↔ A4–A6
   * - B (hold)
     - Remote stop of all devices (stop reason ``REMOTE_STOP``), held for at least 0.5 s
   * - View + Menu together
     - Remote emergency stop of all devices, held for at least 1 s. **Not a safe emergency
       stop**, the emergency stop button in the lab stays the emergency stop.
   * - A, Xbox button, stick clicks
     - No function. A is deliberately unused: a jump of the set value to the actual value while
       holding would give a jerk.

Sticks
------

.. list-table::
   :header-rows: 1
   :widths: 30 35 35

   * - Device
     - Left stick
     - Right stick
   * - Stewart, translation
     - ↑↓ x (surge, ↑ = +), ←→ y (sway, ← = +)
     - ↑↓ z (heave, ↑ = +), ←→ yaw (← = +)
   * - Stewart, rotation (X)
     - ←→ roll (→ = +), ↑↓ pitch (↑ = +)
     - as above
   * - Robot, set 1
     - ←→ A1 (→ = +), ↑↓ A2 (↑ = +)
     - ↑↓ A3 (↑ = +)
   * - Robot, set 2 (X)
     - ←→ A4 (→ = +), ↑↓ A5 (↑ = +)
     - ←→ A6 (→ = +)
   * - Winch
     - –
     - ↑↓ velocity (↑ = up)

Limits
------

Maximum values at 100 % speed, from ``motionlab_teleop/config/teleop.yaml``:

.. list-table::
   :header-rows: 1

   * - Device
     - Velocity
     - Acceleration
   * - Stewart platforms
     - 0.10 m/s, 0.10 rad/s
     - 0.2 m/s², 0.2 rad/s²
   * - Robot
     - 0.30 rad/s per joint
     - 0.5 rad/s²
   * - Winch
     - 0.20 m/s
     - 0.3 m/s²

The set value stays inside 95 % of the software range (``limit_margin``, 2.5 % kept free at
each end). The limit only blocks motion further outwards; it never pulls the set value onto the
limit, so there is no jump.

The teleop does not read the limits from the PLC. The remote interface (``stOut``) only carries
the flag ``bLimitsValid``, not the values, and the bridge reads nothing besides ``stOut``.
``LIMITS`` in ``xbox_teleop.py`` is therefore a copy of the start values of ``GVL_Limits`` (see
:doc:`interface`). After the limits are changed in the HMI, change ``LIMITS`` to the same values
and rebuild and restart the teleop:

* HMI range **wider** than ``LIMITS``: the teleop uses only part of the range, nothing else
  happens.
* HMI range **narrower** than ``LIMITS``: the teleop can send set values outside the PLC limits.
  For a Stewart platform the PLC answers with the error ``SETPOINT_LIMIT`` and the emergency
  stop of the lab.

How it works
------------

Every 10 ms (``rate_hz`` = 100) the node runs one cycle:

1. **Controller check.** If ``/joy`` is older than 0.5 s, nothing is published (see
   :doc:`safety`).
2. **Which devices are engaged.** From ``/motionlab/status``: a device is engaged if
   ``machine.bRunning`` = 1, ``<dev>.bActive`` = 1 and ``<dev>.eSource`` = 13 (ROS2). If the
   status is older than 0.5 s, no device is engaged.
3. **Not engaged:** the target is set to the actual value and a release is sent (empty
   ``JointState``, winch ``NaN``). The bridge holds the actual value, no watchdog fault.
4. **Engaged:** on the first cycle the target starts at the actual value. With dead man pressed
   and the device selected, the stick deflection times the maximum velocity times the speed
   level is the wanted velocity. The actual command velocity follows it with the acceleration
   limit and is integrated onto the target. Without dead man the wanted velocity is 0 and the
   device brakes with three times the acceleration. The target and the velocity are sent
   every cycle, so the bridge watchdog keeps running.
5. **Stop requests.** ``stop_req`` and ``em_stop_req`` are published for all four devices
   every cycle.

Status and log:

.. code-block:: bash

   ros2 topic echo /motionlab/teleop/status    # selected device, speed, stick set, dead man, engaged devices
   journalctl -u motionlab-xbox -f

Configuration
-------------

``motionlab_teleop/config/teleop.yaml``. To use LB + RB as dead man instead of the triggers:

.. code-block:: yaml

   deadman_axes: [-1]
   deadman_buttons: [9, 10]

After a change: ``colcon build`` in the workspace and ``sudo systemctl restart motionlab-xbox``.
