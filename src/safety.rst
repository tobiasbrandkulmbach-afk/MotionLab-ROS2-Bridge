Safety Concept
==============

The bridge can move heavy machines. This page lists what happens when a client, the controller,
the bridge or the network fails.

.. warning::

   The remote stop and remote emergency stop requests over ROS 2 are **not** a safe emergency
   stop. The safe emergency stop is the TwinSAFE circuit with the emergency stop buttons in the
   lab. Always have someone at an emergency stop button when machines move under ROS 2 control.

Three layers decide whether ROS 2 can move a device
---------------------------------------------------

1. **HMI source selection (PLC).** The PLC takes set values from ``stInRos2`` only for a device
   whose source is set to **ROS2** in the HMI, and only while the machine is running and the
   device is active.
2. **Way connected (PLC).** ``FB_RemoteLink`` counts the ROS 2 way as connected only while the
   watchdog counter ``nWatchdog`` changes (timeout 500 ms) and ``nSize`` = 274. If the way is
   lost while it controls a device, the device goes into fault and the central machine control
   requests the emergency stop of all devices, as for every other lost connection.
3. **Bridge command rules.** The bridge decides per device what it writes:

   .. list-table::
      :header-rows: 1
      :widths: 30 70

      * - Situation
        - Behaviour of the bridge
      * - No command received yet
        - Set value = actual value read in the same cycle (platforms and robot hold their
          position, winch velocity 0). Watchdog runs.
      * - Commands arrive (< 0.2 s apart)
        - Set value = last command. Watchdog runs.
      * - Commands stop for longer than ``cmd_timeout`` (0.2 s)
        - The watchdog is **stopped**. After 500 ms the PLC sees the ROS 2 way as lost:
          fault and emergency stop of the controlled device.
      * - No command for longer than ``cmd_forget`` (5 s)
        - The device goes back to "hold actual", the watchdog runs again, the way reconnects.
      * - Release message (empty ``JointState``, winch ``NaN``)
        - Back to "hold actual" at once, without a fault. This is the clean way to stop
          controlling a device.
      * - Bridge stopped or crashed
        - Nothing is written, the watchdog stops, the PLC sees the way as lost.

Why a stale stream ends in an emergency stop: a client that crashes in the middle of a motion
leaves the device at an old set value. Holding that value could be unsafe (for example a robot
in the middle of a path or a platform tracking a wave), so the machine is stopped and an
operator has to acknowledge the fault.

Remote stop and remote emergency stop
-------------------------------------

``<dev>/stop_req`` and ``<dev>/em_stop_req`` set ``bStopReq`` and ``bEmStopReq`` of the device in
``stInRos2``. The PLC only acts on them if the ROS 2 way is the **controlling** way of that
device and the device is active. The HMI tab *Remote* shows the last remote stop with device
and way (for example ``REMOTE EMERGENCY STOP REQUEST: WINCH VIA ROS2``). A pending request also
blocks the start of the machine.

Xbox controller
---------------

The teleop node adds its own rules on top (details in :doc:`teleop`):

* Motion only while **both triggers** (LT + RT) are fully pressed (dead man). Letting go brakes
  the device three times faster than it accelerates and holds the position.
* Velocity and acceleration limits per device, and the set value stays inside 95 % of the
  software range. The range is a copy of the PLC start values and has to be changed by hand
  when the limits are changed in the HMI (see :doc:`teleop`).
* Controller unplugged, battery empty or node dead for more than 0.5 s: the teleop sends
  nothing any more, the bridge stops the watchdog after 0.2 s, the PLC stops the device.

Network and system
------------------

* DDS only on the lab network interface (``192.168.90.101``) and ``localhost``
  (``deploy/fastdds_motionlab.xml``). Clients outside the lab network cannot
  reach the ROS 2 topics.
* The server accepts connections only from the lab network (``ufw``: incoming only on ``eno1``
  from ``192.168.90.0/24``; nothing from the university network on ``eno2``).
* All four services run as the system user ``motionlab-ros2`` without login shell, with
  ``systemd`` hardening: ``NoNewPrivileges``, ``ProtectSystem=strict``, ``ProtectHome``,
  ``PrivateTmp``, empty ``CapabilityBoundingSet``. The network setup at the start of the bridge
  (``ExecStartPre=+``) is the only step that runs as root.
* The ADS connection is plain ADS (TCP 48898). Secure ADS (TLS, port 8016) is not supported by
  the Linux ``AdsLib`` and would need a change of the router configuration on the PLC.
