Architecture
============

Components
----------

.. list-table::
   :header-rows: 1
   :widths: 25 75

   * - Component
     - Task
   * - Main PLC
     - Beckhoff TwinCAT 3, IP ``192.168.90.150``, AMS NetId ``192.168.0.235.1.1``, port 851.
       Offers the remote interface ``GVL_Remote``: ``stOut`` (state, read by every remote way)
       and one input structure per remote way. ROS 2 uses ``stInRos2``.
   * - ``motionlab_ads_bridge``
     - C++ node ``motionlab_bridge`` in namespace ``/motionlab``. Reads ``stOut`` and writes
       ``stInRos2`` over ADS, 100 Hz. Publishes states, subscribes to commands.
   * - ``motionlab_teleop``
     - Python node ``xbox_teleop`` plus ``game_controller_node`` from the ``joy`` package.
       Turns the Xbox controller into commands for the bridge.
   * - ``motionlab_description``
     - URDF and meshes of EM8000, EM1500 and Comau, three ``robot_state_publisher`` and the node
       ``stewart_legs.py``. Only reads the state topics of the bridge. RViz runs on a client or, as a
       web page, on the server (see *Visualization in RViz*).
   * - Beckhoff ``AdsLib``
     - Open source ADS client library (`github.com/Beckhoff/ADS <https://github.com/Beckhoff/ADS>`_,
       tag ``113.0.36-1``), linked statically. Contains its own small AMS router, so no
       TwinCAT installation is needed on Linux.
   * - ``motionlabserver``
     - HP ProLiant DL360 Gen10, Ubuntu Server 24.04, ROS 2 Jazzy. ``eno1`` is in the Motion
       Lab network (``192.168.90.101`` and ``192.168.90.102``), ``eno2`` in the university network.
       Also runs Grafana and its data collector. Services of this project:
       ``motionlab-ros2-bridge``, ``motionlab-xbox``, ``motionlab-visualization``, ``motionlab-rviz-web``.

Data flow
---------

Every 10 ms the bridge runs one cycle (wall timer, ``rate_hz`` = 100):

1. **Read** ``GVL_Remote.stOut`` as one ``AdsVariable<RemoteOut>`` (736 bytes, one ADS request).
2. **Write** (if ``write_enabled``) ``GVL_Remote.stInRos2`` as one ``AdsVariable<RemoteIn>``
   (274 bytes). For each device the set value is either the last command from ROS 2 or, if
   there is none, the actual value just read in step 1 ("hold actual").
3. **Publish** all state topics. The diagnostic topics are published at 10 Hz
   (``status_rate_hz``).

Commands arrive asynchronously through subscriptions and are only stored; they are written to
the PLC in the next cycle. All callbacks run in the single threaded executor of the node, so no
locking is needed.

.. code-block:: text

   ROS client ──/motionlab/<dev>/cmd──► bridge (stores, time stamp)
                                          │ every 10 ms
                                          ▼
   PLC GVL_Remote.stInRos2 ◄──ADS write── RemoteIn {nSize = 274, nWatchdog + 1, set values}
   PLC GVL_Remote.stOut    ──ADS read───► RemoteOut ──► /motionlab/<dev>/state, status, ...

On the PLC side the ROS 2 way is handled like every other remote way:

* ``FB_RemoteLink`` counts the way as **connected** while ``nWatchdog`` keeps changing
  (timeout 500 ms) and ``nSize`` equals 274.
* A device only takes the set values from ``stInRos2`` if **ROS2** (``REMOTE_ROS2`` = 13) is
  selected as its source in the HMI and the way is connected.
* The bridge writes every 10 ms, the PLC runs every 5 ms, so the PLC does not get a new value
  in every cycle. The PLC project smooths the ROS 2 input (``FB_RemoteSmooth``) between
  ``stInRos2`` and the source selection. For this it expects a steady rate of at least 50 Hz
  with ``nWatchdog`` + 1 per new value, which the bridge delivers.

Mapping the PLC structures
--------------------------

``include/motionlab_ads_bridge/remote_structs.hpp`` is a 1:1 copy of the TwinCAT structures
(``pack_mode 1``) as packed C++ structs:

.. list-table::
   :header-rows: 1

   * - TwinCAT
     - C++
     - Size
   * - ``BOOL``, ``BYTE``
     - ``uint8_t``
     - 1 B
   * - ``INT``
     - ``int16_t``
     - 2 B
   * - ``UDINT``
     - ``uint32_t``
     - 4 B
   * - ``ULINT``
     - ``uint64_t``
     - 8 B
   * - ``REAL``
     - ``float``
     - 4 B
   * - ``LREAL``
     - ``double``
     - 8 B

``static_assert`` checks the total sizes (``RemoteOut`` 736 B, ``RemoteIn`` 274 B), the size
of every device block and several offsets. A wrong struct therefore does not compile. At run
time the bridge compares ``stOut.stHeader.nSize`` with ``sizeof(RemoteOut)`` when it connects
and refuses to work on a mismatch. Both PLC and server are little endian, so the bytes are
copied without conversion.
