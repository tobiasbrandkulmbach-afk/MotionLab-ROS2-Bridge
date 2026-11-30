Installation
============

The bridge, the Xbox teleop and the visualization run on the lab server ``motionlabserver`` (HP
ProLiant DL360 Gen10, Ubuntu Server 24.04). This page shows how they are installed there.
Commands are run as a user with ``sudo``.

.. list-table::
   :header-rows: 1
   :widths: 30 70

   * - Item
     - Value on ``motionlabserver``
   * - ROS 2
     - Jazzy Jalisco (``ros-jazzy-ros-base``, ``ros-jazzy-joy``, ``ros-jazzy-xacro``, ``ros-jazzy-rviz2``,
       ``ros-jazzy-joint-state-publisher-gui``, ``ros-dev-tools``)
   * - ADS library
     - Beckhoff ADS, ``github.com/Beckhoff/ADS``, tag ``113.0.36-1``, in ``/opt/motionlab-ros2/ADS``
   * - Workspace
     - ``/opt/motionlab-ros2/ws``
   * - Service user
     - ``motionlab-ros2`` (system user, no login)
   * - Network
     - ``eno1``: Motion Lab network, ``192.168.90.101`` (Grafana collector) and
       ``192.168.90.102`` (bridge); ``eno2``: university network
   * - Main PLC
     - ``192.168.90.150``, AMS NetId ``192.168.0.235.1.1``, port 851

1. ROS 2 Jazzy and build tools
------------------------------

ROS 2 Jazzy is installed from the official Debian packages
(`docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html
<https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html>`_), then:

.. code-block:: bash

   sudo apt install ros-jazzy-ros-base ros-jazzy-joy ros-jazzy-xacro ros-jazzy-rviz2 \
                    ros-jazzy-joint-state-publisher-gui ros-dev-tools \
                    git meson ninja-build g++ xvfb x11vnc novnc python3-websockify

2. Service user and folders
---------------------------

.. code-block:: bash

   sudo useradd --system --home /var/lib/motionlab-ros2 --shell /usr/sbin/nologin motionlab-ros2
   sudo mkdir -p /opt/motionlab-ros2/ws/src
   sudo chown -R $USER: /opt/motionlab-ros2

3. Beckhoff ADS library
-----------------------

.. code-block:: bash

   git clone --branch 113.0.36-1 https://github.com/Beckhoff/ADS /opt/motionlab-ros2/ADS
   cd /opt/motionlab-ros2/ADS
   meson setup build
   ninja -C build

This builds ``build/libAdsLib.a``, which the bridge links statically.

4. ROS 2 packages
-----------------

.. code-block:: bash

   cp -r ros2_ws/src/motionlab_ads_bridge ros2_ws/src/motionlab_teleop ros2_ws/src/motionlab_description \
         /opt/motionlab-ros2/ws/src/
   source /opt/ros/jazzy/setup.bash
   cd /opt/motionlab-ros2/ws
   colcon build

5. ROS environment and DDS profile
----------------------------------

.. code-block:: bash

   sudo cp deploy/ros2_env.sh /etc/profile.d/motionlab-ros2.sh
   sudo cp deploy/fastdds_motionlab.xml /opt/motionlab-ros2/

``ros2_env.sh`` loads ROS 2 and the workspace in every login shell and sets
``ROS_DOMAIN_ID=0``, ``RMW_IMPLEMENTATION=rmw_fastrtps_cpp`` and the Fast DDS profile. The profile
allows DDS only on ``192.168.90.101`` and ``127.0.0.1``, so ROS 2 traffic stays in the lab
network.

6. Second IP address for the bridge
-----------------------------------

The PLC accepts only one ADS connection per IP address, and ``192.168.90.101`` is already used by
the Grafana collector. The bridge therefore talks to the PLC from ``192.168.90.102``. Only the
traffic of the user ``motionlab-ros2`` to the PLC leaves with this address (policy routing,
table 102).

The bridge service sets the address and the routing on every start (``ExecStartPre`` in
``deploy/motionlab-ros2-bridge.service``). The address is also stored in netplan,
``/etc/netplan/60-motionlab-ros2.yaml``:

.. code-block:: yaml

   network:
     version: 2
     ethernets:
       eno1:
         addresses: [192.168.90.102/24]

.. code-block:: bash

   sudo netplan apply

7. ADS route on the PLC
-----------------------

The PLC needs the route ``192.168.90.102.1.1`` → ``192.168.90.102``. It was created with a route
request from the server, sent as ``motionlab-ros2`` so that it leaves with source
``192.168.90.102`` (``pyads`` in a virtual environment):

.. code-block:: python

   import pyads
   pyads.add_route_to_plc("192.168.90.102.1.1", "192.168.90.102", "192.168.90.150",
                          "<PLC user>", "<PLC password>", route_name="motionlab-ros2")

The reply times out, but the route is created anyway. The Grafana collector has its own route
``192.168.90.101.1.2`` → ``192.168.90.101``.

8. Services
-----------

.. code-block:: bash

   sudo install -m 755 deploy/rviz_web.sh /opt/motionlab-ros2/
   sudo cp deploy/motionlab-ros2-bridge.service deploy/motionlab-xbox.service \
           deploy/motionlab-visualization.service deploy/motionlab-rviz-web.service /etc/systemd/system/
   sudo systemctl daemon-reload
   sudo systemctl enable --now motionlab-ros2-bridge motionlab-xbox motionlab-visualization motionlab-rviz-web

``bridge.yaml`` is installed with the package. ``write_enabled: true`` writes ``stInRos2``;
``false`` makes the bridge read only.

9. Firewall
-----------

Incoming connections only from the lab network. Docker publishes ports past the ``ufw`` input
chain, so the Grafana container gets an extra rule in ``DOCKER-USER``:

.. code-block:: bash

   sudo ufw default deny incoming
   sudo ufw default allow outgoing
   sudo ufw allow in on eno1 from 192.168.90.0/24 comment "Motion Lab network"

Append to ``/etc/ufw/after.rules``:

.. code-block:: text

   *filter
   :DOCKER-USER - [0:0]
   -A DOCKER-USER -i eno2 -m conntrack --ctstate RELATED,ESTABLISHED -j RETURN
   -A DOCKER-USER -i eno2 -j DROP
   -A DOCKER-USER -j RETURN
   COMMIT

.. code-block:: bash

   sudo ufw enable

SSH to the server then only works from the lab network.

10. Check
---------

.. code-block:: bash

   journalctl -u motionlab-ros2-bridge -n 20

.. code-block:: text

   PLC 192.168.90.150 (192.168.0.235.1.1:851), local 192.168.90.102.1.1, 100 Hz, write on
   connected to the PLC

In the HMI, tab *Remote*, row **ROS2 (ADS)**: *Connected* and *Layout ok* are green, the
watchdog counts up by about 100 per second.

Updating
--------

Copy the changed files into ``/opt/motionlab-ros2/ws/src/<package>/``, then:

.. code-block:: bash

   source /opt/ros/jazzy/setup.bash && cd /opt/motionlab-ros2/ws && colcon build
   sudo systemctl restart motionlab-ros2-bridge motionlab-xbox motionlab-visualization motionlab-rviz-web
