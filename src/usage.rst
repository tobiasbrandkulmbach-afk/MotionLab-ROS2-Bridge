Usage
=====

Access
------

From a computer in the Motion Lab network (the server does not accept connections from the
university network; ask the lab staff for the account):

.. code-block:: bash

   ssh administrator@192.168.90.101

ROS 2 is loaded in every login shell on the server.

Services
--------

.. code-block:: bash

   systemctl status motionlab-ros2-bridge motionlab-xbox motionlab-visualization motionlab-rviz-web
   journalctl -u motionlab-ros2-bridge -f
   sudo systemctl restart motionlab-ros2-bridge

All services start at boot and restart by themselves after a crash (3 to 5 s).

Reading data
------------

.. code-block:: bash

   ros2 topic list
   ros2 topic echo /motionlab/robot/joint_states
   ros2 topic echo /motionlab/status --once
   ros2 topic echo /motionlab/bridge/status
   ros2 bag record -o em8000_log /motionlab/em8000/state /motionlab/em8000/setpoint

Controlling a device from a ROS 2 client
----------------------------------------

1. Work on ``motionlabserver`` or on a computer in the Motion Lab network ``192.168.90.0/24``,
   ROS 2 Jazzy, ``ROS_DOMAIN_ID=0``, Fast DDS.
2. In the HMI: switch on the ROS 2 way (tab *Remote*), start the machine, activate the device
   and select **ROS2** as its source.
3. Your node reads the actual value, then sends absolute set values that start at it, at a
   steady rate (50 Hz or more).
4. At the end it sends a release (empty ``JointState``) so the bridge holds the actual value
   without a fault.

Minimal Python client: the EM1500 moves 0 … 20 mm up in z and back, three times with 0.1 Hz,
starting and ending at rest at the current pose.

.. code-block:: python

   import math
   import rclpy
   from rclpy.node import Node
   from rclpy.qos import qos_profile_sensor_data
   from sensor_msgs.msg import JointState

   AMP, FREQ, DURATION, RATE = 0.01, 0.1, 30.0, 100.0   # m, Hz, s, Hz


   class HeaveSine(Node):
       def __init__(self):
           super().__init__("heave_sine")
           self.start = None
           self.t = 0.0
           self.create_subscription(JointState, "/motionlab/em1500/state", self.on_state,
                                    qos_profile_sensor_data)
           self.pub = self.create_publisher(JointState, "/motionlab/em1500/cmd", 10)
           self.create_timer(1.0 / RATE, self.cycle)

       def on_state(self, msg):
           if self.start is None:
               self.start = list(msg.position)          # start from the actual pose

       def cycle(self):
           if self.start is None:
               return
           cmd = JointState()
           cmd.header.stamp = self.get_clock().now().to_msg()
           if self.t >= DURATION:
               self.pub.publish(cmd)                    # empty = release, bridge holds actual
               raise SystemExit
           w = 2.0 * math.pi * FREQ
           pos, vel = list(self.start), [0.0] * 6
           pos[2] += AMP * (1.0 - math.cos(w * self.t)) # z, starts and ends with velocity 0
           vel[2] = AMP * w * math.sin(w * self.t)
           cmd.position, cmd.velocity = pos, vel
           self.pub.publish(cmd)
           self.t += 1.0 / RATE


   def main():
       rclpy.init()
       node = HeaveSine()
       try:
           rclpy.spin(node)
       except SystemExit:
           pass
       node.destroy_node()
       rclpy.shutdown()


   if __name__ == "__main__":
       main()

The same pattern works for the robot (``/motionlab/robot/joint_states`` →
``/motionlab/robot/cmd``) and the winch (``/motionlab/winch/cmd``, ``Float64`` velocity, release
with ``NaN``).

Stop and emergency stop requests:

.. code-block:: bash

   ros2 topic pub --once /motionlab/em1500/stop_req std_msgs/msg/Bool "{data: true}"
   ros2 topic pub --once /motionlab/em1500/stop_req std_msgs/msg/Bool "{data: false}"

A request stays active until ``false`` is sent. While it is active the machine cannot be
started.

Xbox controller
---------------

Plug the controller into a USB port of the server, or into a computer in the lab network that
runs only the ``joy`` node (see :doc:`teleop`). Check that it is seen:

.. code-block:: bash

   ros2 topic echo /joy
   ros2 topic echo /motionlab/teleop/status

Bridge parameters
-----------------

``motionlab_ads_bridge/config/bridge.yaml``:

.. list-table::
   :header-rows: 1
   :widths: 22 28 50

   * - Parameter
     - Value
     - Meaning
   * - ``plc_ip``
     - ``192.168.90.150``
     - IP address of the Main PLC
   * - ``plc_netid``, ``plc_port``
     - ``192.168.0.235.1.1``, ``851``
     - AMS NetId and ADS port of the PLC runtime
   * - ``local_netid``
     - ``192.168.90.102.1.1``
     - Own AMS NetId, must match the route on the PLC
   * - ``symbol_out``, ``symbol_in``
     - ``GVL_Remote.stOut``, ``GVL_Remote.stInRos2``
     - PLC symbols read and written
   * - ``rate_hz``
     - ``100.0``
     - Cycle rate: one read and one write per cycle
   * - ``status_rate_hz``
     - ``10.0``
     - Rate of ``status`` and ``bridge/status``
   * - ``cmd_timeout``
     - ``0.2`` s
     - Command stream older than this: watchdog stops
   * - ``cmd_forget``
     - ``5.0`` s
     - No command for this long: device back to "hold actual"
   * - ``ads_timeout_ms``
     - ``500``
     - Timeout of one ADS request
   * - ``write_enabled``
     - ``true``
     - ``false`` = read only

On an ADS error the bridge closes the connection and tries again every 5 s.
