Motion Lab ROS 2 Bridge
=======================

ROS 2 interface for the UiA Motion Lab. A C++ node on the lab server connects the Main PLC
(Beckhoff TwinCAT 3) to ROS 2 over ADS: it publishes the state of the whole lab as ROS topics
and passes set values from ROS clients to the two Stewart platforms (EM8000, EM1500), the Comau
robot and the winch. A second node turns an Xbox controller into a teleoperation device for
all four machines. The package ``motionlab_description`` shows the lab live in RViz, also as a
web page served by the lab server.

.. figure:: src/fig/architecture.svg
   :width: 100%

   The services of this project on the lab server, between the Main PLC and the clients in the
   Motion Lab network.

.. toctree::
   :maxdepth: 2
   :caption: Contents:

   src/overview
   src/architecture
   src/interface
   src/safety
   src/teleop
   src/visualization
   src/installation
   src/usage

Indices and tables
==================

* :ref:`genindex`
* :ref:`search`
