lbr_demos_py
============
.. warning::
    On hardware, do always execute in ``T1`` mode first.

.. contents:: Table of Contents
   :depth: 2
   :local:
   :backlinks: none

LBR Joint Position Command Controller (Hardware only)
-----------------------------------------------------
This demo uses the :ref:`lbr_fri_ros2::LBRJointPositionCommandController` and overlays a sinusoidal motion on joint ``A4``.

#. Client side configurations:

    #. Configure the ``client_command_mode`` to ``position`` in `lbr_system_config.yaml <https://github.com/lbr-stack/lbr_fri_ros2_stack/blob/rolling/lbr_ros2_control/config/lbr_system_config.yaml>`_:octicon:`link-external`
    #. Set the ``update_rate`` to ``100`` in `hardware.yaml <https://github.com/lbr-stack/lbr_fri_ros2_stack/blob/rolling/lbr_ros2_control/config/controllers/hardware.yaml>`_:octicon:`link-external`

#. Remote side configurations:

    #. .. dropdown:: Launch the ``LBRServer`` application on the ``KUKA smartPAD``

        .. thumbnail:: ../../doc/img/applications_lbr_server.png

    #. Select

        - ``FRI send period``: ``10 ms``
        - ``IP address``: ``your configuration``
        - ``FRI control mode``: ``POSITION_CONTROL``
        - ``FRI client command mode``: ``POSITION``

#. Run the robot driver:

    .. code-block:: bash

        ros2 launch lbr_bringup hardware.launch.py \
            ctrl:=lbr_joint_position_command_controller \
            model:=iiwa7 # [iiwa7, iiwa14, med7, med14]

#. Run the `joint_sine_overlay <https://github.com/lbr-stack/lbr_fri_ros2_stack/blob/rolling/lbr_demos/lbr_demos_py/lbr_demos_py/joint_sine_overlay.py>`_:octicon:`link-external` node:

    .. code-block:: bash

        ros2 run lbr_demos_py joint_sine_overlay --ros-args -r __ns:=/lbr

    This node overlays a sinusoidal motion on joint ``A4``.

Joint Trajectory Controller
---------------------------
This demos uses the ``joint_trajectory_controller`` of ``ros2_controllers`` and moves the robot to a predefined configuration.

.. _joint_trajectory_simulation:

Simulation
~~~~~~~~~~
#. Launch the ``LBRBringup``:

    .. code-block:: bash

        ros2 launch lbr_bringup gazebo.launch.py \
            ctrl:=joint_trajectory_controller \
            model:=iiwa7 # [iiwa7, iiwa14, med7, med14]

#. Run the `joint_trajectory_client <https://github.com/lbr-stack/lbr_fri_ros2_stack/blob/rolling/lbr_demos/lbr_demos_py/lbr_demos_py/joint_trajectory_client.py>`_:octicon:`link-external`:

    .. code-block:: bash

        ros2 run lbr_demos_py joint_trajectory_client --ros-args -r __ns:=/lbr

The robot will twist, then move to the zero configuration.

Hardware
~~~~~~~~
#. Client side configurations:

    #. Configure the ``client_command_mode`` to ``position`` in `lbr_system_config.yaml <https://github.com/lbr-stack/lbr_fri_ros2_stack/blob/rolling/lbr_ros2_control/config/lbr_system_config.yaml>`_:octicon:`link-external`
    #. Set the ``update_rate`` to ``100`` in `hardware.yaml <https://github.com/lbr-stack/lbr_fri_ros2_stack/blob/rolling/lbr_ros2_control/config/controllers/hardware.yaml>`_:octicon:`link-external`

#. Remote side configurations:

    #. .. dropdown:: Launch the ``LBRServer`` application on the ``KUKA smartPAD``

        .. thumbnail:: ../../doc/img/applications_lbr_server.png

    #. Select

        - ``FRI send period``: ``10 ms``
        - ``IP address``: ``your configuration``
        - ``FRI control mode``: ``POSITION_CONTROL`` or ``JOINT_IMPEDANCE_CONTROL``
        - ``FRI client command mode``: ``POSITION``

#. Proceed with steps 1 and 2 from `Simulation <joint_trajectory_simulation_>`_ but with ``ros2 launch lbr_bringup hardware.launch.py``.

Cartesian Trajectory Controller
-------------------------------
This demo uses the ``cartesian_trajectory_controller`` of ``ros2_controllers`` and moves the end-effector along a square in the y-z plane, keeping its orientation. The controller interpolates the poses in Cartesian space and solves the inverse kinematics, so the end-effector travels along straight lines. Refer to the `user documentation <https://control.ros.org/rolling/doc/ros2_controllers/cartesian_trajectory_controller/doc/userdoc.html>`_:octicon:`link-external`.

.. warning::
    The ``cartesian_trajectory_controller`` neither checks joint limits nor rejects unreachable poses.

.. _cartesian_trajectory_simulation:

Simulation
~~~~~~~~~~
#. Launch the ``LBRBringup``:

    .. code-block:: bash

        ros2 launch lbr_bringup gazebo.launch.py \
            ctrl:=cartesian_trajectory_controller \
            model:=iiwa7 # [iiwa7, iiwa14, med7, med14]

#. Run the `cartesian_trajectory_client <https://github.com/lbr-stack/lbr_fri_ros2_stack/blob/rolling/lbr_demos/lbr_demos_py/lbr_demos_py/cartesian_trajectory_client.py>`_:octicon:`link-external`:

    .. code-block:: bash

        ros2 run lbr_demos_py cartesian_trajectory_client --ros-args -r __ns:=/lbr

The end-effector will move along a square of ``10 cm`` side length and return to its start pose.

Hardware
~~~~~~~~
#. Client side configurations:

    #. Configure the ``client_command_mode`` to ``position`` in `lbr_system_config.yaml <https://github.com/lbr-stack/lbr_fri_ros2_stack/blob/rolling/lbr_ros2_control/config/lbr_system_config.yaml>`_:octicon:`link-external`
    #. Set the ``update_rate`` to ``100`` in `hardware.yaml <https://github.com/lbr-stack/lbr_fri_ros2_stack/blob/rolling/lbr_ros2_control/config/controllers/hardware.yaml>`_:octicon:`link-external`

#. Remote side configurations:

    #. .. dropdown:: Launch the ``LBRServer`` application on the ``KUKA smartPAD``

        .. thumbnail:: ../../doc/img/applications_lbr_server.png

    #. Select

        - ``FRI send period``: ``10 ms``
        - ``IP address``: ``your configuration``
        - ``FRI control mode``: ``POSITION_CONTROL`` or ``JOINT_IMPEDANCE_CONTROL``
        - ``FRI client command mode``: ``POSITION``

#. Proceed with steps 1 and 2 from `Simulation <cartesian_trajectory_simulation_>`_ but with ``ros2 launch lbr_bringup hardware.launch.py``.

LBR Torque Command Controller (Hardware only)
---------------------------------------------
This demo uses the :ref:`lbr_fri_ros2::LBRTorqueCommandController` and overlays a sinusoidal torque on joint ``A4``.

#. Client side configurations:

    #. Configure the ``client_command_mode`` to ``torque`` in `lbr_system_config.yaml <https://github.com/lbr-stack/lbr_fri_ros2_stack/blob/rolling/lbr_ros2_control/config/lbr_system_config.yaml>`_:octicon:`link-external`
    #. Set the ``update_rate`` to ``500`` in `hardware.yaml <https://github.com/lbr-stack/lbr_fri_ros2_stack/blob/rolling/lbr_ros2_control/config/controllers/hardware.yaml>`_:octicon:`link-external`

#. Remote side configurations:

    #. .. dropdown:: Launch the ``LBRServer`` application on the ``KUKA smartPAD``

        .. thumbnail:: ../../doc/img/applications_lbr_server.png

    #. Select

        - ``FRI send period``: ``2 ms``
        - ``IP address``: ``your configuration``
        - ``FRI control mode``: ``JOINT_IMPEDANCE_CONTROL``
        - ``FRI client command mode``: ``TORQUE``

#. Run the robot driver:

    .. code-block:: bash

        ros2 launch lbr_bringup hardware.launch.py \
            ctrl:=lbr_torque_command_controller \
            model:=iiwa7 # [iiwa7, iiwa14, med7, med14]

#. Run the `torque_sine_overlay <https://github.com/lbr-stack/lbr_fri_ros2_stack/blob/rolling/lbr_demos/lbr_demos_py/lbr_demos_py/torque_sine_overlay.py>`_:octicon:`link-external` node:

    .. code-block:: bash

        ros2 run lbr_demos_py torque_sine_overlay --ros-args -r __ns:=/lbr

    This node overlays a sinusoidal torque on joint ``A4``.

LBR Wrench Command Controller (Hardware only)
---------------------------------------------
This demo uses the :ref:`lbr_fri_ros2::LBRWrenchCommandController` and overlays a sinusoidal force on the x- and y-axis.

#. Client side configurations:

    #. Configure the ``client_command_mode`` to ``wrench`` in `lbr_system_config.yaml <https://github.com/lbr-stack/lbr_fri_ros2_stack/blob/rolling/lbr_ros2_control/config/lbr_system_config.yaml>`_:octicon:`link-external`
    #. Set the ``update_rate`` to ``500`` in `hardware.yaml <https://github.com/lbr-stack/lbr_fri_ros2_stack/blob/rolling/lbr_ros2_control/config/controllers/hardware.yaml>`_:octicon:`link-external`

#. Remote side configurations:

    #. .. dropdown:: Launch the ``LBRServer`` application on the ``KUKA smartPAD``

        .. thumbnail:: ../../doc/img/applications_lbr_server.png

    #. Select

        - ``FRI send period``: ``2 ms``
        - ``IP address``: ``your configuration``
        - ``FRI control mode``: ``CARTESIAN_IMPEDANCE_CONTROL``
        - ``FRI client command mode``: ``WRENCH``

#. Run the robot driver:

    .. code-block:: bash

        ros2 launch lbr_bringup hardware.launch.py \
            ctrl:=lbr_wrench_command_controller \
            model:=iiwa7 # [iiwa7, iiwa14, med7, med14]

#. Run the `wrench_sine_overlay <https://github.com/lbr-stack/lbr_fri_ros2_stack/blob/rolling/lbr_demos/lbr_demos_py/lbr_demos_py/wrench_sine_overlay.py>`_:octicon:`link-external` node:

    .. code-block:: bash

        ros2 run lbr_demos_py wrench_sine_overlay --ros-args -r __ns:=/lbr

    This node overlays a sinusoidal force on the x- and y-axis.