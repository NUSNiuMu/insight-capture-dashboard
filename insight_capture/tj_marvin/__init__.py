"""TJ MARVIN kinematics and collision model, copied from TJ_teleoperation_pico.

Copied 2026-12-09 from TJ_teleoperation_pico main 6ff161f, for the offline
reachability check (:mod:`insight_capture.aruco_capture.reachability`):

* ``kinematics.py``, ``joint_limits.py``, ``_native.py``, ``sdk_loader.py``,
  ``urdf.py``: src/tj_marvin (imports made relative; nothing else changed).
* ``sdk/``: the vendor kinematics SDK (``fx_kine.py`` + ``libKine.so``, Linux
  x86_64), from src/tj_marvin/sdk. The control SDK is not copied: nothing here
  talks to a robot.
* ``arm_collision.py``, ``collision.py``: src/tj_pico_teleop (imports made
  relative).
* ``assets/collision_model.json`` and the two arm URDFs (link frames only; the
  STL meshes are not needed and not copied).
* ``configs/``: robot.json, teleop.json and ccs_m6_40.MvKDCfg, the robot body
  parameters (base spacing, torso, fingertip, start poses, joint limits, table
  height and clearances, collision margins).

``config.py`` is new: the few config types those files need.

When TJ_teleoperation_pico changes these, copy them again as a set.
"""
