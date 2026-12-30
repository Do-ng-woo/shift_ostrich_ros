# Joint setup

Reference: local downloaded shift_ostrich_ros-main/urdf/shift_ostrich.urdf.
Online file contents were unavailable; current remote equality is unverified.
All 10 joint origins and axes match the reference.
Yaw: both +Z. Roll: right -X, left +X. Pitch: both +Y.
Added reference passive damping 0.05, friction 0; these are not measured actuator properties.
Original Xacro is backed up as .xacro.original.
Standalone urdf/Shift_ostrich_walking_lower_body.urdf uses relative ../meshes paths and excludes ROS1 includes.
Masses, inertias, geometry and zero pose are preserved.

## Training angular limits (degrees)

Both sides: hip_yaw [-30, 30], hip_roll [-15, 15], hip_pitch [-45, 30], knee_pitch [-10, 85], ankle_pitch [-45, 30].
User approved rounding of the prior policy target envelope to the nearest 5 degrees.
These are training model bounds, not measured mechanical stops. In particular, negative knee angles require clearance verification.
Both Xacro and standalone URDF now use revolute joints and radian lower/upper limits.
READY: yaw=0, roll=0, hip=-20, knee=40, ankle=-20 degrees; all within limits.
URDF required effort/velocity fields use provisional prior MJLab defaults: effort=1.2 Nm and no-load speed=57 rpm (5.969026 rad/s).
No-load speed is not loaded joint speed; actuator settings must be matched to the new robot before hardware deployment.
URDF axes do not establish hardware tick direction or encoder zero.
MuJoCo loading and physical motion have not been verified.
