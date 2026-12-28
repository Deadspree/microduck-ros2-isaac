# XGO Duck robot description

The URDF is derived from Luwu Dynamics' XGO walking MJCF at revision
`a4c78aacd5eaa724cf246fe12d24bfe1e837fa50` of
https://github.com/LuwuDynamics/xgoduck_rl, whose root license is Apache-2.0.
The upstream project acknowledges Pollen Robotics' MicroDuck. The installed
`LICENSE` is copied without modification from that verified source snapshot.

The converter is original integration code under Apache-2.0. It replaces each
pair of coincident motor/backlash hinges with one effective output joint for
visualization. Body transforms, mesh placements and scales come from the MJCF.
It omits dynamics, actuators and the unmodeled independent beak. An original
virtual LiDAR mount and simple cylinder visual are added for ROS learning; they
do not describe an installed manufacturer sensor. Required
URDF effort/velocity limits are zero placeholders, not physical control limits.

STL meshes are not bundled in the tracked package source. Building verifies and
installs the 15 original files from the locally fetched, locked upstream snapshot.
Their original terms apply. No runtime ONNX policy weights are part of this package.
