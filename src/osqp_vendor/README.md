# Workspace OSQP dependency

This directory makes the official ROS Humble OSQP binary available through
colcon without requiring sudo or a Conan server. OSQP reports version 0.6.2,
which supplies the 0.6 API used by this controller. The upstream MPC README
suggests 0.6.3; its GitHub download was unavailable during installation.

Source: http://packages.ros.org/ros2/ubuntu

Debian package: `ros-humble-osqp-vendor_0.2.0-1jammy.20260304.202429_amd64.deb`

SHA256: `2235f52eede6bb8dceaf86104a7056d76db63f26480f4fb294567a8a0cb25063`

`vendor/include` and `vendor/lib` are unmodified files extracted from that
package. The original Debian archive and copyright notice are retained here.
These binaries target Ubuntu 22.04 amd64.
