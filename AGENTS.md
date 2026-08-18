# Project guidance

This repository is a short learning experiment in geometric vision.

- Before beginning work, read STATUS.md for the current project state.
- Work only on the current milestone unless the user explicitly expands scope.
- Keep the implementation small and direct; avoid frameworks and abstractions.
- Before adding a geometric transformation, document source and destination
  frames, handedness, axis directions, units, pose direction, and quaternion
  ordering.
- Preserve simulator-native ground truth. Add converted poses only as separate,
  clearly named data.
- Do not add ROS, PX4, flight control, SLAM, VIO, neural networks, Docker, CI,
  or real-time processing for Milestone 1.
- Do not start COLMAP integration or terrain-hazard analysis until collection
  output has been visually and numerically verified.


