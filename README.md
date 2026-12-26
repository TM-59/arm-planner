# arm-planner

Robotics in C11: forward and inverse kinematics, Jacobians, trajectories and path planning for robot arms and mobile robots, each checked against theory.

Plain C11 with only `libm`. Every law, formula or theorem the code relies on is stated in the theory handbook (`docs/theory`) with a figure, the function that implements it and the test that checks it numerically.

## Status

Work in progress. The first model and the theory handbook skeleton come in M1.

## Planned models

Robotics: Forward kinematics of a planar arm, Inverse kinematics of a two-link arm, Jacobian and singularities, Numerical IK by damped least squares, Cubic and quintic trajectory planning, Differential-drive robot kinematics, A* path planning on a grid, Rapidly-exploring random trees, Arm dynamics by Lagrange's equations.

## License

MIT, see [LICENSE](LICENSE).
