# arm-planner

Robotics in C11: forward and inverse kinematics, Jacobians, trajectories and path planning for robot arms and mobile robots, each checked against theory.

Plain C11 with only `libm`. Every law, formula or theorem the code relies on is stated in the theory handbook ([docs/theory](docs/theory/README.md)) with a figure, the function that implements it and the test that checks it numerically.

## Models

### Forward kinematics of a planar arm

Each link is described by its standard Denavit–Hartenberg parameters $(a_i, \alpha_i, d_i, \theta_i)$ and contributes the homogeneous transform $A_i = R_z(\theta_i) T_z(d_i) T_x(a_i) R_x(\alpha_i)$; the pose of the hand is $A_1 A_2 \cdots A_n$. For a planar arm ($\alpha_i = d_i = 0$) the hand is at $x = \sum a_i \cos(\theta_1 + \cdots + \theta_i)$, $y = \sum a_i \sin(\theta_1 + \cdots + \theta_i)$, and a two-link arm reaches exactly the annulus $\lvert a_1 - a_2 \rvert \le r \le a_1 + a_2$ ([src/kinematics.c](src/kinematics.c), theory in [docs/theory/01-forward-kinematics.md](docs/theory/01-forward-kinematics.md)).

![A three-link planar arm in four poses, with the closed-form hand positions](docs/theory/figures/arm.svg)

![Hand positions of a two-link arm and the circles that bound them](docs/theory/figures/workspace.svg)

What `make test` compares with theory (measured on the current code; random links and configurations from fixed seeds):

| Check | Measured | Theory | Tolerance |
|---|---|---|---|
| 200 random links: `dh_transform`, built as a product of four elementary transforms | equal to the closed-form matrix (largest difference 0); $R^\top R = I$ and $\det R = 1$ to $3.3 \times 10^{-16}$; last row exactly $(0, 0, 0, 1)$ | the Denavit–Hartenberg matrix, a rigid motion | $1 \times 10^{-12}$; $1 \times 10^{-14}$; exact |
| 3000 planar configurations with 1 to 6 links: hand and every frame origin | within $2.2 \times 10^{-15}$ m; direction within $2.0 \times 10^{-15}$ rad | sums of $a_i \cos$ and $a_i \sin$ of the partial angle sums | $1 \times 10^{-12}$ |
| 10000 configurations of a two-link arm $a = (1, 0.6)$ m | reach within $4.4 \times 10^{-16}$ m of the law of cosines, never outside $[0.4, 1.6]$ m | $r^2 = a_1^2 + a_2^2 + 2a_1a_2\cos\theta_2$ | $1 \times 10^{-12}$ |
| 10000 configurations of a three-link arm $a = (1, 0.3, 0.2)$ m | never outside $[0.5, 1.5]$ m | $\max(0, 2\max a_i - \sum a_i) \le r \le \sum a_i$ | $1 \times 10^{-12}$ |

### Inverse kinematics of a two-link arm

The links and the line from the base to the target form a triangle, so $\cos\theta_2 = (r^2 - a_1^2 - a_2^2) / (2a_1a_2)$, with the elbow on either side of the line. `two_link_ik` returns both solutions and their number: two inside the annulus, one on its edge, none outside ([src/ik.c](src/ik.c), theory in [docs/theory/02-inverse-kinematics.md](docs/theory/02-inverse-kinematics.md)).

![A two-link arm at three targets, each reached with the elbow on either side](docs/theory/figures/ik-poses.svg)

| Check | Measured | Theory | Tolerance |
|---|---|---|---|
| 10000 random arms and targets: hand of both solutions | within $2.3 \times 10^{-14}$ m | the target | $1 \times 10^{-12}$ m |
| 9988 configurations recovered from their hand position | within $1.6 \times 10^{-14}$ rad | the configuration | $1 \times 10^{-12}$ rad |
| 10000 pairs of solutions | within $1.1 \times 10^{-15}$ m | mirror images in the line to the target | $1 \times 10^{-12}$ m |
| Number of solutions: 8 exact targets, 2000 just inside, others just outside, 1000 on the edge | all as predicted | 2, 0, 1 | exact |

### Jacobian and singular configurations

Column $i$ of the Jacobian is the vector from joint $i$ to the hand turned by $90°$. The manipulability $w = \sqrt{\det(J J^\top)}$ vanishes exactly when all links lie on one line; for two links $w = a_1 a_2 \lvert\sin\theta_2\rvert$, zero with the arm stretched or folded ([src/jacobian.c](src/jacobian.c), theory in [docs/theory/03-jacobian.md](docs/theory/03-jacobian.md)).

![Manipulability ellipses of a two-link arm with four elbow angles](docs/theory/figures/ellipses.svg)

| Check | Measured | Theory | Tolerance |
|---|---|---|---|
| 3000 random arms with 1 to 6 links: $J$ | within $8.8 \times 10^{-13}$ m/rad | finite differences of the forward kinematics | $1 \times 10^{-10}$ |
| 10000 two-link arms: $w$ | within $3.3 \times 10^{-16}$ m² | $a_1 a_2 \lvert\sin\theta_2\rvert$ | $1 \times 10^{-12}$ |
| 100 two-link arms: zeros of $\det J$ in one turn of $\theta_2$ | two each, within $4.5 \times 10^{-16}$ rad | $0$ and $\pi$ | $1 \times 10^{-12}$ rad |
| 3150 arms folded onto a line | $w \le 3.4 \times 10^{-15}$ m² | 0 | $1 \times 10^{-12}$ |

### Numerical inverse kinematics by damped least squares

Longer arms are moved towards the target in steps $\Delta q = J^\top (J J^\top + \lambda^2 I)^{-1} e$, which stay below $\lVert e \rVert / (2\lambda)$ where the undamped step blows up. The distance to the target has no local minimum above zero inside the workspace, so `dls_ik` either reaches the target or reports it as out of reach with the arm at the closest pose ([src/dls.c](src/dls.c), theory in [docs/theory/04-numerical-ik.md](docs/theory/04-numerical-ik.md)).

![Length of the step against the elbow angle with and without damping](docs/theory/figures/dls-step.svg)

![Distance of the hand from the target against the number of steps](docs/theory/figures/dls-convergence.svg)

| Check | Measured | Theory | Tolerance |
|---|---|---|---|
| 10000 steps, half of them at or near singular arms | normal equations to $1.5 \times 10^{-11}$, never above the bound | $\lVert \Delta q \rVert \le \lVert e \rVert / (2\lambda)$ | $1 \times 10^{-9}$ |
| 3000 targets in the workspace of arms with 2 to 6 links, 500 of them on its edge | all reached, in at most 231 steps | reachable | $1 \times 10^{-9}$ m |
| 2000 targets outside the workspace | all reported, in at most 8400 steps, $1.1 \times 10^{-13}$ m from the closest distance | $r - \sum a_i$ or $2\max a_i - \sum a_i - r$ | $1 \times 10^{-9}$ m |

### Cubic and quintic trajectories

A cubic polynomial of time meets a prescribed position and velocity at both ends of a motion, a quintic the acceleration too. From rest to rest the cubic starts with a jump to $6\Delta/T^2$; the quintic starts at zero and peaks at $10\Delta/(\sqrt3\,T^2)$ ([src/trajectory.c](src/trajectory.c), theory in [docs/theory/05-trajectories.md](docs/theory/05-trajectories.md)).

![Acceleration of the cubic and the quintic from rest to rest](docs/theory/figures/quintic.svg)

| Check | Measured | Theory | Tolerance |
|---|---|---|---|
| 10000 random cubics: position and velocity at both ends | within $1.0 \times 10^{-14}$ | the prescribed values | $1 \times 10^{-12}$ |
| 10000 random quintics: position, velocity and acceleration at both ends | within $2.9 \times 10^{-13}$ | the prescribed values | $1 \times 10^{-12}$ |
| 200 motions from rest to rest: peak speed and acceleration | within $1.1 \times 10^{-8}$ relative | $\tfrac32$, $6$; $\tfrac{15}{8}$, $\tfrac{10}{\sqrt3}$ (in units of $\Delta/T$, $\Delta/T^2$) | $1 \times 10^{-6}$ |

### Differential-drive robot

Two wheels on one axle give the forward speed $v = \rho(\omega_R + \omega_L)/2$ and the turning rate $\omega = \rho(\omega_R - \omega_L)/b$; at constant speeds the robot drives an arc of radius $v/\omega$. `drive_simulate` integrates the motion for any wheel speeds, `drive_odometry` estimates the pose from the wheel rotations ([src/drive.c](src/drive.c), theory in [docs/theory/06-differential-drive.md](docs/theory/06-differential-drive.md)).

![Paths of a robot for four pairs of wheel speeds](docs/theory/figures/drive-arcs.svg)

| Check | Measured | Theory | Tolerance |
|---|---|---|---|
| 500 random robots over 5 s: integrated pose | within $3.9 \times 10^{-12}$ | the circular arc | $1 \times 10^{-10}$ m and rad |
| 1000 random robots: one odometry update | within $1.6 \times 10^{-14}$ | the circular arc | $1 \times 10^{-11}$ m and rad |
| Changing wheel speeds, 200 to 3200 readings: order of the error | 1.9999 to 2.0000 | 2 | 0.05 |

## Running

```sh
make               # build the tests and the figure generator
make test          # the models against theory (under a second)
make check         # build, tests and the theory handbook check
make theory-figs   # regenerate docs/theory/figures and values.md
make theory-check  # docs/theory against the code
```

Needs a C11 compiler and `make`; the handbook check needs Python 3 (standard library only).

## Planned models

Robotics: A* path planning on a grid, Rapidly-exploring random trees, Arm dynamics by Lagrange's equations.

## License

MIT, see [LICENSE](LICENSE).
