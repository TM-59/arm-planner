# Theory handbook

Why the models are correct, from the repository alone: every law and formula the code relies on, each stated in Markdown **with a figure**, its assumptions, a derivation outline or a reference, the place in the code that implements it, and the test that checks it numerically within a stated tolerance.

- Conventions: SI units, angles in radians; standard Denavit–Hartenberg parameters $(a_i, \alpha_i, d_i, \theta_i)$ with revolute joints, $\theta_i$ = offset + joint variable $q_i$; a transform is a $4 \times 4$ homogeneous matrix acting on column vectors; the planar arm moves in the $x$–$y$ plane of the base frame.
- The reference poses are the closed forms, written out in the tests independently of `src/kinematics.c`; the test configurations are random from fixed seeds.
- Figures and the numbers quoted in the text are produced by the code itself: `make theory-figs` rewrites [figures/](figures/) and [figures/values.md](figures/values.md).
- `make theory-check` fails when a statement has no figure, a link or figure is broken, a legend covers data, a referenced function or test no longer exists, or a public function is missing from the tables below.

## Pages

1. [Forward kinematics of a planar arm](01-forward-kinematics.md) — the Denavit–Hartenberg transform, the pose of a planar arm, the reach of a two-link arm
2. [Inverse kinematics of a two-link arm](02-inverse-kinematics.md) — the two closed-form solutions, and how many there are
3. [The Jacobian and singular configurations](03-jacobian.md) — the velocity of the hand, manipulability, and the joint angles where it vanishes
4. [Numerical inverse kinematics by damped least squares](04-numerical-ik.md) — a joint step that stays bounded near singular configurations, and when the iteration can stop short of the target
5. [Cubic and quintic trajectories](05-trajectories.md) — joint motions that start and end with prescribed position, velocity and acceleration
6. [The differential-drive robot](06-differential-drive.md) — the arc driven at constant wheel speeds, and the pose told by the wheel rotations

## How the pieces depend on each other

```mermaid
flowchart TD
    S01["S01 DH transform A = Rz Tz Tx Rx: closed form, a rigid motion"] --> S02["S02 planar arm: x, y = sums of a_i cos, sin of the partial angle sums"]
    S02 --> S03["S03 two-link reach: law of cosines, annulus |a1 - a2| <= r <= a1 + a2"]
    S03 --> S04["S04 closed-form inverse kinematics: elbow on either side"]
    S04 --> S05["S05 two solutions inside the annulus, one on its edge, none outside"]
    S02 --> S06["S06 Jacobian: column i is the vector from joint i to the hand, turned by 90 degrees"]
    S06 --> S07["S07 singular exactly when all links lie on one line"]
    S03 --> S07
    S06 --> S08["S08 damped least squares: a step no longer than |e| / (2 lambda)"]
    S07 --> S09["S09 at rest away from the target only when it is out of reach"]
    S08 --> S09
    S03 --> S09
    S10["S10 cubic: position and velocity at both ends"] --> S11["S11 quintic: acceleration too"]
    S12["S12 differential drive: constant wheel speeds drive a circular arc"] --> S13["S13 odometry: exact on arcs, second order otherwise"]
```

## Coverage: statement → page → figure → code → test

| ID | Statement | Page | Figure | Code | Test |
|---|---|---|---|---|---|
| S01 | $A_i = R_z(\theta_i) T_z(d_i) T_x(a_i) R_x(\alpha_i)$ equals the closed-form Denavit–Hartenberg matrix, its rotation block satisfies $R^\top R = I$ and $\det R = 1$, and the pose is $T = A_1 \cdots A_n$ | [1](01-forward-kinematics.md) | `figures/frames.svg` | `src/kinematics.c#dh_transform`, `src/kinematics.c#transform_mul`, `src/kinematics.c#forward_kinematics` | `tests/test_kinematics.c#test_dh_transform` |
| S02 | With $\alpha_i = d_i = 0$ the hand is at $x = \sum a_i \cos(\theta_1 + \cdots + \theta_i)$, $y = \sum a_i \sin(\theta_1 + \cdots + \theta_i)$ and points along $\varphi = \sum \theta_i$; frame $k$ sits at the partial sum | [1](01-forward-kinematics.md) | `figures/arm.svg` | `src/kinematics.c#forward_kinematics`, `src/kinematics.c#planar_arm_pose` | `tests/test_kinematics.c#test_planar_forward_kinematics` |
| S03 | A two-link arm reaches $r = \sqrt{a_1^2 + a_2^2 + 2a_1a_2\cos\theta_2}$, so its workspace is the annulus $\lvert a_1 - a_2 \rvert \le r \le a_1 + a_2$; $n$ links reach between $\max(0, 2\max a_i - \sum a_i)$ and $\sum a_i$ | [1](01-forward-kinematics.md) | `figures/workspace.svg` | `src/kinematics.c#planar_arm_pose` | `tests/test_kinematics.c#test_two_link_workspace` |
| S04 | $\cos\theta_2 = (r^2 - a_1^2 - a_2^2) / (2a_1a_2)$ with either sign of $\theta_2$, and $\theta_1 = \operatorname{atan2}(y, x) - \operatorname{atan2}(a_2\sin\theta_2, a_1 + a_2\cos\theta_2)$, put the hand of a two-link arm at $(x, y)$ | [2](02-inverse-kinematics.md) | `figures/ik-poses.svg` | `src/ik.c#two_link_ik` | `tests/test_ik.c#test_ik_returns_target`, `tests/test_ik.c#test_ik_recovers_angles` |
| S05 | There are two solutions for $\lvert a_1 - a_2 \rvert < r < a_1 + a_2$, mirror images in the line from the base to the target, one on either edge and none outside | [2](02-inverse-kinematics.md) | `figures/ik-branches.svg` | `src/ik.c#two_link_ik` | `tests/test_ik.c#test_ik_solution_count`, `tests/test_ik.c#test_ik_solutions_mirror` |
| S06 | $J_i = \partial p / \partial q_i$ is the vector from joint $i$ to the hand turned by $90°$, and $w = \sqrt{\det(J J^\top)}$ is $a_1 a_2 \lvert\sin\theta_2\rvert$ for two links | [3](03-jacobian.md) | `figures/ellipses.svg` | `src/jacobian.c#planar_jacobian`, `src/jacobian.c#manipulability` | `tests/test_jacobian.c#test_jacobian_is_derivative`, `tests/test_jacobian.c#test_jacobian_two_link` |
| S07 | $w$ is at least a quarter of $\bigl(\sum_{i<j} a_i^2 a_j^2 \sin^2(\varphi_i - \varphi_j)\bigr)^{1/2}$ and vanishes exactly when all links are parallel; for two links at $\theta_2 = 0$ and $\pi$ | [3](03-jacobian.md) | `figures/manipulability.svg` | `src/jacobian.c#planar_jacobian`, `src/jacobian.c#manipulability` | `tests/test_jacobian.c#test_singular_angles_two_link`, `tests/test_jacobian.c#test_singular_iff_parallel` |
| S08 | $\Delta q = J^\top (J J^\top + \lambda^2 I)^{-1} e$ minimises $\lVert J\Delta q - e \rVert^2 + \lambda^2 \lVert \Delta q \rVert^2$ and is no longer than $\lVert e \rVert / (2\lambda)$ at any configuration | [4](04-numerical-ik.md) | `figures/dls-step.svg` | `src/dls.c#dls_step` | `tests/test_dls.c#test_dls_step`, `tests/test_dls.c#test_dls_step_bound_is_sharp` |
| S09 | The distance from hand to target has a local minimum above zero only for a target outside the workspace, so an iteration that leaves saddles reaches every reachable target and stops at the distance to the workspace from any other | [4](04-numerical-ik.md) | `figures/dls-convergence.svg` | `src/dls.c#dls_ik` | `tests/test_dls.c#test_dls_ik_reaches`, `tests/test_dls.c#test_dls_ik_reports_unreachable` |
| S10 | $p = p_0 + v_0 T s + (3\Delta - (2v_0 + v_1)T)\,s^2 + ((v_0 + v_1)T - 2\Delta)\,s^3$ with $s = t/T$ is the cubic that meets position and velocity at both ends | [5](05-trajectories.md) | `figures/cubic.svg` | `src/trajectory.c#cubic_trajectory`, `src/trajectory.c#trajectory_at` | `tests/test_trajectory.c#test_cubic_boundary`, `tests/test_trajectory.c#test_rest_to_rest` |
| S11 | One quintic meets position, velocity and acceleration at both ends; from rest to rest it is $p_0 + \Delta(10s^3 - 15s^4 + 6s^5)$ | [5](05-trajectories.md) | `figures/quintic.svg` | `src/trajectory.c#quintic_trajectory`, `src/trajectory.c#trajectory_at` | `tests/test_trajectory.c#test_quintic_boundary`, `tests/test_trajectory.c#test_rest_to_rest` |
| S12 | Wheel speeds $\omega_L$, $\omega_R$ give $v = \rho(\omega_R + \omega_L)/2$ and $\omega = \rho(\omega_R - \omega_L)/b$; at constant speeds the robot drives an arc of radius $v / \omega$ | [6](06-differential-drive.md) | `figures/drive-arcs.svg` | `src/drive.c#drive_twist`, `src/drive.c#drive_wheels`, `src/drive.c#drive_simulate` | `tests/test_drive.c#test_drive_arc`, `tests/test_drive.c#test_drive_twist` |
| S13 | Moving the pose along the chord $\Delta s \sin(\Delta\varphi/2)/(\Delta\varphi/2)$ in the direction $\varphi + \Delta\varphi/2$ is exact at constant wheel speeds; at changing speeds the error falls with the square of the interval | [6](06-differential-drive.md) | `figures/odometry.svg` | `src/drive.c#drive_odometry` | `tests/test_drive.c#test_odometry_exact_on_arcs`, `tests/test_drive.c#test_odometry_order` |

## Checks and tolerances

The poses are sums and products of a few numbers of size about 1, so the closed forms and the products of matrices can differ only by rounding, a few units of $1 \times 10^{-16}$; the tolerance $1 \times 10^{-12}$ (in metres and radians) leaves room for that and nothing else. A largest error that is not a number counts as a failure, and every check needs all its configurations compared.

| Test | What is compared | Tolerance |
|---|---|---|
| `test_dh_transform` | 200 random links: every entry of `dh_transform` against the closed form; $\lVert R^\top R - I \rVert_{\max}$; $\lvert \det R - 1 \rvert$; the last row against $(0, 0, 0, 1)$; 200 links compared | $1 \times 10^{-12}$; $1 \times 10^{-14}$; $1 \times 10^{-14}$; exact |
| `test_planar_forward_kinematics` | $n = 1, \dots, 6$ links, 500 random configurations each: the hand and every frame origin of `forward_kinematics`, and $x$, $y$ of `planar_arm_pose`, against the sums; $\varphi$ against $\sum \theta_i$ on the circle; 3000 configurations compared | $1 \times 10^{-12}$ m; $1 \times 10^{-12}$ rad |
| `test_two_link_workspace` | $a = (1, 0.6)$ m, 10000 random configurations: $r$ against the law of cosines and against $[0.4, 1.6]$ m; the stretched and folded arm against 1.6 and 0.4 m; $a = (1, 0.3, 0.2)$ m, 10000 configurations: $r$ against $[0.5, 1.5]$ m; 20000 configurations compared | $1 \times 10^{-12}$ m |
| `test_ik_returns_target` | 10000 random two-link arms and targets over the whole annulus: the hand of `planar_arm_pose` at both solutions against the target; both signs of $\theta_2$ present; all compared | $1 \times 10^{-12}$ m; exact |
| `test_ik_recovers_angles` | 10000 random configurations with $0.1 \le \lvert\theta_2\rvert \le \pi - 0.1$ and the hand at least 0.05 m from the base: the solution with the sign of $\theta_2$ against the configuration; more than 9000 compared | $1 \times 10^{-12}$ rad |
| `test_ik_solutions_mirror` | 10000 random targets: the elbow of one solution against the mirror image of the other, and the two elbow angles against each other's negative | $1 \times 10^{-12}$ m and rad |
| `test_ik_solution_count` | eight exact targets, 2000 targets just inside, 1000 on the outer edge, others just outside, five bad inputs: number of solutions; hand and elbow angle on the edge | exact; $1 \times 10^{-12}$ m; $1 \times 10^{-6}$ rad |
| `test_jacobian_is_derivative` | 3000 random arms with 1 to 6 links: every column against the five-point central difference of `planar_arm_pose`, step $10^{-3}$ rad | $1 \times 10^{-10}$ m/rad |
| `test_jacobian_two_link` | 10000 random two-link arms: $J$ and $w$ against the closed forms; 0 and 17 links refused | $1 \times 10^{-12}$ m; $1 \times 10^{-12}$ m²; exact |
| `test_singular_angles_two_link` | 100 random two-link arms: number of zeros of $\det J$ in one turn of $\theta_2$; the zeros against $0$ and $\pi$ | exact; $1 \times 10^{-12}$ rad |
| `test_singular_iff_parallel` | 3150 arms with all links on one line: $w$ against 0; 10000 random bent arms: how far $w$ falls below the bound of S07 | $1 \times 10^{-12}$ m² |
| `test_dls_step` | 10000 random arms with 2 to 6 links, half of them singular or nearly so: residual of the normal equations over $\lVert e \rVert \sum a_i$; excess of the step over $\lVert e \rVert / (2\lambda)$ | $1 \times 10^{-9}$ relative |
| `test_dls_step_bound_is_sharp` | 1000 two-link arms: the step along the weakest direction with $\lambda = \sigma_{\min}$ against $\lVert e \rVert / (2\lambda)$, with $\lambda = 0$ against $\lVert e \rVert / \sigma_{\min}$; a singular arm without damping, negative and not-a-number damping and no links refused | $1 \times 10^{-9}$ relative; exact |
| `test_dls_ik_reaches` | arms with 2 to 6 links: 2000 targets over the workspace, 500 on its outer edge, 500 from an arm on the line of the target: all reached; hand of `planar_arm_pose` against the target | exact; $1 \times 10^{-9}$ m |
| `test_dls_ik_reports_unreachable` | 1000 targets beyond the reach, 1000 in the hole: all reported; final distance against the distance to the workspace | exact; $1 \times 10^{-9}$ m |
| `test_dls_ik_refuses` | six bad inputs return $-1$ and an exhausted step limit $-2$ | exact |
| `test_cubic_boundary` | 10000 random motions: position and velocity at both ends; integrals of velocity and acceleration against the changes of position and velocity | $1 \times 10^{-12}$ rad and rad/s |
| `test_quintic_boundary` | 10000 random motions: position, velocity and acceleration at both ends; the same integrals | $1 \times 10^{-12}$ rad, rad/s and rad/s² |
| `test_rest_to_rest` | 100 motions of each kind from rest to rest: 101 positions against the closed forms; peak speed and acceleration of a scan of 10001 times against theirs | $1 \times 10^{-12}$ rad; $1 \times 10^{-6}$ relative |
| `test_trajectory_refuses` | bad durations and boundary values and times outside the motion return $-1$ | exact |
| `test_drive_arc` | 500 random robots over 5 s in 5000 steps: the integrated pose against the arc, a straight line and a turn on the spot | $1 \times 10^{-10}$ m and rad |
| `test_drive_twist` | 1000 pairs of wheel speeds: each wheel's ground speed from $v \mp \omega b/2$, and the inverse | $1 \times 10^{-12}$ m/s and rad/s |
| `test_odometry_exact_on_arcs` | 1000 random robots: one update and ten updates against the arc; a turn of $10^{-13}$ rad against the straight line | $1 \times 10^{-11}$; $2 \times 10^{-12}$ m and rad |
| `test_odometry_order` | changing wheel speeds over 10 s: order of the position error at each doubling from 200 to 3200 readings against 2; the reference with 40000 steps against 20000 | 0.05; $1 \times 10^{-10}$ m |
| `test_drive_refuses` | five bad inputs return $-1$ | exact |
| `test_worse_keeps_nan` | the helper `worse` that folds the largest error: `worse(NaN, 1)` and `worse(1, NaN)` are NaN, so an error seeded with NaN for a refused call stays NaN; `worse(1, 2)` and `worse(2, 1)` are 2 | exact |

## Public functions that state no law

These are plumbing; they appear here so that the check can tell "not a law" from "forgotten".

| Function | What it is |
|---|---|
| `src/svg.c#svg_plot` | writes the line and point charts of this handbook (`make theory-figs`) |
