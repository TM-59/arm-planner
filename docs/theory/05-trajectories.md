# 5. Cubic and quintic trajectories

Inverse kinematics says where the joints have to go; a trajectory says when. A motor cannot jump to a new angle or a new speed, so the joint follows a polynomial of time that starts and ends with prescribed values. Two values at each end fix a cubic, three fix a quintic. The measured numbers quoted here are printed by `make test` or taken from [figures/values.md](figures/values.md), which `make theory-figs` regenerates.

## S10 — A cubic meets position and velocity at both ends

**Statement.** With $s = t / T \in [0, 1]$ and $\Delta = p_1 - p_0$, the only cubic with $p(0) = p_0$, $\dot p(0) = v_0$, $p(T) = p_1$, $\dot p(T) = v_1$ is

$$p = p_0 + v_0 T s + \bigl(3\Delta - (2v_0 + v_1) T\bigr) s^2 + \bigl((v_0 + v_1) T - 2\Delta\bigr) s^3.$$

From rest to rest it is $p_0 + \Delta\,(3s^2 - 2s^3)$, with the largest velocity $\tfrac{3}{2} \Delta / T$ halfway and the largest acceleration $6 \Delta / T^2$ at both ends.

![Three cubic trajectories between the same positions](figures/cubic.svg)

*Figure: cubic trajectories from 0 to 1 rad in 2 s with three pairs of end velocities (lines); the dots are the prescribed positions, and the short grey lines through them the prescribed velocities.*

**Assumptions and where they break.** One joint without limits: the polynomial can overshoot the interval between $p_0$ and $p_1$ when the end velocities are large, and nothing holds the velocity or the acceleration below what the motor allows; $T$ has to be chosen for that. The acceleration is not prescribed, so it jumps at both ends.

**Derivation outline.** Four conditions on four coefficients; the values at $t = 0$ give the first two, and the two at $t = T$ a $2 \times 2$ system with determinant 1. For the motion from rest to rest $\ddot p$ is linear, so its extremes are at the ends and the velocity peaks where it vanishes, at $s = \tfrac12$. Lynch and Park, *Modern Robotics* (2017 preprint), section 9.2.2, give the same polynomial and peaks for rest to rest.

**Code.** `cubic_trajectory` in `src/trajectory.c` computes the coefficients in $s$, and `trajectory_at` evaluates position, velocity and acceleration.

**Check.** `test_cubic_boundary`: for 10000 random pairs of ends ($p$ up to $\pi$ rad, $v$ up to 2 rad/s, $T$ from 1 to 5 s) the four conditions hold within $1 \times 10^{-12}$, and the integrals of velocity and acceleration over the motion, by a quadrature that is exact for these degrees, give the changes of position and velocity within $1 \times 10^{-12}$. `test_rest_to_rest`: 100 motions follow the closed form within $1 \times 10^{-12}$ rad and have its peaks within $1 \times 10^{-6}$ relative on a scan of 10001 times. Measured: ends within $1.0 \times 10^{-14}$, integrals within $1.3 \times 10^{-14}$, closed form within $8.0 \times 10^{-15}$ rad, peaks within $1.1 \times 10^{-8}$.

## S11 — A quintic also meets the acceleration

**Statement.** With $A_0 = a_0 T^2$, $A_1 = a_1 T^2$, $V_0 = v_0 T$ and $V_1 = v_1 T$ the only quintic that also has $\ddot p(0) = a_0$ and $\ddot p(T) = a_1$ is $p = \sum c_k s^k$ with $c_0 = p_0$, $c_1 = V_0$, $c_2 = A_0 / 2$ and

$$\begin{aligned} c_3 &= 10\Delta - 6V_0 - 4V_1 - \tfrac32 A_0 + \tfrac12 A_1, \\ c_4 &= -15\Delta + 8V_0 + 7V_1 + \tfrac32 A_0 - A_1, \\ c_5 &= 6\Delta - 3V_0 - 3V_1 - \tfrac12 A_0 + \tfrac12 A_1. \end{aligned}$$

From rest to rest it is $p_0 + \Delta\,(10s^3 - 15s^4 + 6s^5)$, with the largest velocity $\tfrac{15}{8} \Delta / T$ halfway and the largest acceleration $\tfrac{10}{\sqrt3} \Delta / T^2$ at $s = \tfrac12 \pm \tfrac{1}{2\sqrt3}$.

![Acceleration of the cubic and the quintic from rest to rest](figures/quintic.svg)

*Figure: acceleration from rest to rest over 1 rad in 1 s. The cubic starts and ends with a jump to 6 rad/s²; the quintic starts and ends at zero and peaks at 5.77 rad/s².*

**Assumptions and where they break.** Those of S10. The jerk, the derivative of the acceleration, is bounded but still jumps at the ends. The smoother start costs a peak velocity a quarter higher than that of the cubic.

**Derivation outline.** The values at $t = 0$ give $c_0$, $c_1$, $c_2$. The other three solve $c_3 + c_4 + c_5 = \Delta - V_0 - A_0 / 2$, $3c_3 + 4c_4 + 5c_5 = V_1 - V_0 - A_0$ and $6c_3 + 12c_4 + 20c_5 = A_1 - A_0$, a system with determinant 2. From rest to rest $\dot p\,T / \Delta = 30 s^2 (1 - s)^2$ and $\ddot p\,T^2 / \Delta = 60 s (1 - s)(1 - 2s)$; the latter is extreme at $s(1 - s) = \tfrac16$. Lynch and Park, section 9.2.2, set up the six conditions and leave the solution as an exercise.

**Code.** `quintic_trajectory` and `trajectory_at` in `src/trajectory.c`.

**Check.** `test_quintic_boundary`: for 10000 random pairs of ends (as in S10, with accelerations up to 4 rad/s²) the six conditions and the two integrals hold within $1 \times 10^{-12}$. `test_rest_to_rest` compares the closed form and the peaks as in S10. `test_trajectory_refuses`: durations that are not positive and finite, boundary values that are not numbers and times outside $[0, T]$ are refused. Measured: ends within $2.9 \times 10^{-13}$, integrals within $1.2 \times 10^{-13}$.
