# 6. The differential-drive robot

The simplest mobile robot has two wheels on one axle, each with its own motor, and a caster that only holds it up. It cannot move sideways, yet by turning and driving it reaches every pose. Two questions come first: where does the robot go for given wheel speeds, and how well do the wheel rotations tell where it is? The measured numbers quoted here are printed by `make test` or taken from [figures/values.md](figures/values.md), which `make theory-figs` regenerates.

## S12 — Constant wheel speeds drive a circular arc

**Statement.** A robot with wheel radius $\rho$ and track $b$ whose wheels turn at $\omega_L$ and $\omega_R$ moves like a unicycle with forward speed and turning rate

$$v = \frac{\rho\,(\omega_R + \omega_L)}{2}, \qquad \omega = \frac{\rho\,(\omega_R - \omega_L)}{b}, \qquad \dot x = v \cos\varphi, \quad \dot y = v \sin\varphi, \quad \dot\varphi = \omega.$$

At constant speeds with $\omega \ne 0$ the midpoint of the axle runs along a circle of radius $R = \dfrac{v}{\omega} = \dfrac{b}{2}\,\dfrac{\omega_R + \omega_L}{\omega_R - \omega_L}$:

$$x = x_0 + R\,(\sin\varphi - \sin\varphi_0), \qquad y = y_0 - R\,(\cos\varphi - \cos\varphi_0), \qquad \varphi = \varphi_0 + \omega t.$$

Equal speeds give a straight line, opposite speeds a turn on the spot.

![Paths of a robot for four pairs of wheel speeds](figures/drive-arcs.svg)

*Figure: paths over 6 s of a robot with $\rho = 0.05$ m and $b = 0.3$ m from the origin along $x$, for four pairs of wheel speeds: integrated (dots) and closed form (lines).*

**Assumptions and where they break.** The wheels roll without slipping forwards or sideways on a flat floor and are equal, thin and parallel. Real wheels slip when they accelerate, differ slightly in radius and touch the floor over some width, which blurs $b$. The speeds are taken as given: mass and motors are not modelled.

**Derivation outline.** A wheel that does not slip moves over the ground at $\rho\,\omega_L$ or $\rho\,\omega_R$. The axle is rigid, so the midpoint moves at the mean of the two and the axle turns at their difference over $b$; no sideways slip keeps the velocity along the heading. With $\omega$ constant, $\varphi$ is linear in time and $v\cos\varphi$, $v\sin\varphi$ integrate to the sines and cosines above. Lynch and Park, *Modern Robotics* (2017 preprint), section 13.3.1, give the same equations with $b = 2d$.

**Code.** `drive_twist` and its inverse `drive_wheels` in `src/drive.c`; `drive_simulate` integrates the unicycle equations for any wheel speeds by the classical fourth-order Runge–Kutta method.

**Check.** `test_drive_arc`: 500 random robots ($\rho$ up to 0.1 m, $b$ from 0.2 m, wheel speeds up to 10 rad/s) are integrated over 5 s in 5000 steps and end within $1 \times 10^{-10}$ (m and rad) of the arc, and likewise of the straight line and of the turn on the spot. The step is far finer than the tolerance needs: with $\varphi$ linear in time the method is Simpson's rule, whose relative error $(\omega h)^4 / 2880$ is at most $4 \times 10^{-12}$ at $\omega h = 0.01$. `test_drive_twist`: each wheel's own ground speed follows from $v \mp \omega b / 2$ and the inverse returns the wheel speeds, within $1 \times 10^{-12}$. Measured: arc within $3.9 \times 10^{-12}$, line within $6.1 \times 10^{-13}$, turn on the spot within $3.5 \times 10^{-12}$; wheel speeds within $1.8 \times 10^{-15}$ rad/s.

## S13 — Odometry: exact on arcs, second order otherwise

**Statement.** Let the wheels have turned by $\Delta\theta_L$, $\Delta\theta_R$ since the last reading, $\Delta s = \rho\,(\Delta\theta_R + \Delta\theta_L)/2$ and $\Delta\varphi = \rho\,(\Delta\theta_R - \Delta\theta_L)/b$. If both speeds were constant in between, the pose changed by exactly

$$\Delta x = \Delta s\, \frac{\sin(\Delta\varphi/2)}{\Delta\varphi/2} \cos\Bigl(\varphi + \frac{\Delta\varphi}{2}\Bigr), \qquad \Delta y = \Delta s\, \frac{\sin(\Delta\varphi/2)}{\Delta\varphi/2} \sin\Bigl(\varphi + \frac{\Delta\varphi}{2}\Bigr).$$

For speeds that change, the heading is still exact and the error of the position over a given time falls with the square of the interval between readings.

![Position error of the odometry against the number of readings](figures/odometry.svg)

*Figure: position error after 10 s of changing wheel speeds against the number of readings, on logarithmic axes, for the arc update and for the simpler one that moves along the old heading; the grey lines have slopes $-2$ and $-1$.*

**Assumptions and where they break.** Those of S12, and encoders that read the rotation without error. Slip and an error in $\rho$ or $b$ do not shrink with the interval but add up along the way, which is why odometry is combined with other sensors on real robots.

**Derivation outline.** The chord of an arc of length $\Delta s$ that turns by $\Delta\varphi$ has length $\Delta s \sin(\Delta\varphi/2) / (\Delta\varphi/2)$ and the mean of the two headings as its direction; Lynch and Park, section 13.4, obtain the same displacement from the matrix exponential of the twist. The heading is linear in the rotations, hence exact. When the speeds change over an interval $h$, the heading differs from the linear one along the path by $O(h^2)$, which displaces the end of the interval by $O(h^3)$; $1/h$ intervals add up to $O(h^2)$.

**Code.** `drive_odometry` in `src/drive.c`, with $\sin(u)/u = 1$ at $u = 0$, so that a straight line needs no special formula.

**Check.** `test_odometry_exact_on_arcs`: for 1000 random robots one update over 0.1 to 10 s, and ten shorter ones, end within $1 \times 10^{-11}$ of the arc; wheels that differ by a turn of only $10^{-13}$ rad stay within $2 \times 10^{-12}$ of the straight line. `test_odometry_order`: with $\omega_L = 6 + 2\sin 1.3t$ and $\omega_R = 7 + 3\cos 0.9t$ rad/s over 10 s the error falls with an order within 0.05 of 2 at every doubling from 200 to 3200 readings. The reference is `drive_simulate` with 40000 steps, which agrees with 20000 steps within $1 \times 10^{-10}$. `test_drive_refuses`: five bad inputs are refused. Measured: one update within $1.6 \times 10^{-14}$; orders from 1.9999 to 2.0000, with an error of $1.4 \times 10^{-7}$ m at 3200 readings.
