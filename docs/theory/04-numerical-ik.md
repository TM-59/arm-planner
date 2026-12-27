# 4. Numerical inverse kinematics by damped least squares

Arms with more than two links have no closed form as simple as that of [page 2](02-inverse-kinematics.md), and usually infinitely many solutions. The usual way out is to step towards the target with the Jacobian. Inverting $J$ breaks down near the singular configurations of [page 3](03-jacobian.md); damped least squares trades a little accuracy of each step for a step that stays bounded. The measured numbers quoted here are printed by `make test` or taken from [figures/values.md](figures/values.md), which `make theory-figs` regenerates.

## S08 — The damped step is bounded, at singular configurations too

**Statement.** For an error $e$ of the hand and a damping $\lambda > 0$ the step

$$\Delta q = J^\top (J J^\top + \lambda^2 I)^{-1} e$$

is the unique minimiser of $\lVert J \Delta q - e \rVert^2 + \lambda^2 \lVert \Delta q \rVert^2$, solves $(J^\top J + \lambda^2 I)\,\Delta q = J^\top e$ and satisfies

$$\lVert \Delta q \rVert \le \frac{\lVert e \rVert}{2 \lambda}$$

for every configuration. Along a singular direction with singular value $\sigma$ it is $\sigma / (\sigma^2 + \lambda^2)$ times the error, against $1 / \sigma$ without damping, so the bound is attained at $\sigma = \lambda$.

![Length of the step against the elbow angle with and without damping](figures/dls-step.svg)

*Figure: joint step per metre of error for the arm $a = (1, 0.7)$ m close to the stretched pose and an error along the arm, without damping and with $\lambda = 0.05$ and $0.1$ m. Without damping the step grows without bound as $\theta_2 \to 0$; with it the step peaks near $1 / (2\lambda)$ and falls to zero.*

**Assumptions and where they break.** The planar arm of S06 and an error of position only. The step is the solution of a linear model, so a long step can still increase the distance; the iteration of S09 checks that. Damping slows the arm along weak directions even where they are not singular, so the choice of $\lambda$ is a compromise.

**Derivation outline.** Setting the gradient of the sum to zero gives the normal equations, whose matrix is positive definite, and $(J^\top J + \lambda^2 I)^{-1} J^\top = J^\top (J J^\top + \lambda^2 I)^{-1}$ needs only a $2 \times 2$ system. With the singular value decomposition of $J$ the step along each singular direction is $\sigma / (\sigma^2 + \lambda^2)$, whose largest value over $\sigma$ is $1 / (2\lambda)$. See Buss, *Introduction to Inverse Kinematics with Jacobian Transpose, Pseudoinverse and Damped Least Squares methods* (2009), sections 5 and 6.

**Code.** `dls_step` in `src/dls.c`; with $\lambda = 0$ it refuses a singular arm.

**Check.** `test_dls_step`: for 10000 random arms with 2 to 6 links, half of them on a line or 0.001 rad from it, and $\lambda$ between 0.01 and 1 m, the normal equations hold within $1 \times 10^{-9}$ of $\lVert e \rVert \sum a_i$ and the bound within a factor $1 + 10^{-9}$. `test_dls_step_bound_is_sharp`: for 1000 two-link arms with $\lambda = \sigma_{\min}$ and $e$ along its direction the step is $\lVert e \rVert / (2\lambda)$, and without damping $\lVert e \rVert / \sigma_{\min}$, both within $1 \times 10^{-9}$ relative. Measured: the normal equations within $1.5 \times 10^{-11}$, no step above the bound, and the two lengths within $1.6 \times 10^{-15}$.

## S09 — The arm comes to rest away from the target only when the target is out of reach

**Statement.** Let $d(q)$ be the distance from the hand to the target. If $\nabla d^2 = 0$ and $d > 0$, all links lie on the line through the hand and the target. Such a pose is a local minimum of $d$ only if the target lies outside the workspace: the arm is stretched towards a target with $r \ge \sum a_i$, or folded with the longest link towards a target in the hole $r \le 2\max a_i - \sum a_i$; otherwise it is a saddle or a maximum. An iteration that decreases $d$ and does not stop at saddles therefore ends on a reachable target, and at the distance $r - \sum a_i$ or $2 \max a_i - \sum a_i - r$ from any other one.

![Distance of the hand from the target against the number of steps](figures/dls-convergence.svg)

*Figure: $\log_{10}$ of the distance $d$ for the arm $a = (1, 0.7, 0.4)$ m from one starting pose to three targets: inside the workspace, on its edge ($r = 2.1$ m), where the arm ends up singular, and outside ($r = 2.6$ m), where the distance settles at 0.5 m.*

**Assumptions and where they break.** Joints without limits and an arm that may pass through itself; joint limits create further points of rest. The statement is about exact arithmetic, and it says nothing about how many steps are needed; the tests count them. A target closer to the workspace than the tolerance counts as reached.

**Derivation outline.** $\nabla \tfrac12 d^2 = -J^\top e$ with $e$ the vector from the hand to the target. By S07 the columns of $J$ span the same space as the $a_i u_i^\perp$, so $J^\top e = 0$ means $u_i \parallel e$ for every link. Put the $x$ axis along that line, with signed lengths $b_i = \pm a_i$, the hand at $P = \sum b_i$ and the target at $P + D$ with $D > 0$ (else mirror the axis). For small rotations $\varphi_i$ of the links, to second order,

$$d^2 - D^2 = D \sum b_i \varphi_i^2 + \Bigl( \sum b_i \varphi_i \Bigr)^2.$$

This quadratic form is the diagonal matrix $D\,\mathrm{diag}(b)$ plus a positive semidefinite matrix of rank one, which can lift at most one negative direction. If all $b_i > 0$ it is positive: the arm is stretched and the target beyond it. If two or more are negative it has a negative direction. If one is negative, its determinant $D^{n-1} \prod b_i\,(P + D)$ is nonnegative only for $P + D \le 0$, so the target lies between the hand and the base, $P < 0$, and the single link that points away from the $x$ direction is longer than all the others together. That is the hole of S03.

**Code.** `dls_ik` in `src/dls.c` takes damped steps with $\lambda^2 = \mu\, d \sum a_i$, accepts a step when $d$ does not grow and adapts $\mu$ (Levenberg–Marquardt); damping in proportion to $d$ vanishes at the target. After 30 steps in a row that gain nothing beyond rounding the arm is at rest; it then bends every joint by a fixed amount and continues, which leaves a saddle. Coming to rest twice at the same distance is reported as out of reach.

**Check.** `test_dls_ik_reaches`: 2000 random targets over the workspace of arms with 2 to 6 links from random poses, 500 targets on the outer edge and 500 targets on the line of an arm that starts stretched or folded are all reached: `planar_arm_pose` puts the hand within $1 \times 10^{-9}$ m of the target. `test_dls_ik_reports_unreachable`: 1000 targets beyond the reach by $10^{-6}$ to 1 times the reach and 1000 targets in the hole are all reported, with the final distance within $1 \times 10^{-9}$ m of the distance to the workspace. `test_dls_ik_refuses`: six bad inputs are refused and a limit of one step is reported as such. Measured: all 3000 targets reached, in at most 68 steps inside, 231 on the edge and 84 from a singular start; all 2000 others reported, within $1.1 \times 10^{-13}$ m of the distance to the workspace. The slowest took 902 steps beyond the reach and 8400 in the hole.
