# 3. The Jacobian and singular configurations

The Jacobian turns joint speeds into the velocity of the hand. Where it loses rank the arm is singular: some direction of motion is gone, however fast the joints turn, and near such a configuration a small motion of the hand needs large joint speeds. For a planar arm the singular configurations can be predicted without computing anything: they are the ones with all links on one line. The measured numbers quoted here are printed by `make test` or taken from [figures/values.md](figures/values.md), which `make theory-figs` regenerates.

## S06 — The Jacobian of a planar arm

**Statement.** The hand $p$ of a planar arm with joints at $o_0, \dots, o_{n-1}$ moves with

$$\dot p = J(q)\,\dot q, \qquad J_i = \frac{\partial p}{\partial q_i} = \begin{pmatrix} -(p_y - o_{i-1,y}) \\ p_x - o_{i-1,x} \end{pmatrix}, \qquad i = 1, \dots, n,$$

the vector from joint $i$ to the hand turned by $90°$. Yoshikawa's manipulability $w = \sqrt{\det(J J^\top)}$ is proportional to the area of the ellipse of hand velocities that joint speeds with $\lVert \dot q \rVert = 1$ produce. For two links $w = \lvert \det J \rvert = a_1 a_2 \lvert \sin\theta_2 \rvert$.

![Manipulability ellipses of a two-link arm with four elbow angles](figures/ellipses.svg)

*Figure: the arm $a = (1, 0.7)$ m at $\theta_1 = 90°$ with $\theta_2 = -30°, -90°, -150°$ and $-175°$, and around each hand the velocities reached with $\lVert \dot q \rVert = 1$ rad/s, drawn at 0.25 m per m/s. Close to the folded arm the ellipse is almost a line.*

**Assumptions and where they break.** The arm of S02, and only the position of the hand; the direction of the hand would add a row of ones to $J$ and a unit (rad/s) that cannot be mixed with m/s in one determinant. $J$ is the linear approximation at one configuration: a finite step $\Delta q$ misses by an amount of order $\lVert \Delta q \rVert^2$. The value of $w$ depends on the unit of length and grows with the size of the arm.

**Derivation outline.** Turning joint $i$ alone rotates everything beyond it rigidly about $o_{i-1}$, so the hand moves perpendicular to $p - o_{i-1}$ with that length per radian; the same follows by differentiating the sums of S02. The image of the unit sphere under $J$ is an ellipse whose semi-axes are the singular values of $J$, with product $\sqrt{\det(J J^\top)}$ (Lynch and Park, *Modern Robotics*, 2017 preprint, sections 5.3 and 5.4). By the Cauchy–Binet formula $\det(J J^\top)$ is the sum of the squares of the $2 \times 2$ minors of $J$. For two links the only minor is $\det J = a_1 a_2 \sin\theta_2$.

**Code.** `planar_jacobian` in `src/jacobian.c` takes the joint positions from `forward_kinematics`; `manipulability` sums the squared minors, because forming $\det(J J^\top)$ directly would leave a rounding error of $10^{-16}$ whose root, $10^{-8}$, hides the zero.

**Check.** `test_jacobian_is_derivative`: for 3000 random arms with 1 to 6 links every column is within $1 \times 10^{-10}$ m/rad of the five-point central difference of `planar_arm_pose` with a step of $10^{-3}$ rad, whose own error is below $10^{-11}$ (truncation $h^4 / 30$ of the reach, up to 6 m, and rounding $10^{-15} / h$). `test_jacobian_two_link`: for 10000 random two-link arms $J$ and $w$ are within $1 \times 10^{-12}$ of the closed forms. Measured: $8.8 \times 10^{-13}$ m/rad from the differences, $5.0 \times 10^{-16}$ m and $3.3 \times 10^{-16}$ m² from the closed forms.

## S07 — Singular exactly when all links lie on one line

**Statement.** Let $\varphi_i$ be the direction of link $i$. Then

$$w \ge \frac{1}{4} \Bigl( \sum_{i < j} a_i^2 a_j^2 \sin^2(\varphi_i - \varphi_j) \Bigr)^{1/2},$$

and $w = 0$ exactly when all links are parallel, $\theta_2, \dots, \theta_n \in \{0, \pi\}$. A two-link arm is therefore singular at $\theta_2 = 0$ (stretched) and $\theta_2 = \pi$ (folded) and nowhere else: on the edges of its workspace, where the hand cannot move along the arm.

![Manipulability of a two-link arm against the elbow angle](figures/manipulability.svg)

*Figure: $w$ of the arm $a = (1, 0.7)$ m against $\theta_2$, from `planar_jacobian` and `manipulability` (dots) and $a_1 a_2 \lvert\sin\theta_2\rvert$ (line).*

**Assumptions and where they break.** Those of S06 with positive link lengths. Arms with three or more links can be singular inside their workspace, folded so that the hand lies between the edges. An arm that also has to hold the direction of its hand, or a spatial arm, has other singular configurations.

**Derivation outline.** Let $u_i = (\cos\varphi_i, \sin\varphi_i)$ and $U = [a_1 u_1^\perp, \dots, a_n u_n^\perp]$, with $\perp$ a turn by $90°$. Column $i$ of $J$ is the sum of the columns $i, \dots, n$ of $U$, so $J = U T$ with $T$ the triangular matrix of ones, which is invertible: $J$ has rank below 2 exactly when all $u_i$ are parallel. For the bound, $T^{-1}$ is the identity minus a shift and has norm at most 2, so $T T^\top - \tfrac14 I$ is positive semidefinite, $J J^\top - \tfrac14 U U^\top$ is too, and the determinants of these $2 \times 2$ matrices satisfy $\det(J J^\top) \ge \tfrac{1}{16} \det(U U^\top)$. Cauchy–Binet turns $\det(U U^\top)$ into the sum above.

**Code.** `planar_jacobian` and `manipulability` in `src/jacobian.c`.

**Check.** `test_singular_angles_two_link`: for 100 random two-link arms a scan of one turn of $\theta_2$ in 1000 steps finds exactly two sign changes of $\det J$, and bisection puts them within $1 \times 10^{-12}$ rad of $0$ and $\pi$. `test_singular_iff_parallel`: for 50 random arms of each length $n = 1, \dots, 6$ and every way to fold them onto a line (3150 configurations) $w \le 10^{-12}$; for 10000 random bent arms $w$ is not below the bound by more than $1 \times 10^{-12}$. Measured: two zeros for each of the 100 arms, within $4.5 \times 10^{-16}$ rad; $w \le 3.4 \times 10^{-15}$ m² on a line; no bent arm below the bound.
