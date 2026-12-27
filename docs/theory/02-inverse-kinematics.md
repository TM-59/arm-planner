# 2. Inverse kinematics of a two-link arm

Forward kinematics gives the hand for known joint angles; a robot needs the opposite, the joint angles that bring the hand to a target. For two links in the plane the answer is a triangle: its sides are the two links and the line from the base to the target, so the law of cosines gives the elbow angle, once for each side of that line the elbow can lie on. The measured numbers quoted here are printed by `make test` or taken from [figures/values.md](figures/values.md), which `make theory-figs` regenerates.

## S04 — The closed-form solutions, elbow on either side

**Statement.** Let $r = \sqrt{x^2 + y^2}$ be the distance of the target $(x, y)$ from the base. The joint angles that put the hand of the arm $(a_1, a_2)$ at the target are

$$\cos\theta_2 = \frac{r^2 - a_1^2 - a_2^2}{2 a_1 a_2}, \qquad \theta_2 = \operatorname{atan2}\bigl(\pm\sqrt{1 - \cos^2\theta_2},\ \cos\theta_2\bigr), \qquad \theta_1 = \operatorname{atan2}(y, x) - \operatorname{atan2}(a_2 \sin\theta_2,\ a_1 + a_2 \cos\theta_2).$$

![A two-link arm at three targets, each reached with the elbow on either side](figures/ik-poses.svg)

*Figure: the arm $a = (1, 0.7)$ m at three targets; for each, the pose with $\theta_2 > 0$ (blue) and the one with $\theta_2 < 0$ (orange) end on the same target (black).*

**Assumptions and where they break.** The arm of S02 with two links, joints that turn through a full circle and a target that prescribes the position only. A prescribed hand direction leaves no freedom for a two-link arm and is met only by chance; joint limits can rule out one solution or both. Near $\theta_2 = 0$ and $\pm\pi$ a small change of the target turns the elbow a lot (S07), so there the angles are less exact than the hand position they give.

**Derivation outline.** The distance of S03, $r^2 = a_1^2 + a_2^2 + 2 a_1 a_2 \cos\theta_2$, gives $\cos\theta_2$, and both signs of the sine satisfy it. In the frame of the first link the hand is at $(a_1 + a_2\cos\theta_2,\ a_2\sin\theta_2)$, which $\theta_1$ must turn into the direction of the target; the difference of the two directions is $\theta_1$. Lynch and Park, *Modern Robotics* (2017 preprint), chapter 6, solve the same triangle with the law of cosines and call the two solutions righty and lefty.

**Code.** `two_link_ik` in `src/ik.c`, which writes the solution with $\theta_2 \ge 0$ first and the one with $\theta_2 \le 0$ second.

**Check.** `test_ik_returns_target`: for 10000 random arms ($a_1, a_2 \in [0.1, 1]$ m) and targets spread over the whole annulus, `planar_arm_pose`, the forward kinematics of S02, brings both solutions back to the target within $1 \times 10^{-12}$ m, and the two elbow angles have opposite signs. `test_ik_recovers_angles`: 10000 random configurations with the elbow at least 0.1 rad from straight and from folded, and the hand at least 0.05 m from the base, are recovered from their hand position within $1 \times 10^{-12}$ rad. Measured: the hand within $2.3 \times 10^{-14}$ m of the target, and 9988 configurations (12 fell too close to the base) recovered within $1.6 \times 10^{-14}$ rad.

## S05 — Two solutions inside the annulus, one on its edge, none outside

**Statement.** The number of solutions depends on $r$ alone: two for $\lvert a_1 - a_2 \rvert < r < a_1 + a_2$, one (the arm stretched or folded) on either edge, none outside. The two arms are mirror images of each other in the line from the base to the target, and they merge at the edges. With $a_1 = a_2$ the inner edge is the base itself, where every $\theta_1$ is a solution.

![Elbow angle of both solutions against the distance of the target](figures/ik-branches.svg)

*Figure: the elbow angle $\theta_2$ of both solutions for $a = (1, 0.7)$ m against the distance $r$ of the target, from `two_link_ik` (dots) and from the law of cosines read the other way, $r(\theta_2)$ (line). The branches meet at $r = 0.3$ m with the arm folded and at $r = 1.7$ m with the arm stretched.*

**Assumptions and where they break.** Those of S04. In floating point a target on the edge is on it only up to rounding, so the code treats a target within $1 \times 10^{-14}\,(a_1 + a_2)$ of an edge as lying on it. Because $\theta_2$ grows like the square root of the distance to the edge, a rounding error of $10^{-16}$ in $r$ already opens the elbow by about $10^{-8}$ rad.

**Derivation outline.** $\cos\theta_2$ lies in $(-1, 1)$, equals $\pm 1$ or lies outside $[-1, 1]$ exactly in the three cases, and $\pm\sqrt{1 - \cos^2\theta_2}$ takes two values, one or none. Changing the sign of $\theta_2$ changes the sign of $\operatorname{atan2}(a_2\sin\theta_2, a_1 + a_2\cos\theta_2)$, so the first links of the two solutions lie at equal angles on either side of the line to the target. Near an edge, $1 - \cos\theta_2 \approx \theta_2^2 / 2$ is proportional to the distance to the edge, hence the square root. Lynch and Park state the same bounds on the workspace.

**Code.** `two_link_ik` in `src/ik.c` returns the number of solutions, and $-1$ for a length that is not a positive finite number or a target that is not finite.

**Check.** `test_ik_solution_count`: eight targets with an exact answer (among them the 3-4-5 triangle, the edges of $a = (1, 0.5)$ m and the base of an arm with equal links) give 2, 1 or 0 solutions; 2000 targets inside by $10^{-9}\,(a_1 + a_2)$ give two and the targets outside by as much give none; for 1000 targets on the outer edge the hand is within $1 \times 10^{-12}$ m and the elbow within $1 \times 10^{-6}$ rad of straight; five bad inputs are refused. `test_ik_solutions_mirror`: for 10000 random targets the elbow of one solution is the mirror image of the other within $1 \times 10^{-12}$ m. Measured: every count as predicted, the hand within $4.4 \times 10^{-16}$ m on the edge, the mirror images within $1.1 \times 10^{-15}$ m.
