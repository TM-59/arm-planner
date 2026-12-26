# 1. Forward kinematics of a planar arm

Forward kinematics answers the first question about any robot arm: given the joint angles, where is the hand and which way does it point? The Denavit–Hartenberg convention describes each link by four numbers and turns the answer into a product of $4 \times 4$ homogeneous transforms, one per joint, the same for a planar arm as for an industrial six-axis robot. The model builds each transform from four elementary motions, multiplies them out, and is compared with the closed-form trigonometry of the planar arm. Every measured number quoted here is taken from [figures/values.md](figures/values.md), which `make theory-figs` regenerates.

## S01 — The Denavit–Hartenberg transform is a rigid motion with a closed form

**Statement.** In the standard Denavit–Hartenberg convention the frame of link $i$ is reached from that of link $i - 1$ by a rotation $\theta_i$ about $z$, a translation $d_i$ along $z$, a translation $a_i$ along the new $x$ and a rotation $\alpha_i$ about the new $x$:

$$A_i = R_z(\theta_i)\, T_z(d_i)\, T_x(a_i)\, R_x(\alpha_i) = \begin{pmatrix} \cos\theta_i & -\sin\theta_i \cos\alpha_i & \sin\theta_i \sin\alpha_i & a_i \cos\theta_i \\ \sin\theta_i & \cos\theta_i \cos\alpha_i & -\cos\theta_i \sin\alpha_i & a_i \sin\theta_i \\ 0 & \sin\alpha_i & \cos\alpha_i & d_i \\ 0 & 0 & 0 & 1 \end{pmatrix}.$$

For a revolute joint $\theta_i$ is the joint variable $q_i$ plus a fixed offset. The upper-left $3 \times 3$ block $R$ is a rotation, $R^\top R = I$ and $\det R = 1$, so $A_i$ moves the arm without stretching it; the pose of the last frame is $T = A_1 A_2 \cdots A_n$.

![The frames of a three-link planar arm](figures/frames.svg)

*Figure: a three-link planar arm ($a = 1, 0.7, 0.4$ m) at $q = (30°, 45°, -60°)$; the dots are the frame origins taken from the partial products $A_1 \cdots A_i$, and the grey segments are their $x$ axes, 0.25 m long, which point along each link.*

**Assumptions and where they break.** The joints are revolute and ideal (no backlash, no link bending), and the parameters follow the standard convention; the modified (Craig) convention multiplies the same four motions in another order, $R_x(\alpha_{i-1}) T_x(a_{i-1}) R_z(\theta_i) T_z(d_i)$, and gives different matrices for the same arm. Prismatic joints, which make $d_i$ the variable, are not modelled here.

**Derivation outline.** Each elementary motion is a homogeneous matrix: $R_z(\theta)$ and $R_x(\alpha)$ carry a rotation in the upper-left block, $T_z(d)$ and $T_x(a)$ the identity and a translation in the last column. Multiplying the four from left to right gives the matrix above. Products of rotations are rotations, and a homogeneous matrix with a rotation block and the last row $(0, 0, 0, 1)$ is a rigid motion. See Spong, Hutchinson and Vidyasagar, *Robot Modeling and Control*, chapter 3, and Siciliano, Sciavicco, Villani and Oriolo, *Robotics: Modelling, Planning and Control*, chapter 2.

**Code.** `dh_transform` in `src/kinematics.c` builds $A_i$ as the product of the four elementary matrices with `transform_mul`, not from the closed form; `forward_kinematics` multiplies the transforms of all links and keeps every partial product $A_1 \cdots A_i$.

**Check.** `test_dh_transform`: for 200 random links ($a, d \in [-1, 1]$ m, $\alpha, \theta, q \in [-\pi, \pi]$) every entry of `dh_transform` is within $1 \times 10^{-12}$ of the closed form written out in the test, $\lVert R^\top R - I \rVert_{\max} \le 10^{-14}$, $\lvert \det R - 1 \rvert \le 10^{-14}$ and the last row is exactly $(0, 0, 0, 1)$. All 200 links must be compared. Measured: every entry equal to the closed form (largest difference 0), $R^\top R - I$ and $\det R - 1$ within $3.3 \times 10^{-16}$.

## S02 — The pose of a planar arm: sums of cosines and sines

**Statement.** With $d_i = 0$ and $\alpha_i = 0$ every joint axis is parallel to $z$ and the arm moves in the plane. Its hand, the origin of the last frame, and the direction of the last link are

$$x = \sum_{i=1}^{n} a_i \cos(\theta_1 + \cdots + \theta_i), \qquad y = \sum_{i=1}^{n} a_i \sin(\theta_1 + \cdots + \theta_i), \qquad \varphi = \theta_1 + \cdots + \theta_n,$$

and the origin of frame $k$ is the same sum stopped at $i = k$.

![A three-link planar arm in four poses, with the closed-form hand positions](figures/arm.svg)

*Figure: the arm of S01 in four poses drawn from the frame origins of `forward_kinematics` (lines and small dots), and the hand positions of the closed form (large dots), which sit on the ends of the arms.*

**Assumptions and where they break.** Those of S01, with all joint axes parallel. The angle $\varphi$ is defined modulo $2\pi$, so the check compares angles on the circle. The reach of the arm is the sum of the link lengths; nothing here stops two links from passing through each other.

**Derivation outline.** With $\alpha_i = 0$ and $d_i = 0$, $A_i$ is a planar rotation by $\theta_i$ followed by a step $a_i$ along the rotated $x$ axis. By induction, the product $A_1 \cdots A_k$ has the rotation by $\theta_1 + \cdots + \theta_k$ and the translation $\sum_{i \le k} a_i (\cos, \sin)(\theta_1 + \cdots + \theta_i)$, because multiplying by $A_{k+1}$ adds $a_{k+1}$ times the first column of the accumulated rotation. Spong et al., chapter 3, where the two-link planar arm is the first example.

**Code.** `forward_kinematics` in `src/kinematics.c`; `planar_arm_pose` fills the Denavit–Hartenberg table of a planar arm from its link lengths and returns $x$, $y$ and $\varphi$ read from the last transform.

**Check.** `test_planar_forward_kinematics`: for $n = 1, \dots, 6$ links with lengths in $[0.1, 1]$ m and 500 random configurations each, the hand position and every frame origin from `forward_kinematics`, and $x$, $y$ from `planar_arm_pose`, are within $1 \times 10^{-12}$ m of the sums, and $\varphi$ is within $1 \times 10^{-12}$ rad of $\theta_1 + \cdots + \theta_n$ on the circle. All 3000 configurations must be compared. Measured: frame origins and hand within $2.2 \times 10^{-15}$ m, $\varphi$ within $2.0 \times 10^{-15}$ rad; for the four poses of the figure the hands lie within $5.0 \times 10^{-16}$ m of the closed form.

## S03 — The reach of a two-link arm: the law of cosines and an annulus

**Statement.** The hand of a two-link planar arm is at the distance

$$r = \sqrt{a_1^2 + a_2^2 + 2 a_1 a_2 \cos\theta_2}$$

from the base, whatever $\theta_1$. Its workspace is therefore the annulus $\lvert a_1 - a_2 \rvert \le r \le a_1 + a_2$: the outer circle is reached with the arm stretched ($\theta_2 = 0$), the inner one with the arm folded ($\theta_2 = \pi$). For $n$ links the reach lies between $\max(0, 2\max_i a_i - \sum_i a_i)$ and $\sum_i a_i$.

![Hand positions of a two-link arm and the circles that bound them](figures/workspace.svg)

*Figure: the hand positions of a two-link arm ($a_1 = 1$ m, $a_2 = 0.6$ m) for 2000 random configurations (dots), between the circles $r = a_1 - a_2 = 0.4$ m and $r = a_1 + a_2 = 1.6$ m (lines).*

**Assumptions and where they break.** Those of S02. Every joint turns through a full circle; real joints have limits, which cut the annulus into a smaller region, and with links of equal length the inner circle shrinks to the base itself.

**Derivation outline.** From S02, $x^2 + y^2 = a_1^2 + a_2^2 + 2 a_1 a_2 (\cos\theta_1 \cos(\theta_1 + \theta_2) + \sin\theta_1 \sin(\theta_1 + \theta_2)) = a_1^2 + a_2^2 + 2 a_1 a_2 \cos\theta_2$, and $\cos\theta_2$ runs through $[-1, 1]$. For $n$ links the triangle inequality bounds $r$ by $\sum a_i$, and by $a_j - \sum_{i \ne j} a_i$ from below for the longest link $j$. The same texts discuss this workspace with the inverse kinematics of the two-link arm.

**Code.** `planar_arm_pose` in `src/kinematics.c`.

**Check.** `test_two_link_workspace`: for 10000 random configurations of the arm $a = (1, 0.6)$ m, $r$ is within $1 \times 10^{-12}$ m of the law of cosines and inside $[0.4, 1.6]$ m to $1 \times 10^{-12}$; the stretched and the folded arm reach $1.6$ and $0.4$ m to $1 \times 10^{-12}$; for 10000 configurations of the three-link arm $a = (1, 0.3, 0.2)$ m every reach lies in $[0.5, 1.5]$ m to $1 \times 10^{-12}$. All 20000 configurations must be compared. Measured: the reach is within $4.4 \times 10^{-16}$ m of the law of cosines and never outside the annulus; the 2000 configurations of the figure reach from 0.400000 to 1.600000 m.
