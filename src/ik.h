/* Closed-form inverse kinematics of a two-link planar arm. */
#ifndef IK_H
#define IK_H

/* The joint angles that put the hand of the planar arm with link lengths a[0], a[1] at (x, y).
 * q[0] has the elbow angle theta_2 in [0, pi], q[1] is its mirror image with theta_2 in [-pi, 0].
 * Returns the number of solutions: 2 strictly inside the annulus |a1 - a2| < r < a1 + a2, 1 on its
 * edge (q[0] and q[1] are then the same pose; at the base with a1 = a2 every theta_1 solves and
 * theta_1 = 0 is returned), 0 outside. A target within 1e-14 (a1 + a2) of the edge counts as on it.
 * q is untouched when there is no solution. Returns -1 when a length is not a positive finite number
 * or the target is not finite. */
int two_link_ik(const double a[2], double x, double y, double q[2][2]);

#endif
