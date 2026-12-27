/* Velocity Jacobian and manipulability of a planar arm. */
#ifndef JACOBIAN_H
#define JACOBIAN_H

/* The Jacobian of the hand position of the planar arm with link lengths a[0..n-1] at the joint
 * angles q: (dx/dt, dy/dt) = sum over i of (jx[i], jy[i]) dq_i/dt. Returns 0, or -1 when n < 1 or
 * n > 16. */
int planar_jacobian(const double *a, int n, const double *q, double *jx, double *jy);

/* Yoshikawa's manipulability w = sqrt(det(J J^T)) of the n x 2 columns (jx, jy), as the root of the
 * sum of the squared 2 x 2 minors, which stays exact to rounding where det(J J^T) loses its digits. */
double manipulability(const double *jx, const double *jy, int n);

#endif
