/* Numerical inverse kinematics of a planar arm by damped least squares. */
#ifndef DLS_H
#define DLS_H

/* The damped least-squares step dq = J^T (J J^T + lambda^2 I)^-1 e, the minimiser of
 * |J dq - e|^2 + lambda^2 |dq|^2, for the n columns (jx, jy) and the error e = (ex, ey). Returns 0, or
 * -1 when n < 1, lambda is negative or not finite, or lambda = 0 and J J^T is singular. */
int dls_step(const double *jx, const double *jy, int n, double ex, double ey, double lambda,
             double *dq);

/* Moves the joint angles q[0..n-1] from their starting values until the hand is within tol of (x, y).
 * Writes the final distance and the number of steps tried, accepted or not. Returns 1 when the target
 * is reached; 0 when the arm has come to rest twice at the same distance, which means that the target
 * is out of reach and q is the closest pose; -2 when max_steps ran out; -1 when n < 1 or n > 16, a
 * length or tol is not a positive finite number, or the target or an angle is not finite. */
int dls_ik(const double *a, int n, double x, double y, double tol, int max_steps, double *q,
           double *distance, int *steps);

#endif
