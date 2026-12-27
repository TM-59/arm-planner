/* Cubic and quintic point-to-point trajectories of one joint. */
#ifndef TRAJECTORY_H
#define TRAJECTORY_H

/* p(t) = c[0] + c[1] s + ... + c[5] s^5 with s = t / duration in [0, 1]. */
typedef struct {
    double c[6];
    double duration; /* s */
} Trajectory;

/* The cubic with position p0, p1 and velocity v0, v1 at t = 0 and t = duration. Returns 0, or -1 when
 * the duration is not a positive finite number or a boundary value is not finite. */
int cubic_trajectory(double p0, double v0, double p1, double v1, double duration, Trajectory *out);

/* The quintic that also has the acceleration a0, a1 at the ends. Returns as cubic_trajectory. */
int quintic_trajectory(double p0, double v0, double a0, double p1, double v1, double a1,
                       double duration, Trajectory *out);

/* Position, velocity and acceleration at time t. Returns 0, or -1 when t is outside [0, duration]. */
int trajectory_at(const Trajectory *trajectory, double t, double *p, double *v, double *a);

#endif
