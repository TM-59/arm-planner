/* Cubic and quintic point-to-point trajectories (S10-S11 of docs/theory/05-trajectories.md). Not
 * written yet: the statement and its test come first. */
#include "trajectory.h"

int cubic_trajectory(double p0, double v0, double p1, double v1, double duration, Trajectory *out)
{
    *out = (Trajectory){{p0, v0, p1, v1, 0, 0}, duration};
    return -1;
}

int quintic_trajectory(double p0, double v0, double a0, double p1, double v1, double a1,
                       double duration, Trajectory *out)
{
    *out = (Trajectory){{p0, v0, a0, p1, v1, a1}, duration};
    return -1;
}

int trajectory_at(const Trajectory *trajectory, double t, double *p, double *v, double *a)
{
    *p = *v = *a = trajectory->c[0] * t;
    return -1;
}
