/* Cubic and quintic point-to-point trajectories (S10-S11 of docs/theory/05-trajectories.md). */
#include "trajectory.h"

#include <math.h>

static int usable(double duration)
{
    return duration > 0 && isfinite(duration);
}

int cubic_trajectory(double p0, double v0, double p1, double v1, double duration, Trajectory *out)
{
    double d = p1 - p0, u0 = v0 * duration, u1 = v1 * duration;
    if (!usable(duration) || !isfinite(d) || !isfinite(u0) || !isfinite(u1)) {
        return -1;
    }
    *out = (Trajectory){{p0, u0, 3 * d - 2 * u0 - u1, u0 + u1 - 2 * d, 0, 0}, duration};
    return 0;
}

int quintic_trajectory(double p0, double v0, double a0, double p1, double v1, double a1,
                       double duration, Trajectory *out)
{
    double d = p1 - p0, u0 = v0 * duration, u1 = v1 * duration;
    double w0 = a0 * duration * duration, w1 = a1 * duration * duration;
    if (!usable(duration) || !isfinite(d) || !isfinite(u0) || !isfinite(u1) || !isfinite(w0) ||
        !isfinite(w1)) {
        return -1;
    }
    *out = (Trajectory){{p0, u0, w0 / 2, 10 * d - 6 * u0 - 4 * u1 - 1.5 * w0 + 0.5 * w1,
                         -15 * d + 8 * u0 + 7 * u1 + 1.5 * w0 - w1,
                         6 * d - 3 * u0 - 3 * u1 - 0.5 * w0 + 0.5 * w1},
                        duration};
    return 0;
}

int trajectory_at(const Trajectory *trajectory, double t, double *p, double *v, double *a)
{
    const double *c = trajectory->c, T = trajectory->duration;
    if (!(t >= 0 && t <= T)) {
        return -1;
    }
    double s = t / T, y = 0, dy = 0, half = 0; /* half of the second derivative */
    for (int k = 5; k >= 0; k--) {             /* Horner's rule for the polynomial and derivatives */
        half = half * s + dy;
        dy = dy * s + y;
        y = y * s + c[k];
    }
    *p = y;
    *v = dy / T;
    *a = 2 * half / (T * T);
    return 0;
}
