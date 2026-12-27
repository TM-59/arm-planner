/* Numerical inverse kinematics by damped least squares (S08-S09 of docs/theory/04-numerical-ik.md).
 * Not written yet: the statement and its test come first. */
#include "dls.h"

int dls_step(const double *jx, const double *jy, int n, double ex, double ey, double lambda,
             double *dq)
{
    (void)jx;
    (void)jy;
    (void)n;
    (void)ex;
    (void)ey;
    (void)lambda;
    (void)dq;
    return -1;
}

int dls_ik(const double *a, int n, double x, double y, double tol, int max_steps, double *q,
           double *distance, int *steps)
{
    (void)a;
    (void)n;
    (void)x;
    (void)y;
    (void)tol;
    (void)max_steps;
    (void)q;
    (void)distance;
    (void)steps;
    return -1;
}
