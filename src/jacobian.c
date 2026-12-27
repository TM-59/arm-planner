/* Velocity Jacobian and manipulability of a planar arm (S06-S07 of docs/theory/03-jacobian.md). Not
 * written yet: the statement and its test come first. */
#include "jacobian.h"

int planar_jacobian(const double *a, int n, const double *q, double *jx, double *jy)
{
    (void)a;
    (void)n;
    (void)q;
    (void)jx;
    (void)jy;
    return -1;
}

double manipulability(const double *jx, const double *jy, int n)
{
    (void)jx;
    (void)jy;
    (void)n;
    return -1;
}
