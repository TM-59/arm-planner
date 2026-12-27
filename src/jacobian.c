/* Velocity Jacobian and manipulability of a planar arm (S06-S07 of docs/theory/03-jacobian.md). */
#include "jacobian.h"

#include "kinematics.h"

#include <math.h>

int planar_jacobian(const double *a, int n, const double *q, double *jx, double *jy)
{
    enum { NMAX = 16 };
    if (n < 1 || n > NMAX) {
        return -1;
    }
    DhLink links[NMAX];
    Transform f[NMAX];
    for (int i = 0; i < n; i++) {
        links[i] = (DhLink){a[i], 0, 0, 0};
    }
    forward_kinematics(links, n, q, f);
    double px = f[n - 1].m[0][3], py = f[n - 1].m[1][3];
    for (int i = 0; i < n; i++) {
        /* Joint i sits at the origin of frame i - 1, joint 0 at the base. */
        double ox = i > 0 ? f[i - 1].m[0][3] : 0, oy = i > 0 ? f[i - 1].m[1][3] : 0;
        jx[i] = -(py - oy);
        jy[i] = px - ox;
    }
    return 0;
}

double manipulability(const double *jx, const double *jy, int n)
{
    double w = 0;
    for (int i = 0; i < n; i++) {
        for (int j = i + 1; j < n; j++) {
            w = hypot(w, jx[i] * jy[j] - jx[j] * jy[i]);
        }
    }
    return w;
}
