/* Numerical inverse kinematics by damped least squares (S08-S09 of docs/theory/04-numerical-ik.md). */
#include "dls.h"

#include "jacobian.h"
#include "kinematics.h"

#include <math.h>

enum { NMAX = 16 };

int dls_step(const double *jx, const double *jy, int n, double ex, double ey, double lambda,
             double *dq)
{
    if (n < 1 || !(lambda >= 0) || !isfinite(lambda)) {
        return -1;
    }
    /* J J^T + lambda^2 I = [p r; r s]. Its determinant is the squared manipulability plus the damping
     * terms, all positive, so nothing cancels near a singular configuration. */
    double p = lambda * lambda, s = lambda * lambda, r = 0;
    for (int i = 0; i < n; i++) {
        p += jx[i] * jx[i];
        s += jy[i] * jy[i];
        r += jx[i] * jy[i];
    }
    double w = manipulability(jx, jy, n), l2 = lambda * lambda;
    double det = w * w + l2 * (p + s - l2);
    if (!(det > 1e-28 * (p + s) * (p + s))) {
        return -1;
    }
    double fx = (s * ex - r * ey) / det, fy = (p * ey - r * ex) / det;
    for (int i = 0; i < n; i++) {
        dq[i] = jx[i] * fx + jy[i] * fy;
    }
    return 0;
}

/* The vector from the hand to the target; returns its length. */
static double error_to(const double *a, int n, const double *q, double x, double y, double *ex,
                       double *ey)
{
    double px, py, phi;
    planar_arm_pose(a, n, q, &px, &py, &phi);
    *ex = x - px;
    *ey = y - py;
    return hypot(*ex, *ey);
}

int dls_ik(const double *a, int n, double x, double y, double tol, int max_steps, double *q,
           double *distance, int *steps)
{
    if (n < 1 || n > NMAX || !(tol > 0) || !isfinite(tol) || !isfinite(x) || !isfinite(y)) {
        return -1;
    }
    double reach = 0;
    for (int i = 0; i < n; i++) {
        if (!(a[i] > 0) || !isfinite(a[i]) || !isfinite(q[i])) {
            return -1;
        }
        reach += a[i];
    }
    enum { FLAT = 30 }; /* steps tried in a row without a measurable gain: the arm is at rest */
    const double mu0 = 0.1, rounding = 1e-15 * reach;
    double mu = mu0, rest = INFINITY, ex, ey;
    double d = error_to(a, n, q, x, y, &ex, &ey), mark = d;
    int result = 1, flat = 0;
    *steps = 0;
    while (d > tol) {
        if (flat == FLAT) {
            if (fabs(d - rest) <= tol) {
                result = 0; /* at rest twice at the same distance */
                break;
            }
            rest = d;
            for (int i = 0; i < n; i++) {
                q[i] += (i % 2 ? -0.3 : 0.3) * (i + 1) / n; /* leave a saddle */
            }
            mark = d = error_to(a, n, q, x, y, &ex, &ey);
            mu = mu0;
            flat = 0;
            continue;
        }
        if (*steps >= max_steps) {
            result = -2;
            break;
        }
        ++*steps;
        double jx[NMAX], jy[NMAX], dq[NMAX], next[NMAX], tx, ty;
        planar_jacobian(a, n, q, jx, jy);
        dls_step(jx, jy, n, ex, ey, sqrt(mu * d * reach), dq);
        for (int i = 0; i < n; i++) {
            next[i] = q[i] + dq[i];
        }
        double trial = error_to(a, n, next, x, y, &tx, &ty);
        if (trial <= d) {
            for (int i = 0; i < n; i++) {
                q[i] = next[i];
            }
            d = trial;
            ex = tx;
            ey = ty;
            mu = fmax(mu / 3, 1e-6);
        } else {
            mu *= 4;
        }
        flat++;
        if (d < mark - rounding) {
            mark = d;
            flat = 0;
        }
    }
    *distance = d;
    return result;
}
