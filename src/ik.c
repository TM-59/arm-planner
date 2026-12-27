/* Closed-form inverse kinematics of a two-link planar arm (S04-S05 of
 * docs/theory/02-inverse-kinematics.md). */
#include "ik.h"

#include <math.h>

int two_link_ik(const double a[2], double x, double y, double q[2][2])
{
    if (!(a[0] > 0) || !(a[1] > 0) || !isfinite(a[0]) || !isfinite(a[1]) || !isfinite(x) ||
        !isfinite(y)) {
        return -1;
    }
    double r = hypot(x, y), outer = a[0] + a[1], inner = fabs(a[0] - a[1]), slack = 1e-14 * outer;
    if (r > outer + slack || r < inner - slack) {
        return 0;
    }
    double c = (r * r - a[0] * a[0] - a[1] * a[1]) / (2 * a[0] * a[1]);
    c = fmax(-1, fmin(1, c));
    double s = sqrt((1 - c) * (1 + c));
    if (r >= outer - slack || r <= inner + slack) {
        s = 0; /* on the edge: the arm stretched or folded */
        c = c > 0 ? 1 : -1;
    }
    double direction = r > 0 ? atan2(y, x) : 0;
    for (int k = 0; k < 2; k++) {
        double sk = k == 0 ? s : -s, forward = a[0] + a[1] * c;
        q[k][1] = atan2(sk, c);
        q[k][0] = direction - (r > 0 ? atan2(a[1] * sk, forward) : 0);
    }
    return s > 0 ? 2 : 1;
}
