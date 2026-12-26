/* Forward kinematics by Denavit-Hartenberg transforms (S01-S03 of
 * docs/theory/01-forward-kinematics.md). */
#include "kinematics.h"

#include <math.h>

static void identity(Transform *t)
{
    for (int i = 0; i < 4; i++) {
        for (int j = 0; j < 4; j++) {
            t->m[i][j] = i == j;
        }
    }
}

void transform_mul(const Transform *a, const Transform *b, Transform *out)
{
    Transform r;
    for (int i = 0; i < 4; i++) {
        for (int j = 0; j < 4; j++) {
            double s = 0;
            for (int k = 0; k < 4; k++) {
                s += a->m[i][k] * b->m[k][j];
            }
            r.m[i][j] = s;
        }
    }
    *out = r;
}

void dh_transform(const DhLink *link, double q, Transform *out)
{
    Transform rz, tz, tx, rx;
    double th = link->theta + q;
    identity(&rz);
    rz.m[0][0] = cos(th);
    rz.m[0][1] = -sin(th);
    rz.m[1][0] = sin(th);
    rz.m[1][1] = cos(th);
    identity(&tz);
    tz.m[2][3] = link->d;
    identity(&tx);
    tx.m[0][3] = link->a;
    identity(&rx);
    rx.m[1][1] = cos(link->alpha);
    rx.m[1][2] = -sin(link->alpha);
    rx.m[2][1] = sin(link->alpha);
    rx.m[2][2] = cos(link->alpha);
    transform_mul(&rz, &tz, out);
    transform_mul(out, &tx, out);
    transform_mul(out, &rx, out);
}

int forward_kinematics(const DhLink *links, int n, const double *q, Transform *frames)
{
    if (n < 1) {
        return -1;
    }
    dh_transform(&links[0], q[0], &frames[0]);
    for (int i = 1; i < n; i++) {
        Transform a;
        dh_transform(&links[i], q[i], &a);
        transform_mul(&frames[i - 1], &a, &frames[i]);
    }
    return 0;
}

int planar_arm_pose(const double *a, int n, const double *q, double *x, double *y, double *phi)
{
    enum { NMAX = 16 };
    if (n < 1 || n > NMAX) {
        return -1;
    }
    DhLink links[NMAX];
    Transform frames[NMAX];
    for (int i = 0; i < n; i++) {
        links[i] = (DhLink){a[i], 0, 0, 0};
    }
    forward_kinematics(links, n, q, frames);
    const Transform *t = &frames[n - 1];
    *x = t->m[0][3];
    *y = t->m[1][3];
    *phi = atan2(t->m[1][0], t->m[0][0]);
    return 0;
}
