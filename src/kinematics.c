/* Stubs: the model is not written yet, so every check against theory fails. */
#include "kinematics.h"

#include <math.h>

void transform_mul(const Transform *a, const Transform *b, Transform *out)
{
    (void)a;
    (void)b;
    (void)out;
}

void dh_transform(const DhLink *link, double q, Transform *out)
{
    (void)link;
    (void)q;
    (void)out;
}

int forward_kinematics(const DhLink *links, int n, const double *q, Transform *frames)
{
    (void)links;
    (void)n;
    (void)q;
    (void)frames;
    return -1;
}

int planar_arm_pose(const double *a, int n, const double *q, double *x, double *y, double *phi)
{
    (void)a;
    (void)n;
    (void)q;
    (void)x;
    (void)y;
    (void)phi;
    return -1;
}
