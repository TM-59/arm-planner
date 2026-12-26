/* Forward kinematics by Denavit-Hartenberg transforms. */
#ifndef KINEMATICS_H
#define KINEMATICS_H

/* A homogeneous transform: m[row][column], acting on column vectors (x, y, z, 1). */
typedef struct {
    double m[4][4];
} Transform;

/* Standard Denavit-Hartenberg parameters of one link with a revolute joint. */
typedef struct {
    double a;     /* link length along x_i, m */
    double alpha; /* link twist about x_i, rad */
    double d;     /* link offset along z_(i-1), m */
    double theta; /* joint angle offset about z_(i-1), rad; the joint variable is added to it */
} DhLink;

/* out = a b (out may be a or b). */
void transform_mul(const Transform *a, const Transform *b, Transform *out);

/* The transform A = Rz(theta + q) Tz(d) Tx(a) Rx(alpha) of one link at the joint value q, built as
 * the product of the four elementary transforms. */
void dh_transform(const DhLink *link, double q, Transform *out);

/* The partial products frames[i] = A_1 ... A_(i+1), i = 0..n-1, at the joint values q; frames[n-1]
 * is the pose of the last frame. Returns 0, or -1 when n < 1. */
int forward_kinematics(const DhLink *links, int n, const double *q, Transform *frames);

/* The hand position (x, y) and direction phi of the planar arm with link lengths a[0..n-1] at the
 * joint angles q, from the Denavit-Hartenberg transforms with alpha = d = 0 and no offsets.
 * Returns 0, or -1 when n < 1 or n > 16. */
int planar_arm_pose(const double *a, int n, const double *q, double *x, double *y, double *phi);

#endif
