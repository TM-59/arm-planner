/* Forward kinematics against the closed forms (S01-S03 of docs/theory/01-forward-kinematics.md).
 * The closed forms are written out here, independently of src/kinematics.c. */
#include "../src/kinematics.h"
#include "check.h"

#include <math.h>
#include <stdint.h>

static const double PI = 3.14159265358979323846;

/* The larger of m and d, and NaN when either is NaN (fmax would drop it and let a NaN pass). */
static double worse(double m, double d)
{
    return (isnan(m) || isnan(d)) ? NAN : (d <= m ? m : d);
}

/* worse keeps a NaN held in either argument, so an error seeded with NaN for a refused call stays
 * NaN after finite values are folded in. */
static void test_worse_keeps_nan(void)
{
    CHECK(isnan(worse(NAN, 1.0)));
    CHECK(isnan(worse(1.0, NAN)));
    CHECK(worse(1.0, 2.0) == 2.0);
    CHECK(worse(2.0, 1.0) == 2.0);
}

/* splitmix64: a fixed-seed generator, uniform in [lo, hi). */
static uint64_t state = 0x9e3779b97f4a7c15u;

static double uniform(double lo, double hi)
{
    uint64_t z = (state += 0x9e3779b97f4a7c15u);
    z = (z ^ (z >> 30)) * 0xbf58476d1ce4e5b9u;
    z = (z ^ (z >> 27)) * 0x94d049bb133111ebu;
    z ^= z >> 31;
    return lo + (hi - lo) * (double)(z >> 11) / 9007199254740992.0;
}

static void fill_nan(Transform *t, int count)
{
    for (int k = 0; k < count; k++) {
        for (int i = 0; i < 4; i++) {
            for (int j = 0; j < 4; j++) {
                t[k].m[i][j] = NAN;
            }
        }
    }
}

/* The difference of two angles on the circle, in [0, pi]. */
static double angle_gap(double a, double b)
{
    return fabs(atan2(sin(a - b), cos(a - b)));
}

/* S01: the product of the four elementary motions against the closed-form matrix. */
static void test_dh_transform(void)
{
    double err = 0, ortho = 0, det = 0;
    int last_row = 0, compared = 0;
    for (int k = 0; k < 200; k++) {
        DhLink l = {uniform(-1, 1), uniform(-PI, PI), uniform(-1, 1), uniform(-PI, PI)};
        double q = uniform(-PI, PI), th = l.theta + q;
        double ct = cos(th), st = sin(th), ca = cos(l.alpha), sa = sin(l.alpha);
        const double want[4][4] = {{ct, -st * ca, st * sa, l.a * ct},
                                   {st, ct * ca, -ct * sa, l.a * st},
                                   {0, sa, ca, l.d},
                                   {0, 0, 0, 1}};
        Transform t;
        fill_nan(&t, 1);
        dh_transform(&l, q, &t);
        int finite = 1;
        for (int i = 0; i < 4; i++) {
            for (int j = 0; j < 4; j++) {
                err = worse(err, fabs(t.m[i][j] - want[i][j]));
                finite = finite && isfinite(t.m[i][j]);
            }
        }
        for (int i = 0; i < 3; i++) {
            for (int j = 0; j < 3; j++) {
                double dot = 0;
                for (int r = 0; r < 3; r++) {
                    dot += t.m[r][i] * t.m[r][j];
                }
                ortho = worse(ortho, fabs(dot - (i == j)));
            }
        }
        double(*r)[4] = t.m;
        double d = r[0][0] * (r[1][1] * r[2][2] - r[1][2] * r[2][1]) -
                   r[0][1] * (r[1][0] * r[2][2] - r[1][2] * r[2][0]) +
                   r[0][2] * (r[1][0] * r[2][1] - r[1][1] * r[2][0]);
        det = worse(det, fabs(d - 1));
        last_row += r[3][0] == 0 && r[3][1] == 0 && r[3][2] == 0 && r[3][3] == 1;
        compared += finite;
    }
    printf("  %d of 200 links compared, %d with the last row (0, 0, 0, 1)\n", compared, last_row);
    CHECK_LE(err, 1e-12);
    CHECK_LE(ortho, 1e-14);
    CHECK_LE(det, 1e-14);
    CHECK(last_row == 200);
    CHECK(compared == 200);
}

/* S02: the hand and the frame origins of a planar arm against the sums of cosines and sines. */
static void test_planar_forward_kinematics(void)
{
    double err_frames = 0, err_pose = 0, err_phi = 0;
    int compared = 0;
    for (int n = 1; n <= 6; n++) {
        for (int k = 0; k < 500; k++) {
            DhLink links[6];
            double a[6], q[6], sx[6], sy[6], angle = 0, x = 0, y = 0;
            for (int i = 0; i < n; i++) {
                a[i] = uniform(0.1, 1);
                q[i] = uniform(-PI, PI);
                links[i] = (DhLink){a[i], 0, 0, 0};
                angle += q[i];
                x += a[i] * cos(angle);
                y += a[i] * sin(angle);
                sx[i] = x;
                sy[i] = y;
            }
            Transform frames[6];
            fill_nan(frames, n);
            double px = NAN, py = NAN, phi = NAN;
            int rf = forward_kinematics(links, n, q, frames);
            int rp = planar_arm_pose(a, n, q, &px, &py, &phi);
            int finite = 1;
            for (int i = 0; i < n; i++) {
                err_frames = worse(err_frames, fabs(frames[i].m[0][3] - sx[i]));
                err_frames = worse(err_frames, fabs(frames[i].m[1][3] - sy[i]));
                err_frames = worse(err_frames, fabs(frames[i].m[2][3]));
                finite = finite && isfinite(frames[i].m[0][3]) && isfinite(frames[i].m[1][3]);
            }
            err_pose = worse(err_pose, fabs(px - x));
            err_pose = worse(err_pose, fabs(py - y));
            err_phi = worse(err_phi, angle_gap(phi, angle));
            err_phi = worse(err_phi, angle_gap(atan2(frames[n - 1].m[1][0], frames[n - 1].m[0][0]),
                                               angle));
            compared += rf == 0 && rp == 0 && finite && isfinite(px) && isfinite(py) &&
                        isfinite(phi);
        }
    }
    printf("  %d of 3000 configurations compared\n", compared);
    CHECK_LE(err_frames, 1e-12);
    CHECK_LE(err_pose, 1e-12);
    CHECK_LE(err_phi, 1e-12);
    CHECK(compared == 3000);
}

/* Distance of the hand from the base, NaN when planar_arm_pose refuses. */
static double reach(const double *a, int n, const double *q)
{
    double x = NAN, y = NAN, phi = NAN;
    if (planar_arm_pose(a, n, q, &x, &y, &phi) != 0) {
        return NAN;
    }
    return hypot(x, y);
}

/* How far r lies outside [lo, hi]; 0 inside, NaN for NaN. */
static double outside(double r, double lo, double hi)
{
    return worse(worse(0, lo - r), r - hi);
}

/* S03: the law of cosines and the annulus of the two-link arm; the bounds of a three-link arm. */
static void test_two_link_workspace(void)
{
    const double a2[2] = {1, 0.6}, a3[3] = {1, 0.3, 0.2};
    double err_cos = 0, out2 = 0, err_ends = 0, out3 = 0;
    int compared = 0;
    for (int k = 0; k < 10000; k++) {
        double q[2] = {uniform(-PI, PI), uniform(-PI, PI)};
        double r = reach(a2, 2, q);
        double law = sqrt(a2[0] * a2[0] + a2[1] * a2[1] + 2 * a2[0] * a2[1] * cos(q[1]));
        err_cos = worse(err_cos, fabs(r - law));
        out2 = worse(out2, outside(r, 0.4, 1.6));
        compared += isfinite(r) != 0;
    }
    for (int k = 0; k < 100; k++) {
        double stretched[2] = {uniform(-PI, PI), 0}, folded[2] = {uniform(-PI, PI), PI};
        err_ends = worse(err_ends, fabs(reach(a2, 2, stretched) - 1.6));
        err_ends = worse(err_ends, fabs(reach(a2, 2, folded) - 0.4));
    }
    for (int k = 0; k < 10000; k++) {
        double q[3] = {uniform(-PI, PI), uniform(-PI, PI), uniform(-PI, PI)};
        double r = reach(a3, 3, q);
        out3 = worse(out3, outside(r, 0.5, 1.5));
        compared += isfinite(r) != 0;
    }
    printf("  %d of 20000 configurations compared\n", compared);
    CHECK_LE(err_cos, 1e-12);
    CHECK_LE(out2, 1e-12);
    CHECK_LE(err_ends, 1e-12);
    CHECK_LE(out3, 1e-12);
    CHECK(compared == 20000);
}

int main(void)
{
    RUN(test_dh_transform);
    RUN(test_planar_forward_kinematics);
    RUN(test_two_link_workspace);
    RUN(test_worse_keeps_nan);
    CHECK_DONE();
}
