/* Damped least squares against its normal equations and its bound, and the numerical inverse kinematics
 * against targets inside and outside the workspace (S08-S09 of docs/theory/04-numerical-ik.md). */
#include "../src/dls.h"
#include "../src/jacobian.h"
#include "../src/kinematics.h"
#include "check.h"
#include "helpers.h"

#include <math.h>

enum { NMAX = 6, LIMIT = 10000 };

static const double TOL = 1e-9;

/* An arm of n links between 0.1 and 1 m; returns its reach, the inner edge of its workspace in *hole. */
static double random_arm(int n, double *a, double *hole)
{
    double sum = 0, longest = 0;
    for (int i = 0; i < n; i++) {
        a[i] = uniform(0.1, 1);
        sum += a[i];
        longest = fmax(longest, a[i]);
    }
    *hole = fmax(0, 2 * longest - sum);
    return sum;
}

static void random_angles(int n, double *q)
{
    for (int i = 0; i < n; i++) {
        q[i] = uniform(-PI, PI);
    }
}

/* S08: the step solves the normal equations (J^T J + lambda^2 I) dq = J^T e and is no longer than
 * |e| / (2 lambda), at singular configurations too. */
static void test_dls_step(void)
{
    double residual = 0, excess = -INFINITY;
    int compared = 0;
    for (int k = 0; k < 10000; k++) {
        int n = 2 + k % (NMAX - 1);
        double a[NMAX], q[NMAX], jx[NMAX], jy[NMAX], dq[NMAX], hole;
        double reach = random_arm(n, a, &hole), lambda = pow(10, uniform(-2, 0));
        double t = uniform(-PI, PI), e = uniform(0.01, 1), ex = e * cos(t), ey = e * sin(t);
        random_angles(n, q);
        if (k % 2) { /* every other arm stretched or folded onto a line, or 0.001 rad from it */
            for (int i = 1; i < n; i++) {
                q[i] = (uniform(-1, 1) < 0 ? 0 : PI) + (k % 4 == 1 ? 0.001 : 0);
            }
        }
        for (int i = 0; i < NMAX; i++) {
            dq[i] = NAN;
        }
        planar_jacobian(a, n, q, jx, jy);
        int rc = dls_step(jx, jy, n, ex, ey, lambda, dq);
        double size = 0;
        for (int i = 0; i < n; i++) {
            double lhs = lambda * lambda * dq[i];
            for (int j = 0; j < n; j++) {
                lhs += (jx[i] * jx[j] + jy[i] * jy[j]) * dq[j];
            }
            residual = worse(residual, fabs(lhs - (jx[i] * ex + jy[i] * ey)) / (reach * e));
            size += dq[i] * dq[i];
        }
        excess = worse(excess, sqrt(size) * 2 * lambda / e - 1);
        compared += rc == 0;
    }
    CHECK_LE(residual, 1e-9);
    CHECK_LE(excess, 1e-9);
    CHECK(compared == 10000);
}

/* S08: the bound is attained when lambda is a singular value and e lies along its direction; without
 * damping the step is e / sigma, and a singular arm is refused. */
static void test_dls_step_bound_is_sharp(void)
{
    double sharp = 0, plain = 0;
    int compared = 0;
    for (int k = 0; k < 1000; k++) {
        double a[2] = {uniform(0.1, 1), uniform(0.1, 1)}, q[2] = {uniform(-PI, PI), uniform(0.5, 2.5)};
        double jx[2], jy[2], d1[2] = {NAN, NAN}, d0[2] = {NAN, NAN};
        planar_jacobian(a, 2, q, jx, jy);
        /* Smallest eigenvalue of J J^T = [p r; r s] and its direction. */
        double p = jx[0] * jx[0] + jx[1] * jx[1], s = jy[0] * jy[0] + jy[1] * jy[1];
        double r = jx[0] * jy[0] + jx[1] * jy[1];
        double angle = 0.5 * atan2(2 * r, p - s) + PI / 2;
        double sigma = fabs(jx[0] * jy[1] - jx[1] * jy[0]) /
                       sqrt((p + s) / 2 + hypot((p - s) / 2, r));
        int rc = dls_step(jx, jy, 2, cos(angle), sin(angle), sigma, d1);
        rc |= dls_step(jx, jy, 2, cos(angle), sin(angle), 0, d0);
        sharp = worse(sharp, fabs(hypot(d1[0], d1[1]) * 2 * sigma - 1));
        plain = worse(plain, fabs(hypot(d0[0], d0[1]) * sigma - 1));
        compared += rc == 0;
    }
    CHECK_LE(sharp, 1e-9);
    CHECK_LE(plain, 1e-9);
    CHECK(compared == 1000);
    const double jx[2] = {0, 0}, jy[2] = {2, 1}; /* two links stretched along x */
    double dq[2];
    CHECK(dls_step(jx, jy, 2, 1, 0, 0, dq) == -1);
    CHECK(dls_step(jx, jy, 2, 1, 0, 0.1, dq) == 0);
    CHECK(dls_step(jx, jy, 2, 1, 0, -0.1, dq) == -1 && dls_step(jx, jy, 2, 1, 0, NAN, dq) == -1);
    CHECK(dls_step(jx, jy, 0, 1, 0, 0.1, dq) == -1);
}

static double worst_miss, worst_distance;
static int most_steps;

/* Runs dls_ik from q and returns 1 when it reports the target reached and the hand is there. */
static int reaches(const double *a, int n, double x, double y, double *q)
{
    double hx = NAN, hy = NAN, phi, distance = NAN;
    int steps = 0;
    int rc = dls_ik(a, n, x, y, TOL, LIMIT, q, &distance, &steps);
    planar_arm_pose(a, n, q, &hx, &hy, &phi);
    double miss = hypot(hx - x, hy - y);
    worst_miss = worse(worst_miss, miss);
    most_steps = steps > most_steps ? steps : most_steps;
    return rc == 1 && miss <= TOL && fabs(miss - distance) <= 1e-12;
}

/* S09: every target of the workspace is reached: spread over the annulus, on its outer edge where the
 * arm ends up singular, and from a singular start with the target on the line of the arm. */
static void test_dls_ik_reaches(void)
{
    int spread = 0, edge = 0, line = 0;
    worst_miss = 0;
    most_steps = 0;
    for (int k = 0; k < 2000; k++) {
        int n = 2 + k % (NMAX - 1);
        double a[NMAX], q[NMAX], hole, reach = random_arm(n, a, &hole);
        double r = uniform(hole, reach), t = uniform(-PI, PI);
        random_angles(n, q);
        spread += reaches(a, n, r * cos(t), r * sin(t), q);
    }
    printf("  spread over the workspace: %d of 2000 reached, at most %d steps\n", spread, most_steps);
    most_steps = 0;
    for (int k = 0; k < 500; k++) {
        int n = 2 + k % (NMAX - 1);
        double a[NMAX], q[NMAX], hole, reach = random_arm(n, a, &hole), t = uniform(-PI, PI);
        random_angles(n, q);
        edge += reaches(a, n, reach * cos(t), reach * sin(t), q);
    }
    printf("  on the outer edge: %d of 500 reached, at most %d steps\n", edge, most_steps);
    most_steps = 0;
    for (int k = 0; k < 500; k++) {
        int n = 2 + k % (NMAX - 1);
        double a[NMAX], q[NMAX], hole, reach = random_arm(n, a, &hole);
        for (int i = 0; i < n; i++) {
            q[i] = i > 0 && uniform(-1, 1) < 0 ? PI : 0;
        }
        line += reaches(a, n, (k % 2 ? 1 : -1) * uniform(hole, reach), 0, q);
    }
    printf("  from an arm on the line of the target: %d of 500 reached, at most %d steps\n", line,
           most_steps);
    CHECK(spread == 2000);
    CHECK(edge == 500);
    CHECK(line == 500);
    CHECK_LE(worst_miss, TOL);
}

/* Runs dls_ik and returns 1 when it reports the target unreachable; the distance is compared with the
 * distance from the target to the workspace. */
static int reports(const double *a, int n, double x, double y, double *q, double gap)
{
    double distance = NAN;
    int steps = 0;
    int rc = dls_ik(a, n, x, y, TOL, LIMIT, q, &distance, &steps);
    worst_distance = worse(worst_distance, fabs(distance - gap));
    most_steps = steps > most_steps ? steps : most_steps;
    return rc == 0;
}

/* S09: targets outside the workspace are reported, with the arm at the closest point of the edge. */
static void test_dls_ik_reports_unreachable(void)
{
    int outside = 0, hollow = 0;
    worst_distance = 0;
    most_steps = 0;
    for (int k = 0; k < 1000; k++) {
        int n = 2 + k % (NMAX - 1);
        double a[NMAX], q[NMAX], hole, reach = random_arm(n, a, &hole);
        double gap = reach * pow(10, uniform(-6, 0)), t = uniform(-PI, PI);
        random_angles(n, q);
        outside += reports(a, n, (reach + gap) * cos(t), (reach + gap) * sin(t), q, gap);
    }
    printf("  beyond the reach: %d of 1000 reported, at most %d steps\n", outside, most_steps);
    most_steps = 0;
    for (int k = 0; k < 1000; k++) {
        int n = 2 + k % (NMAX - 1), longest = k % n;
        double a[NMAX], q[NMAX], hole = uniform(0.1, 1), others = 0;
        for (int i = 0; i < n; i++) {
            a[i] = uniform(0.1, 1);
            others += i == longest ? 0 : a[i];
        }
        a[longest] = others + hole;
        double r = hole * uniform(0.01, 0.999), t = uniform(-PI, PI);
        random_angles(n, q);
        hollow += reports(a, n, r * cos(t), r * sin(t), q, hole - r);
    }
    printf("  inside the hole: %d of 1000 reported, at most %d steps\n", hollow, most_steps);
    CHECK(outside == 1000);
    CHECK(hollow == 1000);
    CHECK_LE(worst_distance, 1e-9);
}

static void test_dls_ik_refuses(void)
{
    const double good[2] = {1, 0.5}, zero[2] = {1, 0};
    double q[2] = {0.1, 0.2}, bad[2] = {0.1, NAN}, d;
    int s, refused = 0;
    refused += dls_ik(good, 0, 1, 0, TOL, LIMIT, q, &d, &s) == -1;
    refused += dls_ik(good, 17, 1, 0, TOL, LIMIT, q, &d, &s) == -1;
    refused += dls_ik(zero, 2, 1, 0, TOL, LIMIT, q, &d, &s) == -1;
    refused += dls_ik(good, 2, NAN, 0, TOL, LIMIT, q, &d, &s) == -1;
    refused += dls_ik(good, 2, 1, 0, 0, LIMIT, q, &d, &s) == -1;
    refused += dls_ik(good, 2, 1, 0, TOL, LIMIT, bad, &d, &s) == -1;
    CHECK(refused == 6);
    CHECK(dls_ik(good, 2, 0, 1, TOL, 1, q, &d, &s) == -2 && s == 1);
}

int main(void)
{
    RUN(test_dls_step);
    RUN(test_dls_step_bound_is_sharp);
    RUN(test_dls_ik_reaches);
    RUN(test_dls_ik_reports_unreachable);
    RUN(test_dls_ik_refuses);
    CHECK_DONE();
}
