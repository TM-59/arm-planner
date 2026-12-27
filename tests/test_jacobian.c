/* The Jacobian of a planar arm against the derivative of the forward kinematics, and its singular
 * configurations (S06-S07 of docs/theory/03-jacobian.md). */
#include "../src/jacobian.h"
#include "../src/kinematics.h"
#include "check.h"
#include "helpers.h"

#include <math.h>

enum { NMAX = 6 };

/* The Jacobian pre-filled with NaN, so that a refusal cannot pass. */
static int jacobian(const double *a, int n, const double *q, double *jx, double *jy)
{
    for (int i = 0; i < NMAX; i++) {
        jx[i] = jy[i] = NAN;
    }
    return planar_jacobian(a, n, q, jx, jy);
}

static double manipulability_at(const double *a, int n, const double *q)
{
    double jx[NMAX], jy[NMAX];
    return jacobian(a, n, q, jx, jy) == 0 ? manipulability(jx, jy, n) : NAN;
}

/* S06: every column against the five-point central difference of the hand position. */
static void test_jacobian_is_derivative(void)
{
    const double h = 1e-3;
    double err = 0;
    int compared = 0;
    for (int n = 1; n <= NMAX; n++) {
        for (int k = 0; k < 500; k++) {
            double a[NMAX], q[NMAX], jx[NMAX], jy[NMAX];
            for (int i = 0; i < n; i++) {
                a[i] = uniform(0.1, 1);
                q[i] = uniform(-PI, PI);
            }
            int rc = jacobian(a, n, q, jx, jy);
            for (int i = 0; i < n; i++) {
                static const double weight[4] = {1, -8, 8, -1}, at[4] = {-2, -1, 1, 2};
                double dx = 0, dy = 0, qi = q[i];
                for (int p = 0; p < 4; p++) {
                    double x = NAN, y = NAN, phi;
                    q[i] = qi + at[p] * h;
                    planar_arm_pose(a, n, q, &x, &y, &phi);
                    dx += weight[p] * x / (12 * h);
                    dy += weight[p] * y / (12 * h);
                }
                q[i] = qi;
                err = worse(err, worse(fabs(jx[i] - dx), fabs(jy[i] - dy)));
            }
            compared += rc == 0;
        }
    }
    CHECK_LE(err, 1e-10);
    CHECK(compared == 3000);
}

/* S06: the closed form of the two-link arm, and w = a1 a2 |sin theta_2|. */
static void test_jacobian_two_link(void)
{
    double err = 0, err_w = 0;
    int compared = 0;
    for (int k = 0; k < 10000; k++) {
        double a[2] = {uniform(0.1, 1), uniform(0.1, 1)}, q[2] = {uniform(-PI, PI), uniform(-PI, PI)};
        double jx[NMAX], jy[NMAX], s = q[0] + q[1];
        int rc = jacobian(a, 2, q, jx, jy);
        err = worse(err, fabs(jx[0] - (-a[0] * sin(q[0]) - a[1] * sin(s))));
        err = worse(err, fabs(jx[1] - (-a[1] * sin(s))));
        err = worse(err, fabs(jy[0] - (a[0] * cos(q[0]) + a[1] * cos(s))));
        err = worse(err, fabs(jy[1] - a[1] * cos(s)));
        err_w = worse(err_w, fabs(manipulability(jx, jy, 2) - a[0] * a[1] * fabs(sin(q[1]))));
        compared += rc == 0;
    }
    CHECK_LE(err, 1e-12);
    CHECK_LE(err_w, 1e-12);
    CHECK(compared == 10000);
    double a[17] = {0}, q[17] = {0}, jx[17], jy[17];
    CHECK(planar_jacobian(a, 0, q, jx, jy) == -1 && planar_jacobian(a, 17, q, jx, jy) == -1);
}

/* det J of the two-link arm from planar_jacobian. */
static double determinant(const double a[2], double q1, double q2)
{
    double q[2] = {q1, q2}, jx[NMAX], jy[NMAX];
    return jacobian(a, 2, q, jx, jy) == 0 ? jx[0] * jy[1] - jx[1] * jy[0] : NAN;
}

/* S07: the zeros of det J found by scanning and bisecting are theta_2 = 0 and pi, and no others. */
static void test_singular_angles_two_link(void)
{
    enum { SCAN = 1000 };
    double err = 0;
    int arms = 0;
    for (int k = 0; k < 100; k++) {
        double a[2] = {uniform(0.1, 1), uniform(0.1, 1)}, q1 = uniform(-PI, PI);
        int zeros = 0;
        /* One turn that starts away from both angles, so that each lies inside a step. */
        double from = -1.2345, step = 2 * PI / SCAN;
        for (int i = 0; i < SCAN; i++) {
            double lo = from + i * step, hi = lo + step;
            double dlo = determinant(a, q1, lo), dhi = determinant(a, q1, hi);
            if (!((dlo < 0 && dhi >= 0) || (dlo >= 0 && dhi < 0))) {
                continue;
            }
            for (int b = 0; b < 60; b++) {
                double mid = (lo + hi) / 2, dmid = determinant(a, q1, mid);
                if ((dmid < 0) == (dlo < 0)) {
                    lo = mid;
                } else {
                    hi = mid;
                }
            }
            err = worse(err, zeros == 0 ? fabs(lo) : fabs(lo - PI));
            zeros++;
        }
        arms += zeros == 2;
    }
    printf("  %d of 100 arms with exactly two zeros in a turn\n", arms);
    CHECK(arms == 100);
    CHECK_LE(err, 1e-12);
}

/* S07: w vanishes for every arm with all links on one line, and is at least a quarter of the root of
 * the sum of (a_i a_j sin(phi_i - phi_j))^2 otherwise. */
static void test_singular_iff_parallel(void)
{
    double folded = 0, shortfall = -INFINITY;
    int lines = 0, compared = 0;
    for (int n = 1; n <= NMAX; n++) {
        for (int k = 0; k < 50; k++) {
            double a[NMAX], q[NMAX], q1 = uniform(-PI, PI);
            for (int i = 0; i < n; i++) {
                a[i] = uniform(0.1, 1);
            }
            for (int mask = 0; mask < 1 << (n - 1); mask++) {
                q[0] = q1;
                for (int i = 1; i < n; i++) {
                    q[i] = mask >> (i - 1) & 1 ? PI : 0;
                }
                folded = worse(folded, manipulability_at(a, n, q));
                lines++;
            }
        }
    }
    for (int n = 2; n <= NMAX; n++) {
        for (int k = 0; k < 2000; k++) {
            double a[NMAX], q[NMAX], phi[NMAX], sum = 0;
            for (int i = 0; i < n; i++) {
                a[i] = uniform(0.1, 1);
                q[i] = uniform(-PI, PI);
                phi[i] = i ? phi[i - 1] + q[i] : q[i];
                for (int j = 0; j < i; j++) {
                    sum += pow(a[i] * a[j] * sin(phi[i] - phi[j]), 2);
                }
            }
            shortfall = worse(shortfall, sqrt(sum) / 4 - manipulability_at(a, n, q));
            compared++;
        }
    }
    printf("  %d arms on a line, %d bent arms\n", lines, compared);
    CHECK_LE(folded, 1e-12);
    CHECK_LE(shortfall, 1e-12);
    CHECK(lines == 50 * 63 && compared == 10000);
}

int main(void)
{
    RUN(test_jacobian_is_derivative);
    RUN(test_jacobian_two_link);
    RUN(test_singular_angles_two_link);
    RUN(test_singular_iff_parallel);
    CHECK_DONE();
}
