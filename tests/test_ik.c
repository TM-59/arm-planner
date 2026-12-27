/* Closed-form inverse kinematics of the two-link arm (S04-S05 of
 * docs/theory/02-inverse-kinematics.md). The hand is computed by planar_arm_pose, which knows nothing
 * of src/ik.c. */
#include "../src/ik.h"
#include "../src/kinematics.h"
#include "check.h"
#include "helpers.h"

#include <math.h>

/* Distance between the hand at q and the target (x, y); NaN when planar_arm_pose refuses. */
static double miss(const double a[2], const double q[2], double x, double y)
{
    double hx = NAN, hy = NAN, phi = NAN;
    if (planar_arm_pose(a, 2, q, &hx, &hy, &phi) != 0) {
        return NAN;
    }
    return hypot(hx - x, hy - y);
}

/* A target at distance r from the base in a random direction. */
static int solve_at(const double a[2], double r, double *x, double *y, double q[2][2])
{
    double t = uniform(-PI, PI);
    *x = r * cos(t);
    *y = r * sin(t);
    q[0][0] = q[0][1] = q[1][0] = q[1][1] = NAN;
    return two_link_ik(a, *x, *y, q);
}

/* S04: forward kinematics of both solutions returns the target, over the whole annulus. */
static void test_ik_returns_target(void)
{
    double err = 0;
    int compared = 0;
    for (int k = 0; k < 10000; k++) {
        double a[2] = {uniform(0.1, 1), uniform(0.1, 1)}, x, y, q[2][2];
        double r = uniform(fabs(a[0] - a[1]), a[0] + a[1]);
        int n = solve_at(a, r, &x, &y, q);
        for (int s = 0; s < 2; s++) {
            err = worse(err, miss(a, q[s], x, y));
        }
        compared += n == 2 && q[0][1] > 0 && q[0][1] < PI && q[1][1] < 0 && q[1][1] > -PI;
    }
    printf("  %d of 10000 targets with two solutions, one with each sign of the elbow\n", compared);
    CHECK_LE(err, 1e-12);
    CHECK(compared == 10000);
}

/* S04: the solution with the sign of theta_2 is the configuration the target was made from. */
static void test_ik_recovers_angles(void)
{
    double err = 0;
    int compared = 0;
    for (int k = 0; k < 10000; k++) {
        double a[2] = {uniform(0.1, 1), uniform(0.1, 1)}, x = NAN, y = NAN, phi;
        double q0[2] = {uniform(-PI, PI), uniform(0.1, PI - 0.1)}, q[2][2] = {{NAN, NAN}, {NAN, NAN}};
        int s = k % 2; /* half of the elbows bent the other way */
        q0[1] = s ? -q0[1] : q0[1];
        planar_arm_pose(a, 2, q0, &x, &y, &phi);
        if (hypot(x, y) < 0.05) {
            continue; /* the direction of a target at the base is undefined */
        }
        int n = two_link_ik(a, x, y, q);
        err = worse(err, worse(angle_gap(q[s][0], q0[0]), angle_gap(q[s][1], q0[1])));
        compared += n == 2;
    }
    printf("  %d configurations recovered\n", compared);
    CHECK_LE(err, 1e-12);
    CHECK(compared > 9000);
}

/* S05: the two arms are mirror images in the line from the base to the hand. */
static void test_ik_solutions_mirror(void)
{
    double err = 0;
    int compared = 0;
    for (int k = 0; k < 10000; k++) {
        double a[2] = {uniform(0.1, 1), uniform(0.1, 1)}, x, y, q[2][2];
        double lo = fabs(a[0] - a[1]), hi = a[0] + a[1];
        double r = uniform(lo + 0.05 * (hi - lo), hi);
        int n = solve_at(a, r, &x, &y, q);
        double ex = a[0] * cos(q[0][0]), ey = a[0] * sin(q[0][0]);
        double along = (ex * x + ey * y) / (r * r); /* foot of the elbow on the line, over r */
        double mx = 2 * along * x - ex, my = 2 * along * y - ey;
        err = worse(err, hypot(a[0] * cos(q[1][0]) - mx, a[0] * sin(q[1][0]) - my));
        err = worse(err, angle_gap(q[0][1], -q[1][1]));
        compared += n == 2;
    }
    CHECK_LE(err, 1e-12);
    CHECK(compared == 10000);
}

/* S05: two solutions inside the annulus, one on its edge, none outside. */
static void test_ik_solution_count(void)
{
    static const struct {
        double a[2], x, y;
        int count;
    } exact[8] = {
        {{1, 0.5}, 1.5, 0, 1},   {{1, 0.5}, 0, -1.5, 1}, {{1, 0.5}, 0, 0.5, 1}, {{1, 0.5}, 1, 0, 2},
        {{0.5, 1}, -0.5, 0, 1},  {{1, 0.5}, 0, 0, 0},    {{1, 1}, 0, 0, 1},     {{3, 4}, 0, 5, 2},
    };
    double edge = 0, merge = 0;
    int counted = 0, inside = 0, on_edge = 0, outside = 0, refused = 0;
    for (int k = 0; k < 8; k++) {
        double q[2][2] = {{NAN, NAN}, {NAN, NAN}};
        int n = two_link_ik(exact[k].a, exact[k].x, exact[k].y, q);
        counted += n == exact[k].count;
        for (int s = 0; s < 2 && exact[k].count > 0; s++) {
            edge = worse(edge, miss(exact[k].a, q[s], exact[k].x, exact[k].y));
        }
    }
    for (int k = 0; k < 1000; k++) {
        double a[2] = {uniform(0.1, 1), uniform(0.1, 1)}, x, y, q[2][2];
        double lo = fabs(a[0] - a[1]), hi = a[0] + a[1];
        inside += solve_at(a, lo + 1e-9 * hi, &x, &y, q) == 2;
        inside += solve_at(a, hi - 1e-9 * hi, &x, &y, q) == 2;
        outside += lo > 1e-3 && solve_at(a, lo - 1e-9 * hi, &x, &y, q) != 0;
        outside += solve_at(a, hi + 1e-9 * hi, &x, &y, q) != 0;
        /* On the edge up to the rounding of the target: one solution, or two that nearly touch. */
        int n = solve_at(a, hi, &x, &y, q);
        on_edge += n == 1 || n == 2;
        edge = worse(edge, worse(miss(a, q[0], x, y), miss(a, q[1], x, y)));
        merge = worse(merge, worse(angle_gap(q[0][1], 0), angle_gap(q[1][1], 0)));
    }
    const double good[2] = {1, 0.5}, zero[2] = {1, 0}, negative[2] = {-1, 0.5}, nan[2] = {1, NAN};
    double q[2][2];
    refused += two_link_ik(zero, 1, 0, q) == -1;
    refused += two_link_ik(negative, 1, 0, q) == -1;
    refused += two_link_ik(nan, 1, 0, q) == -1;
    refused += two_link_ik(good, NAN, 0, q) == -1;
    refused += two_link_ik(good, 0, INFINITY, q) == -1;
    printf("  %d of 8 exact targets counted, %d of 2000 just inside, %d of 1000 on the edge, %d wrong "
           "outside, %d of 5 refused\n", counted, inside, on_edge, outside, refused);
    CHECK(counted == 8);
    CHECK(inside == 2000);
    CHECK(on_edge == 1000);
    CHECK(outside == 0);
    CHECK(refused == 5);
    CHECK_LE(edge, 1e-12);
    CHECK_LE(merge, 1e-6);
}

int main(void)
{
    RUN(test_ik_returns_target);
    RUN(test_ik_recovers_angles);
    RUN(test_ik_solutions_mirror);
    RUN(test_ik_solution_count);
    CHECK_DONE();
}
