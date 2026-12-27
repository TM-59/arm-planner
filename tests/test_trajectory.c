/* Cubic and quintic trajectories against their boundary conditions and the closed-form profiles
 * (S10-S11 of docs/theory/05-trajectories.md). */
#include "../src/trajectory.h"
#include "check.h"
#include "helpers.h"

#include <math.h>

typedef struct {
    double p, v, a;
} State;

/* The state at t; NaN when trajectory_at refuses. */
static State at(const Trajectory *tr, double t)
{
    State s = {NAN, NAN, NAN};
    if (trajectory_at(tr, t, &s.p, &s.v, &s.a) != 0) {
        s = (State){NAN, NAN, NAN};
    }
    return s;
}

static State random_state(void)
{
    return (State){uniform(-PI, PI), uniform(-2, 2), uniform(-4, 4)};
}

/* The integrals of v and a over the whole duration by three-point Gauss-Legendre quadrature, exact for
 * the degrees 4 and 3 of a quintic. */
static State integrate(const Trajectory *tr)
{
    State sum = {0, 0, 0};
    const double node = sqrt(0.6);
    for (int k = -1; k <= 1; k++) {
        State s = at(tr, tr->duration * (1 + k * node) / 2);
        double w = tr->duration * (k == 0 ? 8.0 : 5.0) / 18;
        sum.p += w * s.v;
        sum.v += w * s.a;
    }
    return sum;
}

/* S10: a cubic meets position and velocity at both ends, and v and a are its derivatives. */
static void test_cubic_boundary(void)
{
    double ends = 0, derivative = 0;
    int compared = 0;
    for (int k = 0; k < 10000; k++) {
        State b = random_state(), e = random_state();
        double T = uniform(1, 5);
        Trajectory tr;
        compared += cubic_trajectory(b.p, b.v, e.p, e.v, T, &tr) == 0;
        State s0 = at(&tr, 0), s1 = at(&tr, T), sum = integrate(&tr);
        ends = worse(ends, worse(fabs(s0.p - b.p), fabs(s0.v - b.v)));
        ends = worse(ends, worse(fabs(s1.p - e.p), fabs(s1.v - e.v)));
        derivative = worse(derivative, worse(fabs(sum.p - (e.p - b.p)), fabs(sum.v - (e.v - b.v))));
    }
    CHECK_LE(ends, 1e-12);
    CHECK_LE(derivative, 1e-12);
    CHECK(compared == 10000);
}

/* S11: a quintic meets position, velocity and acceleration at both ends. */
static void test_quintic_boundary(void)
{
    double ends = 0, derivative = 0;
    int compared = 0;
    for (int k = 0; k < 10000; k++) {
        State b = random_state(), e = random_state();
        double T = uniform(1, 5);
        Trajectory tr;
        compared += quintic_trajectory(b.p, b.v, b.a, e.p, e.v, e.a, T, &tr) == 0;
        State s0 = at(&tr, 0), s1 = at(&tr, T), sum = integrate(&tr);
        ends = worse(ends, worse(fabs(s0.p - b.p), worse(fabs(s0.v - b.v), fabs(s0.a - b.a))));
        ends = worse(ends, worse(fabs(s1.p - e.p), worse(fabs(s1.v - e.v), fabs(s1.a - e.a))));
        derivative = worse(derivative, worse(fabs(sum.p - (e.p - b.p)), fabs(sum.v - (e.v - b.v))));
    }
    CHECK_LE(ends, 1e-12);
    CHECK_LE(derivative, 1e-12);
    CHECK(compared == 10000);
}

/* Largest |v| and |a| over 10001 times of [0, T]. */
static State peaks(const Trajectory *tr)
{
    State most = {0, 0, 0};
    for (int i = 0; i <= 10000; i++) {
        State s = at(tr, tr->duration * (i / 10000.0));
        most.v = worse(most.v, fabs(s.v));
        most.a = worse(most.a, fabs(s.a));
    }
    return most;
}

/* S10 and S11: from rest to rest over D in T, against 3 s^2 - 2 s^3 and 10 s^3 - 15 s^4 + 6 s^5, with
 * the peak velocity 3 D / 2T and 15 D / 8T and the peak acceleration 6 D / T^2 and 10 D / (sqrt(3)
 * T^2). The scan can miss a peak by the square of half its spacing. */
static void test_rest_to_rest(void)
{
    double shape = 0, peak = 0;
    int compared = 0;
    for (int k = 0; k < 100; k++) {
        double p0 = uniform(-PI, PI), D = uniform(0.1, 3), T = uniform(1, 5);
        Trajectory c, q;
        compared += cubic_trajectory(p0, 0, p0 + D, 0, T, &c) == 0 &&
                    quintic_trajectory(p0, 0, 0, p0 + D, 0, 0, T, &q) == 0;
        for (int i = 0; i <= 100; i++) {
            double s = i / 100.0;
            shape = worse(shape, fabs(at(&c, s * T).p - (p0 + D * s * s * (3 - 2 * s))));
            shape = worse(shape, fabs(at(&q, s * T).p - (p0 + D * s * s * s * (10 - s * (15 - 6 * s)))));
        }
        State mc = peaks(&c), mq = peaks(&q);
        peak = worse(peak, fabs(mc.v / (1.5 * D / T) - 1));
        peak = worse(peak, fabs(mc.a / (6 * D / (T * T)) - 1));
        peak = worse(peak, fabs(mq.v / (1.875 * D / T) - 1));
        peak = worse(peak, fabs(mq.a / (10 / sqrt(3) * D / (T * T)) - 1));
    }
    CHECK_LE(shape, 1e-12);
    CHECK_LE(peak, 1e-6);
    CHECK(compared == 100);
}

static void test_trajectory_refuses(void)
{
    Trajectory tr;
    double p, v, a;
    int refused = 0;
    refused += cubic_trajectory(0, 0, 1, 0, 0, &tr) == -1;
    refused += cubic_trajectory(0, 0, 1, 0, INFINITY, &tr) == -1;
    refused += cubic_trajectory(0, NAN, 1, 0, 1, &tr) == -1;
    refused += quintic_trajectory(0, 0, 0, 1, 0, 0, -1, &tr) == -1;
    refused += quintic_trajectory(0, 0, NAN, 1, 0, 0, 1, &tr) == -1;
    int made = cubic_trajectory(0, 0, 1, 0, 2, &tr) == 0;
    refused += trajectory_at(&tr, -0.001, &p, &v, &a) == -1;
    refused += trajectory_at(&tr, 2.001, &p, &v, &a) == -1;
    refused += trajectory_at(&tr, NAN, &p, &v, &a) == -1;
    CHECK(made && refused == 8);
}

int main(void)
{
    RUN(test_cubic_boundary);
    RUN(test_quintic_boundary);
    RUN(test_rest_to_rest);
    RUN(test_trajectory_refuses);
    CHECK_DONE();
}
