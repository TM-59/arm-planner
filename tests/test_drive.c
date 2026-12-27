/* A differential-drive robot against the circular arc, and its odometry (S12-S13 of
 * docs/theory/06-differential-drive.md). */
#include "../src/drive.h"
#include "check.h"
#include "helpers.h"

#include <math.h>

static double left_speed, right_speed;

static void constant(double t, double *left, double *right)
{
    (void)t;
    *left = left_speed;
    *right = right_speed;
}

static Drive random_drive(void)
{
    return (Drive){uniform(0.03, 0.1), uniform(0.2, 0.6)};
}

static Pose random_pose(void)
{
    return (Pose){uniform(-1, 1), uniform(-1, 1), uniform(-PI, PI)};
}

/* The pose after t on the arc of radius R = v / omega, written out from the wheel speeds. */
static Pose arc(const Drive *d, Pose p, double left, double right, double t)
{
    double omega = d->radius * (right - left) / d->track;
    double radius = d->track / 2 * (right + left) / (right - left), phi = p.phi + omega * t;
    return (Pose){p.x + radius * (sin(phi) - sin(p.phi)), p.y - radius * (cos(phi) - cos(p.phi)), phi};
}

static double gap(Pose a, Pose b)
{
    return worse(hypot(a.x - b.x, a.y - b.y), fabs(a.phi - b.phi));
}

/* S12: the integrated pose of a robot with constant wheel speeds against the arc, a straight line and
 * a turn on the spot. */
static void test_drive_arc(void)
{
    double err_arc = 0, err_line = 0, err_spot = 0;
    int compared = 0;
    for (int k = 0; k < 500; k++) {
        Drive d = random_drive();
        Pose start = random_pose(), p = start;
        left_speed = uniform(-10, 10);
        right_speed = uniform(-10, 10);
        if (fabs(right_speed - left_speed) < 0.01) {
            right_speed += 0.02; /* the straight line has its own case */
        }
        int rc = drive_simulate(&d, constant, 5, 5000, &p);
        err_arc = worse(err_arc, gap(p, arc(&d, start, left_speed, right_speed, 5)));

        double s = d.radius * left_speed * 5;
        right_speed = left_speed;
        p = start;
        rc |= drive_simulate(&d, constant, 5, 5000, &p);
        err_line = worse(err_line, gap(p, (Pose){start.x + s * cos(start.phi),
                                                 start.y + s * sin(start.phi), start.phi}));

        right_speed = -left_speed;
        p = start;
        rc |= drive_simulate(&d, constant, 5, 5000, &p);
        err_spot = worse(err_spot, gap(p, (Pose){start.x, start.y, start.phi - 2 * s / d.track}));
        compared += rc == 0;
    }
    CHECK_LE(err_arc, 1e-10);
    CHECK_LE(err_line, 1e-10);
    CHECK_LE(err_spot, 1e-10);
    CHECK(compared == 500);
}

/* S12: wheel speeds to twist against each wheel's own ground speed, and back. */
static void test_drive_twist(void)
{
    double err = 0, back = 0;
    for (int k = 0; k < 1000; k++) {
        Drive d = random_drive();
        double l = uniform(-10, 10), r = uniform(-10, 10), v, w, l2, r2;
        drive_twist(&d, l, r, &v, &w);
        /* A point at +-track / 2 beside the midpoint moves at v +- omega track / 2. */
        err = worse(err, worse(fabs(v - w * d.track / 2 - d.radius * l),
                               fabs(v + w * d.track / 2 - d.radius * r)));
        drive_wheels(&d, v, w, &l2, &r2);
        back = worse(back, worse(fabs(l2 - l), fabs(r2 - r)));
    }
    CHECK_LE(err, 1e-12);
    CHECK_LE(back, 1e-12);
}

/* S13: at constant wheel speeds one odometry update is exact, however long the interval, and a tiny
 * difference between the wheels does not spoil it. */
static void test_odometry_exact_on_arcs(void)
{
    double one = 0, many = 0, nearly = 0;
    for (int k = 0; k < 1000; k++) {
        Drive d = random_drive();
        Pose start = random_pose(), p = start, q = start, s = start;
        double l = uniform(-10, 10), r = uniform(-10, 10), t = uniform(0.1, 10);
        if (fabs(r - l) < 0.01) {
            r += 0.02;
        }
        Pose want = arc(&d, start, l, r, t);
        drive_odometry(&d, l * t, r * t, &p);
        one = worse(one, gap(p, want));
        for (int i = 0; i < 10; i++) {
            drive_odometry(&d, l * t / 10, r * t / 10, &q);
        }
        many = worse(many, gap(q, want));
        /* Turning by 1e-13 rad moves the end of the line by less than 1e-12 m. */
        double turn = 1e-13 * d.track / d.radius, way = d.radius * l * t;
        drive_odometry(&d, l * t, l * t + turn, &s);
        nearly = worse(nearly, gap(s, (Pose){start.x + way * cos(start.phi),
                                             start.y + way * sin(start.phi), start.phi}));
    }
    CHECK_LE(one, 1e-11);
    CHECK_LE(many, 1e-11);
    CHECK_LE(nearly, 2e-12);
}

/* Wheel speeds that change, and the rotations they add up to from 0 to t. */
static void changing(double t, double *left, double *right)
{
    *left = 6 + 2 * sin(1.3 * t);
    *right = 7 + 3 * cos(0.9 * t);
}

static void rotations(double t, double *left, double *right)
{
    *left = 6 * t + 2 / 1.3 * (1 - cos(1.3 * t));
    *right = 7 * t + 3 / 0.9 * sin(0.9 * t);
}

/* S13: at changing speeds the error of the odometry falls with the square of the interval. */
static void test_odometry_order(void)
{
    const Drive d = {0.05, 0.3};
    const double T = 10;
    Pose truth = {0, 0, 0}, coarse = {0, 0, 0};
    int rc = drive_simulate(&d, changing, T, 40000, &truth);
    rc |= drive_simulate(&d, changing, T, 20000, &coarse);
    double worst_order = 0, before = 0;
    for (int n = 200; n <= 3200; n *= 2) {
        Pose p = {0, 0, 0};
        double l0 = 0, r0 = 0;
        for (int i = 1; i <= n; i++) {
            double l, r;
            rotations(T * i / n, &l, &r);
            drive_odometry(&d, l - l0, r - r0, &p);
            l0 = l;
            r0 = r;
        }
        double e = hypot(p.x - truth.x, p.y - truth.y);
        if (n > 200) {
            double order = log2(before / e);
            printf("  %d readings: error %.3e m, order %.4f\n", n, e, order);
            worst_order = worse(worst_order, fabs(order - 2));
        } else {
            printf("  %d readings: error %.3e m\n", n, e);
        }
        before = e;
    }
    CHECK(rc == 0);
    CHECK_LE(gap(truth, coarse), 1e-10);
    CHECK_LE(worst_order, 0.05);
}

static void test_drive_refuses(void)
{
    const Drive good = {0.05, 0.3}, flat = {0, 0.3}, narrow = {0.05, -1};
    Pose p = {0, 0, 0};
    left_speed = right_speed = 1;
    int refused = 0;
    refused += drive_simulate(&flat, constant, 1, 10, &p) == -1;
    refused += drive_simulate(&narrow, constant, 1, 10, &p) == -1;
    refused += drive_simulate(&good, constant, 0, 10, &p) == -1;
    refused += drive_simulate(&good, constant, NAN, 10, &p) == -1;
    refused += drive_simulate(&good, constant, 1, 0, &p) == -1;
    CHECK(refused == 5 && p.x == 0);
    CHECK(drive_simulate(&good, constant, 1, 10, &p) == 0);
}

int main(void)
{
    RUN(test_drive_arc);
    RUN(test_drive_twist);
    RUN(test_odometry_exact_on_arcs);
    RUN(test_odometry_order);
    RUN(test_drive_refuses);
    CHECK_DONE();
}
