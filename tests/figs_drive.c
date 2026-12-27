/* Figures of docs/theory/06-differential-drive.md. */
#include "../src/drive.h"
#include "../src/svg.h"
#include "figs.h"
#include "helpers.h"

#include <math.h>
#include <stddef.h>

static const Drive ROBOT = {0.05, 0.3};
static double left_speed, right_speed;

static void constant(double t, double *left, double *right)
{
    (void)t;
    *left = left_speed;
    *right = right_speed;
}

/* S12: paths for four pairs of constant wheel speeds. */
static int arcs(void)
{
    enum { C = 4, N = 241, D = 13 };
    static const double speeds[C][2] = {{5, 5}, {4, 6}, {5, 3}, {1, 6}};
    static const char *colors[C] = {"#222222", "#1f77b4", "#2ca02c", "#d62728"};
    static double x[C][N], y[C][N], dx[C][D], dy[C][D];
    static char names[2 * C][64];
    const double T = 6;
    Series s[2 * C];
    for (int k = 0; k < C; k++) {
        double v, omega, worst = 0;
        left_speed = speeds[k][0];
        right_speed = speeds[k][1];
        drive_twist(&ROBOT, left_speed, right_speed, &v, &omega);
        for (int i = 0; i < N; i++) {
            double t = T * i / (N - 1);
            x[k][i] = omega != 0 ? v / omega * sin(omega * t) : v * t;
            y[k][i] = omega != 0 ? v / omega * (1 - cos(omega * t)) : 0;
        }
        for (int i = 0; i < D; i++) {
            Pose p = {0, 0, 0};
            if (i > 0 && drive_simulate(&ROBOT, constant, T * i / (D - 1), 1000 * i, &p) != 0) {
                return -1;
            }
            dx[k][i] = p.x;
            dy[k][i] = p.y;
            int j = i * (N - 1) / (D - 1);
            worst = worse(worst, hypot(p.x - x[k][j], p.y - y[k][j]));
        }
        snprintf(names[2 * k], sizeof names[0], "arc, wheels at %.0f and %.0f rad/s", left_speed,
                 right_speed);
        snprintf(names[2 * k + 1], sizeof names[0], "integrated, %.0f and %.0f rad/s", left_speed,
                 right_speed);
        s[2 * k] = (Series){names[2 * k], x[k], y[k], N, colors[k], SVG_LINE};
        s[2 * k + 1] = (Series){names[2 * k + 1], dx[k], dy[k], D, colors[k], SVG_DOTS};
        fprintf(values, "| drive-arcs.svg | wheels at %.0f and %.0f rad/s | v = %.3f m/s, omega = %.4f "
                        "rad/s; end (%.6f, %.6f) m, at most %.1e m from the arc |\n",
                left_speed, right_speed, v, omega, dx[k][D - 1], dy[k][D - 1], worst);
    }
    Chart ch = {"Paths for constant wheel speeds over 6 s", "x (m)", "y (m)", -1.5, 3, -1.1, 1.2, NULL,
                0, 5};
    return svg_plot(fig_path("drive-arcs.svg"), &ch, s, 2 * C);
}

/* The wheel speeds of tests/test_drive.c and their integrals. */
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

/* S13: the position error after 10 s against the number of readings. */
static int odometry(void)
{
    enum { D = 8 };
    static double n10[D], arc[D], old[D], gx[2][2], gy[2][2];
    const double T = 10;
    Pose truth = {0, 0, 0};
    if (drive_simulate(&ROBOT, changing, T, 40000, &truth) != 0) {
        return -1;
    }
    for (int k = 0; k < D; k++) {
        int n = 25 << k;
        Pose p = {0, 0, 0}, e = {0, 0, 0};
        double l0 = 0, r0 = 0;
        for (int i = 1; i <= n; i++) {
            double l, r, way, turn;
            rotations(T * i / n, &l, &r);
            drive_odometry(&ROBOT, l - l0, r - r0, &p);
            drive_twist(&ROBOT, l - l0, r - r0, &way, &turn);
            e.x += way * cos(e.phi);
            e.y += way * sin(e.phi);
            e.phi += turn;
            l0 = l;
            r0 = r;
        }
        n10[k] = log10(n);
        arc[k] = log10(hypot(p.x - truth.x, p.y - truth.y));
        old[k] = log10(hypot(e.x - truth.x, e.y - truth.y));
        if (k % 3 == 1) {
            fprintf(values, "| odometry.svg | %d readings in 10 s | error %.3e m with the arc, %.3e m "
                            "along the old heading |\n",
                    n, pow(10, arc[k]), pow(10, old[k]));
        }
    }
    for (int i = 0; i < 2; i++) { /* through the last points */
        gx[0][i] = gx[1][i] = i ? n10[D - 1] : n10[0];
        gy[0][i] = arc[D - 1] - 2 * (gx[0][i] - n10[D - 1]);
        gy[1][i] = old[D - 1] - (gx[1][i] - n10[D - 1]);
    }
    Series s[4] = {{"slope -2", gx[0], gy[0], 2, "#888888", SVG_LINE},
                   {"slope -1", gx[1], gy[1], 2, "#888888", SVG_LINE},
                   {"drive_odometry, along the arc", n10, arc, D, "#1f77b4", SVG_DOTS},
                   {"along the old heading", n10, old, D, "#d62728", SVG_DOTS}};
    Chart ch = {"Position error after 10 s of odometry", "log10 (readings)", "log10 (error / 1 m)", 1, 4,
                -8, 0, NULL, 0, 4};
    return svg_plot(fig_path("odometry.svg"), &ch, s, 4);
}

int figs_drive(void)
{
    return arcs() | odometry();
}
