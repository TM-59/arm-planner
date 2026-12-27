/* Figures of docs/theory/05-trajectories.md. */
#include "../src/svg.h"
#include "../src/trajectory.h"
#include "figs.h"

#include <math.h>
#include <stddef.h>

/* S10: cubics from 0 to 1 rad in 2 s with three pairs of end velocities. */
static int cubic(void)
{
    enum { N = 201, C = 3 };
    static const double ends[C][2] = {{0, 0}, {2, 0}, {-1, 2}};
    static const char *colors[C] = {"#1f77b4", "#2ca02c", "#ff7f0e"};
    static double x[C][N], y[C][N], tx[2][3 * C], ty[2][3 * C],
        px[2] = {0, 2}, py[2] = {0, 1};
    static char names[C][48];
    Series s[C + 3];
    for (int k = 0; k < C; k++) {
        Trajectory tr;
        double a, v, miss = 0;
        if (cubic_trajectory(0, ends[k][0], 1, ends[k][1], 2, &tr) != 0) {
            return -1;
        }
        double speed = 0;
        for (int i = 0; i < N; i++) {
            x[k][i] = 2.0 * i / (N - 1);
            trajectory_at(&tr, x[k][i], &y[k][i], &v, &a);
            speed = fmax(speed, fabs(v));
            if (i == 0 || i == N - 1) {
                miss = fmax(miss, fmax(fabs(y[k][i] - py[i > 0]), fabs(v - ends[k][i > 0])));
            }
        }
        for (int e = 0; e < 2; e++) {
            /* Out along the tangent and back through the end point, so that one line shows all. */
            double dt = 0.15 / hypot(1, ends[k][e]);
            for (int j = 0; j < 3; j++) {
                double way = j == 0 ? -dt : j == 1 ? dt : 0;
                tx[e][3 * k + j] = px[e] + way;
                ty[e][3 * k + j] = py[e] + way * ends[k][e];
            }
        }
        snprintf(names[k], sizeof names[0], "v0 = %.0f, v1 = %.0f rad/s", ends[k][0], ends[k][1]);
        s[k] = (Series){names[k], x[k], y[k], N, colors[k], SVG_LINE};
        fprintf(values, "| cubic.svg | %s | ends met within %.1e; largest speed %.4f rad/s |\n", names[k],
                miss, speed);
    }
    s[C] = (Series){"prescribed velocity, start", tx[0], ty[0], 3 * C, "#888888", SVG_LINE};
    s[C + 1] = (Series){"prescribed velocity, end", tx[1], ty[1], 3 * C, "#888888", SVG_LINE};
    s[C + 2] = (Series){"prescribed position", px, py, 2, "#222222", SVG_DOTS};
    Chart ch = {"Cubic trajectories from 0 to 1 rad in 2 s", "t (s)", "p (rad)", -0.2, 2.2, -0.5, 1.5,
                NULL, 0, 4};
    return svg_plot(fig_path("cubic.svg"), &ch, s, C + 3);
}

/* S11: the acceleration of the cubic and the quintic from rest to rest. */
static int quintic(void)
{
    enum { N = 201 };
    static double x[N], c[N], q[N];
    Trajectory tc, tq;
    if (cubic_trajectory(0, 0, 1, 0, 1, &tc) != 0 || quintic_trajectory(0, 0, 0, 1, 0, 0, 1, &tq) != 0) {
        return -1;
    }
    double peak[2] = {0, 0}, speed[2] = {0, 0};
    for (int i = 0; i < N; i++) {
        double p, vc, vq;
        x[i] = (double)i / (N - 1);
        trajectory_at(&tc, x[i], &p, &vc, &c[i]);
        trajectory_at(&tq, x[i], &p, &vq, &q[i]);
        peak[0] = fmax(peak[0], fabs(c[i]));
        peak[1] = fmax(peak[1], fabs(q[i]));
        speed[0] = fmax(speed[0], vc);
        speed[1] = fmax(speed[1], vq);
    }
    fprintf(values, "| quintic.svg | cubic, 1 rad in 1 s from rest to rest | acceleration %.4f at the "
                    "start, at most %.4f rad/s^2; speed at most %.4f rad/s |\n",
            c[0], peak[0], speed[0]);
    fprintf(values, "| quintic.svg | quintic, 1 rad in 1 s from rest to rest | acceleration %.4f at the "
                    "start, at most %.4f rad/s^2 (10 / sqrt(3) = %.4f); speed at most %.4f rad/s |\n",
            q[0], peak[1], 10 / sqrt(3), speed[1]);
    Series s[2] = {{"cubic", x, c, N, "#1f77b4", SVG_LINE}, {"quintic", x, q, N, "#d62728", SVG_LINE}};
    Chart ch = {"Acceleration from rest to rest", "t (s)", "acceleration (rad/s^2)", 0, 1, -8, 8, NULL, 0,
                4};
    return svg_plot(fig_path("quintic.svg"), &ch, s, 2);
}

int figs_trajectory(void)
{
    return cubic() | quintic();
}
