/* Figures of docs/theory/04-numerical-ik.md. */
#include "../src/dls.h"
#include "../src/jacobian.h"
#include "../src/svg.h"
#include "figs.h"
#include "helpers.h"

#include <math.h>
#include <stddef.h>

/* S08: the joint step per metre of error along the arm, close to the stretched pose. */
static int step_length(void)
{
    enum { N = 401, L = 3 };
    static const double lambda[L] = {0, 0.05, 0.1}, a[2] = {1, 0.7};
    static const char *names[L] = {"no damping", "lambda = 0.05 m", "lambda = 0.1 m"};
    static const char *colors[L] = {"#222222", "#1f77b4", "#d62728"};
    static double x[L][N], y[L][N];
    Series s[L];
    for (int k = 0; k < L; k++) {
        int count = 0;
        double peak = 0, at = 0;
        for (int i = 0; i < N; i++) {
            double deg = -60 + 120.0 * i / (N - 1), q[2] = {0, deg * PI / 180}, jx[2], jy[2], dq[2];
            planar_jacobian(a, 2, q, jx, jy);
            /* The error points from the base to the hand. */
            double hx = jy[0], hy = -jx[0], r = hypot(hx, hy);
            if (dls_step(jx, jy, 2, hx / r, hy / r, lambda[k], dq) != 0) {
                continue; /* singular and undamped */
            }
            x[k][count] = deg;
            y[k][count] = hypot(dq[0], dq[1]);
            if (y[k][count] > peak) {
                peak = y[k][count];
                at = fabs(deg);
            }
            count++;
        }
        s[k] = (Series){names[k], x[k], y[k], count, colors[k], SVG_LINE};
        if (lambda[k] > 0) {
            fprintf(values, "| dls-step.svg | %s | longest step %.3f rad per m at %.1f deg, bound 1 / (2 "
                            "lambda) = %.0f |\n",
                    names[k], peak, at, 1 / (2 * lambda[k]));
        } else {
            fprintf(values, "| dls-step.svg | %s | %d of %d angles solved, longest step %.1f rad per m at "
                            "%.1f deg |\n",
                    names[k], count, N, peak, at);
        }
    }
    Chart ch = {"Joint step for an error along the arm", "theta_2 (deg)", "step (rad per m)", -60, 60, 0,
                24, NULL, 0, 6};
    return svg_plot(fig_path("dls-step.svg"), &ch, s, L);
}

/* S09: the distance from the target against the number of steps. */
static int convergence(void)
{
    enum { N = 41, T = 3 };
    static const double a[3] = {1, 0.7, 0.4}, r[T] = {1.2, 2.1, 2.6}, angle = 2;
    static const char *names[T] = {"inside, r = 1.2 m", "on the edge, r = 2.1 m",
                                   "outside, r = 2.6 m"};
    static const char *colors[T] = {"#1f77b4", "#2ca02c", "#d62728"};
    static double x[T][N], y[T][N];
    Series s[T];
    for (int k = 0; k < T; k++) {
        int count = 0, steps = 0, rc = -2;
        double d = 0;
        while (count < N && rc == -2) {
            double q[3] = {0.3, 0.8, -0.5};
            rc = dls_ik(a, 3, r[k] * cos(angle), r[k] * sin(angle), 1e-9, count, q, &d, &steps);
            if (rc == -1) {
                return -1;
            }
            x[k][count] = count;
            y[k][count] = log10(d);
            count++;
        }
        s[k] = (Series){names[k], x[k], y[k], count, colors[k], SVG_LINE_DOTS};
        double q[3] = {0.3, 0.8, -0.5};
        rc = dls_ik(a, 3, r[k] * cos(angle), r[k] * sin(angle), 1e-9, 10000, q, &d, &steps);
        fprintf(values, "| dls-convergence.svg | %s | %s after %d steps, distance %.12f m |\n", names[k],
                rc == 1 ? "reached" : rc == 0 ? "out of reach" : "not settled", steps, d);
    }
    Chart ch = {"Distance from the target", "steps tried", "log10 (d / 1 m)", 0, 40, -12, 3, NULL, 0, 5};
    return svg_plot(fig_path("dls-convergence.svg"), &ch, s, T);
}

int figs_dls(void)
{
    return step_length() | convergence();
}
