/* Figures of docs/theory/02-inverse-kinematics.md. */
#include "../src/ik.h"
#include "../src/kinematics.h"
#include "../src/svg.h"
#include "figs.h"
#include "helpers.h"

#include <math.h>
#include <stddef.h>

static const double A[2] = {1, 0.7};

/* S04: both poses at three targets. Each series is one line from the base to a target and back, so
 * that it appears once in the legend. */
static int poses(void)
{
    enum { T = 3, P = 5 * T };
    static const double target[T][2] = {{1.2, 0.5}, {-0.9, 0.7}, {0.3, -0.8}};
    static double x[2][P], y[2][P], tx[T], ty[T];
    const DhLink links[2] = {{A[0], 0, 0, 0}, {A[1], 0, 0, 0}};
    for (int t = 0; t < T; t++) {
        double q[2][2];
        tx[t] = target[t][0];
        ty[t] = target[t][1];
        if (two_link_ik(A, tx[t], ty[t], q) != 2) {
            return -1;
        }
        for (int k = 0; k < 2; k++) {
            Transform f[2];
            if (forward_kinematics(links, 2, q[k], f) != 0) {
                return -1;
            }
            double *px = &x[k][5 * t], *py = &y[k][5 * t];
            px[0] = py[0] = px[4] = py[4] = 0;
            px[1] = px[3] = f[0].m[0][3];
            py[1] = py[3] = f[0].m[1][3];
            px[2] = f[1].m[0][3];
            py[2] = f[1].m[1][3];
            fprintf(values, "| ik-poses.svg | target (%.1f, %.1f) m, elbow angle %s 0 | q = (%.6f, "
                            "%.6f) rad, hand %.1e m from the target |\n",
                    tx[t], ty[t], k == 0 ? ">" : "<", q[k][0], q[k][1],
                    hypot(px[2] - tx[t], py[2] - ty[t]));
        }
    }
    Series s[3] = {{"elbow angle > 0", x[0], y[0], P, "#1f77b4", SVG_LINE_DOTS},
                   {"elbow angle < 0", x[1], y[1], P, "#ff7f0e", SVG_LINE_DOTS},
                   {"target", tx, ty, T, "#222222", SVG_DOTS}};
    Chart ch = {"Two solutions for each target", "x (m)", "y (m)", -2.4, 2.4, -1.2, 1.2, NULL, 0, 6};
    return svg_plot(fig_path("ik-poses.svg"), &ch, s, 3);
}

/* S05: the elbow angle of both solutions against the distance of the target. */
static int branches(void)
{
    enum { N = 201, D = 29 };
    static double lr[N], lt[N], dr[2 * D], dt[2 * D];
    for (int i = 0; i < N; i++) {
        double t = -PI + 2 * PI * i / (N - 1);
        lr[i] = sqrt(A[0] * A[0] + A[1] * A[1] + 2 * A[0] * A[1] * cos(t));
        lt[i] = t * 180 / PI;
    }
    double worst = 0;
    for (int i = 0; i < D; i++) {
        double r = 0.3 + 1.4 * i / (D - 1), q[2][2];
        if (two_link_ik(A, r, 0, q) < 1) {
            return -1;
        }
        for (int k = 0; k < 2; k++) {
            dr[2 * i + k] = r;
            dt[2 * i + k] = q[k][1] * 180 / PI;
            double law = sqrt(A[0] * A[0] + A[1] * A[1] + 2 * A[0] * A[1] * cos(q[k][1]));
            worst = worse(worst, fabs(law - r));
        }
    }
    fprintf(values, "| ik-branches.svg | a = (1, 0.7) m, %d distances from 0.3 to 1.7 m | largest "
                    "distance from r(theta_2) %.1e m |\n",
            D, worst);
    Series s[2] = {{"law of cosines, r(theta_2)", lr, lt, N, "#222222", SVG_LINE},
                   {"two_link_ik, both solutions", dr, dt, 2 * D, "#d62728", SVG_DOTS}};
    Chart ch = {"Elbow angle against the distance of the target", "r (m)", "theta_2 (deg)", 0, 2, -200,
                200, NULL, 0, 4};
    return svg_plot(fig_path("ik-branches.svg"), &ch, s, 2);
}

int figs_ik(void)
{
    return poses() | branches();
}
