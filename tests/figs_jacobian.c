/* Figures of docs/theory/03-jacobian.md. */
#include "../src/jacobian.h"
#include "../src/kinematics.h"
#include "../src/svg.h"
#include "figs.h"
#include "helpers.h"

#include <math.h>
#include <stddef.h>

static const double A[2] = {1, 0.7};

/* S06: the hand velocities reached with unit joint speed, at four elbow angles. */
static int ellipses(void)
{
    enum { E = 4, N = 121 };
    static const double elbow[E] = {-30, -90, -150, -175};
    static const char *colors[E] = {"#1f77b4", "#2ca02c", "#ff7f0e", "#d62728"};
    static double x[E][3], y[E][3], ex[E][N], ey[E][N];
    static char names[2 * E][48];
    const DhLink links[2] = {{A[0], 0, 0, 0}, {A[1], 0, 0, 0}};
    Series s[2 * E];
    for (int k = 0; k < E; k++) {
        double q[2] = {PI / 2, elbow[k] * PI / 180}, jx[2], jy[2];
        Transform f[2];
        if (forward_kinematics(links, 2, q, f) != 0 || planar_jacobian(A, 2, q, jx, jy) != 0) {
            return -1;
        }
        x[k][0] = y[k][0] = 0;
        for (int j = 0; j < 2; j++) {
            x[k][j + 1] = f[j].m[0][3];
            y[k][j + 1] = f[j].m[1][3];
        }
        double longest = 0, shortest = INFINITY;
        for (int i = 0; i < N; i++) {
            double t = 2 * PI * i / (N - 1);
            double vx = jx[0] * cos(t) + jx[1] * sin(t), vy = jy[0] * cos(t) + jy[1] * sin(t);
            ex[k][i] = x[k][2] + 0.25 * vx;
            ey[k][i] = y[k][2] + 0.25 * vy;
            longest = fmax(longest, hypot(vx, vy));
            shortest = fmin(shortest, hypot(vx, vy));
        }
        snprintf(names[2 * k], sizeof names[0], "arm, theta_2 = %.0f deg", elbow[k]);
        snprintf(names[2 * k + 1], sizeof names[0], "hand velocities, %.0f deg", elbow[k]);
        s[2 * k] = (Series){names[2 * k], x[k], y[k], 3, colors[k], SVG_LINE_DOTS};
        s[2 * k + 1] = (Series){names[2 * k + 1], ex[k], ey[k], N, colors[k], SVG_LINE};
        fprintf(values, "| ellipses.svg | theta_2 = %.0f deg | w = %.6f m^2 (a1 a2 sin = %.6f); fastest "
                        "%.3f and slowest %.3f m/s of %d directions |\n",
                elbow[k], manipulability(jx, jy, 2), A[0] * A[1] * fabs(sin(q[1])), longest, shortest,
                N - 1);
    }
    Chart ch = {"Hand velocities for unit joint speed", "x (m)", "y (m)", -1.6, 2.4, -0.1, 1.93, NULL, 0,
                5};
    return svg_plot(fig_path("ellipses.svg"), &ch, s, 2 * E);
}

/* S07: the manipulability against the elbow angle. */
static int elbow_sweep(void)
{
    enum { N = 361, D = 37 };
    static double lx[N], ly[N], dx[D], dy[D];
    double worst = 0;
    for (int i = 0; i < N; i++) {
        lx[i] = -180 + i;
        ly[i] = A[0] * A[1] * fabs(sin(lx[i] * PI / 180));
    }
    for (int i = 0; i < D; i++) {
        double q[2] = {0.4, (-180 + 10 * i) * PI / 180}, jx[2], jy[2];
        if (planar_jacobian(A, 2, q, jx, jy) != 0) {
            return -1;
        }
        dx[i] = -180 + 10 * i;
        dy[i] = manipulability(jx, jy, 2);
        worst = worse(worst, fabs(dy[i] - A[0] * A[1] * fabs(sin(q[1]))));
    }
    fprintf(values, "| manipulability.svg | a = (1, 0.7) m | w = %.1e m^2 at -180 deg, %.1e at 0 deg, "
                    "%.6f at 90 deg; largest distance from the closed form %.1e m^2 |\n",
            dy[0], dy[18], dy[27], worst);
    Series s[2] = {{"a1 a2 |sin(theta_2)|", lx, ly, N, "#222222", SVG_LINE},
                   {"planar_jacobian, manipulability", dx, dy, D, "#d62728", SVG_DOTS}};
    Chart ch = {"Manipulability of a two-link arm", "theta_2 (deg)", "w (m^2)", -180, 180, 0, 0.8, NULL,
                0, 4};
    return svg_plot(fig_path("manipulability.svg"), &ch, s, 2);
}

int figs_jacobian(void)
{
    return ellipses() | elbow_sweep();
}
