/* Regenerates the figures of docs/theory and the measured values quoted there:
 *   ./theory_figs docs/theory/figures
 * The figures of docs/theory/01-forward-kinematics.md are here, those of the other pages in
 * tests/figs_<model>.c. Every value is computed by the models of src/; nothing is drawn by hand. */
#include "../src/kinematics.h"
#include "../src/svg.h"
#include "figs.h"

#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

static char dir[512];
FILE *values;
static const double PI = 3.14159265358979323846;
static const double A[3] = {1, 0.7, 0.4};
static const char *colors[4] = {"#1f77b4", "#ff7f0e", "#2ca02c", "#d62728"};

const char *fig_path(const char *name)
{
    static char buf[600];
    snprintf(buf, sizeof buf, "%s/%s", dir, name);
    return buf;
}

static double rad(double deg)
{
    return deg * PI / 180;
}

/* The base and the frame origins of the three-link planar arm at q, from forward_kinematics. */
static int origins(const double *q, double *x, double *y, Transform *frames)
{
    DhLink links[3];
    for (int i = 0; i < 3; i++) {
        links[i] = (DhLink){A[i], 0, 0, 0};
    }
    if (forward_kinematics(links, 3, q, frames) != 0) {
        return -1;
    }
    x[0] = y[0] = 0;
    for (int i = 0; i < 3; i++) {
        x[i + 1] = frames[i].m[0][3];
        y[i + 1] = frames[i].m[1][3];
    }
    return 0;
}

/* S01: the frames of the arm at q = (30, 45, -60) degrees. */
static int frames_figure(void)
{
    static double x[4], y[4], ax[3][2], ay[3][2];
    static char names[4][64];
    const double q[3] = {rad(30), rad(45), rad(-60)};
    Transform f[3];
    Series s[4];
    if (origins(q, x, y, f) != 0) {
        return -1;
    }
    s[0] = (Series){"links and frame origins", x, y, 4, colors[0], SVG_LINE_DOTS};
    for (int i = 0; i < 3; i++) {
        ax[i][0] = x[i + 1];
        ay[i][0] = y[i + 1];
        ax[i][1] = x[i + 1] + 0.25 * f[i].m[0][0];
        ay[i][1] = y[i + 1] + 0.25 * f[i].m[1][0];
        snprintf(names[i + 1], sizeof names[0], "x axis of frame %d", i + 1);
        s[i + 1] = (Series){names[i + 1], ax[i], ay[i], 2, "#888888", SVG_LINE};
        fprintf(values, "| frames.svg | q = (30, 45, -60) deg, frame %d | origin (%.12f, %.12f) m, "
                        "x axis (%.12f, %.12f) |\n",
                i + 1, x[i + 1], y[i + 1], f[i].m[0][0], f[i].m[1][0]);
    }
    Chart ch = {"Frames of a three-link planar arm", "x (m)", "y (m)", -0.8, 3.6, -0.3, 1.93, NULL, 0,
                5};
    return svg_plot(fig_path("frames.svg"), &ch, s, 4);
}

/* S02: four poses from forward_kinematics and the closed-form hand positions. */
static int arm_figure(void)
{
    static const double deg[4][3] = {{0, 0, 0}, {90, -90, 0}, {160, -40, -60}, {-60, 30, 60}};
    static double x[4][4], y[4][4], hx[4], hy[4];
    static char names[4][64];
    Series s[5];
    double worst = 0;
    for (int p = 0; p < 4; p++) {
        double q[3] = {rad(deg[p][0]), rad(deg[p][1]), rad(deg[p][2])}, angle = 0;
        Transform f[3];
        if (origins(q, x[p], y[p], f) != 0) {
            return -1;
        }
        hx[p] = hy[p] = 0;
        for (int i = 0; i < 3; i++) {
            angle += q[i];
            hx[p] += A[i] * cos(angle);
            hy[p] += A[i] * sin(angle);
        }
        double gap = hypot(x[p][3] - hx[p], y[p][3] - hy[p]);
        worst = gap > worst ? gap : worst;
        snprintf(names[p], sizeof names[0], "q = (%.0f, %.0f, %.0f) deg", deg[p][0], deg[p][1],
                 deg[p][2]);
        s[p] = (Series){names[p], x[p], y[p], 4, colors[p], SVG_LINE_DOTS};
        fprintf(values, "| arm.svg | %s | hand (%.12f, %.12f) m, closed form (%.12f, %.12f) m |\n",
                names[p], x[p][3], y[p][3], hx[p], hy[p]);
    }
    fprintf(values, "| arm.svg | four poses | largest distance from the closed form %.1e m |\n", worst);
    s[4] = (Series){"closed-form hand", hx, hy, 4, "#222222", SVG_DOTS};
    Chart ch = {"A three-link planar arm in four poses", "x (m)", "y (m)", -2.3, 3.6, -1.5, 1.5,
                NULL, 0, 6};
    return svg_plot(fig_path("arm.svg"), &ch, s, 5);
}

/* S03: 2000 hand positions of the two-link arm and the circles r = a1 - a2, a1 + a2. */
static int workspace_figure(void)
{
    enum { K = 2000, C = 181 };
    static double px[K], py[K], ix[C], iy[C], ox[C], oy[C];
    const double a[2] = {1, 0.6};
    uint64_t state = 12345;
    double lo = 10, hi = 0;
    for (int k = 0; k < K; k++) {
        double q[2], phi;
        for (int j = 0; j < 2; j++) {
            state = state * 6364136223846793005u + 1442695040888963407u;
            q[j] = -PI + 2 * PI * (double)(state >> 11) / 9007199254740992.0;
        }
        if (planar_arm_pose(a, 2, q, &px[k], &py[k], &phi) != 0) {
            return -1;
        }
        double r = hypot(px[k], py[k]);
        lo = r < lo ? r : lo;
        hi = r > hi ? r : hi;
    }
    for (int i = 0; i < C; i++) {
        double t = 2 * PI * i / (C - 1);
        ix[i] = 0.4 * cos(t);
        iy[i] = 0.4 * sin(t);
        ox[i] = 1.6 * cos(t);
        oy[i] = 1.6 * sin(t);
    }
    fprintf(values, "| workspace.svg | a = (1, 0.6) m, 2000 random configurations | reach from "
                    "%.6f to %.6f m (bounds 0.4 and 1.6 m) |\n",
            lo, hi);
    Series s[3] = {{"hand positions", px, py, K, colors[0], SVG_DOTS},
                   {"r = a1 + a2", ox, oy, C, colors[3], SVG_LINE},
                   {"r = a1 - a2", ix, iy, C, colors[2], SVG_LINE}};
    Chart ch = {"Workspace of a two-link arm", "x (m)", "y (m)", -2.4, 4.5, -1.75, 1.75, NULL, 0,
                6};
    return svg_plot(fig_path("workspace.svg"), &ch, s, 3);
}

int main(int argc, char **argv)
{
    if (argc != 2 || strlen(argv[1]) >= sizeof dir) {
        fprintf(stderr, "usage: %s <output directory>\n", argv[0]);
        return 2;
    }
    strcpy(dir, argv[1]);
    values = fopen(fig_path("values.md"), "w");
    if (!values) {
        perror("values.md");
        return 1;
    }
    fprintf(values, "# Measured values\n\nWritten by `make theory-figs` (tests/theory_figs.c); "
                    "do not edit by hand.\n\nThree-link arm a = (1, 0.7, 0.4) m "
                    "or two-link arm a = (1, 0.7) m unless stated.\n\n"
                    "| Figure | Point | Value |\n|---|---|---|\n");
    int bad = frames_figure() | arm_figure() | workspace_figure() | figs_ik() |
              figs_jacobian() | figs_dls() | figs_trajectory() | figs_drive();
    if (fclose(values) != 0 || bad) {
        fprintf(stderr, "theory_figs: could not write every figure\n");
        return 1;
    }
    return 0;
}
