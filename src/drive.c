/* Kinematics and odometry of a differential-drive robot (S12-S13 of
 * docs/theory/06-differential-drive.md). */
#include "drive.h"

#include <math.h>

void drive_twist(const Drive *drive, double left, double right, double *v, double *omega)
{
    *v = drive->radius * (right + left) / 2;
    *omega = drive->radius * (right - left) / drive->track;
}

void drive_wheels(const Drive *drive, double v, double omega, double *left, double *right)
{
    *left = (v - omega * drive->track / 2) / drive->radius;
    *right = (v + omega * drive->track / 2) / drive->radius;
}

static Pose rate(const Drive *drive, WheelSpeeds speeds, double t, double phi)
{
    double left, right, v, omega;
    speeds(t, &left, &right);
    drive_twist(drive, left, right, &v, &omega);
    return (Pose){v * cos(phi), v * sin(phi), omega};
}

int drive_simulate(const Drive *drive, WheelSpeeds speeds, double duration, int steps, Pose *pose)
{
    if (!(drive->radius > 0) || !isfinite(drive->radius) || !(drive->track > 0) ||
        !isfinite(drive->track) || !(duration > 0) || !isfinite(duration) || steps < 1) {
        return -1;
    }
    double h = duration / steps;
    for (int i = 0; i < steps; i++) {
        double t = duration * i / steps;
        Pose k1 = rate(drive, speeds, t, pose->phi);
        Pose k2 = rate(drive, speeds, t + h / 2, pose->phi + h / 2 * k1.phi);
        Pose k3 = rate(drive, speeds, t + h / 2, pose->phi + h / 2 * k2.phi);
        Pose k4 = rate(drive, speeds, t + h, pose->phi + h * k3.phi);
        pose->x += h / 6 * (k1.x + 2 * k2.x + 2 * k3.x + k4.x);
        pose->y += h / 6 * (k1.y + 2 * k2.y + 2 * k3.y + k4.y);
        pose->phi += h / 6 * (k1.phi + 2 * k2.phi + 2 * k3.phi + k4.phi);
    }
    return 0;
}

void drive_odometry(const Drive *drive, double left, double right, Pose *pose)
{
    double way, turn;
    drive_twist(drive, left, right, &way, &turn);
    double half = turn / 2, chord = half != 0 ? way * sin(half) / half : way;
    pose->x += chord * cos(pose->phi + half);
    pose->y += chord * sin(pose->phi + half);
    pose->phi += turn;
}
