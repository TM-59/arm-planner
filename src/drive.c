/* Kinematics and odometry of a differential-drive robot (S12-S13 of
 * docs/theory/06-differential-drive.md). Not written yet: the statement and its test come first. */
#include "drive.h"

void drive_twist(const Drive *drive, double left, double right, double *v, double *omega)
{
    (void)drive;
    *v = left * 0;
    *omega = right * 0;
}

void drive_wheels(const Drive *drive, double v, double omega, double *left, double *right)
{
    (void)drive;
    *left = v * 0;
    *right = omega * 0;
}

int drive_simulate(const Drive *drive, WheelSpeeds speeds, double duration, int steps, Pose *pose)
{
    (void)drive;
    (void)speeds;
    (void)duration;
    (void)steps;
    (void)pose;
    return -1;
}

void drive_odometry(const Drive *drive, double left, double right, Pose *pose)
{
    (void)drive;
    (void)left;
    (void)right;
    (void)pose;
}
