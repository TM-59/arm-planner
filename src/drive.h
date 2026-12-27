/* Kinematics and odometry of a differential-drive robot. */
#ifndef DRIVE_H
#define DRIVE_H

/* Two wheels on one axle, each with its own motor. */
typedef struct {
    double radius; /* of the wheels, m */
    double track;  /* distance between the wheels, m */
} Drive;

/* The midpoint of the axle and the heading, which counts full turns. */
typedef struct {
    double x, y; /* m */
    double phi;  /* rad, counterclockwise from the x axis */
} Pose;

/* Writes the angular speeds of the left and the right wheel at time t, rad/s. */
typedef void (*WheelSpeeds)(double t, double *left, double *right);

/* Forward speed v (m/s) and turning rate omega (rad/s) for the wheel speeds, and the inverse. */
void drive_twist(const Drive *drive, double left, double right, double *v, double *omega);
void drive_wheels(const Drive *drive, double v, double omega, double *left, double *right);

/* Integrates x' = v cos(phi), y' = v sin(phi), phi' = omega from *pose at t = 0 to t = duration with
 * the given number of fourth-order Runge-Kutta steps. Returns 0, or -1 when the radius, the track or
 * the duration is not a positive finite number or steps < 1. */
int drive_simulate(const Drive *drive, WheelSpeeds speeds, double duration, int steps, Pose *pose);

/* Odometry: moves the pose along the arc of the wheel rotations left and right (rad) since the last
 * reading, exact when both wheels turned at constant speed in between. */
void drive_odometry(const Drive *drive, double left, double right, Pose *pose);

#endif
