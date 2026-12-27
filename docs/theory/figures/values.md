# Measured values

Written by `make theory-figs` (tests/theory_figs.c); do not edit by hand.

Three-link arm a = (1, 0.7, 0.4) m or two-link arm a = (1, 0.7) m unless stated.

| Figure | Point | Value |
|---|---|---|
| frames.svg | q = (30, 45, -60) deg, frame 1 | origin (0.866025403784, 0.500000000000) m, x axis (0.866025403784, 0.500000000000) |
| frames.svg | q = (30, 45, -60) deg, frame 2 | origin (1.047198735356, 1.176148078402) m, x axis (0.258819045103, 0.965925826289) |
| frames.svg | q = (30, 45, -60) deg, frame 3 | origin (1.433569065872, 1.279675696443) m, x axis (0.965925826289, 0.258819045103) |
| arm.svg | q = (0, 0, 0) deg | hand (2.100000000000, 0.000000000000) m, closed form (2.100000000000, 0.000000000000) m |
| arm.svg | q = (90, -90, 0) deg | hand (1.100000000000, 1.000000000000) m, closed form (1.100000000000, 1.000000000000) m |
| arm.svg | q = (160, -40, -60) deg | hand (-1.089692620786, 1.294648087489) m, closed form (-1.089692620786, 1.294648087489) m |
| arm.svg | q = (-60, 30, 60) deg | hand (1.452627944163, -1.016025403784) m, closed form (1.452627944163, -1.016025403784) m |
| arm.svg | four poses | largest distance from the closed form 5.0e-16 m |
| workspace.svg | a = (1, 0.6) m, 2000 random configurations | reach from 0.400000 to 1.600000 m (bounds 0.4 and 1.6 m) |
| ik-poses.svg | target (1.2, 0.5) m, elbow angle > 0 | q = (-0.167279, 1.427449) rad, hand 1.1e-16 m from the target |
| ik-poses.svg | target (1.2, 0.5) m, elbow angle < 0 | q = (0.956861, -1.427449) rad, hand 0.0e+00 m from the target |
| ik-poses.svg | target (-0.9, 0.7) m, elbow angle > 0 | q = (1.826682, 1.706931) rad, hand 1.1e-16 m from the target |
| ik-poses.svg | target (-0.9, 0.7) m, elbow angle < 0 | q = (3.134417, -1.706931) rad, hand 2.2e-16 m from the target |
| ik-poses.svg | target (0.3, -0.8) m, elbow angle > 0 | q = (-1.970836, 2.144632) rad, hand 1.1e-16 m from the target |
| ik-poses.svg | target (0.3, -0.8) m, elbow angle < 0 | q = (-0.453215, -2.144632) rad, hand 5.6e-17 m from the target |
| ik-branches.svg | a = (1, 0.7) m, 29 distances from 0.3 to 1.7 m | largest distance from r(theta_2) 1.7e-16 m |
| ellipses.svg | theta_2 = -30 deg | w = 0.350000 m^2 (a1 a2 sin = 0.350000); fastest 1.775 and slowest 0.202 m/s of 120 directions |
| ellipses.svg | theta_2 = -90 deg | w = 0.700000 m^2 (a1 a2 sin = 0.700000); fastest 1.300 and slowest 0.539 m/s of 120 directions |
| ellipses.svg | theta_2 = -150 deg | w = 0.350000 m^2 (a1 a2 sin = 0.350000); fastest 0.736 and slowest 0.476 m/s of 120 directions |
| ellipses.svg | theta_2 = -175 deg | w = 0.061009 m^2 (a1 a2 sin = 0.061009); fastest 0.761 and slowest 0.081 m/s of 120 directions |
| manipulability.svg | a = (1, 0.7) m | w = 6.9e-17 m^2 at -180 deg, 0.0e+00 at 0 deg, 0.700000 at 90 deg; largest distance from the closed form 1.1e-16 m^2 |
| dls-step.svg | no damping | 400 of 401 angles solved, longest step 501.6 rad per m at 0.3 deg |
| dls-step.svg | lambda = 0.05 m | longest step 9.999 rad per m at 7.5 deg, bound 1 / (2 lambda) = 10 |
| dls-step.svg | lambda = 0.1 m | longest step 4.999 rad per m at 15.0 deg, bound 1 / (2 lambda) = 5 |
| dls-convergence.svg | inside, r = 1.2 m | reached after 6 steps, distance 0.000000000122 m |
| dls-convergence.svg | on the edge, r = 2.1 m | reached after 17 steps, distance 0.000000000493 m |
| dls-convergence.svg | outside, r = 2.6 m | out of reach after 120 steps, distance 0.500000000000 m |
| cubic.svg | v0 = 0, v1 = 0 rad/s | ends met within 0.0e+00; largest speed 0.7500 rad/s |
| cubic.svg | v0 = 2, v1 = 0 rad/s | ends met within 0.0e+00; largest speed 2.0000 rad/s |
| cubic.svg | v0 = -1, v1 = 2 rad/s | ends met within 0.0e+00; largest speed 2.0000 rad/s |
| quintic.svg | cubic, 1 rad in 1 s from rest to rest | acceleration 6.0000 at the start, at most 6.0000 rad/s^2; speed at most 1.5000 rad/s |
| quintic.svg | quintic, 1 rad in 1 s from rest to rest | acceleration 0.0000 at the start, at most 5.7733 rad/s^2 (10 / sqrt(3) = 5.7735); speed at most 1.8750 rad/s |
| drive-arcs.svg | wheels at 5 and 5 rad/s | v = 0.250 m/s, omega = 0.0000 rad/s; end (1.500000, 0.000000) m, at most 1.5e-13 m from the arc |
| drive-arcs.svg | wheels at 4 and 6 rad/s | v = 0.250 m/s, omega = 0.3333 rad/s; end (0.681973, 1.062110) m, at most 1.1e-13 m from the arc |
| drive-arcs.svg | wheels at 5 and 3 rad/s | v = 0.200 m/s, omega = -0.3333 rad/s; end (0.545578, -0.849688) m, at most 8.8e-14 m from the arc |
| drive-arcs.svg | wheels at 1 and 6 rad/s | v = 0.175 m/s, omega = 0.8333 rad/s; end (-0.201374, 0.150431) m, at most 1.1e-13 m from the arc |
| odometry.svg | 50 readings in 10 s | error 5.882e-04 m with the arc, 6.225e-02 m along the old heading |
| odometry.svg | 400 readings in 10 s | error 9.206e-06 m with the arc, 7.745e-03 m along the old heading |
| odometry.svg | 3200 readings in 10 s | error 1.439e-07 m with the arc, 9.675e-04 m along the old heading |
