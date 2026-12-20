#ifndef MISSION_STATE_H
#define MISSION_STATE_H
/* Educational plant state, independent of the original flight-program images. */
typedef struct {
    double r[2], v[2], radius, mu, fuel, dry, thrust, isp, thrust_scale;
    double altitude, radial_speed, speed, range, closing, q, load, energy;
    double pericenter, apocenter, elapsed, stage_wait, jettisoned, burned;
    double chute_area, peak_load, peak_q, thrust_now, contact_speed;
    int scenario, stage, done, failed, autopilot, cutoff, chute_failed, chute, events;
} MissionDemo;
#endif
