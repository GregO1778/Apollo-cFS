#ifndef APOLLO_H
#define APOLLO_H
#include <stdint.h>
#include <stddef.h>
#include "mission_state.h"
#ifdef _WIN32
#define API __declspec(dllexport)
#else
#define API __attribute__((visibility("default")))
#endif
#define APOLLO_VERSION 1
#define APOLLO_DT 0.01
#define APOLLO_G 1.62
/* Deliberate configurable simulation quantization, not an asserted LM calibration. */
#define APOLLO_PIPA_SCALE 0.01
typedef struct {
    double t, pos[3], vel[3], nav_pos[3], nav_vel[3], target[3];
    double mass, dry_mass, fuel, throttle, accel[3], pulse_residual[3];
    double pitch, roll, gimbal_pitch, gimbal_roll, attitude[3], rate[3];
    double touchdown_v, touchdown_horizontal, deda_value, ags_throttle;
    double orbit_pos[3], orbit_vel[3];
    uint32_t ticks, imu_ticks, gnc_ticks, ags_ticks, display_ticks, dropped;
    uint32_t tmr[3], voted, imu_sequence, accepted_sequence;
    uint16_t jet_inhibit, jet_stuck, jets, actual_jets, alarm, deda_address;
    int program, authority, ags_mode, contact, crashed, engine, radar_fault, imu_fault;
    int tmr_fault, verb, noun, entry_mode, entry_digits, entry_value, op_error;
    int external_ags, ags_valid, ags_age, handoff, restarts;
    char registers[3][8], event[128];
    MissionDemo demo;
} ApolloState;
API int agc_decode(uint16_t word);
API int agc_encode(int value, uint16_t *word);
API uint16_t agc_add(uint16_t a, uint16_t b);
API uint32_t lvdc_vote(uint32_t a, uint32_t b, uint32_t c, uint16_t *fault);
API int ags_parse(const char *address, const char *value, uint16_t *addr, double *fraction);
API uint32_t ags_encode(double fraction);
API double ags_decode(uint32_t word);
API uint16_t apollo_crc(const unsigned char *bytes, size_t len);
API int dsky_format(double value, char out[8]);
API void apollo_init(ApolloState *s);
API void apollo_tick(ApolloState *s);
API int apollo_command(ApolloState *s, const char *name, double a, double b);
API int apollo_key(ApolloState *s, const char *key);
API int apollo_deda(ApolloState *s, const char *address, const char *value);
API int apollo_pulses(ApolloState *s, uint32_t seq, const int pulses[3], double dt);
API double ags_guidance(int active, double altitude, double velocity, double mass);
API const char *apollo_json(const ApolloState *s);
API size_t apollo_size(void);
API int apollo_valid(const ApolloState *s);
#endif
