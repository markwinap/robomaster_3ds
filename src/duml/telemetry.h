/*
 * Telemetry subject uuids + parsers — dji_robomaster_re NOTES/14 §6.8/§7.
 * All fifteen layouts verified by dual-implementation cross-check
 * (port of robomaster_web packages/core/src/telemetry.ts).
 *
 * A push arrives as a 48/08 frame; the subject body is the payload AFTER
 * the 2-byte (sub_mode, msg_id) header.
 */
#ifndef DMUML_TELEMETRY_H
#define DMUML_TELEMETRY_H

#include <stdint.h>

/* subject uuids */
#define SUBJ_VELOCITY    0x0002000949a4009cULL
#define SUBJ_POSITION    0x00020009eeb7ceceULL
#define SUBJ_ATTITUDE    0x000200096b986306ULL
#define SUBJ_IMU         0x00020009a7985b8dULL
#define SUBJ_ESC         0x00020009c14cb7c5ULL
#define SUBJ_BATTERY     0x000200096862229fULL
#define SUBJ_CHASSIS_MODE 0x000200094fcb1146ULL
#define SUBJ_SBUS        0x0002000988223568ULL
#define SUBJ_SERVO       0x000200095f0059e7ULL
#define SUBJ_ARM         0x0002000926abd64dULL
#define SUBJ_GRIPPER     0x00020009124d156aULL
#define SUBJ_GIMBAL_POS  0x00020009f79b3c97ULL
#define SUBJ_TOF         0x0002000986e4c05aULL
#define SUBJ_SA_STATUS   0x000200094a2c6d55ULL
#define SUBJ_PINBOARD    0x00020009eebb9ffcULL

typedef struct {
    /* chassis */
    struct { float vgx, vgy, vgz, vbx, vby, vbz; } velocity;
    struct { float x, y, yaw; } position;          /* yaw unreliable (§7 #2) */
    struct { float yaw, pitch, roll; } attitude;
    struct { float accX, accY, accZ, gyroX, gyroY, gyroZ; } imu;
    struct { uint16_t adc; int16_t temperature; int32_t current; uint8_t percent; } battery;
    struct { int16_t rpm[4]; int16_t angle[4]; uint32_t timestamp[4]; uint8_t state[4]; } esc;
    struct { uint8_t misCurType, sdkCurType; } chassisMode;
    /* gimbal */
    struct { float yawGround, pitchGround, yaw, pitch; uint8_t returnCenter, optionMode; } gimbalPos;
    /* sensors */
    struct { uint8_t cmdId, direct, flag; uint16_t distanceMm; } tof[4];
    struct { uint16_t saFlags; } saStatus;         /* bit per NOTES/14 SA_BITS order */
    /* freshness bitmask for the HUD */
    uint32_t seen; /* SUBJ_* presence is tracked by index in telemetry_note() */
} duml_telemetry_t;

/* Which subjects the HUD subscribes to (indices into the table below). */
enum {
    T_VELOCITY, T_POSITION, T_ATTITUDE, T_IMU, T_BATTERY, T_ESC,
    T_CHASSIS_MODE, T_GIMBAL_POS, T_TOF, T_SA_STATUS, T_COUNT
};

/* uuid for a subscription index; -1 if unknown. */
uint64_t duml_subject_uuid(int idx);
int duml_subject_index(uint64_t uuid); /* -1 = not parsed (sbus/servo/... ) */

/* Parse a subject body into tel. Returns 0 on success, -1 short/unknown. */
int duml_parse_subject(int idx, const uint8_t *b, int len, duml_telemetry_t *tel);

#endif /* DMUML_TELEMETRY_H */
