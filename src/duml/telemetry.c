#include <string.h>
#include "telemetry.h"

static const uint64_t uuid_table[T_COUNT] = {
    SUBJ_VELOCITY, SUBJ_POSITION, SUBJ_ATTITUDE, SUBJ_IMU, SUBJ_BATTERY,
    SUBJ_ESC, SUBJ_CHASSIS_MODE, SUBJ_GIMBAL_POS, SUBJ_TOF, SUBJ_SA_STATUS,
};

uint64_t duml_subject_uuid(int idx) {
    return (idx >= 0 && idx < T_COUNT) ? uuid_table[idx] : 0;
}

int duml_subject_index(uint64_t uuid) {
    for (int i = 0; i < T_COUNT; i++)
        if (uuid_table[i] == uuid) return i;
    return -1;
}

static uint16_t rd16(const uint8_t *b, int o) { return (uint16_t)(b[o] | (b[o + 1] << 8)); }
static int16_t rd16s(const uint8_t *b, int o) { return (int16_t)rd16(b, o); }
static uint32_t rd32(const uint8_t *b, int o) {
    return (uint32_t)b[o] | ((uint32_t)b[o + 1] << 8) | ((uint32_t)b[o + 2] << 16) |
           ((uint32_t)b[o + 3] << 24);
}
static float rdf32(const uint8_t *b, int o) {
    uint32_t v = rd32(b, o);
    float f;
    memcpy(&f, &v, 4); /* armv7 + host are little-endian */
    return f;
}

int duml_parse_subject(int idx, const uint8_t *b, int len, duml_telemetry_t *tel) {
    switch (idx) {
    case T_VELOCITY:
        if (len < 24) return -1;
        tel->velocity.vgx = rdf32(b, 0);  tel->velocity.vgy = rdf32(b, 4);
        tel->velocity.vgz = rdf32(b, 8);  tel->velocity.vbx = rdf32(b, 12);
        tel->velocity.vby = rdf32(b, 16); tel->velocity.vbz = rdf32(b, 20);
        break;
    case T_POSITION:
        if (len < 12) return -1;
        tel->position.x = rdf32(b, 0);
        tel->position.y = rdf32(b, 4);
        tel->position.yaw = rdf32(b, 8);
        break;
    case T_ATTITUDE:
        if (len < 12) return -1;
        tel->attitude.yaw = rdf32(b, 0);
        tel->attitude.pitch = rdf32(b, 4);
        tel->attitude.roll = rdf32(b, 8);
        break;
    case T_IMU:
        if (len < 24) return -1;
        tel->imu.accX = rdf32(b, 0);  tel->imu.accY = rdf32(b, 4);
        tel->imu.accZ = rdf32(b, 8);  tel->imu.gyroX = rdf32(b, 12);
        tel->imu.gyroY = rdf32(b, 16); tel->imu.gyroZ = rdf32(b, 20);
        break;
    case T_BATTERY:
        if (len < 9) return -1;
        tel->battery.adc = rd16(b, 0);
        tel->battery.temperature = rd16s(b, 2);
        tel->battery.current = (int32_t)rd32(b, 4);
        tel->battery.percent = b[8];
        break;
    case T_ESC:
        if (len < 36) return -1;
        for (int i = 0; i < 4; i++) {
            tel->esc.rpm[i] = rd16s(b, 0 + i * 2);
            tel->esc.angle[i] = rd16s(b, 8 + i * 2);
            tel->esc.timestamp[i] = rd32(b, 16 + i * 4);
            tel->esc.state[i] = b[32 + i];
        }
        break;
    case T_CHASSIS_MODE:
        if (len < 2) return -1;
        tel->chassisMode.misCurType = b[0];
        tel->chassisMode.sdkCurType = b[1];
        break;
    case T_GIMBAL_POS:
        if (len < 9) return -1;
        tel->gimbalPos.yawGround = rd16s(b, 0) / 10.0f;
        tel->gimbalPos.pitchGround = rd16s(b, 2) / 10.0f;
        tel->gimbalPos.yaw = rd16s(b, 4) / 10.0f;
        tel->gimbalPos.pitch = rd16s(b, 6) / 10.0f;
        tel->gimbalPos.returnCenter = (b[8] >> 2) & 1;
        tel->gimbalPos.optionMode = b[8] & 1;
        break;
    case T_TOF:
        if (len < 20) return -1;
        for (int i = 0; i < 4; i++) {
            int o = i * 5;
            tel->tof[i].cmdId = b[o];
            tel->tof[i].direct = b[o + 1];
            tel->tof[i].flag = b[o + 2];
            /* the ONLY big-endian field in the whole protocol (§7 #13) */
            tel->tof[i].distanceMm = (uint16_t)((b[o + 3] << 8) | b[o + 4]);
        }
        break;
    case T_SA_STATUS:
        if (len < 2) return -1;
        tel->saStatus.saFlags = (uint16_t)(b[0] | (b[1] << 8));
        break;
    default:
        return -1;
    }
    tel->seen |= 1u << idx;
    return 0;
}
