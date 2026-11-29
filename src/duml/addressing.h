/*
 * DUML addressing — dji_robomaster_re NOTES/14_raw_protocol_spec.md §3.
 *
 *   packid = (module & 0x1f) | ((instance << 5) & 0xe0)
 *   host id (decimal label, humans only) = module*100 + instance
 *
 * Port of robomaster_web packages/core/src/addressing.ts.
 */
#ifndef DMUML_ADDRESSING_H
#define DMUML_ADDRESSING_H

#include <stdint.h>

static inline uint8_t duml_host2byte(int module, int instance) {
    return (uint8_t)((module & 0x1f) | ((instance << 5) & 0xe0));
}
static inline int duml_byte2module(uint8_t packid) { return packid & 0x1f; }
static inline int duml_byte2instance(uint8_t packid) { return (packid >> 5) & 0x7; }

/* The SDK client occupies host 906 -> packid 0xc9. */
#define DMUML_CLIENT_PACKID duml_host2byte(9, 6) /* 0xc9 */
/* hdvt / mb router — the default command receiver, host 900 -> packid 0x09. */
#define DMUML_TARGET_PACKID duml_host2byte(9, 0) /* 0x09 */
/* The USB CDC gadget has exactly one host slot (host 1000 -> 0x0a). Not
 * reachable from a 3DS (no USB host), kept for completeness. */
#define DMUML_HOST_PACKID duml_host2byte(10, 0) /* 0x0a */

/* Device hosts. On the raw-bus path (bridge) the receiver byte IS the FC's
 * dispatcher — these must be addressed directly (NOTES/13 §2.1). */
#define PK_CAMERA  duml_host2byte(1, 0)  /* 0x01 */
#define PK_CHASSIS duml_host2byte(3, 6)  /* 0xc3 */
#define PK_GIMBAL  duml_host2byte(4, 0)  /* 0x04 */
#define PK_FC      duml_host2byte(8, 1)  /* 0x28 */
#define PK_BLASTER duml_host2byte(23, 0) /* 0x17 */
#define PK_GRIPPER duml_host2byte(27, 1) /* 0x3b */
#define PK_ARM     duml_host2byte(27, 2) /* 0x5b */
#define PK_SERVO(id) duml_host2byte(25, (id))

/* cmdsets — NOTES/14 §4. */
#define CS_COMMON  0x00
#define CS_CAMERA  0x02
#define CS_GIMBAL  0x04
#define CS_VISION  0x0a
#define CS_ARM_SUB 0x33
#define CS_RM      0x3f
#define CS_VBUS    0x48

/* attri bits — NOTES/14 §2. Match acks on bit 7 ONLY: firmware echoes the
 * need-ack bits back on replies (live capture showed attri 0xc0). */
#define ATTRI_ACK           0x80
#define ATTRI_ACK_ON_FINISH 0x40
#define ATTRI_ACK_IMMEDIATE 0x20

#endif /* DMUML_ADDRESSING_H */
