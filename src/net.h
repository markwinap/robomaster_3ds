/*
 * UDP carrier over the 3DS soc service. The robot is reached either through
 * its AP (192.168.2.1) or through a LAN where the bus bridge runs; the
 * bridge listens on UDP 20020 (cmd) and 30030 (proxy handshake) —
 * robomaster_web/tools/duml_bus_bridge.py.
 *
 * The 3DS cannot create a WiFi connection from homebrew: the user must have
 * saved the network in system settings (System Settings > Internet Settings)
 * before launching. socInit then attaches to it.
 */
#ifndef RM3DS_NET_H
#define RM3DS_NET_H

#include <stdint.h>

#define RM3DS_CMD_PORT   20020
#define RM3DS_PROXY_PORT 30030
#define RM3DS_CLIENT_PORT 10100 /* our bound source port, 10100-10500 per spec */

/* Allocates the soc buffer and brings up the socket service.
 * Returns 0 on success. */
int rm3ds_net_init(void);
void rm3ds_net_exit(void);

/* Binds a UDP socket to RM3DS_CLIENT_PORT and remembers the robot address.
 * Returns 0 on success. */
int rm3ds_udp_open(const char *robot_ip);
void rm3ds_udp_close(void);

/* Send to the robot's cmd port (20020) or proxy port (30030). */
int rm3ds_udp_send(int port, const uint8_t *buf, int len);

/* Non-blocking receive. Returns payload length, 0 when nothing is waiting,
 * -1 on error. */
int rm3ds_udp_recv(uint8_t *buf, int cap);

/* Link status for the HUD. */
int rm3ds_udp_connected(void);

#endif /* RM3DS_NET_H */
