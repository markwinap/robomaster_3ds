/*
 * UDP carrier over the 3DS soc service. Two robot transports ride it, and
 * only the port pair differs:
 *
 *   stock wireless — UDP 10607, sw_v2 packets (src/swv2.c, src/swlink.c).
 *       Nothing installed on the robot; bind our own port to 10608 like the
 *       official app does. dji_robomaster_re NOTES/14 §1.9.
 *   bus bridge — UDP 20020 (cmd) / 30030 (proxy handshake), v1 DUML frames
 *       (src/session.c). Needs robomaster_web/tools/duml_bus_bridge.py
 *       running on the robot, so it is the fallback.
 *
 * The robot is reached either through its AP (192.168.2.1) or through a LAN
 * where the bridge runs; when the address is unknown — a STA-mode DHCP lease
 * moves — src/discovery.c finds it (SN listen on 40927, manage sweep on
 * 10607).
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
#define RM3DS_CLIENT_PORT 10100 /* bridge path source port, 10100-10500 per spec */

/* Allocates the soc buffer and brings up the socket service.
 * Returns 0 on success. */
int rm3ds_net_init(void);
void rm3ds_net_exit(void);

/* Binds a UDP socket to local_port and remembers the robot address.
 * Pass SWV2_CLIENT_PORT for the stock path, RM3DS_CLIENT_PORT for the bridge.
 * Returns 0 on success. */
int rm3ds_udp_open(const char *robot_ip, int local_port);
void rm3ds_udp_close(void);

/* Send to a robot port: SWV2_PORT, RM3DS_CMD_PORT or RM3DS_PROXY_PORT. */
int rm3ds_udp_send(int port, const uint8_t *buf, int len);

/* Non-blocking receive. Returns payload length, 0 when nothing is waiting,
 * -1 on error. */
int rm3ds_udp_recv(uint8_t *buf, int cap);

/* Link status for the HUD. */
int rm3ds_udp_connected(void);

/* --- proxy-box video receive path -----------------------------------------
 * The 3DS only listens here; the companion box pushes transcoded Annex-B
 * datagrams to 3DS_IP:port.  No IP configuration on the 3DS: the box knows
 * where to send.  A second, receive-only socket beside the control socket. */
#define RM3DS_VIDEO_PORT 41621 /* proxy box -> 3DS; the proxy CLI sends here */

/* Binds a receive-only UDP socket to local_port (pass RM3DS_VIDEO_PORT).
 * Returns 0 on success. */
int rm3ds_video_open(int local_port);
void rm3ds_video_close(void);

/* Non-blocking receive from the video socket.  Payload length, 0 when
 * nothing is waiting, -1 on error. */
int rm3ds_video_recv(uint8_t *buf, int cap);

#endif /* RM3DS_NET_H */
