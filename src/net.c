#include <string.h>
#include <stdlib.h>
#include <malloc.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <fcntl.h>
#include <unistd.h>
#include <3ds.h>
#include "net.h"

#define SOC_ALIGN       0x1000
#define SOC_BUFFERSIZE  0x100000

static u32 *soc_buffer = NULL;
static int sock = -1;
static struct sockaddr_in robot_addr; /* port filled in per send */
static int link_up;

int rm3ds_net_init(void) {
    soc_buffer = memalign(SOC_ALIGN, SOC_BUFFERSIZE);
    if (!soc_buffer) return -1;
    Result r = socInit(soc_buffer, SOC_BUFFERSIZE);
    if (R_FAILED(r)) { /* 0xC0A01805-ish: no saved WiFi connection */
        free(soc_buffer);
        soc_buffer = NULL;
        return (int)r;
    }
    return 0;
}

void rm3ds_net_exit(void) {
    rm3ds_udp_close();
    rm3ds_video_close();
    if (soc_buffer) {
        socExit();
        free(soc_buffer);
        soc_buffer = NULL;
    }
}

int rm3ds_udp_open(const char *robot_ip, int local_port) {
    rm3ds_udp_close();
    sock = socket(AF_INET, SOCK_DGRAM, 0);
    if (sock < 0) return -1;

    struct sockaddr_in me;
    memset(&me, 0, sizeof(me));
    me.sin_family = AF_INET;
    me.sin_addr.s_addr = INADDR_ANY;
    me.sin_port = htons((unsigned short)local_port);
    if (bind(sock, (struct sockaddr *)&me, sizeof(me)) < 0) {
        closesocket(sock);
        sock = -1;
        return -1;
    }
    int fl = fcntl(sock, F_GETFL, 0);
    fcntl(sock, F_SETFL, fl | O_NONBLOCK);

    memset(&robot_addr, 0, sizeof(robot_addr));
    robot_addr.sin_family = AF_INET;
    robot_addr.sin_addr.s_addr = inet_addr(robot_ip);
    robot_addr.sin_port = 0;
    link_up = 1;
    return 0;
}

void rm3ds_udp_close(void) {
    if (sock >= 0) {
        closesocket(sock);
        sock = -1;
    }
    link_up = 0;
}

int rm3ds_udp_send(int port, const uint8_t *buf, int len) {
    if (sock < 0) return -1;
    struct sockaddr_in to = robot_addr;
    to.sin_port = htons((unsigned short)port);
    int n = sendto(sock, buf, (size_t)len, 0, (struct sockaddr *)&to, sizeof(to));
    return n;
}

int rm3ds_udp_recv(uint8_t *buf, int cap) {
    if (sock < 0) return -1;
    int n = recvfrom(sock, buf, (size_t)cap, 0, NULL, NULL);
    return n;
}

int rm3ds_udp_connected(void) { return link_up && sock >= 0; }

/* --- proxy-box video receive socket ---------------------------------------
 * Receive-only: the box pushes to us, we never send on it.  Lives beside the
 * control socket inside the same socInit buffer. */
static int vsock = -1;

int rm3ds_video_open(int local_port) {
    rm3ds_video_close();
    vsock = socket(AF_INET, SOCK_DGRAM, 0);
    if (vsock < 0) return -1;

    struct sockaddr_in me;
    memset(&me, 0, sizeof(me));
    me.sin_family = AF_INET;
    me.sin_addr.s_addr = INADDR_ANY;
    me.sin_port = htons((unsigned short)local_port);
    if (bind(vsock, (struct sockaddr *)&me, sizeof(me)) < 0) {
        closesocket(vsock);
        vsock = -1;
        return -1;
    }
    int fl = fcntl(vsock, F_GETFL, 0);
    fcntl(vsock, F_SETFL, fl | O_NONBLOCK);
    return 0;
}

void rm3ds_video_close(void) {
    if (vsock >= 0) {
        closesocket(vsock);
        vsock = -1;
    }
}

int rm3ds_video_recv(uint8_t *buf, int cap) {
    if (vsock < 0) return -1;
    int n = recvfrom(vsock, buf, (size_t)cap, 0, NULL, NULL);
    return n;
}
