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
static struct sockaddr_in robot_cmd, robot_proxy;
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
    if (soc_buffer) {
        socExit();
        free(soc_buffer);
        soc_buffer = NULL;
    }
}

int rm3ds_udp_open(const char *robot_ip) {
    rm3ds_udp_close();
    sock = socket(AF_INET, SOCK_DGRAM, 0);
    if (sock < 0) return -1;

    struct sockaddr_in me;
    memset(&me, 0, sizeof(me));
    me.sin_family = AF_INET;
    me.sin_addr.s_addr = INADDR_ANY;
    me.sin_port = htons(RM3DS_CLIENT_PORT);
    if (bind(sock, (struct sockaddr *)&me, sizeof(me)) < 0) {
        closesocket(sock);
        sock = -1;
        return -1;
    }
    int fl = fcntl(sock, F_GETFL, 0);
    fcntl(sock, F_SETFL, fl | O_NONBLOCK);

    memset(&robot_cmd, 0, sizeof(robot_cmd));
    robot_cmd.sin_family = AF_INET;
    robot_cmd.sin_addr.s_addr = inet_addr(robot_ip);
    robot_cmd.sin_port = htons(RM3DS_CMD_PORT);
    robot_proxy = robot_cmd;
    robot_proxy.sin_port = htons(RM3DS_PROXY_PORT);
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
    struct sockaddr_in *to = (port == RM3DS_PROXY_PORT) ? &robot_proxy : &robot_cmd;
    int n = sendto(sock, buf, (size_t)len, 0, (struct sockaddr *)to, sizeof(*to));
    return n;
}

int rm3ds_udp_recv(uint8_t *buf, int cap) {
    if (sock < 0) return -1;
    int n = recvfrom(sock, buf, (size_t)cap, 0, NULL, NULL);
    return n;
}

int rm3ds_udp_connected(void) { return link_up && sock >= 0; }
