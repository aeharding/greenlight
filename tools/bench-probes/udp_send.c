/*
 * Greenlight OS — Minimal Localhost UDP Datagram Sender for HIL Bench Probes
 *
 * Usage: udp_send <port> <payload> [ipv4_addr=127.0.0.1]
 */
#include <arpa/inet.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <unistd.h>

int main(int argc, char **argv) {
    if (argc < 3) {
        fprintf(stderr, "usage: %s <port> <payload> [ipv4_addr=127.0.0.1]\n", argv[0]);
        return 2;
    }
    int port = atoi(argv[1]);
    if (port <= 0 || port > 65535) {
        fprintf(stderr, "invalid port: %s\n", argv[1]);
        return 2;
    }
    const char *payload = argv[2];
    const char *host = (argc > 3) ? argv[3] : "127.0.0.1";

    int fd = socket(AF_INET, SOCK_DGRAM, 0);
    if (fd < 0) {
        perror("socket");
        return 1;
    }

    struct sockaddr_in dst;
    memset(&dst, 0, sizeof(dst));
    dst.sin_family = AF_INET;
    dst.sin_port = htons((uint16_t)port);
    if (inet_pton(AF_INET, host, &dst.sin_addr) != 1) {
        fprintf(stderr, "invalid IPv4 address: %s\n", host);
        close(fd);
        return 2;
    }

    ssize_t sent = sendto(fd, payload, strlen(payload), 0, (struct sockaddr *)&dst, sizeof(dst));
    if (sent < 0) {
        perror("sendto");
        close(fd);
        return 1;
    }
    close(fd);
    return 0;
}
