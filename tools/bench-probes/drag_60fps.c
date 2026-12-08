/*
 * Greenlight OS — Deterministic 60 Hz CarPlay Touch Drag Probe
 *
 * Streams smooth horizontal sinusoidal touch drags ("T 1 <x> <y>") at a
 * monotonic-clock-paced rate to the CarPlay legacy HID UDP bridge
 * (default 127.0.0.1:49876), finishing cleanly with a touch-up ("T 0 <x> <y>").
 *
 * Usage: drag_60fps [duration_sec=15] [hz=60] [udp_port=49876]
 */
#define _POSIX_C_SOURCE 200809L
#include <arpa/inet.h>
#include <math.h>
#include <netinet/in.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>

static void add_ns(struct timespec *ts, long ns) {
    ts->tv_nsec += ns;
    while (ts->tv_nsec >= 1000000000L) {
        ts->tv_nsec -= 1000000000L;
        ts->tv_sec += 1;
    }
}

static void sleep_until_monotonic(const struct timespec *target) {
#if defined(__linux__)
    clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, target, NULL);
#else
    struct timespec now, rem;
    clock_gettime(CLOCK_MONOTONIC, &now);
    long sec = (long)(target->tv_sec - now.tv_sec);
    long nsec = target->tv_nsec - now.tv_nsec;
    if (nsec < 0) {
        sec -= 1;
        nsec += 1000000000L;
    }
    if (sec > 0 || (sec == 0 && nsec > 0)) {
        rem.tv_sec = sec;
        rem.tv_nsec = nsec;
        nanosleep(&rem, NULL);
    }
#endif
}

int main(int argc, char **argv) {
    int dur_sec = (argc > 1) ? atoi(argv[1]) : 15;
    if (dur_sec <= 0 || dur_sec > 600) dur_sec = 15;
    int hz = (argc > 2) ? atoi(argv[2]) : 60;
    if (hz <= 0 || hz > 120) hz = 60;
    int port = (argc > 3) ? atoi(argv[3]) : 49876;
    if (port <= 0 || port > 65535) port = 49876;

    int fd = socket(AF_INET, SOCK_DGRAM, 0);
    if (fd < 0) {
        perror("socket");
        return 1;
    }

    struct sockaddr_in dst;
    memset(&dst, 0, sizeof(dst));
    dst.sin_family = AF_INET;
    dst.sin_port = htons((uint16_t)port);
    (void)inet_pton(AF_INET, "127.0.0.1", &dst.sin_addr);

    int total_ticks = dur_sec * hz;
    long period_ns = 1000000000L / hz;
    struct timespec next_ts;
    clock_gettime(CLOCK_MONOTONIC, &next_ts);
    struct timespec start_ts = next_ts;

    char buf[64];
    int last_x = 460;
    for (int i = 0; i < total_ticks; i++) {
        int x = 460 + (int)(220.0 * sin((double)i * 0.11));
        if (x < 200) x = 200;
        if (x > 720) x = 720;
        last_x = x;
        int n = snprintf(buf, sizeof(buf), "T 1 %d 240", x);
        if (n > 0) {
            (void)sendto(fd, buf, (size_t)n, 0, (struct sockaddr *)&dst, sizeof(dst));
        }
        add_ns(&next_ts, period_ns);
        sleep_until_monotonic(&next_ts);
    }

    int n = snprintf(buf, sizeof(buf), "T 0 %d 240", last_x);
    if (n > 0) {
        (void)sendto(fd, buf, (size_t)n, 0, (struct sockaddr *)&dst, sizeof(dst));
    }

    struct timespec end_ts;
    clock_gettime(CLOCK_MONOTONIC, &end_ts);
    double elapsed = (double)(end_ts.tv_sec - start_ts.tv_sec)
        + (double)(end_ts.tv_nsec - start_ts.tv_nsec) / 1e9;
    printf("DRAG_DONE ticks=%d hz=%d port=%d elapsed=%.3fs\n", total_ticks, hz, port, elapsed);
    close(fd);
    return 0;
}
