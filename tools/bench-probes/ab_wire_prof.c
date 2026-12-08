/*
 * Greenlight OS — Dual-Stack IPv4/IPv6 Wi-Fi Wire Profiler (AF_PACKET)
 *
 * Captures raw L2 frames on a Linux wireless AP interface (e.g., wlan0) for
 * a bounded duration and reports per-flow:
 *   - TX/RX packet, data-packet, and payload-byte counts
 *   - Exact IPv4 TOS / IPv6 Traffic Class (DSCP/WMM AC) histograms
 *   - Inbound data inter-packet gaps (>25ms, >40ms, >70ms, max_ms)
 *   - Wire-level TCP TX->RX RPC RTT percentiles (p50, p95, p99, max)
 *
 * Usage: ab_wire_prof [iface=wlan0] [duration_sec=15]
 */
#define _DEFAULT_SOURCE
#define _POSIX_C_SOURCE 200809L
#include <arpa/inet.h>
#include <errno.h>
#include <linux/if_ether.h>
#include <linux/if_packet.h>
#include <net/if.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/select.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>

static uint64_t now_us(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000ULL + (uint64_t)(ts.tv_nsec / 1000L);
}

typedef struct {
    int used;
    uint8_t ipver;   /* 4 or 6 */
    uint8_t proto;   /* 6=TCP, 17=UDP */
    uint16_t local_port;
    uint16_t remote_port;
    uint64_t tx_pkts;
    uint64_t tx_bytes;
    uint64_t tx_data_pkts;
    uint64_t rx_pkts;
    uint64_t rx_bytes;
    uint64_t rx_data_pkts;
    uint32_t tx_tos_counts[256];
    uint32_t rx_tos_counts[256];
    uint64_t last_rx_data_us;
    uint64_t rx_gap_gt25;
    uint64_t rx_gap_gt40;
    uint64_t rx_gap_gt70;
    uint64_t rx_gap_max_us;
    uint64_t pending_tx_us;
    int has_pending;
    uint32_t rtts_us[4096];
    int rtt_count;
} flow_t;

#define MAX_FLOWS 64
static flow_t flows[MAX_FLOWS];

static flow_t *get_flow(uint8_t ipver, uint8_t proto, uint16_t lport, uint16_t rport) {
    for (int i = 0; i < MAX_FLOWS; i++) {
        if (flows[i].used && flows[i].ipver == ipver && flows[i].proto == proto
            && flows[i].local_port == lport && flows[i].remote_port == rport) {
            return &flows[i];
        }
    }
    for (int i = 0; i < MAX_FLOWS; i++) {
        if (!flows[i].used) {
            memset(&flows[i], 0, sizeof(flow_t));
            flows[i].used = 1;
            flows[i].ipver = ipver;
            flows[i].proto = proto;
            flows[i].local_port = lport;
            flows[i].remote_port = rport;
            return &flows[i];
        }
    }
    return NULL;
}

static int cmp_u32(const void *a, const void *b) {
    uint32_t ua = *(const uint32_t *)a;
    uint32_t ub = *(const uint32_t *)b;
    return (ua > ub) - (ua < ub);
}

static void print_tos_hist(const char *label, const uint32_t counts[256]) {
    int first = 1;
    printf("%s={", label);
    for (int i = 0; i < 256; i++) {
        if (counts[i] > 0) {
            if (!first) printf(",");
            printf("0x%02x:%u", i, counts[i]);
            first = 0;
        }
    }
    printf("}");
}

int main(int argc, char **argv) {
    const char *ifname = (argc > 1) ? argv[1] : "wlan0";
    int dur_sec = (argc > 2) ? atoi(argv[2]) : 15;
    if (dur_sec <= 0 || dur_sec > 600) dur_sec = 15;

    int fd = socket(AF_PACKET, SOCK_RAW, htons(ETH_P_ALL));
    if (fd < 0) {
        perror("socket");
        return 1;
    }

    struct ifreq ifr;
    memset(&ifr, 0, sizeof(ifr));
    strncpy(ifr.ifr_name, ifname, IFNAMSIZ - 1);
    if (ioctl(fd, SIOCGIFINDEX, &ifr) < 0) {
        perror("SIOCGIFINDEX");
        close(fd);
        return 1;
    }
    int ifindex = ifr.ifr_ifindex;

    uint8_t local_mac[6] = {0};
    if (ioctl(fd, SIOCGIFHWADDR, &ifr) == 0) {
        memcpy(local_mac, ifr.ifr_hwaddr.sa_data, 6);
    }

    struct sockaddr_ll sll;
    memset(&sll, 0, sizeof(sll));
    sll.sll_family = AF_PACKET;
    sll.sll_protocol = htons(ETH_P_ALL);
    sll.sll_ifindex = ifindex;
    if (bind(fd, (struct sockaddr *)&sll, sizeof(sll)) < 0) {
        perror("bind");
        close(fd);
        return 1;
    }

    int rcvbuf = 2 * 1024 * 1024;
    (void)setsockopt(fd, SOL_SOCKET, SO_RCVBUF, &rcvbuf, sizeof(rcvbuf));

    uint64_t t_start = now_us();
    uint64_t t_end = t_start + (uint64_t)dur_sec * 1000000ULL;
    uint8_t buf[2048];
    uint64_t total_tx = 0, total_rx = 0;

    while (1) {
        uint64_t t_now = now_us();
        if (t_now >= t_end) break;
        uint64_t rem = t_end - t_now;
        struct timeval tv;
        tv.tv_sec = (time_t)(rem / 1000000ULL);
        tv.tv_usec = (suseconds_t)(rem % 1000000ULL);
        fd_set rfds;
        FD_ZERO(&rfds);
        FD_SET(fd, &rfds);
        int sr = select(fd + 1, &rfds, NULL, NULL, &tv);
        if (sr <= 0) continue;

        struct sockaddr_ll from;
        socklen_t fromlen = sizeof(from);
        ssize_t n = recvfrom(fd, buf, sizeof(buf), 0, (struct sockaddr *)&from, &fromlen);
        if (n < 14) continue;
        uint64_t ts = now_us();

        int is_tx = (from.sll_pkttype == PACKET_OUTGOING);
        if (!is_tx && memcmp(buf + 6, local_mac, 6) == 0) is_tx = 1;
        if (is_tx) total_tx++; else total_rx++;

        uint16_t ethertype = (uint16_t)(((uint16_t)buf[12] << 8) | buf[13]);
        uint8_t ipver = 0, proto = 0, tos = 0;
        size_t l4_off = 0;
        size_t l4_len = 0;

        if (ethertype == 0x0800 && n >= 34) {
            if ((buf[14] >> 4) != 4) continue;
            uint8_t ihl = (uint8_t)((buf[14] & 0x0F) * 4);
            if (ihl < 20 || (size_t)(14U + ihl) > (size_t)n) continue;
            ipver = 4;
            uint16_t tot_len = (uint16_t)(((uint16_t)buf[16] << 8) | buf[17]);
            tos = buf[15];
            proto = buf[23];
            l4_off = 14U + ihl;
            if (tot_len >= ihl && l4_off <= (size_t)n) {
                l4_len = (size_t)(tot_len - ihl);
                if (l4_off + l4_len > (size_t)n) l4_len = (size_t)n - l4_off;
            }
        } else if (ethertype == 0x86DD && n >= 54) {
            ipver = 6;
            tos = (uint8_t)(((buf[14] & 0x0F) << 4) | ((buf[15] & 0xF0) >> 4));
            uint16_t plen = (uint16_t)(((uint16_t)buf[18] << 8) | buf[19]);
            proto = buf[20];
            l4_off = 54;
            l4_len = plen;
            if (l4_off + l4_len > (size_t)n) l4_len = (size_t)n - l4_off;
        } else {
            continue;
        }

        if ((proto != 6 && proto != 17) || l4_off + 8 > (size_t)n) continue;
        uint16_t sport = (uint16_t)(((uint16_t)buf[l4_off] << 8) | buf[l4_off + 1]);
        uint16_t dport = (uint16_t)(((uint16_t)buf[l4_off + 2] << 8) | buf[l4_off + 3]);
        uint16_t lport = is_tx ? sport : dport;
        uint16_t rport = is_tx ? dport : sport;

        size_t payload_len = 0;
        if (proto == 6) {
            if (l4_off + 20 > (size_t)n) continue;
            size_t doff = (size_t)(((buf[l4_off + 12] >> 4) & 0x0F) * 4);
            if (doff < 20 || l4_off + doff > (size_t)n) continue;
            payload_len = (l4_len > doff) ? (l4_len - doff) : 0;
        } else {
            payload_len = (l4_len > 8) ? (l4_len - 8) : 0;
        }

        flow_t *fl = get_flow(ipver, proto, lport, rport);
        if (!fl) continue;

        if (is_tx) {
            fl->tx_pkts++;
            fl->tx_bytes += payload_len;
            fl->tx_tos_counts[tos]++;
            if (payload_len > 0) {
                fl->tx_data_pkts++;
                if (proto == 6 && !fl->has_pending) {
                    fl->pending_tx_us = ts;
                    fl->has_pending = 1;
                }
            }
        } else {
            fl->rx_pkts++;
            fl->rx_bytes += payload_len;
            fl->rx_tos_counts[tos]++;
            if (payload_len > 0) {
                fl->rx_data_pkts++;
                if (fl->last_rx_data_us > 0) {
                    uint64_t gap = ts - fl->last_rx_data_us;
                    if (gap > fl->rx_gap_max_us) fl->rx_gap_max_us = gap;
                    if (gap > 25000ULL) fl->rx_gap_gt25++;
                    if (gap > 40000ULL) fl->rx_gap_gt40++;
                    if (gap > 70000ULL) fl->rx_gap_gt70++;
                }
                fl->last_rx_data_us = ts;
                if (proto == 6 && fl->has_pending) {
                    uint64_t rtt = ts - fl->pending_tx_us;
                    fl->has_pending = 0;
                    if (fl->rtt_count < 4096) {
                        fl->rtts_us[fl->rtt_count++] = (uint32_t)rtt;
                    }
                }
            }
        }
    }

    printf("WIRE_SUMMARY iface=%s dur=%ds total_tx=%llu total_rx=%llu\n",
           ifname, dur_sec, (unsigned long long)total_tx, (unsigned long long)total_rx);
    for (int i = 0; i < MAX_FLOWS; i++) {
        if (!flows[i].used) continue;
        flow_t *fl = &flows[i];
        printf("FLOW v%u %s lport=%u rport=%u tx_pkts=%llu tx_data=%llu tx_bytes=%llu "
               "rx_pkts=%llu rx_data=%llu rx_bytes=%llu "
               "rx_gaps(>25ms=%llu,>40ms=%llu,>70ms=%llu,max_ms=%.2f) ",
               fl->ipver, fl->proto == 6 ? "TCP" : "UDP",
               fl->local_port, fl->remote_port,
               (unsigned long long)fl->tx_pkts, (unsigned long long)fl->tx_data_pkts,
               (unsigned long long)fl->tx_bytes,
               (unsigned long long)fl->rx_pkts, (unsigned long long)fl->rx_data_pkts,
               (unsigned long long)fl->rx_bytes,
               (unsigned long long)fl->rx_gap_gt25, (unsigned long long)fl->rx_gap_gt40,
               (unsigned long long)fl->rx_gap_gt70,
               (double)fl->rx_gap_max_us / 1000.0);
        print_tos_hist("tx_tos", fl->tx_tos_counts);
        printf(" ");
        print_tos_hist("rx_tos", fl->rx_tos_counts);
        if (fl->rtt_count > 0) {
            qsort(fl->rtts_us, (size_t)fl->rtt_count, sizeof(uint32_t), cmp_u32);
            double p50 = (double)fl->rtts_us[(int)((double)(fl->rtt_count - 1) * 0.50 + 0.5)] / 1000.0;
            double p95 = (double)fl->rtts_us[(int)((double)(fl->rtt_count - 1) * 0.95 + 0.5)] / 1000.0;
            double p99 = (double)fl->rtts_us[(int)((double)(fl->rtt_count - 1) * 0.99 + 0.5)] / 1000.0;
            double mx  = (double)fl->rtts_us[fl->rtt_count - 1] / 1000.0;
            printf(" wire_rtt(n=%d,p50=%.2fms,p95=%.2fms,p99=%.2fms,max=%.2fms)",
                   fl->rtt_count, p50, p95, p99, mx);
        }
        printf("\n");
    }
    close(fd);
    return 0;
}
