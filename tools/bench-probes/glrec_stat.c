/*
 * Greenlight OS — Flight Recorder (`events.glrec`) Byte-Range Percentile Analyzer
 *
 * Scans an `events.glrec` session stream (framed GLR1 or raw NDJSON) across an
 * optional byte range [start_offset, end_offset] and emits exact p50/p95/p99/max
 * telemetry for CarPlay Events RTT, queueing, Screen RX gaps, VPU pacing, and
 * CODA960 decode latency.
 *
 * Usage: glrec_stat <events.glrec> [start_offset=0] [end_offset=-1]
 */
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int cmp_u32(const void *a, const void *b) {
    uint32_t ua = *(const uint32_t *)a;
    uint32_t ub = *(const uint32_t *)b;
    return (ua > ub) - (ua < ub);
}

static int extract_u64(const char *line, const char *key, uint64_t *out) {
    const char *p = strstr(line, key);
    if (!p) return 0;
    p += strlen(key);
    char *end = NULL;
    unsigned long long v = strtoull(p, &end, 10);
    if (end == p) return 0;
    *out = (uint64_t)v;
    return 1;
}

static uint32_t clamp_u32(uint64_t x) {
    return (x > (uint64_t)UINT32_MAX) ? UINT32_MAX : (uint32_t)x;
}

typedef struct {
    uint32_t *vals;
    size_t n;
    size_t cap;
} vec_t;

static void vec_push(vec_t *v, uint32_t x) {
    if (v->n == v->cap) {
        size_t ncap = v->cap ? v->cap * 2 : 1024;
        uint32_t *nv = (uint32_t *)realloc(v->vals, ncap * sizeof(uint32_t));
        if (!nv) return;
        v->vals = nv;
        v->cap = ncap;
    }
    v->vals[v->n++] = x;
}

static void print_stats_ms(const char *name, vec_t *v) {
    if (v->n == 0) {
        printf("%s: n=0\n", name);
        return;
    }
    qsort(v->vals, v->n, sizeof(uint32_t), cmp_u32);
    uint64_t sum = 0;
    size_t gt25 = 0, gt40 = 0, gt70 = 0;
    for (size_t i = 0; i < v->n; i++) {
        sum += v->vals[i];
        if (v->vals[i] > 25000U) gt25++;
        if (v->vals[i] > 40000U) gt40++;
        if (v->vals[i] > 70000U) gt70++;
    }
    double avg = (double)sum / (double)v->n / 1000.0;
    double p50 = (double)v->vals[(size_t)((double)(v->n - 1) * 0.50 + 0.5)] / 1000.0;
    double p95 = (double)v->vals[(size_t)((double)(v->n - 1) * 0.95 + 0.5)] / 1000.0;
    double p99 = (double)v->vals[(size_t)((double)(v->n - 1) * 0.99 + 0.5)] / 1000.0;
    double mx  = (double)v->vals[v->n - 1] / 1000.0;
    printf("%s: n=%zu avg=%.2fms p50=%.2fms p95=%.2fms p99=%.2fms max=%.2fms "
           "(>25ms=%zu >40ms=%zu >70ms=%zu)\n",
           name, v->n, avg, p50, p95, p99, mx, gt25, gt40, gt70);
}

int main(int argc, char **argv) {
    if (argc < 2) {
        fprintf(stderr, "usage: %s <events.glrec> [start_offset] [end_offset]\n", argv[0]);
        return 1;
    }
    FILE *f = fopen(argv[1], "rb");
    if (!f) {
        perror("fopen");
        return 1;
    }
    long start_off = (argc > 2) ? atol(argv[2]) : 0;
    long end_off   = (argc > 3) ? atol(argv[3]) : -1;
    if (start_off > 0 && fseek(f, start_off, SEEK_SET) != 0) {
        perror("fseek");
        fclose(f);
        return 1;
    }

    vec_t ev_rtt = {0}, ev_q = {0}, sc_gap = {0}, vpu_gap = {0}, vpu_dec = {0};
    size_t hid_udp = 0, ev_tx = 0, ev_rx_err = 0;
    size_t vpu_lag1 = 0, vpu_lag2p = 0, vpu_idr = 0;
    uint64_t vpu_lag_max = 0;
    size_t stats_n = 0;
    uint64_t stats_sent_sum = 0, stats_enc_sum = 0, stats_loss_max = 0, stats_bps_sum = 0;

    char line[4096];
    while (fgets(line, sizeof(line), f)) {
        if (end_off >= 0 && ftell(f) > end_off) break;
        /* Skip any binary GLR1 framing prefix before the JSON object. */
        const char *json = strchr(line, '{');
        if (!json) continue;

        if (strstr(json, "\"t\":\"cp_ev_rx\"")) {
            uint64_t rtt = 0, st = 200;
            if (extract_u64(json, "\"rtt_us\":", &rtt)) vec_push(&ev_rtt, clamp_u32(rtt));
            if (extract_u64(json, "\"status\":", &st) && st != 200) ev_rx_err++;
        } else if (strstr(json, "\"t\":\"cp_ev_tx\"")) {
            ev_tx++;
            uint64_t q = 0;
            if (extract_u64(json, "\"queue_us\":", &q)) vec_push(&ev_q, clamp_u32(q));
        } else if (strstr(json, "\"t\":\"cp_hid_udp\"")) {
            hid_udp++;
        } else if (strstr(json, "\"t\":\"cp_sc_rx\"")) {
            uint64_t gap = 0;
            if (extract_u64(json, "\"gap_us\":", &gap)) vec_push(&sc_gap, clamp_u32(gap));
        } else if (strstr(json, "\"t\":\"vpu_frame\"")) {
            uint64_t rgap = 0, vus = 0, lag = 0;
            if (extract_u64(json, "\"read_gap_us\":", &rgap)) vec_push(&vpu_gap, clamp_u32(rgap));
            if (extract_u64(json, "\"vpu_us\":", &vus)) vec_push(&vpu_dec, clamp_u32(vus));
            if (extract_u64(json, "\"lag\":", &lag)) {
                if (lag == 1) vpu_lag1++;
                else if (lag >= 2) vpu_lag2p++;
                if (lag > vpu_lag_max) vpu_lag_max = lag;
            }
            if (strstr(json, "\"idr\":true")) vpu_idr++;
        } else if (strstr(json, "\"t\":\"cp_stats\"")) {
            uint64_t bps = 0, enc = 0, sent = 0, loss = 0;
            (void)extract_u64(json, "\"tx_bps\":", &bps);
            (void)extract_u64(json, "\"enc_fps\":", &enc);
            (void)extract_u64(json, "\"sent_fps\":", &sent);
            (void)extract_u64(json, "\"loss_x10000\":", &loss);
            stats_n++;
            stats_bps_sum += bps;
            stats_enc_sum += enc;
            stats_sent_sum += sent;
            if (loss > stats_loss_max) stats_loss_max = loss;
        }
    }
    fclose(f);

    printf("GLREC_COUNTS hid_udp=%zu ev_tx=%zu ev_rx=%zu ev_rx_err=%zu "
           "vpu_idr=%zu vpu_lag1=%zu vpu_lag2p=%zu vpu_lag_max=%llu\n",
           hid_udp, ev_tx, ev_rtt.n, ev_rx_err, vpu_idr, vpu_lag1, vpu_lag2p,
           (unsigned long long)vpu_lag_max);
    if (stats_n > 0) {
        printf("GLREC_CP_STATS n=%zu avg_tx_kbps=%.1f avg_enc_fps=%.1f "
               "avg_sent_fps=%.1f max_loss_x10000=%llu\n",
               stats_n,
               (double)stats_bps_sum / (double)stats_n / 1000.0,
               (double)stats_enc_sum / (double)stats_n,
               (double)stats_sent_sum / (double)stats_n,
               (unsigned long long)stats_loss_max);
    }
    print_stats_ms("EV_RTT", &ev_rtt);
    print_stats_ms("EV_QUEUE", &ev_q);
    print_stats_ms("SC_RX_GAP", &sc_gap);
    print_stats_ms("VPU_READ_GAP", &vpu_gap);
    print_stats_ms("VPU_DEC_US", &vpu_dec);

    free(ev_rtt.vals);
    free(ev_q.vals);
    free(sc_gap.vals);
    free(vpu_gap.vals);
    free(vpu_dec.vals);
    return 0;
}
