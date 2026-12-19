#include <stdint.h>
#include <hls_math.h>
#include <ap_int.h>
#include "nco_lut.h"

#define RX_COMPLEX       28551
#define TEMPLATE_COMPLEX 4384

#define RX_SCALARS       (RX_COMPLEX * 2)
#define TEMPLATE_SCALARS (TEMPLATE_COMPLEX * 2)

#define FS_HZ            30720000.0f
#define PSS_PAIR_START   2208
#define MAX_DELAY        64

#define RX_WIN_COMPLEX   (MAX_DELAY + TEMPLATE_COMPLEX)
#define RX_WIN_SCALARS   (RX_WIN_COMPLEX * 2)

#define COARSE_STEP      4
#define FINE_RADIUS      4
#define N_CFO            13
#define N_FINE_CFO       5
#define N_BRANCHES       26
#define MAX_TOP_K        4
#define MAX_REFINED      36

#define PI_F             3.14159265358979323846f
#define RELATIVE_THRESHOLD 0.60f

static const float CFO_BANK[N_CFO] = {
    -60000.0f, -50000.0f, -40000.0f,
    -30000.0f, -20000.0f, -10000.0f,
         0.0f,
     10000.0f,  20000.0f,  30000.0f,
     40000.0f,  50000.0f,  60000.0f
};

static const float FINE_CFO[N_FINE_CFO] = {
    -5000.0f, -2500.0f, 0.0f, 2500.0f, 5000.0f
};

struct Branch {
    float score;
    int timing;
    int cfo_index;
    int nid2;
};

struct RefinedPeak {
    float score;
    float timing_float;
    int timing;
    float cfo;
    int nid2;
    float psr;
};

// ------------------------------------------------------------
// Fixed-point correlation: integer NCO + integer MAC, no float in the loop.
// Same maths as the float version: score = |sum rx*conj(t*osc)| / sqrt(Erx*Eref)
// ------------------------------------------------------------
#define PHASE_K   (4294967296.0f / FS_HZ)   // cfo_hz -> 32-bit phase increment
#define ROT_SHIFT 12                        // rotated template = t*osc*2^(15-12)
#define ROT_SCALE (1.0f / (float)(1 << (15 - ROT_SHIFT)))
typedef ap_int<48> acc_t;

static inline int16_t lo16(uint32_t w) { return (int16_t)(w & 0xFFFF); }
static inline int16_t hi16(uint32_t w) { return (int16_t)(w >> 16); }

static float correlation_score(
    const uint32_t rx_pk[RX_WIN_COMPLEX],
    const uint32_t t0_pk[TEMPLATE_COMPLEX],
    const uint32_t t1_pk[TEMPLATE_COMPLEX],
    const float rx_energy,          // energy of the rx window at this delay
    const float ref_energy,         // energy of the selected template
    int nid2,
    int local_start,
    float cfo_hz
) {
    #pragma HLS INLINE off

    const uint32_t inc  = (uint32_t)(int32_t)(cfo_hz * PHASE_K);
    const uint32_t inc2 = inc << 1;

    acc_t acc_i[2] = {0, 0};
    acc_t acc_q[2] = {0, 0};
    #pragma HLS ARRAY_PARTITION variable=acc_i complete
    #pragma HLS ARRAY_PARTITION variable=acc_q complete

    uint32_t phase = 0;
    CORR: for (int m = 0; m < TEMPLATE_COMPLEX / 2; ++m) {
        #pragma HLS PIPELINE II=1
        for (int u = 0; u < 2; ++u) {
            #pragma HLS UNROLL
            const int n = 2 * m + u;
            const uint32_t ph  = phase + (u ? inc : 0u);
            const uint32_t idx = ((ph + (1u << 21)) >> 22) & (NCO_SIZE - 1);
            const int oc = COS_LUT[idx];
            const int os = SIN_LUT[idx];

            const uint32_t rw = rx_pk[local_start + n];
            const uint32_t tw = (nid2 == 0) ? t0_pk[n] : t1_pk[n];
            const int ri = lo16(rw);
            const int rq = hi16(rw);
            const int ti = lo16(tw);
            const int tq = hi16(tw);

            const int rot_i = (ti * oc - tq * os) >> ROT_SHIFT;
            const int rot_q = (ti * os + tq * oc) >> ROT_SHIFT;

            acc_i[u] += (acc_t)ri * rot_i + (acc_t)rq * rot_q;
            acc_q[u] += (acc_t)rq * rot_i - (acc_t)ri * rot_q;
        }
        phase += inc2;
    }

    const float ci = (float)(acc_i[0] + acc_i[1]) * ROT_SCALE;
    const float cq = (float)(acc_q[0] + acc_q[1]) * ROT_SCALE;
    const float corr_power  = ci * ci + cq * cq;
    const float denominator = rx_energy * ref_energy;
    if (denominator <= 0.0f)
        return 0.0f;
    return hls::sqrtf(corr_power / denominator);
}

static float parabolic_offset(float ym, float y0, float yp) {
    const float denominator = ym - 2.0f * y0 + yp;
    if (hls::fabsf(denominator) < 1.0e-12f)
        return 0.0f;
    float offset = 0.5f * (ym - yp) / denominator;
    if (offset > 0.5f) offset = 0.5f;
    if (offset < -0.5f) offset = -0.5f;
    return offset;
}

// ------------------------------------------------------------
// Top-Level HLS Function (All 7 Parameters Mapped)
// ------------------------------------------------------------
void cpp_sync(
    const int16_t rx_iq[RX_SCALARS],
    const int16_t template0_iq[TEMPLATE_SCALARS],
    const int16_t template1_iq[TEMPLATE_SCALARS],
    int *timing_sample,
    int *cfo_hz,
    int *n_id2,
    int *adaptive_top_k,
    int *status
) {
    // 3 Memory Interfaces (Parameters 1, 2, 3)
    #pragma HLS INTERFACE m_axi port=rx_iq offset=slave bundle=gmem0 depth=57102
    #pragma HLS INTERFACE m_axi port=template0_iq offset=slave bundle=gmem1 depth=8768
    #pragma HLS INTERFACE m_axi port=template1_iq offset=slave bundle=gmem2 depth=8768

    // 5 Control / Scalar Output Parameters (Parameters 4, 5, 6, 7, and AXI Return)
    #pragma HLS INTERFACE s_axilite port=timing_sample bundle=control
    #pragma HLS INTERFACE s_axilite port=cfo_hz bundle=control
    #pragma HLS INTERFACE s_axilite port=n_id2 bundle=control
    #pragma HLS INTERFACE s_axilite port=adaptive_top_k bundle=control
    #pragma HLS INTERFACE s_axilite port=status bundle=control
    #pragma HLS INTERFACE s_axilite port=return bundle=control

    // I and Q packed into one 32-bit word: one BRAM read per complex sample.
    uint32_t rx_pk[RX_WIN_COMPLEX];
    uint32_t t0_pk[TEMPLATE_COMPLEX];
    uint32_t t1_pk[TEMPLATE_COMPLEX];
    #pragma HLS BIND_STORAGE variable=rx_pk type=ram_2p impl=bram
    #pragma HLS BIND_STORAGE variable=t0_pk type=ram_2p impl=bram
    #pragma HLS BIND_STORAGE variable=t1_pk type=ram_2p impl=bram

    // Energies are independent of CFO: compute once instead of per correlation.
    float rx_energy_tab[MAX_DELAY + 1];
    float ref_energy_tab[2];

    int16_t pend_i = 0;
    COPY_RX: for (int i = 0; i < RX_WIN_SCALARS; ++i) {
        #pragma HLS PIPELINE II=1
        const int16_t v = rx_iq[2 * PSS_PAIR_START + i];
        if ((i & 1) == 0) pend_i = v;
        else rx_pk[i >> 1] = ((uint32_t)(uint16_t)v << 16) | (uint16_t)pend_i;
    }

    int16_t p0 = 0, p1 = 0;
    acc_t e0 = 0, e1 = 0;
    COPY_TEMPLATES: for (int i = 0; i < TEMPLATE_SCALARS; ++i) {
        #pragma HLS PIPELINE II=1
        const int16_t a = template0_iq[i];
        const int16_t b = template1_iq[i];
        if ((i & 1) == 0) { p0 = a; p1 = b; }
        else {
            t0_pk[i >> 1] = ((uint32_t)(uint16_t)a << 16) | (uint16_t)p0;
            t1_pk[i >> 1] = ((uint32_t)(uint16_t)b << 16) | (uint16_t)p1;
            e0 += (acc_t)p0 * p0 + (acc_t)a * a;
            e1 += (acc_t)p1 * p1 + (acc_t)b * b;
        }
    }
    ref_energy_tab[0] = (float)e0;
    ref_energy_tab[1] = (float)e1;

    // Sliding-window rx energy for every delay 0..MAX_DELAY (exact integer).
    acc_t win = 0;
    RXE_INIT: for (int n = 0; n < TEMPLATE_COMPLEX; ++n) {
        #pragma HLS PIPELINE II=1
        const uint32_t w = rx_pk[n];
        win += (acc_t)lo16(w) * lo16(w) + (acc_t)hi16(w) * hi16(w);
    }
    rx_energy_tab[0] = (float)win;
    RXE_SLIDE: for (int d = 0; d < MAX_DELAY; ++d) {
        #pragma HLS PIPELINE II=1
        const uint32_t wo = rx_pk[d];
        const uint32_t wn = rx_pk[d + TEMPLATE_COMPLEX];
        win += (acc_t)lo16(wn) * lo16(wn) + (acc_t)hi16(wn) * hi16(wn)
             - (acc_t)lo16(wo) * lo16(wo) - (acc_t)hi16(wo) * hi16(wo);
        rx_energy_tab[d + 1] = (float)win;
    }

    *timing_sample = -1;
    *cfo_hz = 0;
    *n_id2 = -1;
    *adaptive_top_k = 0;
    *status = 0;

    Branch branches[N_BRANCHES];
    int branch_count = 0;

    for (int nid = 0; nid < 2; ++nid) {
        for (int cf = 0; cf < N_CFO; ++cf) {
            float best_score = -1.0f;
            int best_timing = PSS_PAIR_START;

            for (int delay = 0; delay <= MAX_DELAY; delay += COARSE_STEP) {
                const float score = correlation_score(
                    rx_pk, t0_pk, t1_pk, rx_energy_tab[delay], ref_energy_tab[nid],
                    nid, delay, CFO_BANK[cf]
                );

                if (score > best_score) {
                    best_score = score;
                    best_timing = PSS_PAIR_START + delay;
                }
            }

            branches[branch_count].score = best_score;
            branches[branch_count].timing = best_timing;
            branches[branch_count].cfo_index = cf;
            branches[branch_count].nid2 = nid;
            ++branch_count;
        }
    }

    for (int i = 0; i < N_BRANCHES; ++i) {
        for (int j = i + 1; j < N_BRANCHES; ++j) {
            if (branches[j].score > branches[i].score) {
                const Branch temp = branches[i];
                branches[i] = branches[j];
                branches[j] = temp;
            }
        }
    }

    const float best_coarse = branches[0].score;
    const float second_coarse = branches[1].score;
    const float ratio = best_coarse / (second_coarse + 1.0e-12f);

    int top_k;
    if (ratio > 1.20f)
        top_k = 1;
    else if (ratio > 1.08f)
        top_k = 2;
    else
        top_k = MAX_TOP_K;

    Branch selected[MAX_TOP_K];
    int selected_count = 0;

    for (int i = 0; i < N_BRANCHES; ++i) {
        bool duplicate = false;
        for (int j = 0; j < selected_count; ++j) {
            const int timing_difference = branches[i].timing - selected[j].timing;
            const int cfo_difference = branches[i].cfo_index - selected[j].cfo_index;
            const bool same_timing = (timing_difference > -COARSE_STEP) && (timing_difference < COARSE_STEP);
            const bool same_cfo = (cfo_difference == 0);

            if (branches[i].nid2 == selected[j].nid2 && same_timing && same_cfo) {
                duplicate = true;
            }
        }

        if (!duplicate && selected_count < top_k) {
            selected[selected_count] = branches[i];
            ++selected_count;
        }

        if (selected_count >= top_k)
            break;
    }

    RefinedPeak refined[MAX_REFINED];
    int refined_count = 0;

    for (int b = 0; b < selected_count; ++b) {
        const Branch current = selected[b];

        int lo = current.timing - FINE_RADIUS;
        int hi = current.timing + FINE_RADIUS;

        if (lo < PSS_PAIR_START) lo = PSS_PAIR_START;
        if (hi > PSS_PAIR_START + MAX_DELAY) hi = PSS_PAIR_START + MAX_DELAY;

        const int timing_count = hi - lo + 1;
        float score_matrix[9][N_FINE_CFO];
        float best_fine_score = -1.0f;
        int best_fine_cfo_index = 0;

        for (int f = 0; f < N_FINE_CFO; ++f) {
            const float candidate_cfo = CFO_BANK[current.cfo_index] + FINE_CFO[f];

            for (int ti = 0; ti < timing_count; ++ti) {
                const int timing = lo + ti;
                const float score = correlation_score(
                    rx_pk, t0_pk, t1_pk, rx_energy_tab[timing - PSS_PAIR_START],
                    ref_energy_tab[current.nid2],
                    current.nid2, timing - PSS_PAIR_START, candidate_cfo
                );

                score_matrix[ti][f] = score;
                if (score > best_fine_score) {
                    best_fine_score = score;
                    best_fine_cfo_index = f;
                }
            }
        }

        const float final_cfo = CFO_BANK[current.cfo_index] + FINE_CFO[best_fine_cfo_index];
        float profile[9];
        for (int ti = 0; ti < timing_count; ++ti) {
            profile[ti] = score_matrix[ti][best_fine_cfo_index];
        }

        for (int p = 1; p < timing_count - 1; ++p) {
            const bool local_peak = (profile[p] >= profile[p - 1]) && (profile[p] > profile[p + 1]);
            if (!local_peak)
                continue;

            float offset = parabolic_offset(profile[p - 1], profile[p], profile[p + 1]);
            float sidelobe = 0.0f;
            for (int q = 0; q < timing_count; ++q) {
                if ((q < p - 2) || (q > p + 2)) {
                    if (profile[q] > sidelobe)
                        sidelobe = profile[q];
                }
            }

            const float psr = profile[p] / (sidelobe + 1.0e-12f);
            if (refined_count < MAX_REFINED) {
                refined[refined_count].score = profile[p];
                refined[refined_count].timing = lo + p;
                refined[refined_count].timing_float = (float)(lo + p) + offset;
                refined[refined_count].cfo = final_cfo;
                refined[refined_count].nid2 = current.nid2;
                refined[refined_count].psr = psr;
                ++refined_count;
            }
        }
    }

    if (refined_count == 0) {
        const Branch fallback = branches[0];
        int lo = fallback.timing - FINE_RADIUS;
        int hi = fallback.timing + FINE_RADIUS;
        if (lo < PSS_PAIR_START) lo = PSS_PAIR_START;
        if (hi > PSS_PAIR_START + MAX_DELAY) hi = PSS_PAIR_START + MAX_DELAY;

        float best_score = -1.0f;
        int best_timing = lo;
        for (int t = lo; t <= hi; ++t) {
            const float score = correlation_score(
                rx_pk, t0_pk, t1_pk, rx_energy_tab[t - PSS_PAIR_START],
                ref_energy_tab[fallback.nid2],
                fallback.nid2, t - PSS_PAIR_START, CFO_BANK[fallback.cfo_index]
            );
            if (score > best_score) {
                best_score = score;
                best_timing = t;
            }
        }

        refined[0].score = best_score;
        refined[0].timing = best_timing;
        refined[0].timing_float = (float)best_timing;
        refined[0].cfo = CFO_BANK[fallback.cfo_index];
        refined[0].nid2 = fallback.nid2;
        refined[0].psr = 0.0f;
        refined_count = 1;
    }

    float global_peak = 0.0f;
    int strongest_index = 0;
    for (int i = 0; i < refined_count; ++i) {
        if (refined[i].score > global_peak) {
            global_peak = refined[i].score;
            strongest_index = i;
        }
    }

    const float threshold = RELATIVE_THRESHOLD * global_peak;
    int chosen_index = strongest_index;
    bool credible_found = false;

    for (int i = 0; i < refined_count; ++i) {
        if (refined[i].score >= threshold) {
            if (!credible_found || refined[i].timing < refined[chosen_index].timing) {
                chosen_index = i;
                credible_found = true;
            }
        }
    }

    const RefinedPeak result = refined[chosen_index];
    *timing_sample  = (int)(result.timing_float + 0.5f);
    *cfo_hz         = (int)(result.cfo + 0.5f);
    *n_id2          = result.nid2;
    *adaptive_top_k = top_k;
    *status         = 1;
}