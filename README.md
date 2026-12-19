Senior Design Project · Team CIM-01 · Semester VII, 2026–27

# Low-Latency Timing Synchronization for 5G V2X Communication

Department of Electronics and Communication Engineering, KLE Technological University, Hubballi

Guide: Prof. Nivedita Shettar

Laxmi S H Laxmi M Sachin Kartik S Hiremath Raghavendra Urankar

[Problem](#problem) [Methods](#methods) [Software results](#software) [Why Method 1](#why) [FPGA results](#hardware) [Limits & future](#limits) [References](#refs)

## Why synchronization matters

Every V2X link begins with finding the symbol timing and carrier-frequency offset (CFO) of the sidelink synchronization signal (S-PSS/S-SSS).

### Problem statement

Develop a low-latency synchronization mechanism for 5G V2X communication that can accurately detect timing offsets between transmitted and received vehicular signals under high-mobility and multipath channel conditions.

### Objectives

1. Study synchronization challenges under high mobility and multipath.
2. Develop a low-latency method for accurate timing-offset detection.
3. Evaluate it under different channel conditions.
4. Implement the selected method on the PYNQ-Z2 FPGA and verify it against the software model.

**Scope.** A baseband simulation with software-generated 16-bit I/Q samples. No over-the-air RF testing, and not a full 3GPP-compliant receiver.

## Three methods, one search problem

All three correlate the received samples with the known S-PSS for each identity; they differ in how the search over timing, CFO and identity is organized.

- Received I/Q samples
- Coarse timing scan (step 4)
- Test 13 CFO hypotheses × 2 identities
- Adaptive Top-K shortlist (K = 1, 2 or 4)
- Fine timing and CFO search near candidates
- Earliest reliable peak
- Timing, CFO, N_ID2, status

### Method 1 – Adaptive hierarchical (selected)

Search quickly over a wide range, then spend extra calculations only around the most promising peaks. Watch-out: correct acquisition is lower than Method 3, and detection alone does not prove the first arriving path was found.

## Software comparison

Python (Google Colab): 18 operating points × 500 trials = 9,000 shared captures; AWGN and three-path channels, −6/0/+6 dB, 0/120/240 km/h; thresholds calibrated for 5 % false alarm.

| Metric | Method 1 | Method 2 | Method 3 |
| --- | --- | --- | --- |
| Detection PD (%) | 99.76 | 99.34 | 99.47 |
| Correct acquisition (%) | 61.61 | 61.90 | 67.59 |
| First-path RMSE (samples) | 2.68 | 3.00 | 2.42 |
| CFO MAE (Hz) | 880 | 629 | 2,645 |
| Median Python time (ms) | 10.47 | 12.89 | 86.31 |
| Complex MACs (M) | 2.15 | 0.52 | 3.87 |
| Measured false alarm (%) | 4.22 | 4.26 | 4.14 |

### Median processing time (ms)

Method 1 (selected)

**10.47**

Method 2

**12.89**

Method 3

**86.31**

**Read with care.** Detection probability is not timing success: correct acquisition also requires the right first-path timing, which is why it is only 62–68 %. In the three-path channel acquisition is about 30 % for Methods 1–2 and 42 % for Method 3.

## Why Method 1 went to hardware

### Reasons

- Highest detection probability and shortest runtime, about 8× faster than Method 3, with false alarm below 5 %.
- Matches the low-latency goal.
- The coarse search is a regular correlation workload and the adaptive shortlist refines only the strongest candidates, which suits FPGA parallelism.

### Accepted trade-off

Method 3 acquires and times better but needs 86.31 ms and 3.87 M MACs. Method 2 has fewer MACs and the best CFO error but lower detection.

## FPGA implementation and results

Method 1 as the HLS IP core `cpp_sync_0` on the PYNQ-Z2 (Zynq-7000 XC7Z020), PL clock 125 MHz, controlled from Python over AXI4-Lite; the IP reads I/Q and templates from DDR over AXI masters.

**100 %** AWGN acquisition and joint lock from +5 dB

**64–73 %** three-path acquisition from +5 dB

**154.47 ms** latency plateau at ≥ +10 dB (≈ 19.3 M cycles)

**≈ 28×** faster than the on-board ARM (modelled, 26–29×)

AWGN Three-path Correct acquisition (%) vs nominal SNR (dB), 100 trials per point

### Adaptive Top-K

After 442 coarse evaluations the IP keeps K = 1, 2 or 4 branches from the best/second-best ratio (>1.20 → 1, >1.08 → 2, else 4). At ≥ +10 dB fine work falls from 180 to 45 evaluations (75 % less); total evaluations range 487–622.

### Mobility (30–360 km/h)

Timing and acquisition stayed correct at all six speeds (100 %, RMSE 0). The CFO output moves in about 2.5 kHz steps, so Doppler tracking is **not** demonstrated.

**Latency in context.** Python on a desktop CPU takes 10.47 ms, so this first, non-optimized design (163.14 ms mean) is slower in wall-clock time. The ARM figure (≈ 4,549 ms) is modelled from five timed correlations. Hardware tests used Hanning-smoothed pseudo-random templates, delays on a 4-sample grid and a nominal SNR 28 dB above the effective one, so software and hardware trends, not exact values, should be compared. Vivado utilization and timing reports and hardware false-alarm tests are still to be done.

## Limitations and future scope

### Limitations

- FPGA latency far above real-time V2X needs.
- Multipath acquisition limited to 64–73 % on hardware, 30 % in software.
- Doppler not resolved below about 2.5 kHz.
- Software-generated baseband I/Q only.

### Future scope

- Parallel correlators, pipelining and fixed-point normalization toward millisecond latency.
- Better first-path selection in multipath; finer CFO resolution.
- RF front end, S-SSS, and later sidelink receiver stages.

## References

1. 3GPP TS 38.211, NR; Physical channels and modulation (S-PSS, S-SSS definitions).
2. J. Zhang et al., “A robust timing synchronization algorithm based on PSSS for LTE-V2X,” *Computers*, vol. 13, no. 1, p. 12, 2024.
3. Y.-H. You and Y.-A. Jung, “Complexity-efficient sidelink synchronization signal detection scheme for cellular V2X,” *Mathematics*, vol. 11, no. 18, p. 4003, 2023.
4. R. Tuninato et al., “A comprehensive study on the synchronization procedure in 5G NR with 3GPP-compliant link-level simulator,” *EURASIP J. Wireless Commun. Netw.*, art. 111, 2023.
5. J. Oh, K. Kwak and K. Lee, “Timing offset independent PSCCH detection method for 5G-NR V2X SL systems,” IEEE ICCE, 2024.
6. M. Abbasi et al., “Synchronization techniques in D2D- and V2V-enabled cellular networks: a survey,” *Comput. Electr. Eng.*, vol. 90, 106955, 2021.
7. TUL PYNQ-Z2 manual; AMD DS190, UG585, UG994, UG1399; Arm IHI 0022; PYNQ documentation.

Senior Design Project Report, KLE Technological University, 2026–27. Figures are from the project’s Colab notebook and PYNQ-Z2 test logs.