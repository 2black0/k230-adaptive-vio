# PCFR
## Percentile-Calibrated Feature Replenishment for Efficient Equivariant Visual-Inertial Odometry on Embedded RISC-V

**Authors:** Ardy Seto Priambodo, Djoko Purwanto, and Ronny Mardiyanto from *Institut Teknologi Sepuluh Nopember (ITS)*; Kai-Yi Wong from *National Sun Yat-sen University (NSYSU)*.

<p align="center">
  <img src="figures/k230.png" width="28%" alt="Kendryte K230 Setup" />
  <img src="figures/visual-PCFR.png" width="46%" alt="PCFR Adaptation Behavior" />
  <img src="figures/PCFR-trade-off.png" width="23%" alt="Accuracy vs Latency Trade-off" />
</p>

PCFR (Percentile-Calibrated Feature Replenishment) is a causal accepted-observation feedback controller for Equivariant Visual-Inertial Odometry (EqVIO), evaluated natively on the Canaan Kendryte K230 with a 1.6 GHz XuanTie C908 RISC-V core. PCFR extends [EqVIO](https://github.com/pvangoor/eqvio) by switching the next-frame feature replenishment trigger level between 5 and 20 based on observations accepted by the filter, without altering the EqVIO filter equations.

**Features:**
- **Online Observation-Supply Threshold Calibration:** Continuously calibrates $\tau_k = P_{40}(F_k)$ from recently accepted filter observations to trigger replenishment only when needed.
- **Asymmetric Recovery Persistence ($H=5$):** Enforces multi-frame stabilization before lowering the replenishment trigger level, mitigating feature depletion in aggressive motion.
- **Native Embedded RISC-V Support:** Runs single-threaded on the 1.6 GHz XuanTie C908 core with measured controller overhead of 0.959 $\mu$s/frame ($<0.007\%$ of frame time).
- **Lossless 20 Hz Streaming Replay & Stress Testing:** Timestamp-paced 20 Hz streaming reproduction evaluates tail execution time, deadline exceedance, and co-running CPU stress headroom (20--29\% P95 reduction, 45--74\% fewer $>50$ ms exceedances).
- **Multi-Dataset Generalization:** Evaluated without retuning on 11 EuRoC-MAV (pinhole), 6 TUM-VI Room (fisheye), 9 UZH-FPV sequences on the K230, and desktop full-resolution EqVIO.

Under 20 Hz streaming replay, PCFR reduces mean per-sequence P95 pipeline execution time relative to Default EqVIO by **29.1% on EuRoC-MAV** (35.27 to 25.00 ms) and **15.2% on TUM-VI** (24.94 to 21.14 ms), lowers mean CPU occupancy by **9.3 and 4.4 percentage points**, and lowers mean SE(3) RMSE ATE from 0.318 to **0.291 m** on EuRoC-MAV and from 0.594 to **0.511 m** on TUM-VI with **0/17 divergences**, outperforming all tested static trigger levels (5--40), open-loop matched-duty gating, fixed thresholds ($\tau=4$--$10$), and tracked-count feedback.

**Video Demonstration:**

<div align="center">
  <a href="figures/k230-video.mp4">
    <img src="figures/k230-video.gif" alt="Kendryte K230 Hardware Demonstration" width="85%" />
  </a>
  <p><em>20 Hz streaming replay on Kendryte K230 (click animation to play full video).</em></p>
</div>

**Related Manuscript:**
* **Percentile-Calibrated Feature Replenishment for Efficient Equivariant Visual-Inertial Odometry on Embedded RISC-V**, Ardy Seto Priambodo, Kai-Yi Wong, Djoko Purwanto, and Ronny Mardiyanto.

---

## 1. Structure

- `src/`, `include/`, `libs/`, `external/`: EqVIO and PCFR source.
- `configs/`, `intrinsics.yaml`: estimator and camera configurations.
- `figures/`: hardware setup photo, performance plots, demo GIF, and video.
- `scripts/`: build and EuRoC/TUM-VI run entrypoints; `scripts-old/` preserves legacy tools.
- `other/`: LEVIO, LARVIO, and OpenVINS ports; each has its own README.
- `results/<method>/<dataset>/<sequence>/`: manuscript results for EqVIO,
  PCFR, LARVIO, OpenVINS, and LEVIO. Profiles and PCFR variants are nested
  within each sequence; power logs are in `results/PCFR/Power/`.
- `results/manuscript/`: generated sequence metrics, dataset means, and source
  hashes exported from the archived run summaries.
- `results/revision/`: controlled baseline sweeps (static 5--40, open-loop matched-duty, fixed $\tau=4$--$10$, tracked-count feedback), clamped/$u_k=0$ shortfall and sensitivity ablations, 4 s blur stress test, desktop full-resolution EqVIO, 9-sequence UZH-FPV, and K230 5$\times$ repeatability, overhead, and co-running CPU stress logs.

---

## 2. Prerequisites

### 2.1 Host Environment
- Ubuntu 20.04 / 22.04 LTS (x86_64)
- CMake 3.16+, GCC 9+, OpenCV 4.x, Eigen3

### 2.2 Canaan Kendryte K230 Toolchain
- Prepared `k230_linux_sdk` with `riscv64-unknown-linux-gnu-gcc`
- Target board: Canaan Kendryte K230 (1.6 GHz XuanTie C908, 1 GB RAM, Linux)

---

## 3. Build PCFR

### 3.1 Build on Host
```bash
bash scripts/build.sh --target host
```

### 3.2 Cross-Compile for Canaan K230
```bash
K230_SDK=/path/to/k230_linux_sdk bash scripts/build.sh --target k230
```

---

## 4. Run Experiments

Datasets are not included. Host inputs default to `~/dataset/EuRoC-MAV-376` and `~/dataset/TUM-VI-256`; K230 inputs default to `euroc_<sequence>` and `tumvi_<room>` under `/root/dataset/PGM-half`. Provision every sequence before running the loops.

### 4.1 EuRoC-MAV (11 Sequences, All Five Arms)
```bash
# Choose target: host or k230. For K230, set: TARGET=k230; SERIAL_ARGS=(--serial k230-02)
TARGET=host
SERIAL_ARGS=()

EUROC_SEQUENCES=(MH_01_easy MH_02_easy MH_03_medium MH_04_difficult MH_05_difficult
                 V1_01_easy V1_02_medium V1_03_difficult
                 V2_01_easy V2_02_medium V2_03_difficult)
for sequence in "${EUROC_SEQUENCES[@]}"; do
  bash scripts/run_euroc_mav.sh --target "$TARGET" --sequence "$sequence" \
    --resolution half --arm all "${SERIAL_ARGS[@]}"
done
```

### 4.2 TUM-VI (6 Room Sequences, All Five Arms)
```bash
TUMVI_ROOMS=(room1 room2 room3 room4 room5 room6)
for room in "${TUMVI_ROOMS[@]}"; do
  bash scripts/run_tum_vi.sh --target "$TARGET" --sequence "$room" \
    --resolution half --arm all "${SERIAL_ARGS[@]}"
done
```

Arm folders: `eqvio` → `EqVIO`, `hold-only` → `Auto-Hold`, `base-policy` → `Fixed-Threshold`, `sc-fbc` → `Dual-Loop`, `floor-only` → `PCFR`. Results are saved under `result/<target>/<arm>/{EuRoC-MAV/<sequence>,TUM-VI/<room>}/`. External-method build/run commands are in `other/{levio,larvio,openvins}/README.md`.

---

See `LICENSE` and the individual `other/` license files for licensing terms.

Thanks to [EqVIO](https://github.com/pvangoor/eqvio).
