# WiDopTra

Experimental data for **Doppler-based Drone Trajectory Reconstruction via Bistatic Wi-Fi Sensing**.

The dataset contains **case1** and **case2**, each recorded with three bistatic Wi-Fi sensing links. It includes reference/surveillance IQ, RTK ground truth, trajectory reconstruction results, and figures.

## Animations

### Doppler sign and drone motion

<p align="center">
  <img src="Imgs/animations/doppler_sign_demo_en.gif" width="390" alt="Drone motion and an illustrative signed Doppler curve">
</p>

The video illustrates motion away from and toward the receiver, with an illustrative Doppler inset. The inset is generated for explaining the Doppler sign; it is not a measured spectrogram from case1 or case2.

### From multi-link Doppler to the reconstructed trajectory

<p align="center">
  <img src="Imgs/animations/case1_trajectory_reconstruction_en.gif" width="100%" alt="Case 1: initial-state search, EKF filtering, RTS smoothing, and control-point refinement">
</p>

The case1 animation presents initial-state search, EKF filtering, RTS smoothing, and control-point refinement alongside the three Doppler maps. The saved trajectories and final control points are retained. Candidate motion and intermediate control-point transitions illustrate the stages rather than reproduce solver iteration logs.

## Experimental setup

Three commercial Wi-Fi routers serve as illuminators, and three USRP X310 receivers collect reference and surveillance signals through separate directional antennas. The target is a DJI M400 drone; onboard RTK positioning provides ground truth.

The link frequencies are 2.412 GHz, 2.437 GHz, and 2.462 GHz. The released IQ sampling rate is 1 MS/s. Doppler detection uses 0.4-s windows with a 0.04-s interval between adjacent windows.

<p align="center">
  <img src="Imgs/system_model1.png" width="44%" alt="Bistatic Wi-Fi sensing system model">
  <img src="Imgs/EXPERIMENTS.png" width="52%" alt="Outdoor experimental setup">
</p>

## Method overview

1. **Doppler estimation and denoising.** Compute the cross-ambiguity function (CAF) between the interference-suppressed surveillance signal and the reference signal, and aggregate the detection windows into a time-Doppler map. Background subtraction and median absolute deviation (MAD) scaling normalize the map. The paper formulates robust principal component analysis (RPCA) denoising as a decomposition into a low-rank background and a sparse component highlighting target-related Doppler peaks.
2. **Ridge recovery and validity screening.** Constant false-alarm rate (CFAR) detection identifies Doppler candidates, and second-order dynamic programming (DP) recovers a continuous time-frequency ridge. Relative-response screening rejects unreliable observations; isolated retained runs shorter than two consecutive windows are removed.
3. **Coarse trajectory search.** Run an extended Kalman filter (EKF) followed by Rauch-Tung-Striebel (RTS) smoothing for multiple candidate initial states. Select the coarse trajectory using accumulated Doppler fitting error. Only valid Doppler observations enter the measurement update; if none are available, retain the predicted state and covariance.
4. **Observation weighting.** Multiply a link reliability factor, a local ridge-support factor, and a residual attenuation factor to obtain each valid observation's weight. These quantify link-wide validity and fitting error, valid-observation support in a temporal neighborhood, and consistency with the coarse trajectory. Residual attenuation uses Cauchy reweighting.
5. **Control-point refinement.** Represent the horizontal trajectory by sparse control points with linear interpolation. Starting from the coarse trajectory, minimize a least-squares objective comprising weighted Doppler residuals, deviation from the coarse trajectory, and second-order control-point differences. Solve with a trust-region reflective algorithm, then apply moving-average smoothing with endpoint replication.

**EKF** and **EKF+RTS** denote the two baselines. **JointOpt** denotes the final trajectory after reliability-weighted control-point refinement. RTK positions provide ground truth for evaluation and visualization.

## Dataset structure

```text
data/
  iq/
    sur1/                 case1.dat, case2.dat
    sur2/                 case1.dat, case2.dat
    sur3/                 case1.dat, case2.dat
  ground_truth/           case1.csv, case2.csv
  manifest.json           format, geometry, and checksums
results/                  case1.csv, case2.csv
Imgs/
  animations/             two English-language GIFs
  raw_doppler/            case1/case2, links 1-3
  recovered_doppler/      case1/case2, links 1-3
  case1_trajectory.png, case2_trajectory.png
  case1_cdf.png, case2_cdf.png
  system_model1.png, EXPERIMENTS.png
```

The numerical release contains six dual-channel IQ files, two ground-truth CSVs, and two final trajectory-result CSVs. Intermediate CAF matrices, CFAR/DP candidates, solver outputs, and algorithm source code are not included.

## IQ format

Each `.dat` file contains **20,400,000 complex samples per channel** at **1 MS/s**. Samples are little-endian `complex64` (`<c8`): float32 I followed by float32 Q. The complete reference channel is stored first, followed by the complete surveillance channel; the two channels are not sample-interleaved.

These measured baseband samples were preserved after anti-alias filtering and downsampling, before channel alignment, clutter cancellation, CAF calculation, or trajectory reconstruction.

Each case has its own relative time origin. Ground truth contains 501 timestamps separated by 0.04 s. The IQ includes the tail required to complete the final 0.4-s detection window. Window timestamps follow the window-start convention used to generate the data.

```python
import numpy as np

samples = np.memmap("data/iq/sur1/case1.dat", dtype="<c8", mode="r")
n = 20_400_000
reference = samples[:n]
surveillance = samples[n:]
ground_truth = np.genfromtxt(
    "data/ground_truth/case1.csv", delimiter=",", names=True
)
```

Replace `case1` with `case2` to read the other case. `sur1`, `sur2`, and `sur3` identify the three sensing links.

## Ground truth and trajectory results

`data/ground_truth/case1.csv` and `data/ground_truth/case2.csv` contain `time_s,x_m,y_m,z_m`. Positions are in the experiment's local Cartesian frame, in meters; z is ground-relative height.

`results/case1.csv` and `results/case2.csv` each contain 501 timestamps and 14 columns:

| Columns | Description |
|---|---|
| `time_s` | Relative time in seconds |
| `rtk_x_m`, `rtk_y_m`, `rtk_z_m` | Ground-truth XYZ position |
| `ekf_x_m`, `ekf_y_m`, `ekf_error_m` | EKF XY position and horizontal error |
| `ekf_rts_x_m`, `ekf_rts_y_m`, `ekf_rts_error_m` | EKF+RTS XY position and horizontal error |
| `jointopt_x_m`, `jointopt_y_m`, `jointopt_z_m`, `jointopt_error_m` | JointOpt XYZ position and horizontal error |

Coordinates and errors are in meters. Evaluation concerns the horizontal XY trajectory: `error_m` is the XY Euclidean distance to ground truth. Mean error is the average horizontal error; RMSE is the square root of its mean square.

## Trajectories and error CDFs

| case1 | case2 |
|---|---|
| <img src="Imgs/case1_trajectory.png" width="100%" alt="Case 1 trajectory comparison"> | <img src="Imgs/case2_trajectory.png" width="100%" alt="Case 2 trajectory comparison"> |
| <img src="Imgs/case1_cdf.png" width="100%" alt="Case 1 horizontal-error CDF"> | <img src="Imgs/case2_cdf.png" width="100%" alt="Case 2 horizontal-error CDF"> |

## Multi-link Doppler figures

Raw Doppler plots show the input time-Doppler maps before ridge recovery, with an RTK-derived reference curve labeled **Ground truth**. Here, raw refers to the Doppler-processing input, not an unprocessed IQ waveform.

Recovered plots show the enhanced display map with **DP ridge**, **Retained ridge**, and **Ground truth** overlays. Display enhancement is used for visualization; the overlaid curves are the corresponding estimates and reference.

### case1

Input Doppler maps:

<p align="center">
  <img src="Imgs/raw_doppler/case1_link1_raw_doppler.png" width="32%" alt="Case 1, Link 1: Input Doppler maps">
  <img src="Imgs/raw_doppler/case1_link2_raw_doppler.png" width="32%" alt="Case 1, Link 2: Input Doppler maps">
  <img src="Imgs/raw_doppler/case1_link3_raw_doppler.png" width="32%" alt="Case 1, Link 3: Input Doppler maps">
</p>

Recovered Doppler ridges:

<p align="center">
  <img src="Imgs/recovered_doppler/case1_link1_recovered_doppler.png" width="32%" alt="Case 1, Link 1: Recovered Doppler ridges">
  <img src="Imgs/recovered_doppler/case1_link2_recovered_doppler.png" width="32%" alt="Case 1, Link 2: Recovered Doppler ridges">
  <img src="Imgs/recovered_doppler/case1_link3_recovered_doppler.png" width="32%" alt="Case 1, Link 3: Recovered Doppler ridges">
</p>

### case2

Input Doppler maps:

<p align="center">
  <img src="Imgs/raw_doppler/case2_link1_raw_doppler.png" width="32%" alt="Case 2, Link 1: Input Doppler maps">
  <img src="Imgs/raw_doppler/case2_link2_raw_doppler.png" width="32%" alt="Case 2, Link 2: Input Doppler maps">
  <img src="Imgs/raw_doppler/case2_link3_raw_doppler.png" width="32%" alt="Case 2, Link 3: Input Doppler maps">
</p>

Recovered Doppler ridges:

<p align="center">
  <img src="Imgs/recovered_doppler/case2_link1_recovered_doppler.png" width="32%" alt="Case 2, Link 1: Recovered Doppler ridges">
  <img src="Imgs/recovered_doppler/case2_link2_recovered_doppler.png" width="32%" alt="Case 2, Link 2: Recovered Doppler ridges">
  <img src="Imgs/recovered_doppler/case2_link3_recovered_doppler.png" width="32%" alt="Case 2, Link 3: Recovered Doppler ridges">
</p>

## Download

The IQ files are stored using Git LFS. Install Git LFS, then run:

```bash
git lfs install
git clone https://github.com/meowwwu/WiDopTra.git
cd WiDopTra
git lfs pull
```
