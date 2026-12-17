[README.md](https://github.com/user-attachments/files/36501152/README.md)
SDR_Radar — AI-Assisted Multistatic Passive Radar System
AI-Assisted Development of a Multistatic Passive Radar System Using SDRplay Devices for Real-Time Target Tracking and Visualization

Faculty of Engineering and Technology, Cyprus University of Technology, Limassol, Cyprus
Authors: Paul Christodoulides, Georgios A. Florides

Overview
This repository contains the software platform for a complete, low-cost multistatic passive radar system (PRS) using up to three GPS-synchronized SDRplay RSPduo software-defined radio (SDR) receivers (six coherent channels). The system performs real-time target detection, tracking, and visualization using ambient FM and DVB-T2 broadcasts as non-cooperative illuminators.

The architecture integrates:

Up to 3 RSPduo receivers (6 coherent tuners) for direction-of-arrival (DOA) estimation

Live SDR acquisition and a configurable multi-target simulation mode

Cross-ambiguity (CAF) range–Doppler processing with clutter mitigation

2D Ordered-Statistic CFAR (2D OS-CFAR) detection

MUSIC high-resolution direction finding

Unscented Kalman Filter (UKF) target tracking

Python visualization and event-recording suite (5 modules)

JSON-based strict configuration (PRadar.json / PRadar_sim.json)

AI was used as an engineering aid for code generation, JSON configuration structuring, algorithm integration, visualization scripting, documentation, and troubleshooting.

Key Features
Multistatic Passive Radar: Up to 3 × RSPduo dual-tuner SDRs = 6 phase-coherent channels.

Real & Simulated Modes: real (live SDRplay hardware) or sim (synthetic scenarios).

Signal Processing Pipeline:

Cross-Ambiguity Function (CAF) for range–Doppler maps

Clutter cancellation / adaptive filtering

2D OS-CFAR with sub-bin refinement

MUSIC algorithm for azimuth/elevation DOA

6-state UKF for target tracking

Multilateration:

3-TX nonlinear least-squares with LM damping + grid initialization

2-SDR fallback geometric estimation

Geodetic / ECEF / ENU conversions

Calibration:

MUSIC azimuth offset per SDR (--calibrate)

Per-SDR range bias (--calibrate-range)

Saved to music_calib.json

Validation & Telemetry:

ADS-B bounding-box, time-window, outlier, and ellipse-residual validation

TCP socket JSON telemetry (port 
5051
)

Recorder thread and event logging

Optional CUDA Acceleration with CPU fallback.

Experimental Results (from the study)
Field frequency-screening and range-bias calibration trials were conducted in Cyprus across:

FM: 88.2–107.0 MHz

DVB-T2: 490.0–514.0 MHz

Single-channel (1-SDR) detections at 514.0 MHz (SDR 2) were validated against concurrent ADS-B air-traffic tracks over the full deduplicated evaluation set (n = 940 valid entries; ADS-B target range up to ~180 km):

Metric	Value
Median range error (all valid entries)	3.64%
Mean range error (all valid entries)	5.31%
Median velocity error (450–1100 km/h, n = 582)	3.67%
Mean velocity error (same regime)	7.42%
Median range error (same regime)	4.08%
Detections were associated to ADS-B tracks by kinematic proximity.

Operating Modes
Per 
main1.c
:

Mode	Description
0	Mode 0 — 2D CFAR + JSON output only
1	Module 1 — MUSIC + 3-TX Multilateration + 6-state UKF
2	Module 2 — 1D OS-CFAR + 1D UKF (range/velocity)
3	Module 3 — Aggregated multi-SDR + MUSIC + 3-TX Multilateration + UKF
Command-Line Usage
text
Usage: PRadar2.exe [real|sim] [mode: 0|1|2|3]
       PRadar2.exe --calibrate [tx_index] [num_frames]
       PRadar2.exe --calibrate-range [ref_tx_index] [num_frames]
Interactive prompts
If arguments are omitted, the program prompts for:

Data source (real / sim, default real)

Operating mode (0–3, default 3)

Number of SDRs to use (1..MAX_DEVICES, default 1)

SDR index/indices (e.g. 0 or 0, 1)

Calibration
cmd
PRadar2.exe --calibrate all 15
PRadar2.exe --calibrate 0 15
PRadar2.exe --calibrate-range 0 15
Calibration results are written to music_calib.json.

Configuration
Two JSON configuration files are used and strictly validated at startup by configuration.c:

PRadar.json — live hardware mode

PRadar_sim.json — simulated mode

Sections include:

sdr_position (lat, lon, height)

Yagi/antenna geometry (yagi_azimuth_deg, yagi_beamwidth_deg, pole_separation_m, pole2_bearing_deg, roof_height_m)

transmitters (serial, freq_mhz, lat/lon/height, pointing_azimuth_deg, range_bias_m, grdb, lna_state)

target_output (velocity/angle/altitude/timestamp flags, max_targets_per_device)

RF/CFAR/processing (sample_rate, block_interval_ms, buffer_size, c, cfar_guard_cells, cfar_training_cells, cfar_threshold_db)

antenna_array (num_antennas, wavelength, positions, pointing_azimuths_deg)

MUSIC & UKF (music_resolution_deg, music_az_offset_deg, ukf_process_noise, ukf_measurement_noise)

Tracking/kinematic limits (min_velocity_kph, min_confidence, altitude_change_m, angle
_threshold_deg
, 
max_track_age_ms
, 
use_music
, doppler_notch_hz, max_speed_mps, altitude_min_m, altitude_max_m)

validation (ADS-B centre, radius, bbox, time window, range outlier, min range, min abs velocity, ellipse residual max, include_sdr)

Visualization Suite (Python)
The C backend outputs JSON messages consumed by five Python modules:

PRadar.py — listens on a TCP port for fused, trilaterated target data; plots time-series (velocity, altitude, confidence) and displays targets on a map of Cyprus.

SDRdetect.py — system diagnostics: FFT spectrum, SNR, raw per-device detections.

PRgraphs.py — signal processing dashboard: range/Doppler profiles, MUSIC spectrum, Range–Doppler ambiguity matrix.

SDRdata.py — advanced metrics/telemetry per target; logging, long-term storage, automated warnings.

SDRVideo.py — interactive playback for previously recorded events (post-event analysis and validation).

The TCP listener in main1.c is initialized on port 5051.

Repository Structure
text
SDR_Radar/
├── configuration.c / .h     # Strict JSON configuration loader
├── data_validator.c         # IQ block validation, FFT spectrum, SNR
├── Geodetic_ECEF.c / .h     # LLA / ECEF / ENU transforms
├── main1.c                  # Entry point, threading, CLI, calibration modes
├── modules2DS2.c            # 2D/3D multilateration + MUSIC + UKF pipeline
├── MUSIC_algorithm.c        # MUSIC DOA
├── UKF_tracking.c           # Unscented Kalman Filter
├── detection.c              # 2D OS-CFAR & peak refinement
├── ambiguity.c              # Cross-Ambiguity Function (CAF)
├── json_output.c            # JSON telemetry
├── sockets.c                # TCP networking (port 5051)
├── cuda_accel.c             # Optional CUDA acceleration
├── music_calibration.c      # MUSIC/range-bias calibration
├── PRadar.json              # Live configuration
├── PRadar_sim.json          # Simulated configuration
├── music_calib.json         # Calibration offsets
└── Scripts/                 # Python visualizers (PRadar.py, SDRdetect.py, ...)
Build Requirements
Windows (Win32 threads, Winsock2)

C compiler (MSVC / MinGW)

SDRplay API (for real mode)

cJSON library

Python 3 with plotting/mapping libraries

Optional: CUDA toolkit

Antenna Considerations (from the study)
Commercial FM (87.8–101.4 MHz): whip-type vertical antennas (quarter-wavelength ~73–86 cm), mounted high and unobstructed.

Multi-tuner spacing: ~1.5 m between antennas to reduce mutual coupling.

UHF (DVB-T, 550–600 MHz): shorter antennas (~50–54 cm) improve resolution for smaller targets (UAVs/drones) at the cost of higher attenuation and multipath.

Keywords
Passive Radar System; multistatic radar; software-defined radio; RSPduo; Artificial Intelligence; Unscented Kalman Filter; MUSIC algorithm; 2D OS-CFAR; ADS-B validation.
