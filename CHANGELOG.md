# Changelog

## 0.8.0-r55 (2026-12-24)

- Optical image stabilizer of the main camera (needs linux-gs101 7.3.10-r337): on while the camera runs, follows the focus
  position, control `OpticalStabilizationMode`.
- Flash for photos: `FlashMode` and `AePrecaptureTrigger`. A weak light first measures the scene and helps the autofocus, then
  one request is lit by the flash. Only active with a section `Flash:` in the tuning file of the camera.
- The metering before the flash is limited in milliseconds instead of frames. In the dark a photo could take up to 13 s.
- The exposure of the auto exposure is smoothed over time for the tone mapping; the statistics on the CPU are kept per thread.
- Autofocus: thresholds of the phase detection from the tuning file, its zero point is learned after a contrast scan.

## 0.8.0-r54 (2026-12-19)

- Rebased onto libcamera 0.8.0. Four backports are part of it now (debayer log and matrix fixes, IMX355 properties)
  and were dropped; the AGC gain step backport went into the AGC patch.
- The software ISP IPA is called `softisp` in 0.8.0: the tuning files move from `ipa/simple/` to `ipa/softisp/`.
- libcamera 0.8.0 moved the exposure control to the AGC of libipa. The series keeps the MSV AGC of 0.7 that our
  tuning files configure (new patch "ipa: softisp: Keep the MSV AGC of libcamera 0.7").
- Our lens shading correction replaces the one of 0.8.0 (17x17 grid, gains up to 4.0; the corners of the main camera
  need more than 5).
- Upstream now brings the Bayesian AWB of libipa and leaves saturated pixels out of the AWB sums; our patches for this
  shrink to the start colour temperature and the saturation level of 240.

## 0.7.2-r50 (2026-12-18)

First release as a separate repository: the patch series of the libcamera package r50 on top of libcamera 0.7.2.
