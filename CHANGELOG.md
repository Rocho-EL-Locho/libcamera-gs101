# Changelog

## 0.8.0-r57 (2026-12-31)

- Tap to focus and expose, like Android's camera applications: `AfMetering` with `AfMeteringWindows` and `AfWindows` (in pixels of
  `ScalerCropMaximum`, the limits of the control tell how large that is). The autofocus searches at that place right away; when the
  application goes back to `AfMeteringAuto`, the lens stays until the scene changes. The exposure takes the same place with some
  surroundings, also with a fixed focus: libcamera has no such control for it, and Google's library in the gcam AE service takes the
  place itself (needs the service of `oriole-camera` 1.2.0, an older one ignores it). Tried with a simulated lens and scene
  (`test/ipa/metering_region.cpp`) and the real statistics code (`test/swstats-af-window.cpp`). On the phone the main camera
  focuses near and far where you tap; **exposure, front camera and video are not tried there yet**.
- Autofocus: the filters of the focus value no longer ring from the left edge of the window into it. In the first column that added 5 to
  13 % of noise with a textured picture, more with little contrast.
- No more bands in the image under lamps that flicker with the mains. The exposure time is rounded to whole periods (10 ms with
  50 Hz mains), and in scenes with a lamp in view the short exposure of the tone mapping does not go below one period any more; the
  lamp itself gets a little brighter for that. The frequency comes from the time zone. Android has a flicker sensor next to the rear
  cameras, here the bands themselves are searched for in the rows of the image; without them the short exposures for moving things stay.
  Tried with simulated cameras and lamps (`test/ipa/flicker.cpp`, `test/ipa/gcam_ae.cpp`), **not under a real lamp yet**. With 60 Hz
  mains and 30 images per second the bands stand still and are not found, only the rounding works there. Switch: `mainsFrequency: -1`
  in the section `GcamAe:` of the tuning file.

## 0.8.0-r56 (2026-12-24)

- A second processed stream on demand: a small view finder and photos in the full size from the same frame. The big one is only
  computed for a request that has a buffer for it. With the camera app open the GPU needs 1.6 instead of 2.3 W, 1.0 W together with
  linux-gs101 7.3.10-r338.
- Noise reduction in half the size for small streams; `draft::NoiseReductionMode` HighQuality asks for the full size, for photos.
- Autofocus: after a pan the lens follows the phase detection at once, in about 0.25 s instead of 1.7 to 4.6 s, and reports
  `Scanning` until then.
- The statistics cover the whole picture and a smaller output shows its middle. With 16:9 videos exposure, white balance and
  autofocus only saw the upper left part, and the video showed that part.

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
