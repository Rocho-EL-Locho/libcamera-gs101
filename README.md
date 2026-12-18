# libcamera-gs101

libcamera 0.8.0 plus a patch series for the camera of the Google Pixel 6 (gs101, codename oriole). The history starts
with the unchanged upstream release v0.8.0; every following commit is one patch, in the order in which the
package builds them. This repository is what the `libcamera` package of the port ships (package revision r54).
The series for libcamera 0.7.2 stays available under the tag `v0.7.2-r50`.

Since libcamera 0.8.0 the software ISP IPA is called `softisp` (it was `simple`), so the tuning files are looked up
in `/usr/share/libcamera/ipa/softisp/` and `/etc/libcamera/ipa/softisp/`.

What the patches add:

- a `simple` pipeline handler variant for the gs101 CSIS receiver, with the software ISP;
- sensor properties and helpers for the Sony IMX355 (front), Sony IMX386 (ultrawide) and Samsung S5KGN1 (main,
  with quad Bayer colour filter layout support);
- software ISP improvements: lens shading correction, tone curve and colour lookup table, saturated blocks left out
  of the AWB sums, noise reduction (raw spatial and temporal, chroma at half resolution), Malvar-He-Cutler
  demosaicing with partial cross-colour detail, defect pixel correction and sharpening, local tone mapping with an
  HDRnet grid, white balance before demosaicing, statistics only on every second frame and sampling of large
  frames to save CPU time, preferring the high-capacity CPUs;
- exposure control: vertical blanking and digital gain of the sensor, a Bayesian AWB hookup, a client for the
  Pixel 6 gcam AE service, with a fallback to the stock `Agc` algorithm;
- contrast autofocus with a focus lens, modelled on Google's gAF, and phase detection autofocus (PDAF) for the GN1
  through an external service;
- a few backports from upstream contributors (debayer fixes, IMX355 properties, quad Bayer layout, AGC gain step);
  their commits keep the original authors.

Not included: the camera tuning files of the stock image and Google's gcam and PDAF libraries. They come from the
factory image on the device. The AE and PDAF services live in
[oriole-camera](https://github.com/Rocho-EL-Locho/oriole-camera).

Build it like upstream libcamera (see `README.rst`), for example with `meson setup output && meson compile -C output`.

Documentation (German) in the main project:

- [Front camera: ledger K.4](https://github.com/Rocho-EL-Locho/pixel6-nura-postmarketos-unofficial/blob/main/docs/kamera/2026-10-20-k4-ledger.md)
- [Image quality: ledger K.5a](https://github.com/Rocho-EL-Locho/pixel6-nura-postmarketos-unofficial/blob/main/docs/kamera/2026-10-24-k5a-ledger.md)
- [Denoising like Android: K.5d](https://github.com/Rocho-EL-Locho/pixel6-nura-postmarketos-unofficial/blob/main/docs/kamera/k5d/2026-10-25-k5d-ledger.md)
- [Rear cameras: ledger K.6](https://github.com/Rocho-EL-Locho/pixel6-nura-postmarketos-unofficial/blob/main/docs/kamera/k6/2026-10-25-k6-ledger.md)
- [Autofocus research: K.6d](https://github.com/Rocho-EL-Locho/pixel6-nura-postmarketos-unofficial/blob/main/docs/kamera/k6/2026-10-25-k6d-af-rea.md)
- [PDAF data path: K.6e](https://github.com/Rocho-EL-Locho/pixel6-nura-postmarketos-unofficial/blob/main/docs/kamera/k6/2026-10-25-k6e-pd-datenweg.md)

Part of the unofficial [Pixel 6 port of Nura (formerly postmarketOS)](https://github.com/Rocho-EL-Locho/pixel6-nura-postmarketos-unofficial). Issues go to the main project.

> [!IMPORTANT]
> Code and text in this repository were written largely with AI (Claude). Nura, postmarketOS and the libcamera
> project do not accept AI-generated contributions of this kind: do not submit anything from here upstream, not even
> in parts or rewritten, and do not ask them for help with it. This is not an official project of Nura,
> postmarketOS, libcamera or Google.

## License

libcamera is licensed as described by the upstream project (LGPL-2.1-or-later for the library, GPL-2.0-or-later
for the tools; see `LICENSES/`). The patches of this fork are under the same terms as the files they change.
