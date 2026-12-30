/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2023-2026 Red Hat Inc.
 *
 * Authors:
 * Hans de Goede <hdegoede@redhat.com>
 *
 * DebayerParams header
 */

#pragma once

#include <array>
#include <stdint.h>

#include "libcamera/internal/matrix.h"
#include "libcamera/internal/software_isp/swisp_stats.h"
#include "libcamera/internal/vector.h"

namespace libcamera {

struct DebayerParams {
	Matrix<float, 3, 3> combinedMatrix = { { 1.0, 0.0, 0.0,
						 0.0, 1.0, 0.0,
						 0.0, 0.0, 1.0 } };
	RGB<double> blackLevel = RGB<double>({ 0.0, 0.0, 0.0 });
	float gamma = 1.0;
	float contrastExp = 1.0;
	RGB<double> gains = RGB<double>({ 1.0, 1.0, 1.0 });

	/*
	 * Lens shading correction: gains on a grid over the sensor output
	 * frame, the outer nodes lie on the frame edges. The GPU debayer
	 * uploads the grid again whenever lscSequence changes; 0 means no
	 * correction.
	 */
	static constexpr unsigned int kLscGridWidth = 33;
	static constexpr unsigned int kLscGridHeight = 25;
	uint32_t lscSequence = 0;
	std::array<RGB<float>, kLscGridWidth * kLscGridHeight> lscGains;

	/*
	 * Tone curve after the colour correction, used instead of the gamma
	 * when toneCurveSequence is not 0: the outputs for the inputs
	 * (i / (kToneCurveSize - 1))^2, which keeps the steep start of the
	 * curve exact. The GPU debayer uploads it when the number changes.
	 */
	static constexpr unsigned int kToneCurveSize = 256;
	uint32_t toneCurveSequence = 0;
	std::array<float, kToneCurveSize> toneCurve;

	/*
	 * Colour lookup table on the tone mapped RGB: corrections of the
	 * BT.601 full range chroma (Cb, Cr) relative to the plain conversion,
	 * on a kClutSize^3 grid indexed [R][G][B] (B fastest), in units of
	 * clutLsb. clutStrength scales the corrections per frame, 0 means no
	 * table. The GPU debayer uploads the grid when clutSequence changes.
	 */
	static constexpr unsigned int kClutSize = 17;
	uint32_t clutSequence = 0;
	float clutLsb = 0.0f;
	float clutStrength = 0.0f;
	std::array<int8_t, kClutSize * kClutSize * kClutSize * 2> clutDelta;

	/*
	 * Local tone mapping: a bilateral grid of affine coefficients (slope
	 * A, offset B) over the frame and the guide g(Y) = ln(1 + 64 Y) / ln 65
	 * of the linear luminance, indexed [y][x][depth][A, B]. The colour
	 * after the CCM is scaled by (A Y + B) / Y. 0 in ltmSequence means no
	 * tone mapping; the GPU debayer uploads the grid when it changes.
	 */
	static constexpr unsigned int kLtmGridWidth = 16;
	static constexpr unsigned int kLtmGridHeight = 12;
	static constexpr unsigned int kLtmGridDepth = 8;
	uint32_t ltmSequence = 0;
	std::array<float, kLtmGridWidth * kLtmGridHeight * kLtmGridDepth * 2> ltmGrid;

	/*
	 * Noise reduction on the raw Bayer data before the debayering: the
	 * noise variance per normalised level v (after the black level) is
	 * denoiseSlope * v + denoiseOffset, already scaled by the strength;
	 * red and blue use denoiseRbScale times that variance. A slope of 0
	 * turns the noise reduction off.
	 */
	float denoiseSlope = 0.0f;
	float denoiseOffset = 0.0f;
	float denoiseRbScale = 1.0f;

	/*
	 * Raw noise variance per normalised level for the chroma and temporal
	 * noise reduction: noiseSlope * v + noiseOffset (without strength).
	 */
	float noiseSlope = 0.0f;
	float noiseOffset = 0.0f;

	/*
	 * Chroma noise reduction at half resolution after the raw one.
	 * Neighbours count while their luminance and chroma lie within
	 * chromaGuide and chromaRange sigmas. chromaStrength blends the
	 * blurred chroma in, 0 turns it off.
	 */
	float chromaGuide = 2.0f;
	float chromaRange = 3.0f;
	float chromaStrength = 0.0f;

	/*
	 * Temporal noise reduction of the raw data: tnrCurrent is the minimum
	 * weight of the current frame, 1 turns it off. The mean difference of
	 * the local 3x3 neighbourhoods is compared with tnrScale times the raw
	 * sigma; blending fades out between tnrMotionLow and tnrMotionHigh of
	 * those sigmas.
	 */
	float tnrCurrent = 1.0f;
	float tnrScale = 0.25f;
	float tnrMotionLow = 1.0f;
	float tnrMotionHigh = 3.0f;

	/*
	 * Compute the full size also if no output needs it yet, so that the
	 * temporal noise reduction has a history for the photo that follows.
	 */
	bool highQuality = false;

	/*
	 * Luminance sharpening of the output: unsharp mask amount (0 = off),
	 * coring and halo limit in output levels (0..1).
	 */
	float sharpenAmount = 0.0f;
	float sharpenCoring = 0.0f;
	float sharpenHalo = 0.0f;

	/*
	 * Share of the cross colour detail (Malvar-He-Cutler) added to the
	 * bilinear demosaicing of the noise reduced data, 0..1.
	 */
	float demosaicHpf = 1.0f;

	/* Zones to gather the focus statistics in */
	SwIspStats::AfWindow afWindow;
};

} /* namespace libcamera */
