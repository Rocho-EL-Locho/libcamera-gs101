/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2023, Linaro Ltd
 *
 * Statistics data format used by the software ISP and software IPA
 */

#pragma once

#include <array>
#include <stdint.h>

#include "libcamera/internal/vector.h"

namespace libcamera {

/**
 * \brief Statistics for the Software ISP
 *
 * The software ISP computes two types of statistics:
 *
 * - The accumulator counts the number of non-saturated pixels and sums their
 *   R, G and B channels individually. Pixels that have any saturated channel
 *   are skipped as they don't provide accurate colour information due to
 *   clipping.
 *
 * - The histogram groups pixels in bins based on their luminance and counts
 *   the number of pixels in each bin. Saturated pixels are included.
 *
 * The value types are large enough to not overflow. Should they still overflow
 * for some reason, no check is performed and they wrap around.
 */
struct SwIspStats {
	/**
	 * \brief True if the statistics buffer contains valid data, false if
	 *        no statistics were generated for this frame
	 */
	bool valid;
	/**
	 * \brief Sums of colour channels of all the unsaturated pixels
	 */
	RGB<uint64_t> sum_;
	/**
	 * \brief Number of unsaturated pixels accumulated in \a sum_
	 */
	uint64_t numPixels_;
	/**
	 * \brief Number of bins in the yHistogram
	 */
	static constexpr unsigned int kYHistogramSize = 64;
	/**
	 * \brief Type of the histogram.
	 */
	using Histogram = std::array<uint32_t, kYHistogramSize>;
	/**
	 * \brief A histogram of luminance values of all the sampled pixels
	 */
	Histogram yHistogram;

	/**
	 * \brief Size of the exposure statistics grid
	 */
	static constexpr unsigned int kAeGridWidth = 64;
	static constexpr unsigned int kAeGridHeight = 48;
	static constexpr unsigned int kAeZones = kAeGridWidth * kAeGridHeight;
	/**
	 * \brief Values at or above this level (8 bit) count as saturated
	 */
	static constexpr unsigned int kAeSaturatedLevel = 250;
	/**
	 * \brief Exposure statistics per zone and Bayer channel (R, Gr, Gb, B)
	 *
	 * Sums and counts of the sampled pixels below kAeSaturatedLevel and of
	 * the saturated ones, in 8 bit with the black level, like the AE
	 * statistics of a hardware ISP. Only gathered for some input formats,
	 * see aeValid.
	 */
	std::array<std::array<uint32_t, kAeZones>, 4> aeSum;
	std::array<std::array<uint16_t, kAeZones>, 4> aeCount;
	std::array<std::array<uint32_t, kAeZones>, 4> aeSatSum;
	std::array<std::array<uint16_t, kAeZones>, 4> aeSatCount;
	/**
	 * \brief Size of the downscaled image
	 */
	static constexpr unsigned int kThumbWidth = 256;
	static constexpr unsigned int kThumbHeight = 192;
	/**
	 * \brief Downscaled image: sums of R, (Gr + Gb) / 2 and B of the
	 * sampled pixels per thumbnail pixel (8 bit, with the black level), and
	 * their counts
	 */
	std::array<std::array<uint16_t, kThumbWidth * kThumbHeight>, 3> thumbSum;
	std::array<uint8_t, kThumbWidth * kThumbHeight> thumbCount;
	/**
	 * \brief Size of the contrast (focus) statistics grid
	 */
	static constexpr unsigned int kAfGridWidth = 16;
	static constexpr unsigned int kAfGridHeight = 12;
	static constexpr unsigned int kAfZones = kAfGridWidth * kAfGridHeight;
	/**
	 * \brief Zones of the focus window (first and behind the last column
	 * and row); by default the middle third of the image
	 */
	struct AfWindow {
		uint8_t x0 = 5;
		uint8_t x1 = 11;
		uint8_t y0 = 4;
		uint8_t y1 = 8;

		bool operator==(const AfWindow &other) const
		{
			return x0 == other.x0 && x1 == other.x1 &&
			       y0 == other.y0 && y1 == other.y1;
		}
	};
	/**
	 * \brief The focus window of this frame, see DebayerParams::afWindow;
	 * only its zones are filled
	 */
	AfWindow afWindow;
	/**
	 * \brief Focus value per zone: energy of the gAF band-pass filters on
	 * the 2x2 block luminance (sum of four 8-bit values) of the sampled
	 * line pairs, and the number of blocks. Valid with aeValid.
	 */
	std::array<uint64_t, kAfZones> afSharp;
	std::array<uint32_t, kAfZones> afCount;
	/**
	 * \brief True if the exposure grid and the downscaled image are valid
	 */
	bool aeValid;
};

/**
 * \brief Phase detection lines of the sensor (Pixel 6 GN1, local)
 *
 * The GN1 sends its dual pixel lines on virtual channel 1. The gs101 CSIS
 * driver writes them behind the image into the same buffer: the frame size
 * of the capture is larger than stride x height. On statistics frames the
 * CPU statistics copy them here for the AF algorithm of the IPA.
 */
struct SwIspPd {
	/** \brief Largest PD frame: 4064 x 768 packed RAW10 */
	static constexpr size_t kMaxBytes = 4064 * 768 * 5 / 4;

	/* Leave the data uninitialised: the pages stay unused without PD */
	SwIspPd() {}

	/** \brief Frame number of the data, valid only with bytes > 0 */
	uint32_t frame = 0;
	/** \brief Bytes of PD data in data */
	uint32_t bytes = 0;
	/** \brief The PD lines, densely packed RAW10 */
	uint8_t data[kMaxBytes];
};

} /* namespace libcamera */
