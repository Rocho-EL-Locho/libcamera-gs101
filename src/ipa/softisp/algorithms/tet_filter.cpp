/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Temporal smoothing of the exposures for the tone mapping (Pixel 6 port, local)
 *
 * The HDRnet pipeline of Google's camera HAL (libcatpipe) does not use the
 * short and long TET of the gcam AE as they are. For every frame it moves each
 * by a part of the way in the log domain:
 *
 *   tet = exp2(s * log2(previous) + (1 - s) * log2(new))
 *
 * and derives the hdr ratio from the result, where neither can be below the TET
 * the frame was taken with:
 *
 *   hdr ratio = max(long, frame) / max(short, frame)
 *
 * Without it every change of the AE result is a step in brightness, as the
 * temporal filter of the grid rescales the previous grid to the new ratio.
 */

#include "tet_filter.h"

#include <algorithm>
#include <cmath>

namespace libcamera {

namespace ipa::softisp::algorithms {

void TetFilter::reset()
{
	valid_ = false;
}

/*
 * \a frames is the number of frames since the last call: the strength is that
 * for one frame, but there are statistics for some of them only.
 */
double TetFilter::hdrRatio(double shortTet, double longTet, double frameTet,
			   unsigned int frames)
{
	if (shortTet <= 0.0 || longTet <= 0.0 || frameTet <= 0.0) {
		reset();
		return 1.0;
	}

	const double logShort = std::log2(shortTet), logLong = std::log2(longTet);
	if (!valid_) {
		short_ = logShort;
		long_ = logLong;
		valid_ = true;
	} else {
		const double weight = std::pow(strength_, std::max(frames, 1U));
		short_ += (1.0 - weight) * (logShort - short_);
		long_ += (1.0 - weight) * (logLong - long_);
	}

	return std::max(std::max(std::exp2(long_), frameTet) /
				std::max(std::exp2(short_), frameTet),
			1.0);
}

} /* namespace ipa::softisp::algorithms */

} /* namespace libcamera */
