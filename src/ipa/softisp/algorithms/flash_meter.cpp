/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Exposure for an image with flash (Pixel 6 port, local)
 *
 * Like the flash exposure of Google's camera HAL (EvaluateFlashTes in libg3a):
 * the level per exposure is the sum of the ambient light and the light of the
 * flash, and the latter is that of the pre-flash times a constant. Blocks that
 * the pre-flash reaches count more than the background.
 */

#include "flash_meter.h"

#include <algorithm>
#include <cmath>

namespace libcamera {

namespace ipa::softisp::algorithms {

void FlashMeter::setAmbient(const std::vector<double> &levels, double tet)
{
	ambient_.resize(levels.size());
	std::transform(levels.begin(), levels.end(), ambient_.begin(),
		       [tet](double level) { return level / tet; });
}

/* 0 if there is nothing to base the exposure on */
double FlashMeter::flashTet(const std::vector<double> &levels, double tet,
			    const Tuning &tuning) const
{
	if (levels.empty() || levels.size() != ambient_.size() || tet <= 0.0)
		return 0.0;

	double sum[2] = {};
	unsigned int count[2] = {};
	for (size_t i = 0; i < levels.size(); i++) {
		const double lit = levels[i] / tet;
		const double flash = std::max(lit - ambient_[i], 0.0);
		const bool roi = lit > tuning.roiThreshold * ambient_[i];

		sum[roi] += ambient_[i] + tuning.gain * flash;
		count[roi]++;
	}

	double level;
	if (!count[1])
		level = sum[0] / count[0];
	else if (!count[0])
		level = sum[1] / count[1];
	else
		level = tuning.roiWeight * sum[1] / count[1] +
			(1.0 - tuning.roiWeight) * sum[0] / count[0];

	return level > 0.0 ? tuning.target / level : 0.0;
}

} /* namespace ipa::softisp::algorithms */

} /* namespace libcamera */
