/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Exposure for an image with flash (Pixel 6 port, local)
 */

#pragma once

#include <vector>

namespace libcamera {

namespace ipa::softisp::algorithms {

/*
 * From a measurement without and one with the pre-flash. The levels are linear
 * without black level, one per image block; tet is the total exposure time (ms
 * x gain) they were taken with. No dependency on the IPA context, so that it
 * can be tested.
 */
class FlashMeter
{
public:
	struct Tuning {
		double target;		/* wanted level */
		double gain;		/* light of the main flash, pre-flash = 1 */
		double roiThreshold;	/* lit / unlit from which a block counts as lit */
		double roiWeight;	/* of the lit blocks, the others get the rest */
	};

	void setAmbient(const std::vector<double> &levels, double tet);
	double flashTet(const std::vector<double> &levels, double tet,
			const Tuning &tuning) const;

private:
	std::vector<double> ambient_;	/* level per tet */
};

} /* namespace ipa::softisp::algorithms */

} /* namespace libcamera */
