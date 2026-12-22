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
 * without black level, one per image block, row by row; tet is the total
 * exposure time (ms x gain) they were taken with. No dependency on the IPA
 * context, so that it can be tested.
 */
class FlashMeter
{
public:
	struct Tuning {
		double target;		/* wanted level */
		double gain;		/* light of the main flash, pre-flash = 1 */
		double roiThreshold;	/* lit / unlit from which a block counts as lit */
		double roiWeight;	/* of the lit blocks, the others get the rest */
		double centreWeight;	/* loss of weight towards the corners of a region */
		double saturation;	/* level from which a block does not count */
	};

	void setAmbient(const std::vector<double> &levels, unsigned int width, double tet);
	double flashTet(const std::vector<double> &levels, double tet,
			const Tuning &tuning) const;

private:
	struct Region {
		unsigned int x0, y0, x1, y1;	/* inclusive */
	};

	std::vector<Region> regions(const std::vector<bool> &lit) const;

	unsigned int width_ = 0;
	std::vector<double> ambient_;
	double ambientTet_ = 0.0;
};

} /* namespace ipa::softisp::algorithms */

} /* namespace libcamera */
