/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Exposure for an image with flash (Pixel 6 port, local)
 *
 * The flash exposure of Google's camera HAL (single_frame_flash_control.cc and
 * single_frame_flash_utils.cc in libg3a):
 *
 *  - Blocks that the pre-flash makes brighter by more than a threshold, for the
 *    same exposure, form regions of connected blocks. The first row and column
 *    do not take part.
 *  - The level of the lit regions is the mean over their bounding boxes. The
 *    weight falls from the centre of a box to its corners, saturated blocks do
 *    not count.
 *  - The level with pre-flash is that of the lit regions and of the remaining
 *    blocks with fixed weights, or the mean of all blocks if there is no region.
 *  - Per exposure it is the sum of the ambient light and the pre-flash, and the
 *    light of the main flash is that of the pre-flash times a constant. The
 *    exposure for the flash reaches the target level with that sum. If the
 *    pre-flash has no effect the exposure without it stays.
 *
 * Not from there: if all blocks of the lit regions are saturated they count
 * nevertheless.
 */

#include "flash_meter.h"

#include <algorithm>
#include <cmath>
#include <numeric>

namespace libcamera {

namespace ipa::softisp::algorithms {

namespace {

double mean(const std::vector<double> &v)
{
	return std::accumulate(v.begin(), v.end(), 0.0) / v.size();
}

} /* namespace */

void FlashMeter::setAmbient(const std::vector<double> &levels, unsigned int width, double tet)
{
	ambient_ = levels;
	width_ = width;
	ambientTet_ = tet;
}

/* Bounding boxes of the regions, neighbours share an edge */
std::vector<FlashMeter::Region> FlashMeter::regions(const std::vector<bool> &lit) const
{
	std::vector<bool> done(lit.size());
	std::vector<Region> out;

	for (unsigned int start = 0; start < lit.size(); start++) {
		if (!lit[start] || done[start])
			continue;

		Region r{ start % width_, start / width_, start % width_, start / width_ };
		std::vector<unsigned int> todo{ start };
		done[start] = true;
		while (!todo.empty()) {
			const unsigned int i = todo.back();
			const unsigned int x = i % width_, y = i / width_;
			todo.pop_back();
			r = { std::min(r.x0, x), std::min(r.y0, y),
			      std::max(r.x1, x), std::max(r.y1, y) };

			auto add = [&](bool inside, unsigned int n) {
				if (inside && lit[n] && !done[n]) {
					done[n] = true;
					todo.push_back(n);
				}
			};
			add(x > 0, i - 1);
			add(x + 1 < width_, i + 1);
			add(y > 0, i - width_);
			add(i + width_ < lit.size(), i + width_);
		}
		out.push_back(r);
	}

	return out;
}

/* 0 if there is nothing to base the exposure on */
double FlashMeter::flashTet(const std::vector<double> &levels, double tet,
			    const Tuning &tuning) const
{
	if (levels.empty() || !width_ || levels.size() != ambient_.size() ||
	    tet <= 0.0 || ambientTet_ <= 0.0)
		return 0.0;

	std::vector<bool> lit(levels.size());
	double restSum = 0.0;
	unsigned int restCount = 0;
	for (unsigned int i = 0; i < levels.size(); i++) {
		lit[i] = i % width_ && i >= width_ && levels[i] > 0.0 &&
			 levels[i] / tet >= tuning.roiThreshold * ambient_[i] / ambientTet_;
		if (!lit[i]) {
			restSum += levels[i];
			restCount++;
		}
	}

	/* With and without the saturated blocks */
	double sum[2] = {}, weights[2] = {};
	const std::vector<Region> rois = regions(lit);
	for (const Region &r : rois) {
		const double w = r.x1 - r.x0 + 1, h = r.y1 - r.y0 + 1;
		for (unsigned int y = r.y0; y <= r.y1; y++) {
			for (unsigned int x = r.x0; x <= r.x1; x++) {
				const double level = levels[y * width_ + x];
				const double distance = std::hypot((x - r.x0) / w - 0.5,
								   (y - r.y0) / h - 0.5);
				const double weight = 1.0 - tuning.centreWeight * distance / M_SQRT1_2;
				for (unsigned int k = level < tuning.saturation ? 0 : 1; k < 2; k++) {
					sum[k] += weight * level;
					weights[k] += weight;
				}
			}
		}
	}

	double level = mean(levels);
	const unsigned int k = weights[0] > 0.0 ? 0 : 1;
	if (weights[k] > 0.0)
		level = tuning.roiWeight * sum[k] / weights[k] +
			(1.0 - tuning.roiWeight) * (restCount ? restSum / restCount : 0.0);

	const double ambient = mean(ambient_) / ambientTet_;
	const double flash = level / tet - ambient;
	if (flash <= 0.0)
		return ambient > 0.0 ? ambientTet_ : 0.0;

	return tuning.target / (ambient + tuning.gain * flash);
}

} /* namespace ipa::softisp::algorithms */

} /* namespace libcamera */
