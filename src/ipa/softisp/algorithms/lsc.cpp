/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Lens shading correction
 */

#include "lsc.h"

#include <algorithm>
#include <cmath>
#include <stdint.h>

#include <libcamera/base/log.h>
#include <libcamera/base/utils.h>

#include "softisp/ipa_context.h"

namespace libcamera {

LOG_DEFINE_CATEGORY(IPASoftLsc)

namespace ipa::softisp::algorithms {

namespace {

/* Recompute the grid only on bigger changes */
constexpr unsigned int kTemperatureThreshold = 100;
constexpr float kStrengthThreshold = 0.02f;

} /* namespace */

/*
 * The tuning data holds gain tables per colour temperature on a grid over the
 * full pixel array (the sensor's active area); the outer nodes lie on its
 * edges:
 *
 *   - Lsc:
 *       grid: [ 33, 25 ]
 *       sets:
 *         - ct: 4100
 *           r: [ ... ]
 *           g: [ ... ]
 *           b: [ ... ]
 *       gainFadeStart: 8.0
 *       gainFadeEnd: 16.0
 *
 * At configure time the tables are resampled to the part of the pixel array
 * the sensor mode reads out. Per frame the table is interpolated by the
 * colour temperature of the AWB. Towards high analogue gain (dark scenes) the
 * luminance part of the correction fades out between gainFadeStart and
 * gainFadeEnd, it would mainly amplify the noise in the corners there; the
 * colour part stays.
 */
int Lsc::init(IPAContext &context, const ValueNode &tuningData)
{
	std::vector<unsigned int> grid =
		tuningData["grid"].get<std::vector<unsigned int>>().value_or(utils::defopt);
	if (grid.size() != 2 || grid[0] < 2 || grid[1] < 2) {
		LOG(IPASoftLsc, Error) << "Invalid 'grid', expected [ width, height ]";
		return -EINVAL;
	}
	grid_ = Size(grid[0], grid[1]);
	const size_t nodes = grid_.width * grid_.height;

	for (const auto &set : tuningData["sets"].asList()) {
		auto ct = set["ct"].get<unsigned int>();
		std::vector<double> r = set["r"].get<std::vector<double>>().value_or(utils::defopt);
		std::vector<double> g = set["g"].get<std::vector<double>>().value_or(utils::defopt);
		std::vector<double> b = set["b"].get<std::vector<double>>().value_or(utils::defopt);
		if (!ct || r.size() != nodes || g.size() != nodes || b.size() != nodes) {
			LOG(IPASoftLsc, Error)
				<< "Invalid set, expected 'ct' and " << nodes
				<< " gains in 'r', 'g' and 'b'";
			return -EINVAL;
		}

		Table table{ *ct, {} };
		table.gains.reserve(nodes);
		for (size_t i = 0; i < nodes; i++)
			table.gains.push_back(RGB<float>{ { static_cast<float>(r[i]),
							     static_cast<float>(g[i]),
							     static_cast<float>(b[i]) } });
		tables_.push_back(std::move(table));
	}

	if (tables_.empty()) {
		LOG(IPASoftLsc, Error) << "No 'sets' in the tuning data";
		return -EINVAL;
	}

	std::sort(tables_.begin(), tables_.end(),
		  [](const Table &a, const Table &b) { return a.ct < b.ct; });

	gainFadeStart_ = tuningData["gainFadeStart"].get<double>(8.0);
	gainFadeEnd_ = tuningData["gainFadeEnd"].get<double>(16.0);
	if (gainFadeEnd_ <= gainFadeStart_) {
		LOG(IPASoftLsc, Error) << "gainFadeEnd must be above gainFadeStart";
		return -EINVAL;
	}

	context.lscEnabled = true;

	return 0;
}

RGB<float> Lsc::sample(const Table &table, const Size &grid, double x, double y)
{
	/* x and y in grid units, clamped to the grid */
	x = std::clamp(x, 0.0, grid.width - 1.0);
	y = std::clamp(y, 0.0, grid.height - 1.0);
	unsigned int x0 = std::min<unsigned int>(x, grid.width - 2);
	unsigned int y0 = std::min<unsigned int>(y, grid.height - 2);
	float fx = x - x0;
	float fy = y - y0;

	auto at = [&](unsigned int i, unsigned int j) {
		return table.gains[j * grid.width + i];
	};

	return (at(x0, y0) * (1.0f - fx) + at(x0 + 1, y0) * fx) * (1.0f - fy) +
	       (at(x0, y0 + 1) * (1.0f - fx) + at(x0 + 1, y0 + 1) * fx) * fy;
}

int Lsc::configure(IPAContext &context,
		   [[maybe_unused]] const IPAConfigInfo &configInfo)
{
	/*
	 * The tables cover the active area; the analog crop is given relative
	 * to the physical pixel array since libcamera 0.8.0.
	 */
	const Size active = context.sensorInfo.activeArea.size();
	Rectangle crop = context.sensorInfo.analogCrop;
	if (!crop.isNull())
		crop.translateBy(-context.sensorInfo.activeArea.topLeft());
	frameTables_.clear();
	if (active.isNull()) {
		LOG(IPASoftLsc, Warning)
			<< "Unknown pixel array size, no lens shading correction";
		return 0;
	}
	if (crop.isNull())
		crop = Rectangle(active);

	/*
	 * Node (i, j) of the frame grid lies at this position of the pixel
	 * array, in units of the full grid.
	 */
	const Size frameGrid(DebayerParams::kLscGridWidth, DebayerParams::kLscGridHeight);
	for (const Table &table : tables_) {
		Table frameTable{ table.ct, {} };
		frameTable.gains.reserve(frameGrid.width * frameGrid.height);
		for (unsigned int j = 0; j < frameGrid.height; j++) {
			double py = crop.y + crop.height * j / (frameGrid.height - 1.0);
			double y = py / active.height * (grid_.height - 1);
			for (unsigned int i = 0; i < frameGrid.width; i++) {
				double px = crop.x + crop.width * i / (frameGrid.width - 1.0);
				double x = px / active.width * (grid_.width - 1);
				frameTable.gains.push_back(sample(table, grid_, x, y));
			}
		}
		frameTables_.push_back(std::move(frameTable));
	}

	LOG(IPASoftLsc, Debug)
		<< frameTables_.size() << " tables for the crop " << crop
		<< " of the pixel array " << active;

	update_ = true;

	return 0;
}

void Lsc::prepare(IPAContext &context,
		  [[maybe_unused]] const uint32_t frame,
		  IPAFrameContext &frameContext,
		  DebayerParams *params)
{
	if (frameTables_.empty()) {
		params->lscSequence = 0;
		return;
	}

	const unsigned int ct = frameContext.awb.colourTemperature;
	const double gain = context.activeState.agc.again;
	const float strength = std::clamp((gainFadeEnd_ - gain) /
						  (gainFadeEnd_ - gainFadeStart_),
					  0.0, 1.0);

	if (!update_ && utils::abs_diff(ct, lastCt_) < kTemperatureThreshold &&
	    std::abs(strength - lastStrength_) < kStrengthThreshold)
		return;

	update_ = false;
	lastCt_ = ct;
	lastStrength_ = strength;

	/* Interpolate between the two tables around ct, clamped at the ends. */
	auto upper = std::find_if(frameTables_.begin(), frameTables_.end(),
				  [ct](const Table &t) { return t.ct >= ct; });
	const Table &hi = upper == frameTables_.end() ? frameTables_.back() : *upper;
	const Table &lo = upper == frameTables_.begin() || upper == frameTables_.end()
				  ? hi
				  : *(upper - 1);
	const float lambda = hi.ct == lo.ct
				     ? 0.0f
				     : static_cast<float>(ct - lo.ct) / (hi.ct - lo.ct);

	/*
	 * Fade out only the luminance part (the green gain) and keep the
	 * colour ratios: the corners stay neutral in the dark.
	 */
	for (size_t i = 0; i < params->lscGains.size(); i++) {
		RGB<float> g = lo.gains[i] * (1.0f - lambda) + hi.gains[i] * lambda;
		const float luminance = 1.0f + (g.g() - 1.0f) * strength;
		params->lscGains[i] = g * (luminance / g.g());
	}

	/* 0 means no correction for the debayer. */
	if (++sequence_ == 0)
		sequence_ = 1;
	params->lscSequence = sequence_;

	/* The exposure statistics are taken before the correction. */
	context.activeState.lsc.grid = Size(DebayerParams::kLscGridWidth,
					    DebayerParams::kLscGridHeight);
	context.activeState.lsc.gains.assign(params->lscGains.begin(),
					     params->lscGains.end());

	LOG(IPASoftLsc, Debug)
		<< "Grid for " << ct << " K (tables " << lo.ct << "/" << hi.ct
		<< "), strength " << strength << " at gain " << gain;
}

REGISTER_IPA_ALGORITHM(Lsc, "Lsc")

} /* namespace ipa::softisp::algorithms */

} /* namespace libcamera */
