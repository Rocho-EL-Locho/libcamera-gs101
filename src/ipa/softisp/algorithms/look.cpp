/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Tone curve and colour lookup table
 */

#include "look.h"

#include <algorithm>
#include <cmath>
#include <vector>

#include <libcamera/base/log.h>
#include <libcamera/base/utils.h>

#include "softisp/ipa_context.h"

namespace libcamera {

LOG_DEFINE_CATEGORY(IPASoftLook)

namespace ipa::softisp::algorithms {

/*
 * The look of the image after the colour correction, as a tuned ISP pipeline
 * renders it:
 *
 *   - Look:
 *       # Tone curve on [0, 1], piecewise linear; replaces the gamma
 *       toneCurve:
 *         x: [ 0.0, ..., 1.0 ]
 *         y: [ 0.0, ..., 1.0 ]
 *       # New BT.601 full range Cb/Cr for the tone mapped RGB on a
 *       # size^3 grid indexed [R][G][B]; Y is kept. One list per R index
 *       # with size^2 values, B fastest (the YAML parser limits the length
 *       # of a list)
 *       clut:
 *         size: 17
 *         u:
 *           - [ ... ]
 *         v:
 *           - [ ... ]
 *       gainFadeStart: 8.0
 *       gainFadeEnd: 24.0
 *
 * The table travels as corrections relative to the plain conversion. Towards
 * high analogue gain (dark scenes) the corrections fade out between
 * gainFadeStart and gainFadeEnd, they mostly colour the noise there.
 */
int Look::init([[maybe_unused]] IPAContext &context, const ValueNode &tuningData)
{
	if (tuningData.contains("toneCurve")) {
		int ret = parseToneCurve(tuningData["toneCurve"]);
		if (ret)
			return ret;
	}

	if (tuningData.contains("clut")) {
		int ret = parseClut(tuningData["clut"]);
		if (ret)
			return ret;
	}

	if (!hasToneCurve_ && !hasClut_) {
		LOG(IPASoftLook, Error) << "Neither 'toneCurve' nor 'clut' in the tuning data";
		return -EINVAL;
	}

	gainFadeStart_ = tuningData["gainFadeStart"].get<double>(8.0);
	gainFadeEnd_ = tuningData["gainFadeEnd"].get<double>(24.0);
	if (gainFadeEnd_ <= gainFadeStart_) {
		LOG(IPASoftLook, Error) << "gainFadeEnd must be above gainFadeStart";
		return -EINVAL;
	}

	return 0;
}

int Look::parseToneCurve(const ValueNode &tuningData)
{
	std::vector<double> x = tuningData["x"].get<std::vector<double>>().value_or(utils::defopt);
	std::vector<double> y = tuningData["y"].get<std::vector<double>>().value_or(utils::defopt);
	if (x.size() < 2 || x.size() != y.size() ||
	    !std::is_sorted(x.begin(), x.end()) || x.front() != 0.0 || x.back() != 1.0) {
		LOG(IPASoftLook, Error)
			<< "Invalid 'toneCurve', expected 'x' rising from 0 to 1 and as many 'y'";
		return -EINVAL;
	}

	/* Sample at the squares of evenly spaced points, as the shader reads. */
	for (unsigned int i = 0; i < toneCurve_.size(); i++) {
		double t = static_cast<double>(i) / (toneCurve_.size() - 1);
		t *= t;
		size_t k = std::upper_bound(x.begin(), x.end(), t) - x.begin();
		k = std::clamp<size_t>(k, 1, x.size() - 1);
		double f = (t - x[k - 1]) / (x[k] - x[k - 1]);
		toneCurve_[i] = std::clamp(y[k - 1] + f * (y[k] - y[k - 1]), 0.0, 1.0);
	}

	hasToneCurve_ = true;
	return 0;
}

int Look::parseClut(const ValueNode &tuningData)
{
	constexpr unsigned int n = DebayerParams::kClutSize;
	auto size = tuningData["size"].get<unsigned int>();

	auto readSlices = [&](const ValueNode &node) {
		std::vector<double> values;
		for (const auto &slice : node.asList()) {
			std::vector<double> s = slice.get<std::vector<double>>().value_or(utils::defopt);
			if (s.size() != n * n)
				return std::vector<double>{};
			values.insert(values.end(), s.begin(), s.end());
		}
		return values;
	};
	std::vector<double> u = readSlices(tuningData["u"]);
	std::vector<double> v = readSlices(tuningData["v"]);
	if (size != n || u.size() != n * n * n || v.size() != n * n * n) {
		LOG(IPASoftLook, Error)
			<< "Invalid 'clut', expected size " << n << " and "
			<< n << " lists of " << n * n << " values in 'u' and 'v'";
		return -EINVAL;
	}

	/* Corrections relative to the plain BT.601 conversion of the grid. */
	std::vector<double> delta(n * n * n * 2);
	double maxDelta = 0.0;
	for (unsigned int i = 0; i < n * n * n; i++) {
		double r = static_cast<double>(i / (n * n)) / (n - 1);
		double g = static_cast<double>((i / n) % n) / (n - 1);
		double b = static_cast<double>(i % n) / (n - 1);
		delta[i * 2] = u[i] - (-0.168736 * r - 0.331264 * g + 0.5 * b);
		delta[i * 2 + 1] = v[i] - (0.5 * r - 0.418688 * g - 0.081312 * b);
		maxDelta = std::max({ maxDelta, std::abs(delta[i * 2]), std::abs(delta[i * 2 + 1]) });
	}

	clutLsb_ = std::max(maxDelta / 127.0, 1e-6);
	for (unsigned int i = 0; i < delta.size(); i++)
		clutDelta_[i] = std::clamp<long>(std::lround(delta[i] / clutLsb_), -127, 127);

	LOG(IPASoftLook, Debug)
		<< "Colour lookup table: largest correction " << maxDelta
		<< ", step " << clutLsb_;

	hasClut_ = true;
	return 0;
}

int Look::configure([[maybe_unused]] IPAContext &context,
		    [[maybe_unused]] const IPAConfigInfo &configInfo)
{
	update_ = true;
	return 0;
}

void Look::prepare(IPAContext &context,
		   [[maybe_unused]] const uint32_t frame,
		   [[maybe_unused]] IPAFrameContext &frameContext,
		   DebayerParams *params)
{
	if (hasClut_) {
		const double gain = context.activeState.agc.again;
		params->clutStrength = std::clamp((gainFadeEnd_ - gain) /
							  (gainFadeEnd_ - gainFadeStart_),
						  0.0, 1.0);
	}

	if (!update_)
		return;
	update_ = false;

	/* 0 means no curve or table for the debayer. */
	if (++sequence_ == 0)
		sequence_ = 1;

	if (hasToneCurve_) {
		params->toneCurve = toneCurve_;
		params->toneCurveSequence = sequence_;
	}

	if (hasClut_) {
		params->clutDelta = clutDelta_;
		params->clutLsb = clutLsb_;
		params->clutSequence = sequence_;
	}
}

REGISTER_IPA_ALGORITHM(Look, "Look")

} /* namespace ipa::softisp::algorithms */

} /* namespace libcamera */
