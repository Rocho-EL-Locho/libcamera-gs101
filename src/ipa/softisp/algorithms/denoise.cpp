/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Noise reduction on the raw Bayer data
 */

#include "denoise.h"

#include <algorithm>
#include <cmath>

#include <libcamera/base/log.h>
#include <libcamera/base/utils.h>

#include "softisp/ipa_context.h"

namespace libcamera {

LOG_DEFINE_CATEGORY(IPASoftDenoise)

namespace ipa::softisp::algorithms {

/*
 * Edge preserving noise reduction before the debayering. The GPU averages
 * each pixel with its neighbours of the same colour, weighted by how far
 * they lie from it in units of strength x sigma. The noise model gives sigma
 * per normalised level v (0..1 after the black level) and total gain G
 * (analogue x digital):
 *
 *   - Denoise:
 *       # sigma^2 = shot * G * v + read * G^2 + floor
 *       noiseModel: [ 1.89e-4, 6.4e-8, 4.0e-7 ]
 *       # Strength over the total gain, piecewise linear
 *       strength:
 *         gain: [ 1.0, 4.0, 16.0, 64.0 ]
 *         value: [ 1.0, 1.25, 2.0, 2.5 ]
 *       # Strength factor of red and blue against green
 *       rbFactor: 1.4
 *       # Chroma noise reduction at half resolution: blend over the total
 *       # gain, neighbours count within guide sigmas of luminance and range
 *       # sigmas of chroma
 *       chroma:
 *         gain: [ 1.0, 64.0 ]
 *         value: [ 1.0, 1.0 ]
 *         guide: 2.0
 *         range: 3.0
 *
 * A strength of 0 turns the noise reduction off, without 'chroma' there is no
 * chroma noise reduction.
 */
int Denoise::init([[maybe_unused]] IPAContext &context, const ValueNode &tuningData)
{
	std::vector<double> model = tuningData["noiseModel"].get<std::vector<double>>().value_or(utils::defopt);
	if (model.size() != 3 || model[0] <= 0.0 || model[1] < 0.0 || model[2] < 0.0) {
		LOG(IPASoftDenoise, Error)
			<< "Invalid 'noiseModel', expected [ shot, read, floor ] with shot > 0";
		return -EINVAL;
	}
	shot_ = model[0];
	read_ = model[1];
	floor_ = model[2];

	if (parseTable(tuningData["strength"], gains_, strengths_)) {
		LOG(IPASoftDenoise, Error) << "Invalid 'strength'";
		return -EINVAL;
	}

	rbFactor_ = tuningData["rbFactor"].get<double>(1.0);

	if (tuningData.contains("chroma")) {
		const ValueNode &chroma = tuningData["chroma"];
		if (parseTable(chroma, chromaGains_, chromaStrengths_)) {
			LOG(IPASoftDenoise, Error) << "Invalid 'chroma'";
			return -EINVAL;
		}
		chromaGuide_ = chroma["guide"].get<double>(2.0);
		chromaRange_ = chroma["range"].get<double>(3.0);
		if (chromaGuide_ <= 0.0 || chromaRange_ <= 0.0) {
			LOG(IPASoftDenoise, Error) << "Chroma 'guide' and 'range' must be positive";
			return -EINVAL;
		}
	}

	return 0;
}

/* A table of values >= 0 over rising gains, 'gain' and 'value' lists */
int Denoise::parseTable(const ValueNode &tuningData, std::vector<double> &gains,
			std::vector<double> &values)
{
	gains = tuningData["gain"].get<std::vector<double>>().value_or(utils::defopt);
	values = tuningData["value"].get<std::vector<double>>().value_or(utils::defopt);
	if (gains.empty() || gains.size() != values.size() ||
	    !std::is_sorted(gains.begin(), gains.end()) ||
	    std::any_of(values.begin(), values.end(), [](double v) { return v < 0.0; })) {
		LOG(IPASoftDenoise, Error)
			<< "Expected rising 'gain' and as many 'value' >= 0";
		return -EINVAL;
	}

	return 0;
}

double Denoise::interpolate(const std::vector<double> &gains,
			    const std::vector<double> &values, double gain)
{
	if (gain <= gains.front())
		return values.front();
	if (gain >= gains.back())
		return values.back();

	size_t k = std::upper_bound(gains.begin(), gains.end(), gain) - gains.begin();
	double f = (gain - gains[k - 1]) / (gains[k] - gains[k - 1]);
	return values[k - 1] + f * (values[k] - values[k - 1]);
}

void Denoise::prepare(IPAContext &context,
		      [[maybe_unused]] const uint32_t frame,
		      [[maybe_unused]] IPAFrameContext &frameContext,
		      DebayerParams *params)
{
	const auto &agc = context.activeState.agc;
	const double gain = std::max(agc.again, 1.0) * (agc.dgain > 0.0 ? agc.dgain : 1.0);
	const double slope = shot_ * gain;
	const double offset = read_ * gain * gain + floor_;
	const double k2 = std::pow(interpolate(gains_, strengths_, gain), 2);

	params->denoiseSlope = slope * k2;
	params->denoiseOffset = offset * k2;
	params->denoiseRbScale = rbFactor_ * rbFactor_;

	if (!chromaGains_.empty()) {
		params->chromaSlope = slope;
		params->chromaOffset = offset;
		params->chromaGuide = chromaGuide_;
		params->chromaRange = chromaRange_;
		params->chromaStrength = interpolate(chromaGains_, chromaStrengths_, gain);
	}

	LOG(IPASoftDenoise, Debug)
		<< "Gain " << gain << ", strength " << std::sqrt(k2)
		<< ", chroma " << params->chromaStrength;
}

REGISTER_IPA_ALGORITHM(Denoise, "Denoise")

} /* namespace ipa::softisp::algorithms */

} /* namespace libcamera */
