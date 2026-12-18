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
 *
 * A strength of 0 turns the noise reduction off.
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

	gains_ = tuningData["strength"]["gain"].get<std::vector<double>>().value_or(utils::defopt);
	strengths_ = tuningData["strength"]["value"].get<std::vector<double>>().value_or(utils::defopt);
	if (gains_.empty() || gains_.size() != strengths_.size() ||
	    !std::is_sorted(gains_.begin(), gains_.end()) ||
	    std::any_of(strengths_.begin(), strengths_.end(), [](double s) { return s < 0.0; })) {
		LOG(IPASoftDenoise, Error)
			<< "Invalid 'strength', expected rising 'gain' and as many 'value' >= 0";
		return -EINVAL;
	}

	rbFactor_ = tuningData["rbFactor"].get<double>(1.0);

	return 0;
}

double Denoise::strength(double gain) const
{
	if (gain <= gains_.front())
		return strengths_.front();
	if (gain >= gains_.back())
		return strengths_.back();

	size_t k = std::upper_bound(gains_.begin(), gains_.end(), gain) - gains_.begin();
	double f = (gain - gains_[k - 1]) / (gains_[k] - gains_[k - 1]);
	return strengths_[k - 1] + f * (strengths_[k] - strengths_[k - 1]);
}

void Denoise::prepare(IPAContext &context,
		      [[maybe_unused]] const uint32_t frame,
		      [[maybe_unused]] IPAFrameContext &frameContext,
		      DebayerParams *params)
{
	const auto &agc = context.activeState.agc;
	const double gain = std::max(agc.again, 1.0) * (agc.dgain > 0.0 ? agc.dgain : 1.0);
	const double k2 = std::pow(strength(gain), 2);

	params->denoiseSlope = shot_ * gain * k2;
	params->denoiseOffset = (read_ * gain * gain + floor_) * k2;
	params->denoiseRbScale = rbFactor_ * rbFactor_;

	LOG(IPASoftDenoise, Debug)
		<< "Gain " << gain << ", strength " << std::sqrt(k2);
}

REGISTER_IPA_ALGORITHM(Denoise, "Denoise")

} /* namespace ipa::softisp::algorithms */

} /* namespace libcamera */
