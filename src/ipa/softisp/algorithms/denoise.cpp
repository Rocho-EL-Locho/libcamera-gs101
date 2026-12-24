/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Noise reduction on the raw Bayer data
 */

#include "denoise.h"

#include <algorithm>
#include <array>
#include <cmath>

#include <libcamera/base/log.h>
#include <libcamera/base/utils.h>

#include <libcamera/control_ids.h>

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
 *       # or instead Android's HQDNS table (std_lut_y): sigma at the levels
 *       # (of 4095) per gain, divided by scale (Android's sigma / measured
 *       # sigma, 0.55 on the front camera); per gain the IPA fits
 *       # sigma^2 = slope * v + offset and interpolates over the gain
 *       noiseTable:
 *         scale: 0.55
 *         levels: [ 0, 64, 128, 256, 640, 1024, 2048, 4095 ]
 *         gain: [ 1.0, 2.0, 4.0 ]
 *         sigma:
 *           - [ 0.0005, 0.001, 0.0015, 0.002, 0.0029, 0.0037, 0.0049, 0.0068 ]
 *           - ...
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
 *       # Temporal noise reduction: minimum weight of the current frame over
 *       # the total gain (1 = off), the noise of the local mean difference
 *       # against the raw noise, and the motion range in those sigmas
 *       temporal:
 *         gain: [ 1.0, 64.0 ]
 *         value: [ 0.4, 0.4 ]
 *         scale: 0.25
 *         motion: [ 1.0, 3.0 ]
 *       # Luminance sharpening of the output over the total gain: unsharp
 *       # mask amount, coring of the remaining noise and halo limit in
 *       # output levels (0..1)
 *       sharpen:
 *         gain: [ 1.0, 16.0, 64.0 ]
 *         value: [ 0.8, 0.5, 0.25 ]
 *         coring: [ 0.004, 0.008, 0.012 ]
 *         halo: 0.02
 *       # Share of the cross colour detail in the demosaicing over the total
 *       # gain (Android's hpf_power)
 *       demosaic:
 *         gain: [ 1.0, 4.0, 32.0, 64.0, 128.0 ]
 *         value: [ 0.5, 0.4, 0.4, 0.2, 0.08 ]
 *
 * A strength of 0 turns the noise reduction off, without 'chroma', 'temporal'
 * or 'sharpen' there is no chroma or temporal noise reduction or sharpening.
 */
int Denoise::init(IPAContext &context, const ValueNode &tuningData)
{
	if (tuningData.contains("noiseTable")) {
		if (parseNoiseTable(tuningData["noiseTable"]))
			return -EINVAL;
	} else {
		std::vector<double> model = tuningData["noiseModel"].get<std::vector<double>>().value_or(utils::defopt);
		if (model.size() != 3 || model[0] <= 0.0 || model[1] < 0.0 || model[2] < 0.0) {
			LOG(IPASoftDenoise, Error)
				<< "Invalid 'noiseModel', expected [ shot, read, floor ] with shot > 0";
			return -EINVAL;
		}
		shot_ = model[0];
		read_ = model[1];
		floor_ = model[2];
	}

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

	if (tuningData.contains("temporal")) {
		const ValueNode &temporal = tuningData["temporal"];
		if (parseTable(temporal, temporalGains_, temporalCurrent_) ||
		    std::any_of(temporalCurrent_.begin(), temporalCurrent_.end(),
				[](double v) { return v > 1.0; })) {
			LOG(IPASoftDenoise, Error) << "Invalid 'temporal', values must be in [0, 1]";
			return -EINVAL;
		}
		temporalScale_ = temporal["scale"].get<double>(0.25);
		std::vector<double> motion = temporal["motion"].get<std::vector<double>>().value_or(utils::defopt);
		if (motion.size() != 2 || motion[0] < 0.0 || motion[1] <= motion[0] ||
		    temporalScale_ <= 0.0) {
			LOG(IPASoftDenoise, Error)
				<< "Invalid temporal 'scale' or 'motion', expected [ low, high ]";
			return -EINVAL;
		}
		motionLow_ = motion[0];
		motionHigh_ = motion[1];
	}

	if (tuningData.contains("sharpen")) {
		const ValueNode &sharpen = tuningData["sharpen"];
		sharpenCorings_ = sharpen["coring"].get<std::vector<double>>().value_or(utils::defopt);
		if (parseTable(sharpen, sharpenGains_, sharpenAmounts_) ||
		    sharpenCorings_.size() != sharpenGains_.size()) {
			LOG(IPASoftDenoise, Error) << "Invalid 'sharpen', expected as many 'coring' as 'gain'";
			return -EINVAL;
		}
		sharpenHalo_ = sharpen["halo"].get<double>(0.02);
	}

	if (tuningData.contains("demosaic") &&
	    parseTable(tuningData["demosaic"], demosaicGains_, demosaicHpfs_)) {
		LOG(IPASoftDenoise, Error) << "Invalid 'demosaic'";
		return -EINVAL;
	}

	const std::array modes = {
		ControlValue(controls::draft::NoiseReductionModeFast),
		ControlValue(controls::draft::NoiseReductionModeHighQuality),
	};
	context.ctrlMap[&controls::draft::NoiseReductionMode] =
		ControlInfo(modes, controls::draft::NoiseReductionModeFast);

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

/*
 * Fit sigma^2 = slope * v + offset to each gain row of the table, least
 * squares on the relative error so that the dark levels count as much as the
 * bright ones.
 */
int Denoise::parseNoiseTable(const ValueNode &tuningData)
{
	const double scale = tuningData["scale"].get<double>(1.0);
	std::vector<double> levels = tuningData["levels"].get<std::vector<double>>().value_or(utils::defopt);
	std::vector<double> gains = tuningData["gain"].get<std::vector<double>>().value_or(utils::defopt);
	const auto &rows = tuningData["sigma"].asList();

	if (scale <= 0.0 || levels.size() < 2 || gains.empty() ||
	    !std::is_sorted(gains.begin(), gains.end()) ||
	    std::distance(rows.begin(), rows.end()) != static_cast<ptrdiff_t>(gains.size())) {
		LOG(IPASoftDenoise, Error)
			<< "Invalid 'noiseTable', expected 'levels', rising 'gain' and a 'sigma' row per gain";
		return -EINVAL;
	}

	for (const auto &row : rows) {
		std::vector<double> sigma = row.get<std::vector<double>>().value_or(utils::defopt);
		if (sigma.size() != levels.size()) {
			LOG(IPASoftDenoise, Error) << "'noiseTable' row with " << sigma.size()
						   << " values for " << levels.size() << " levels";
			return -EINVAL;
		}

		double sww = 0.0, swv = 0.0, swvv = 0.0, sws = 0.0, swvs = 0.0;
		for (size_t i = 0; i < levels.size(); i++) {
			const double v = levels[i] / 4095.0;
			const double s2 = std::pow(sigma[i] / scale, 2);
			if (s2 <= 0.0)
				continue;
			const double w = 1.0 / (s2 * s2);
			sww += w;
			swv += w * v;
			swvv += w * v * v;
			sws += w * s2;
			swvs += w * v * s2;
		}
		const double det = sww * swvv - swv * swv;
		if (det <= 0.0) {
			LOG(IPASoftDenoise, Error) << "'noiseTable' row cannot be fitted";
			return -EINVAL;
		}
		const double slope = (sww * swvs - swv * sws) / det;
		const double offset = (sws - slope * swv) / sww;
		tableSlopes_.push_back(std::max(slope, 1e-9));
		tableOffsets_.push_back(std::max(offset, 0.0));
	}
	tableGains_ = std::move(gains);

	for (size_t i = 0; i < tableGains_.size(); i++)
		LOG(IPASoftDenoise, Debug) << "Noise at gain " << tableGains_[i] << ": sigma^2 = "
					   << tableSlopes_[i] << " v + " << tableOffsets_[i];

	return 0;
}

void Denoise::noise(double gain, double &slope, double &offset) const
{
	if (tableGains_.empty()) {
		slope = shot_ * gain;
		offset = read_ * gain * gain + floor_;
		return;
	}

	slope = interpolate(tableGains_, tableSlopes_, gain);
	offset = interpolate(tableGains_, tableOffsets_, gain);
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

/*
 * Small outputs get their noise reduction at half the size of the sensor. In
 * the mode HighQuality it runs in the full size as well. Applications ask for
 * that some requests before a photo, the temporal noise reduction then has
 * frames to work with.
 */
void Denoise::queueRequest([[maybe_unused]] IPAContext &context,
			   [[maybe_unused]] const uint32_t frame,
			   IPAFrameContext &frameContext, const ControlList &controls)
{
	const auto &mode = controls.get(controls::draft::NoiseReductionMode);

	frameContext.highQuality =
		mode && *mode == controls::draft::NoiseReductionModeHighQuality;
}

void Denoise::prepare(IPAContext &context,
		      [[maybe_unused]] const uint32_t frame,
		      IPAFrameContext &frameContext,
		      DebayerParams *params)
{
	params->highQuality = frameContext.highQuality;

	const auto &agc = context.activeState.agc;
	const double gain = std::max(agc.again, 1.0) * (agc.dgain > 0.0 ? agc.dgain : 1.0);
	double slope, offset;
	noise(gain, slope, offset);
	const double k2 = std::pow(interpolate(gains_, strengths_, gain), 2);

	params->denoiseSlope = slope * k2;
	params->denoiseOffset = offset * k2;
	params->denoiseRbScale = rbFactor_ * rbFactor_;

	params->noiseSlope = slope;
	params->noiseOffset = offset;

	if (!chromaGains_.empty()) {
		params->chromaGuide = chromaGuide_;
		params->chromaRange = chromaRange_;
		params->chromaStrength = interpolate(chromaGains_, chromaStrengths_, gain);
	}

	if (!temporalGains_.empty()) {
		params->tnrCurrent = interpolate(temporalGains_, temporalCurrent_, gain);
		params->tnrScale = temporalScale_;
		params->tnrMotionLow = motionLow_;
		params->tnrMotionHigh = motionHigh_;
	}

	if (!sharpenGains_.empty()) {
		params->sharpenAmount = interpolate(sharpenGains_, sharpenAmounts_, gain);
		params->sharpenCoring = interpolate(sharpenGains_, sharpenCorings_, gain);
		params->sharpenHalo = sharpenHalo_;
	}

	if (!demosaicGains_.empty())
		params->demosaicHpf = std::min(interpolate(demosaicGains_, demosaicHpfs_, gain), 1.0);

	LOG(IPASoftDenoise, Debug)
		<< "Gain " << gain << ", strength " << std::sqrt(k2)
		<< ", chroma " << params->chromaStrength
		<< ", temporal " << params->tnrCurrent
		<< ", sharpen " << params->sharpenAmount
		<< ", demosaic " << params->demosaicHpf;
}

REGISTER_IPA_ALGORITHM(Denoise, "Denoise")

} /* namespace ipa::softisp::algorithms */

} /* namespace libcamera */
