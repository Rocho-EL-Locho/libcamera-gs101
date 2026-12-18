/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2024, Red Hat Inc.
 *
 * Exposure and gain
 */

#include "agc.h"

#include <algorithm>
#include <cmath>
#include <numeric>
#include <stdint.h>

#include <libcamera/base/log.h>

#include "control_ids.h"

namespace libcamera {

using namespace std::literals::chrono_literals;

LOG_DEFINE_CATEGORY(IPASoftExposure)

namespace ipa::softisp::algorithms {

/*
 * The number of bins to use for the optimal exposure calculations.
 */
static constexpr unsigned int kExposureBinsCount = 5;

/*
 * The exposure is optimal when the mean sample value of the histogram is
 * in the middle of the range.
 */
static constexpr float kExposureOptimal = kExposureBinsCount / 2.0;

/*
 * This implements the hysteresis for the exposure adjustment.
 * It is small enough to have the exposure close to the optimal, and is big
 * enough to prevent the exposure from wobbling around the optimal value.
 */
static constexpr float kExposureSatisfactory = 0.2;

/*
 * Proportional gain for exposure/gain adjustment. Maps the MSV error to a
 * multiplicative correction factor:
 *
 *   factor = 1.0 + kExpProportionalGain * error
 *
 * With kExpProportionalGain = 0.04:
 *   - max error ~2.5 -> factor 1.10 (~10% step, same as before)
 *   - error 1.0      -> factor 1.04 (~4% step)
 *   - error 0.3      -> factor 1.012 (~1.2% step)
 *
 * This replaces the fixed 10% bang-bang step with a proportional correction
 * that converges smoothly and avoids overshooting near the target.
 */
static constexpr float kExpProportionalGain = 0.04;

/*
 * Maximum multiplicative step per frame, to bound the correction when the
 * scene changes dramatically.
 */
static constexpr float kExpMaxStep = 0.15;

/*
 * Width of the band above highlightMinMsv in which the highlight protection
 * neither darkens nor lets the AGC brighten.
 */
static constexpr double kHighlightHoldBand = 0.3;

Agc::Agc()
{
}

/*
 * The tuning data can add highlight protection and longer frames in the dark:
 *
 *   - Agc:
 *       # The brightest highlightQuantile of the pixels should stay at or
 *       # below highlightTarget of the clipping level; to get there the AGC
 *       # does not darken the mean below highlightMinMsv (of 5 bins), and
 *       # below it, it brightens even if the highlights clip.
 *       highlightQuantile: 0.02
 *       highlightTarget: 0.9
 *       highlightMinMsv: 1.5
 *       # In the dark: exposure up to the frame length of the mode, gain up
 *       # to longFrameGain, frames up to maxFrameDuration (us), then gain.
 *       maxFrameDuration: 66667
 *       longFrameGain: 4.0
 */
int Agc::init([[maybe_unused]] IPAContext &context, const ValueNode &tuningData)
{
	highlightQuantile_ = tuningData["highlightQuantile"].get<double>(0.0);
	highlightTarget_ = tuningData["highlightTarget"].get<double>(highlightTarget_);
	highlightMinMsv_ = tuningData["highlightMinMsv"].get<double>(highlightMinMsv_);
	if (highlightQuantile_ < 0.0 || highlightQuantile_ >= 1.0 ||
	    highlightTarget_ <= 0.0) {
		LOG(IPASoftExposure, Error) << "Invalid highlight protection";
		return -EINVAL;
	}

	auto maxFrameDuration = tuningData["maxFrameDuration"].get<double>();
	if (maxFrameDuration)
		maxFrameDuration_ = *maxFrameDuration * 1us;
	longFrameGain_ = tuningData["longFrameGain"].get<double>(longFrameGain_);

	return 0;
}

int Agc::configure(IPAContext &context,
		   [[maybe_unused]] const IPAConfigInfo &configInfo)
{
	const auto &config = context.configuration.agc;

	frameLengthMax_ = 0;
	context.activeState.agc.vblank = config.vblankDefault.value_or(0);
	if (!config.vblankDefault || !maxFrameDuration_)
		return 0;

	const int32_t height = config.frameLengthDefault - *config.vblankDefault;
	const int32_t lines = maxFrameDuration_ / config.lineDuration;
	frameLengthMax_ = std::clamp(lines, config.frameLengthDefault,
				     height + config.vblankMax);

	LOG(IPASoftExposure, Debug)
		<< "Frame length " << config.frameLengthDefault << "-"
		<< frameLengthMax_ << " lines, exposure margin "
		<< config.exposureMargin;

	return 0;
}

void Agc::updateExposure(IPAContext &context, IPAFrameContext &frameContext, double exposureMSV)
{
	const auto &config = context.configuration.agc;
	int32_t &exposure = frameContext.sensor.exposure;
	double &again = frameContext.sensor.gain;

	double error = kExposureOptimal - exposureMSV;

	if (std::abs(error) <= kExposureSatisfactory)
		return;

	/*
	 * Calculate a correction factor from the error and limit it to avoid
	 * oscillations.
	 */
	float step = std::clamp(static_cast<float>(error) * kExpProportionalGain,
				-kExpMaxStep, kExpMaxStep);
	float factor = 1.0f + step;

	auto raiseGain = [&](double gain) {
		double next = gain * factor;
		return next - gain < config.againMinStep ? gain + config.againMinStep : next;
	};
	auto lowerGain = [&](double gain) {
		double next = gain * factor;
		return gain - next < config.againMinStep ? gain - config.againMinStep : next;
	};

	/*
	 * Longer frames raise the exposure limit. Without them the frame
	 * length stays at the mode's one and the exposure limit at its maximum.
	 */
	const bool longFrames = frameLengthMax_ > config.frameLengthDefault;
	const int32_t height = longFrames ? config.frameLengthDefault - *config.vblankDefault : 0;
	int32_t frameLength = longFrames ? height + frameContext.sensor.vblank : 0;
	const int32_t exposureMax = longFrames ? frameLength - config.exposureMargin
					       : config.exposureMax;

	if (factor > 1.0f) {
		/*
		 * Scene too dark: increase exposure first, then gain up to
		 * longFrameGain_, then the frame length, then the gain further.
		 */
		if (exposure < exposureMax) {
			int32_t next = static_cast<int32_t>(exposure * factor);
			exposure = std::min(std::max(next, exposure + 1), exposureMax);
		} else if (longFrames && again < longFrameGain_) {
			again = std::min(raiseGain(again), longFrameGain_);
		} else if (longFrames && frameLength < frameLengthMax_) {
			int32_t next = static_cast<int32_t>(frameLength * factor);
			frameLength = std::min(std::max(next, frameLength + 1), frameLengthMax_);
			exposure = frameLength - config.exposureMargin;
		} else {
			again = raiseGain(again);
		}
	} else {
		/* Scene too bright: the same steps backwards. */
		if (longFrames && again > longFrameGain_) {
			again = std::max(lowerGain(again), longFrameGain_);
		} else if (longFrames && frameLength > config.frameLengthDefault) {
			int32_t next = static_cast<int32_t>(frameLength * factor);
			frameLength = std::max(std::min(next, frameLength - 1),
					       config.frameLengthDefault);
			exposure = std::min(exposure, frameLength - config.exposureMargin);
		} else if (again > config.again10) {
			again = lowerGain(again);
		} else {
			int32_t next = static_cast<int32_t>(exposure * factor);
			exposure = std::min(next, exposure - 1);
		}
	}

	if (longFrames)
		frameContext.sensor.vblank = frameLength - height;
	exposure = std::clamp(exposure, config.exposureMin,
			      longFrames ? frameLength - config.exposureMargin
					 : config.exposureMax);
	again = std::clamp(again, config.againMin, config.againMax);

	context.activeState.agc.exposure = exposure;
	context.activeState.agc.again = again;
	context.activeState.agc.vblank = frameContext.sensor.vblank;
	frameContext.sensor.dgain = 1.0;

	LOG(IPASoftExposure, Debug)
		<< "exposureMSV " << exposureMSV
		<< " error " << error << " factor " << factor
		<< " exp " << exposure << " again " << again
		<< " frame length " << (longFrames ? frameLength : 0);
}

/*
 * Level of the brightest highlightQuantile_ of the pixels relative to the
 * clipping level of the output. The luminance histogram comes from the raw
 * colours, the AWB gains still raise red and blue: for a grey pixel the raw
 * luminance is the output level times 0.299 / gR + 0.587 + 0.114 / gB.
 */
double Agc::highlightLevel(const IPAContext &context, const SwIspStats *stats) const
{
	const auto &histogram = stats->yHistogram;
	const uint64_t total = std::accumulate(histogram.begin(), histogram.end(), uint64_t(0));
	if (!total)
		return 0.0;

	const uint64_t quantile = std::max<uint64_t>(total * highlightQuantile_, 1);
	uint64_t count = 0;
	unsigned int bin = SwIspStats::kYHistogramSize;
	while (bin > 0) {
		count += histogram[--bin];
		if (count >= quantile)
			break;
	}

	const double black = context.activeState.blc.level;
	const double y = (bin + 1) * 256.0 / SwIspStats::kYHistogramSize;
	const auto &gains = context.activeState.awb.automatic.gains;
	const double rawPerOutput = 0.299 / gains.r() + 0.587 + 0.114 / gains.b();

	return (y - black) / (256.0 - black) / rawPerOutput;
}

void Agc::process(IPAContext &context,
		  [[maybe_unused]] const uint32_t frame,
		  IPAFrameContext &frameContext,
		  const SwIspStats *stats,
		  ControlList &metadata)
{
	utils::Duration exposureTime =
		context.configuration.agc.lineDuration * frameContext.sensor.exposure;
	metadata.set(controls::ExposureTime, exposureTime.get<std::micro>());
	metadata.set(controls::AnalogueGain, frameContext.sensor.gain);
	if (frameLengthMax_ > context.configuration.agc.frameLengthDefault) {
		const int32_t height = context.configuration.agc.frameLengthDefault -
				       *context.configuration.agc.vblankDefault;
		utils::Duration frameDuration = context.configuration.agc.lineDuration *
						(height + frameContext.sensor.vblank);
		metadata.set(controls::FrameDuration, frameDuration.get<std::micro>());
	}

	if (!context.activeState.agc.valid) {
		/*
		 * Init active-state from sensor values in case updateExposure()
		 * does not run for the first frame.
		 */
		context.activeState.agc.exposure = frameContext.sensor.exposure;
		context.activeState.agc.again = frameContext.sensor.gain;
		if (context.configuration.agc.vblankDefault)
			context.activeState.agc.vblank = frameContext.sensor.vblank;
		context.activeState.agc.valid = true;
	}

	if (!stats->valid) {
		/*
		 * Use the new exposure and gain values calculated the last time
		 * there were valid stats.
		 */
		frameContext.sensor.exposure = context.activeState.agc.exposure;
		frameContext.sensor.gain = context.activeState.agc.again;
		frameContext.sensor.vblank = context.activeState.agc.vblank;
		frameContext.sensor.dgain = 1.0;
		return;
	}

	/*
	 * Calculate Mean Sample Value (MSV) according to formula from:
	 * https://www.araa.asn.au/acra/acra2007/papers/paper84final.pdf
	 */
	const auto &histogram = stats->yHistogram;
	const unsigned int blackLevelHistIdx =
		context.activeState.blc.level / (256 / SwIspStats::kYHistogramSize);
	const unsigned int histogramSize =
		SwIspStats::kYHistogramSize - blackLevelHistIdx;
	const unsigned int yHistValsPerBin = histogramSize / kExposureBinsCount;
	const unsigned int yHistValsPerBinMod =
		histogramSize / (histogramSize % kExposureBinsCount + 1);
	int exposureBins[kExposureBinsCount] = {};
	unsigned int denom = 0;
	unsigned int num = 0;

	if (yHistValsPerBin == 0) {
		LOG(IPASoftExposure, Debug)
			<< "Not adjusting exposure due to insufficient histogram data";
		return;
	}

	for (unsigned int i = 0; i < histogramSize; i++) {
		unsigned int idx = (i - (i / yHistValsPerBinMod)) / yHistValsPerBin;
		exposureBins[idx] += histogram[blackLevelHistIdx + i];
	}

	for (unsigned int i = 0; i < kExposureBinsCount; i++) {
		LOG(IPASoftExposure, Debug) << i << ": " << exposureBins[i];
		denom += exposureBins[i];
		num += exposureBins[i] * (i + 1);
	}

	float exposureMSV = (denom == 0 ? 0 : static_cast<float>(num) / denom);

	if (highlightQuantile_ > 0.0) {
		const double highlight = highlightLevel(context, stats);
		/*
		 * Darken while the mean is clearly above highlightMinMsv, the
		 * steps getting smaller towards it; just above it hold, so
		 * that darkening and brightening do not alternate.
		 */
		const double room = exposureMSV - highlightMinMsv_ - kHighlightHoldBand;
		if (highlight > highlightTarget_ && room > 0.0) {
			/* Highlights clip: darken, the more the further above. */
			double over = std::clamp((highlight - highlightTarget_) /
							 (1.0 - highlightTarget_),
						 0.0, 1.0);
			exposureMSV = kExposureOptimal + kExposureSatisfactory +
				      (1.0 + 1.5 * over) * std::min(room / 0.5, 1.0);
		} else if (highlight > highlightTarget_ * 0.95 &&
			   exposureMSV >= highlightMinMsv_ &&
			   exposureMSV < kExposureOptimal) {
			/*
			 * Brighter would clip the highlights: hold. Below
			 * highlightMinMsv the mean comes first, a dark scene
			 * with a bright light in it must not stay dark.
			 */
			exposureMSV = kExposureOptimal;
		}

		LOG(IPASoftExposure, Debug)
			<< "highlight level " << highlight << " -> MSV " << exposureMSV;
	}

	updateExposure(context, frameContext, exposureMSV);
}

REGISTER_IPA_ALGORITHM(Agc, "Agc")

} /* namespace ipa::softisp::algorithms */

} /* namespace libcamera */
