/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2024-2026 Red Hat Inc.
 *
 * Auto white balance
 */

#include "awb.h"

#include <numeric>
#include <stdint.h>

#include <libcamera/base/log.h>

#include <libcamera/control_ids.h>

#include "libipa/awb_bayes.h"
#include "libipa/colours.h"
#include "simple/ipa_context.h"

namespace libcamera {

LOG_DEFINE_CATEGORY(IPASoftAwb)

namespace ipa::soft::algorithms {

namespace {

/*
 * The software ISP statistics have no zones, the AWB sees the mean colour of
 * the whole frame, like the rkisp1 AWB.
 */
class SoftAwbStats final : public AwbStats
{
public:
	SoftAwbStats(const RGB<double> &rgbMeans)
		: rgbMeans_(rgbMeans)
	{
		rg_ = rgbMeans_.r() / rgbMeans_.g();
		bg_ = rgbMeans_.b() / rgbMeans_.g();
	}

	double computeColourError(const RGB<double> &gains) const override
	{
		double deltaR = gains.r() * rg_ - 1.0;
		double deltaB = gains.b() * bg_ - 1.0;

		return deltaR * deltaR + deltaB * deltaB;
	}

	RGB<double> rgbMeans() const override
	{
		return rgbMeans_;
	}

private:
	RGB<double> rgbMeans_;
	double rg_;
	double bg_;
};

} /* namespace */

int Awb::init([[maybe_unused]] IPAContext &context, const ValueNode &tuningData)
{
	/*
	 * Without an algorithm in the tuning file the plain grey world below
	 * is used. With "bayes" the gains are searched along the grey curve
	 * of the sensor (colourGains), which also gives the colour temperature
	 * for the CCM.
	 */
	std::string algo = tuningData["algorithm"].get<std::string>("grey");
	if (algo == "grey")
		return 0;

	if (algo != "bayes") {
		LOG(IPASoftAwb, Error) << "Unknown AWB algorithm: " << algo;
		return -EINVAL;
	}

	awbAlgo_ = std::make_unique<AwbBayes>();
	int ret = awbAlgo_->init(tuningData);
	if (ret)
		return ret;

	initialCt_ = tuningData["initialColourTemperature"].get<unsigned int>(initialCt_);

	return 0;
}

int Awb::configure(IPAContext &context,
		   [[maybe_unused]] const IPAConfigInfo &configInfo)
{
	auto &gains = context.activeState.awb.gains;
	gains = { { 1.0, 1.0, 1.0 } };

	/* Start on the grey curve, the first frames are not green then. */
	if (awbAlgo_) {
		auto initial = awbAlgo_->gainsFromColourTemperature(initialCt_);
		if (initial)
			gains = { { static_cast<float>(initial->r()), 1.0,
				    static_cast<float>(initial->b()) } };
		context.activeState.awb.temperatureK = initialCt_;
	}

	return 0;
}

void Awb::prepare(IPAContext &context,
		  [[maybe_unused]] const uint32_t frame,
		  IPAFrameContext &frameContext,
		  DebayerParams *params)
{
	auto &gains = context.activeState.awb.gains;

	frameContext.gains = gains;
	params->gains = gains;
}

void Awb::process(IPAContext &context,
		  [[maybe_unused]] const uint32_t frame,
		  IPAFrameContext &frameContext,
		  const SwIspStats *stats,
		  ControlList &metadata)
{
	const SwIspStats::Histogram &histogram = stats->yHistogram;
	const uint8_t blackLevel = context.activeState.blc.level;

	metadata.set(controls::ColourGains, { frameContext.gains.r(),
					      frameContext.gains.b() });

	if (!stats->valid)
		return;

	/*
	 * The colour sums leave out (nearly) saturated blocks. If hardly any
	 * block is left, the scene is mostly clipped: keep the previous gains
	 * instead of balancing on a few pixels.
	 */
	const uint64_t nSampled = std::accumulate(
		histogram.begin(), histogram.end(), uint64_t(0));
	const uint64_t nPixels = stats->sumCount_;
	if (nPixels < nSampled / 16)
		return;

	/*
	 * Black level must be subtracted to get the correct AWB ratios, they
	 * would be off if they were computed from the whole brightness range
	 * rather than from the sensor range.
	 */
	const uint64_t offset = blackLevel * nPixels;
	const uint64_t minValid = 1;
	/*
	 * Make sure the sums are at least minValid, while preventing unsigned
	 * integer underflow.
	 */
	const RGB<uint64_t> sum = stats->sum_.max(offset + minValid) - offset;

	if (awbAlgo_) {
		const RGB<double> means{ { static_cast<double>(sum.r()),
					   static_cast<double>(sum.g()),
					   static_cast<double>(sum.b()) } };
		AwbResult result = awbAlgo_->calculateAwb(SoftAwbStats{ means }, 0);

		auto &gains = context.activeState.awb.gains;
		gains = { { static_cast<float>(result.gains.r()), 1.0,
			    static_cast<float>(result.gains.b()) } };
		context.activeState.awb.temperatureK = result.colourTemperature;
		metadata.set(controls::ColourTemperature,
			     context.activeState.awb.temperatureK);

		LOG(IPASoftAwb, Debug)
			<< "R/G " << sum.r() / static_cast<double>(sum.g())
			<< " B/G " << sum.b() / static_cast<double>(sum.g())
			<< " -> gain R/B: " << gains
			<< "; temperature: " << result.colourTemperature;
		return;
	}

	/*
	 * Calculate red and blue gains for AWB.
	 * Clamp max gain at 4.0, this also avoids 0 division.
	 */
	auto &gains = context.activeState.awb.gains;
	gains = { {
		sum.r() <= sum.g() / 4 ? 4.0f : static_cast<float>(sum.g()) / sum.r(),
		1.0,
		sum.b() <= sum.g() / 4 ? 4.0f : static_cast<float>(sum.g()) / sum.b(),
	} };

	RGB<double> rgbGains{ { 1 / gains.r(), 1 / gains.g(), 1 / gains.b() } };
	context.activeState.awb.temperatureK = estimateCCT(rgbGains);
	metadata.set(controls::ColourTemperature, context.activeState.awb.temperatureK);

	LOG(IPASoftAwb, Debug)
		<< "gain R/B: " << gains << "; temperature: "
		<< context.activeState.awb.temperatureK;
}

REGISTER_IPA_ALGORITHM(Awb, "Awb")

} /* namespace ipa::soft::algorithms */

} /* namespace libcamera */
