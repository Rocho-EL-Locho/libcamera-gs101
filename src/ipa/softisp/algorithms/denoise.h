/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Noise reduction on the raw Bayer data
 */

#pragma once

#include <vector>

#include "algorithm.h"

namespace libcamera {

namespace ipa::softisp::algorithms {

class Denoise : public Algorithm
{
public:
	Denoise() = default;
	~Denoise() = default;

	int init(IPAContext &context, const ValueNode &tuningData) override;
	void prepare(IPAContext &context,
		     const uint32_t frame,
		     IPAFrameContext &frameContext,
		     DebayerParams *params) override;

private:
	static int parseTable(const ValueNode &tuningData, std::vector<double> &gains,
			      std::vector<double> &values);
	static double interpolate(const std::vector<double> &gains,
				  const std::vector<double> &values, double gain);

	/* sigma^2 = shot * gain * v + read * gain^2 + floor */
	double shot_;
	double read_;
	double floor_;

	std::vector<double> gains_;
	std::vector<double> strengths_;
	double rbFactor_;

	std::vector<double> chromaGains_;
	std::vector<double> chromaStrengths_;
	double chromaGuide_;
	double chromaRange_;

	std::vector<double> temporalGains_;
	std::vector<double> temporalCurrent_;
	double temporalScale_;
	double motionLow_;
	double motionHigh_;

	std::vector<double> sharpenGains_;
	std::vector<double> sharpenAmounts_;
	std::vector<double> sharpenCorings_;
	double sharpenHalo_;

	std::vector<double> demosaicGains_;
	std::vector<double> demosaicHpfs_;
};

} /* namespace ipa::softisp::algorithms */

} /* namespace libcamera */
