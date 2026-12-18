/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Tone curve and colour lookup table
 */

#pragma once

#include <array>
#include <stdint.h>

#include "libcamera/internal/software_isp/debayer_params.h"

#include "algorithm.h"

namespace libcamera {

namespace ipa::softisp::algorithms {

class Look : public Algorithm
{
public:
	Look() = default;
	~Look() = default;

	int init(IPAContext &context, const ValueNode &tuningData) override;
	int configure(IPAContext &context, const IPAConfigInfo &configInfo) override;
	void prepare(IPAContext &context,
		     const uint32_t frame,
		     IPAFrameContext &frameContext,
		     DebayerParams *params) override;

private:
	int parseToneCurve(const ValueNode &tuningData);
	int parseClut(const ValueNode &tuningData);

	bool hasToneCurve_ = false;
	std::array<float, DebayerParams::kToneCurveSize> toneCurve_;

	bool hasClut_ = false;
	float clutLsb_ = 0.0f;
	std::array<int8_t, DebayerParams::kClutSize * DebayerParams::kClutSize *
				   DebayerParams::kClutSize * 2>
		clutDelta_;

	double gainFadeStart_;
	double gainFadeEnd_;

	bool update_ = true;
	uint32_t sequence_ = 0;
};

} /* namespace ipa::softisp::algorithms */

} /* namespace libcamera */
