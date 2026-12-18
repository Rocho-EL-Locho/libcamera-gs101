/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2024, Red Hat Inc.
 *
 * Exposure and gain
 */

#pragma once

#include "algorithm.h"

namespace libcamera {

namespace ipa::softisp::algorithms {

class Agc : public Algorithm
{
public:
	Agc();
	~Agc() = default;

	int init(IPAContext &context, const ValueNode &tuningData) override;
	int configure(IPAContext &context, const IPAConfigInfo &configInfo) override;
	void process(IPAContext &context, const uint32_t frame,
		     IPAFrameContext &frameContext,
		     const SwIspStats *stats,
		     ControlList &metadata) override;

private:
	void updateExposure(IPAContext &context, IPAFrameContext &frameContext, double exposureMSV);
	double highlightLevel(const IPAContext &context, const SwIspStats *stats) const;

	/* Highlight protection, off with a quantile of 0 */
	double highlightQuantile_ = 0.0;
	double highlightTarget_ = 0.9;
	double highlightMinMsv_ = 1.5;

	/* Longer frames in the dark, beyond the frame length of the mode */
	utils::Duration maxFrameDuration_;
	double longFrameGain_ = 4.0;
	int32_t frameLengthMax_ = 0;
};

} /* namespace ipa::softisp::algorithms */

} /* namespace libcamera */
