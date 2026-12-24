/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Flash control (Pixel 6 port, local)
 */

#pragma once

#include <vector>

#include <libcamera/base/utils.h>

#include "algorithm.h"
#include "flash_meter.h"

namespace libcamera {

namespace ipa::softisp::algorithms {

class Flash : public Algorithm
{
public:
	Flash() = default;
	~Flash() = default;

	int init(IPAContext &context, const ValueNode &tuningData) override;
	int configure(IPAContext &context, const IPAConfigInfo &configInfo) override;
	void queueRequest(IPAContext &context, const uint32_t frame,
			  IPAFrameContext &frameContext,
			  const ControlList &controls) override;
	void process(IPAContext &context, const uint32_t frame,
		     IPAFrameContext &frameContext, const SwIspStats *stats,
		     ControlList &metadata) override;

private:
	enum class Phase {
		Idle,
		Ambient,	/* measure without the LED */
		Settle,		/* pre-flash on, wait for frames lit by it */
		Converge,	/* wait for exposure and white balance */
		Focus,		/* wait for the autofocus, then converge again */
	};

	static void led(IPAContext &context, int32_t mode, int32_t current);
	std::vector<double> levels(const IPAContext &context, const SwIspStats *stats) const;
	void split(IPAContext &context, double tet) const;
	void enter(Phase phase);
	void converge();
	void finish(IPAContext &context, const IPAFrameContext &frameContext,
		    const std::vector<double> &level, double tet);

	/* Tuning */
	FlashMeter::Tuning meterTuning_;
	int32_t preCurrent_;
	int32_t mainCurrent_;
	int32_t torchCurrent_;
	unsigned int settleFrames_;
	utils::Duration timeout_;
	utils::Duration focusTimeout_;
	double tolerance_;

	/* State */
	Phase phase_ = Phase::Idle;
	FlashMeter meter_;
	unsigned int frames_ = 0;
	utils::time_point start_;
	unsigned int stable_ = 0;
	bool focused_ = false;
	double lastTet_ = 0.0;
	double lastGains_[2] = {};
	int32_t mode_ = 0;
};

} /* namespace ipa::softisp::algorithms */

} /* namespace libcamera */
