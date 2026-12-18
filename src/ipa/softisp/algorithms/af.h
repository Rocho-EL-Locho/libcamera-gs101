/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Contrast autofocus for the simple IPA (Pixel 6 port, local)
 */

#pragma once

#include <vector>

#include "algorithm.h"

namespace libcamera {

namespace ipa::softisp::algorithms {

class Af : public Algorithm
{
public:
	Af() = default;
	~Af() = default;

	int init(IPAContext &context, const ValueNode &tuningData) override;
	int configure(IPAContext &context, const IPAConfigInfo &configInfo) override;
	void queueRequest(typename Module::Context &context, const uint32_t frame,
			  typename Module::FrameContext &frameContext,
			  const ControlList &controls) override;
	void process(IPAContext &context, const uint32_t frame,
		     IPAFrameContext &frameContext, const SwIspStats *stats,
		     ControlList &metadata) override;

private:
	enum class Phase {
		Idle,		/* manual mode or nothing to do */
		Coarse,		/* sweep from infinity towards macro */
		Fine,		/* small steps around the coarse peak */
		Focused,	/* watch the scene, rescan when it changes */
	};

	struct Sample {
		int32_t position;
		double contrast;
	};

	double measure(const SwIspStats *stats, double *luma) const;
	void startScan(IPAContext &context);
	void moveTo(IPAContext &context, int32_t position);
	int32_t peak(const std::vector<Sample> &samples) const;
	float dioptres(int32_t position) const;

	/* Tuning */
	int32_t infinity_ = 0;		/* lens code at infinity focus */
	int32_t macro_ = 1023;		/* lens code at the closest focus */
	float macroDioptres_ = 10.0f;	/* closest focus distance in dioptres */
	unsigned int coarseSteps_ = 12;
	unsigned int fineSteps_ = 6;
	double rescanContrast_ = 0.7;	/* fraction of the focused contrast */
	double rescanLuma_ = 0.3;	/* relative luminance change */
	unsigned int rescanFrames_ = 3;	/* statistics periods in a row */

	/* State */
	bool enabled_ = false;
	int32_t mode_;
	int32_t state_;
	Phase phase_ = Phase::Idle;
	std::vector<Sample> samples_;
	int32_t position_ = 0;
	int32_t step_ = 0;
	double focusedContrast_ = 0.0;
	double focusedLuma_ = 0.0;
	unsigned int changed_ = 0;
	bool settle_ = false;
};

} /* namespace ipa::softisp::algorithms */

} /* namespace libcamera */
