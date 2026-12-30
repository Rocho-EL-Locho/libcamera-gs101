/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Contrast autofocus for the simple IPA (Pixel 6 port, local)
 */

#pragma once

#include <utility>
#include <vector>

#include "algorithm.h"
#include "gaf_pd.h"
#include "metering_region.h"
#include "pdaf_client.h"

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
	void prepare(IPAContext &context, const uint32_t frame,
		     IPAFrameContext &frameContext, DebayerParams *params) override;
	void process(IPAContext &context, const uint32_t frame,
		     IPAFrameContext &frameContext, const SwIspStats *stats,
		     ControlList &metadata) override;

private:
	enum class PdState {
		Unknown,	/* no usable estimate, or not sure yet */
		Focused,
		Defocused,
	};

	enum class Phase {
		Idle,		/* manual mode or nothing to do */
		Coarse,		/* hill climbing with the coarse steps */
		Fine,		/* small steps around the coarse peak */
		Focused,	/* watch the scene, search again when it changes */
		Changed,	/* scene changed, wait until it is stable again */
		Pd,		/* phase detection: measure, jump, measure again */
	};

	struct Sample {
		int position;	/* logical lens position */
		double fv;
	};

	static double measure(const SwIspStats *stats, double *luma);
	void setRegion(IPAContext &context);
	void watch();
	int coarseStep(int position) const;
	void startSearch(IPAContext &context);
	void startFine(IPAContext &context);
	void endSearch(IPAContext &context, int position, int32_t state, bool contrast = false);
	void startCoarse(IPAContext &context);
	void startFineAt(IPAContext &context, int centre, int span, int step, int over);
	double logicalExact(double dac) const;
	int logical(double dac) const;
	GafPd::Input gafInput(const PdafClient::Estimate &e,
			      const IPAFrameContext &frameContext) const;
	PdState pdMonitor(IPAContext &context, uint32_t frame,
			  const IPAFrameContext &frameContext);
	void searchGaf(IPAContext &context, const PdafClient::Estimate &e,
		       const IPAFrameContext &frameContext);
	PdafClient::Estimate pdEstimate(IPAContext &context, uint32_t frame,
					const IPAFrameContext &frameContext);
	static double frameDuration(const IPAContext &context,
				    const IPAFrameContext &frameContext);
	static double statsInterval(const IPAContext &context,
				    const IPAFrameContext &frameContext);
	void moveTo(IPAContext &context, int position);
	int32_t dac(int position) const;
	float dioptres(int position) const;
	static int peak(const std::vector<Sample> &samples);

	/*
	 * Tuning. Logical lens positions (gAF actuator tuning): 0..range_,
	 * calibrated macro and infinity at macroLogical_ and infinityLogical_.
	 */
	int32_t infinityDac_ = 0;
	int32_t macroDac_ = 4095;
	int range_ = 324;
	int macroLogical_ = 14;
	int infinityLogical_ = 296;
	int hyperfocalLogical_ = 291;		/* fail position */
	float macroDistance_ = 0.105f;		/* metres at macroLogical_ */
	int searchMin_ = 30;
	int searchMax_ = 310;
	int start_ = 200;
	int centre_ = 215;
	std::vector<std::pair<int, int>> coarseZones_;	/* from position, step */
	double riseRatio_ = 1.005;
	double fallRatio_ = 0.995;
	double stop2_ = 0.90;			/* two points below this of the peak */
	double stop3_ = 0.85;			/* three points below this */
	double flatRatio_ = 1.18;		/* max/min below this: no peak */
	int fineStep_ = 4;
	int fineOver_ = 3;
	double fineDrop_ = 0.04;
	double sceneChange_ = 0.20;		/* relative FV change ... */
	unsigned int sceneFrames_ = 5;		/* ... over this many statistics */
	double stableChange_ = 0.15;		/* stable again below this ... */
	unsigned int stableFrames_ = 4;		/* ... over this many statistics */
	double gainRatio_ = 1.12;		/* restart the search when the gain ... */
	double exposureRatio_ = 1.2;		/* ... or the exposure changes more */
	unsigned int fineSamples_ = 2;		/* statistics per fine position */

	/* Phase detection (PdafClient), thresholds in actuator DAC steps */
	PdafClient pdaf_;
	GafPd gaf_;			/* replaces the thresholds below */
	double pdInFocus_ = 80.0;		/* fine search from here */
	double pdRefocus_ = 200.0;		/* search again when focused */
	unsigned int pdMaxJumps_ = 3;
	double pdSkipFine_ = 0.95;		/* confidence to end without fine search */
	unsigned int pdSkipTiles_ = 8;
	unsigned int pdMisses_ = 0;		/* statistics without a PD estimate */
	unsigned int pdJumps_ = 0;
	unsigned int pdOff_ = 0;		/* focused: estimates beyond pdRefocus_ */
	unsigned int pdHits_ = 0;		/* scene changed: estimates in focus */
	double pdLastDefocus_ = 0.0;		/* before the last jump ... */
	double pdLastJump_ = 0.0;		/* ... and its size, DAC steps */
	unsigned int settle_ = 0;		/* statistics to skip at the start */
	unsigned int pdWait_ = 0;		/* statistics to skip after a jump */
	unsigned int startFrames_ = 3;
	double lumaChange_ = 0.3;

	/* Where to measure, by the application */
	MeteringRegion region_;
	SwIspStats::AfWindow window_;

	/* State */
	bool enabled_ = false;
	int32_t mode_;
	int32_t state_;
	Phase phase_ = Phase::Idle;
	std::vector<Sample> samples_;
	int position_ = 0;
	int direction_ = 1;
	bool reversed_ = false;		/* direction decided against */
	bool turned_ = false;		/* turned at the first end */
	int origin_ = 0;
	int fineEnd_ = 0;
	int fineStepNow_ = 4;
	double fvMin_ = 0.0;
	double fvMax_ = 0.0;
	double focusedFv_ = 0.0;
	double focusedLuma_ = 0.0;
	unsigned int changed_ = 0;
	unsigned int stable_ = 0;
	double prevFv_ = 0.0;
	double prevLuma_ = 0.0;
	double fineSum_ = 0.0;
	unsigned int fineCount_ = 0;
	bool aeRef_ = false;
	double aeGain_ = 0.0;
	double aeExposure_ = 0.0;
};

} /* namespace ipa::softisp::algorithms */

} /* namespace libcamera */
