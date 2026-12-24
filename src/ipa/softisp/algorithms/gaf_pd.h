/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Decisions of Google's gAF on phase detection estimates (Pixel 6 port, local)
 */

#pragma once

#include <array>
#include <vector>

namespace libcamera {

class ValueNode;

namespace ipa::softisp::algorithms {

/*
 * All positions and steps are logical lens positions, the confidence goes from
 * 0 to 1000. No dependency on the IPA context, so that it can be tested.
 */
class GafPd
{
public:
	enum class Action {
		Hold,		/* not confident yet, keep the lens */
		Move,		/* move to target and measure again */
		Focused,	/* done at target */
		FineScan,	/* contrast scan around target with step */
		GiveUp,		/* leave the search to the contrast */
	};

	struct Result {
		Action action;
		int target;
		int step;
	};

	struct Input {
		double steps;		/* from position to the PD target */
		double confidence;
		int position;
		double gain;
	};

	int init(const ValueNode &tuningData);
	bool enabled() const { return enabled_; }

	void reset(bool contrast = false);
	Result search(const Input &in);
	bool defocused(const Input &in, double frameMs);
	/* After defocused(): sure that the lens is where it should be */
	bool focused() const;

	/* State of the last call, for the log */
	double steps() const { return steps_; }
	double factor() const { return factor_; }

private:
	struct Table {
		std::vector<double> x;
		std::vector<double> y;

		int init(const ValueNode &data, const char *xName, const char *yName);
		double at(double v, double empty) const;
	};

	void update(const Input &in);
	int fineStep(double confidence) const;

	/* Tuning */
	bool enabled_ = false;
	double confidenceMin_;
	double confidenceMax_;
	double skipFineConfidence_;
	double weight_;
	double inFocus_;
	double trigger_;
	unsigned int triggerCount_;
	double stableRange_;
	double stableMs_;
	unsigned int maxNoMove_;
	unsigned int maxMoves_;
	double maxReference_;
	double fineStepFactor_;
	Table noise_;		/* by gain */
	Table dof_;		/* by lens position */
	Table rate_;		/* by steps to target */
	Table fineConfidence_;	/* by confidence */

	/* State */
	unsigned int confident_ = 0;
	bool filterValid_ = false;
	int filter_ = 0;		/* filtered target position */
	double steps_ = 0.0;
	double factor_ = 1.0;
	unsigned int noMove_ = 0;
	unsigned int moves_ = 0;
	unsigned int defocused_ = 0;
	double stable_ = 0.0;
	std::array<int, 3> targets_ = {};
	unsigned int targetCount_ = 0;
	unsigned int learn_ = 0;	/* estimates left for the reference */
	double reference_ = 0.0;
};

} /* namespace ipa::softisp::algorithms */

} /* namespace libcamera */
