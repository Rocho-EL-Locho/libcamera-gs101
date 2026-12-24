/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Decisions of Google's gAF on phase detection estimates (Pixel 6 port, local)
 *
 * From libg3a of the camera HAL (gaf_metric_algos_pd_legacy.cc,
 * gaf_searchlet_pd.cc):
 *
 *  - An estimate counts as confident at once above confidenceMax, after three
 *    in a row above confidenceMin, and not at all below that.
 *  - The target position is low-pass filtered (weight), starting from the
 *    current position.
 *  - All thresholds that depend on the sharpness of the measurement scale with
 *    the larger of a noise factor (by gain) and a depth of field factor (by
 *    lens position).
 *  - Search: while not confident the lens waits, after maxNoMove estimates the
 *    search is given up. Otherwise the lens moves by a part (rate) of the way,
 *    until it is within inFocus of the target. A contrast scan follows only if
 *    the confidence is not above skipFineConfidence.
 *  - Focused: a new search starts when the lens is more than trigger x factor
 *    away in more than triggerCount estimates, and the last three targets have
 *    stayed within stableRange x factor for more than stableTime.
 *
 * Not from Android: maxMoves, a limit in case the defocus does not follow the
 * lens. And the reference: at the contrast peak the phase detection can still
 * see a constant defocus (about 13 steps with the GN1 in its 2x2 mode), which is
 * more than the trigger, so that every contrast scan would start the next search.
 * The first estimates after such a scan are taken as zero, up to maxReference.
 * Left out: the gyro condition, the extra waiting time in dark scenes and
 * the tables for tripod, touch and faces.
 *
 *   gaf:
 *     confidenceMin: ...
 *     confidenceMax: ...
 *     skipFineConfidence: ...
 *     weight: ...
 *     inFocus: ...
 *     trigger: ...
 *     triggerCount: ...
 *     stableRange: ...
 *     stableTime: ...           # ms
 *     maxNoMove: ...
 *     maxReference: ...         # default 2 x inFocus
 *     fineStep: ...
 *     noiseGain: [ ... ]        # and noiseFactor
 *     dofPosition: [ ... ]      # and dofFactor
 *     rateSteps: [ ... ]        # and rate
 *     fineConfidence: [ ... ]   # and fineFactor
 *
 * The estimates come with every second frame here, with every frame in Android:
 * the tuning has to use a larger weight and half of maxNoMove for the same
 * speed.
 */

#include "gaf_pd.h"

#include <algorithm>
#include <cmath>
#include <errno.h>

#include <libcamera/base/log.h>

#include "libcamera/internal/value_node.h"

namespace libcamera {

LOG_DEFINE_CATEGORY(IPASoftGafPd)

namespace ipa::softisp::algorithms {

/* Estimates that make up the reference after a contrast scan */
static constexpr unsigned int kReferenceCount = 3;

int GafPd::Table::init(const ValueNode &data, const char *xName, const char *yName)
{
	x = data[xName].get<std::vector<double>>().value_or(std::vector<double>{});
	y = data[yName].get<std::vector<double>>().value_or(std::vector<double>{});

	if (x.size() == y.size() &&
	    std::adjacent_find(x.begin(), x.end(), std::greater_equal<>()) == x.end())
		return 0;

	LOG(IPASoftGafPd, Error) << "Invalid table " << xName << "/" << yName;
	return -EINVAL;
}

/* Linear between the entries, constant outside */
double GafPd::Table::at(double v, double empty) const
{
	if (x.empty())
		return empty;
	if (v <= x.front())
		return y.front();
	if (v >= x.back())
		return y.back();

	const size_t i = std::upper_bound(x.begin(), x.end(), v) - x.begin();
	return y[i - 1] + (y[i] - y[i - 1]) * (v - x[i - 1]) / (x[i] - x[i - 1]);
}

int GafPd::init(const ValueNode &tuningData)
{
	/* No defaults for what comes from the tuning of the camera */
	auto required = [&](const char *name, double *value) {
		auto v = tuningData[name].get<double>();
		if (!v || *v <= 0.0) {
			LOG(IPASoftGafPd, Error) << "Missing or invalid " << name;
			return false;
		}
		*value = *v;
		return true;
	};

	if (!required("confidenceMin", &confidenceMin_) ||
	    !required("confidenceMax", &confidenceMax_) ||
	    !required("skipFineConfidence", &skipFineConfidence_) ||
	    !required("weight", &weight_) ||
	    !required("inFocus", &inFocus_) ||
	    !required("trigger", &trigger_) ||
	    !required("stableRange", &stableRange_) ||
	    !required("stableTime", &stableMs_) ||
	    !required("fineStep", &fineStepFactor_))
		return -EINVAL;
	if (weight_ > 1.0 || confidenceMax_ < confidenceMin_) {
		LOG(IPASoftGafPd, Error) << "Invalid weight or confidence range";
		return -EINVAL;
	}

	triggerCount_ = tuningData["triggerCount"].get<unsigned int>(1);
	maxNoMove_ = tuningData["maxNoMove"].get<unsigned int>(5);
	maxMoves_ = tuningData["maxMoves"].get<unsigned int>(12);
	maxReference_ = tuningData["maxReference"].get<double>(2.0 * inFocus_);

	if (noise_.init(tuningData, "noiseGain", "noiseFactor") ||
	    dof_.init(tuningData, "dofPosition", "dofFactor") ||
	    rate_.init(tuningData, "rateSteps", "rate") ||
	    fineConfidence_.init(tuningData, "fineConfidence", "fineFactor"))
		return -EINVAL;

	enabled_ = true;
	reset();
	return 0;
}

/* New search, or end of one at the peak of the contrast or the PD target */
void GafPd::reset(bool contrast)
{
	learn_ = contrast ? kReferenceCount : 0;
	reference_ = 0.0;
	confident_ = 0;
	filterValid_ = false;
	steps_ = 0.0;
	noMove_ = 0;
	moves_ = 0;
	defocused_ = 0;
	stable_ = 0.0;
	targetCount_ = 0;
}

void GafPd::update(const Input &in)
{
	factor_ = std::max(noise_.at(in.gain, 1.0), dof_.at(in.position, 1.0));

	if (in.confidence < confidenceMin_)
		confident_ = 0;
	else if (in.confidence > confidenceMax_)
		confident_ = 3;
	else
		confident_ = std::min(confident_ + 1, 3U);

	if (!filterValid_) {
		filter_ = in.position;
		filterValid_ = true;
	}
	if (in.confidence > confidenceMin_)
		filter_ += std::lround(weight_ * (in.position + in.steps - filter_));

	steps_ = filter_ - in.position;
}

int GafPd::fineStep(double confidence) const
{
	const double factor = std::max(factor_, fineConfidence_.at(confidence, 1.0));

	return std::max(static_cast<int>(fineStepFactor_ * factor), 1);
}

GafPd::Result GafPd::search(const Input &in)
{
	update(in);

	if (confident_ < 3) {
		if (++noMove_ >= maxNoMove_)
			return { Action::GiveUp, in.position, 0 };
		return { Action::Hold, in.position, 0 };
	}
	noMove_ = 0;

	const double distance = std::abs(steps_);
	if (distance <= inFocus_)
		return { in.confidence > skipFineConfidence_ ? Action::Focused : Action::FineScan,
			 filter_, fineStep(in.confidence) };

	if (++moves_ > maxMoves_)
		return { Action::GiveUp, in.position, 0 };

	const int move = std::lround(steps_ * rate_.at(distance, 0.5));
	return { Action::Move, in.position + move, 0 };
}

bool GafPd::defocused(const Input &estimate, double frameMs)
{
	if (learn_) {
		if (estimate.confidence > confidenceMin_) {
			reference_ += estimate.steps / kReferenceCount;
			learn_--;
		}
		/* That much is no error of the measurement */
		if (!learn_ && std::abs(reference_) > maxReference_)
			reference_ = 0.0;
		return false;
	}

	Input in = estimate;
	in.steps -= reference_;
	update(in);

	const bool confident = confident_ == 3;
	if (confident)
		targets_[targetCount_++ % targets_.size()] = filter_;

	const unsigned int n = std::min<unsigned int>(targetCount_, targets_.size());
	int range = 0;
	if (n) {
		const auto [lo, hi] = std::minmax_element(targets_.begin(), targets_.begin() + n);
		range = *hi - *lo;
	}
	stable_ = range <= static_cast<int>(factor_ * stableRange_) ? stable_ + frameMs : 0.0;

	if (confident && std::abs(steps_) > trigger_ * factor_)
		defocused_++;
	else
		defocused_ = 0;

	return confident && stable_ > stableMs_ && defocused_ > triggerCount_;
}

bool GafPd::focused() const
{
	return !learn_ && confident_ == 3 && std::abs(steps_) <= trigger_ * factor_;
}

} /* namespace ipa::softisp::algorithms */

} /* namespace libcamera */
