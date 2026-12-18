/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Contrast autofocus for the simple IPA (Pixel 6 port, local)
 *
 * Continuous and triggered contrast AF on the focus statistics of the
 * software ISP (SwIspStats::afSharp): a coarse sweep from infinity towards
 * macro, a fine search around the peak with a parabolic fit, then watching
 * the scene and scanning again when the contrast or the brightness changes.
 * The lens codes of infinity and macro come from the tuning file.
 *
 * The statistics come every fourth frame. The lens moves right after a
 * statistics frame and has three frames (about 200 ms) to settle before the
 * next one (AK7377 settles in a few ms), so every statistics frame counts.
 */

#include "af.h"

#include <algorithm>
#include <cmath>

#include <libcamera/base/log.h>

#include <libcamera/control_ids.h>

namespace libcamera {

namespace ipa::softisp::algorithms {

LOG_DEFINE_CATEGORY(IPASoftAf)

/* Centre window of the 16x12 contrast grid: the middle third of the image */
static constexpr unsigned int kWinX0 = 5, kWinX1 = 11;
static constexpr unsigned int kWinY0 = 4, kWinY1 = 8;

int Af::init(IPAContext &context, const ValueNode &tuningData)
{
	infinity_ = tuningData["infinity"].get<int32_t>(infinity_);
	macro_ = tuningData["macro"].get<int32_t>(macro_);
	macroDioptres_ = tuningData["macroDioptres"].get<float>(macroDioptres_);
	coarseSteps_ = tuningData["coarseSteps"].get<unsigned int>(coarseSteps_);
	fineSteps_ = tuningData["fineSteps"].get<unsigned int>(fineSteps_);
	rescanContrast_ = tuningData["rescanContrast"].get<double>(rescanContrast_);
	rescanLuma_ = tuningData["rescanLuma"].get<double>(rescanLuma_);
	rescanFrames_ = tuningData["rescanFrames"].get<unsigned int>(rescanFrames_);

	context.ctrlMap[&controls::AfMode] =
		ControlInfo(controls::AfModeValues, controls::AfModeContinuous);
	context.ctrlMap[&controls::AfTrigger] = ControlInfo(controls::AfTriggerValues);
	context.ctrlMap[&controls::LensPosition] =
		ControlInfo(0.0f, macroDioptres_, 0.0f);

	return 0;
}

int Af::configure(IPAContext &context, [[maybe_unused]] const IPAConfigInfo &configInfo)
{
	enabled_ = context.configuration.lens.present;
	if (!enabled_)
		return 0;

	const auto &lens = context.configuration.lens;
	infinity_ = std::clamp(infinity_, lens.min, lens.max);
	macro_ = std::clamp(macro_, lens.min, lens.max);

	mode_ = controls::AfModeContinuous;
	state_ = controls::AfStateIdle;
	phase_ = Phase::Idle;
	startScan(context);

	return 0;
}

void Af::queueRequest(typename Module::Context &context,
		      [[maybe_unused]] const uint32_t frame,
		      [[maybe_unused]] typename Module::FrameContext &frameContext,
		      const ControlList &controls)
{
	if (!enabled_)
		return;

	const auto &mode = controls.get(controls::AfMode);
	if (mode && *mode != mode_) {
		mode_ = *mode;
		phase_ = Phase::Idle;
		state_ = controls::AfStateIdle;
		if (mode_ == controls::AfModeContinuous)
			startScan(context);
	}

	const auto &lensPos = controls.get(controls::LensPosition);
	if (mode_ == controls::AfModeManual && lensPos) {
		const float f = std::clamp(*lensPos / macroDioptres_, 0.0f, 1.0f);
		moveTo(context, infinity_ + std::lround(f * (macro_ - infinity_)));
	}

	const auto &trigger = controls.get(controls::AfTrigger);
	if (mode_ == controls::AfModeAuto && trigger) {
		if (*trigger == controls::AfTriggerStart)
			startScan(context);
		else if (*trigger == controls::AfTriggerCancel) {
			phase_ = Phase::Idle;
			state_ = controls::AfStateIdle;
		}
	}
}

/* Normalised contrast of the centre window and its mean level (8 bit) */
double Af::measure(const SwIspStats *stats, double *luma) const
{
	uint64_t sharp = 0, count = 0;

	for (unsigned int y = kWinY0; y < kWinY1; y++) {
		for (unsigned int x = kWinX0; x < kWinX1; x++) {
			const unsigned int z = y * SwIspStats::kAfGridWidth + x;
			sharp += stats->afSharp[z];
			count += stats->afCount[z];
		}
	}

	/* Mean green level (8 bit) of the same window in the downscaled image */
	uint64_t gSum = 0, gCount = 0;
	for (unsigned int y = kWinY0 * SwIspStats::kThumbHeight / SwIspStats::kAfGridHeight;
	     y < kWinY1 * SwIspStats::kThumbHeight / SwIspStats::kAfGridHeight; y++) {
		for (unsigned int x = kWinX0 * SwIspStats::kThumbWidth / SwIspStats::kAfGridWidth;
		     x < kWinX1 * SwIspStats::kThumbWidth / SwIspStats::kAfGridWidth; x++) {
			const unsigned int t = y * SwIspStats::kThumbWidth + x;
			gSum += stats->thumbSum[1][t];
			gCount += stats->thumbCount[t];
		}
	}
	*luma = gCount ? static_cast<double>(gSum) / gCount : 0.0;
	if (!count)
		return 0.0;

	/* Squared differences scale with the square of the brightness */
	const double l = std::max(*luma, 4.0);
	return static_cast<double>(sharp) / count / (l * l);
}

void Af::startScan(IPAContext &context)
{
	samples_.clear();
	step_ = (macro_ - infinity_) / static_cast<int32_t>(std::max(coarseSteps_, 2u) - 1);
	phase_ = Phase::Coarse;
	state_ = controls::AfStateScanning;
	changed_ = 0;
	moveTo(context, infinity_);
}

void Af::moveTo(IPAContext &context, int32_t position)
{
	const auto &lens = context.configuration.lens;

	position_ = std::clamp(position, lens.min, lens.max);
	context.activeState.lens.position = position_;
	context.activeState.lens.valid = true;
}

/* Lens code of the contrast maximum, parabola through the best three */
int32_t Af::peak(const std::vector<Sample> &samples) const
{
	auto best = std::max_element(samples.begin(), samples.end(),
				     [](const Sample &a, const Sample &b) {
					     return a.contrast < b.contrast;
				     });
	if (best == samples.begin() || best + 1 == samples.end())
		return best->position;

	const Sample &a = *(best - 1), &b = *best, &c = *(best + 1);
	const double denom = (a.contrast - 2 * b.contrast + c.contrast);
	if (denom >= 0.0)
		return b.position;

	const double offset = 0.5 * (a.contrast - c.contrast) / denom;
	const double h = 0.5 * (c.position - a.position);
	return b.position + std::lround(std::clamp(offset, -1.0, 1.0) * h);
}

float Af::dioptres(int32_t position) const
{
	if (macro_ == infinity_)
		return 0.0f;
	const float f = static_cast<float>(position - infinity_) / (macro_ - infinity_);
	return std::clamp(f, 0.0f, 1.0f) * macroDioptres_;
}

void Af::process(IPAContext &context, [[maybe_unused]] const uint32_t frame,
		 [[maybe_unused]] IPAFrameContext &frameContext,
		 const SwIspStats *stats, ControlList &metadata)
{
	if (!enabled_)
		return;

	metadata.set(controls::AfState, state_);
	metadata.set(controls::LensPosition, dioptres(position_));

	if (!stats->valid || !stats->aeValid || phase_ == Phase::Idle)
		return;

	double luma;
	const double contrast = measure(stats, &luma);

	switch (phase_) {
	case Phase::Coarse: {
		samples_.push_back({ position_, contrast });
		const double best = std::max_element(samples_.begin(), samples_.end(),
						     [](const Sample &a, const Sample &b) {
							     return a.contrast < b.contrast;
						     })->contrast;
		const size_t n = samples_.size();
		/* Past the peak: two falling samples well below the best */
		const bool falling = n >= 3 &&
				     samples_[n - 1].contrast < samples_[n - 2].contrast &&
				     samples_[n - 2].contrast < samples_[n - 3].contrast &&
				     contrast < 0.8 * best;
		if (position_ == macro_ || falling) {
			const int32_t centre = peak(samples_);
			const int32_t span = std::abs(step_);
			const int32_t fine = std::max<int32_t>(1, 2 * span / static_cast<int32_t>(std::max(fineSteps_, 2u)));
			samples_.clear();
			step_ = macro_ > infinity_ ? fine : -fine;
			phase_ = Phase::Fine;
			moveTo(context, centre - (macro_ > infinity_ ? span : -span));
		} else {
			int32_t next = position_ + step_;
			if ((step_ > 0 && next > macro_) || (step_ < 0 && next < macro_))
				next = macro_;
			moveTo(context, next);
		}
		break;
	}

	case Phase::Fine:
		samples_.push_back({ position_, contrast });
		if (samples_.size() > fineSteps_) {
			moveTo(context, peak(samples_));
			phase_ = Phase::Focused;
			focusedContrast_ = 0.0;
			state_ = controls::AfStateFocused;
		} else {
			moveTo(context, position_ + step_);
		}
		break;

	case Phase::Focused:
		/* The first measurement at the final position is the reference */
		if (focusedContrast_ == 0.0) {
			focusedContrast_ = contrast;
			focusedLuma_ = luma;
			LOG(IPASoftAf, Debug) << "Focused at " << position_
					      << ", contrast " << contrast << ", level " << luma;
			break;
		}
		if (mode_ != controls::AfModeContinuous)
			break;
		if (contrast < rescanContrast_ * focusedContrast_ ||
		    std::abs(luma - focusedLuma_) > rescanLuma_ * std::max(focusedLuma_, 1.0))
			changed_++;
		else
			changed_ = 0;
		if (changed_ >= rescanFrames_) {
			LOG(IPASoftAf, Debug) << "Scene changed: contrast " << contrast << " (focused "
					      << focusedContrast_ << "), level " << luma << " (focused "
					      << focusedLuma_ << ")";
			startScan(context);
		}
		break;

	case Phase::Idle:
		break;
	}
}

REGISTER_IPA_ALGORITHM(Af, "Af")

} /* namespace ipa::softisp::algorithms */

} /* namespace libcamera */
