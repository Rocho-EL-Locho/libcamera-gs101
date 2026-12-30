/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Contrast autofocus for the simple IPA (Pixel 6 port, local)
 *
 * The contrast part of Google's gAF (libg3a, tuning gaf_rear_normal and
 * actuator_tuning_rear_normal, REA docs/kamera/k6/2026-10-25-k6d-af-rea.md):
 * logical lens positions 0..324 linear in the lens travel, the calibrated
 * macro and infinity codes of the module at the logical anchors 14 and 296,
 * coarse hill climbing with zone dependent steps from position 200, stop two
 * points below 90 % or three below 85 % of the peak, a fine search with
 * step 4, and a new search when the focus value changes by more than 20 %
 * over five statistics. The focus value is the energy of gAF's band-pass
 * filters (SwStatsCpu).
 *
 * At the end of the search range the search turns around once; at the second
 * end it has a peak only if max/min of the focus values reaches
 * thres_flat_curve_ratio, otherwise it fails and parks the lens at the fail
 * position (enable_infinite_fail_position: the hyperfocal anchor) like
 * gaf_contrast_algo_legacy.cc (libg3a 0x7dfc40, 0x7e2860).
 *
 * Like gAF the search restarts when the gain changes by more than x1.12 or the
 * exposure by more than x1.2 (gain_ratio_threshold, exposure_ratio_threshold),
 * the fine search takes two statistics per position, and after a scene change
 * (> 20 % over five statistics) the new search waits until the focus value is
 * stable again (< 15 % over four statistics, trigger_algo).
 *
 * With the PD lines of the GN1 (PdafClient, libgoog_pdaf2_core.so of the HAL)
 * a search starts with phase detection: the defocus of the window predicts the
 * lens target, the lens jumps there (at most pdMaxJumps), and a short fine
 * search with the contrast finishes, like gAF's PD followed by a fine scan. A
 * very confident estimate ends the search at the PD target without the fine
 * scan (skip_fine_scan_threshold).
 * Without a confident estimate the contrast search runs as before. When
 * focused, a confident defocus beyond pdRefocus in two statistics starts a new
 * search. The first statistics after the start are skipped while the lens
 * powers up and settles (frame_wait_coarse_scan_start), and after a jump the
 * defocus has to move with the lens, else the search falls back to the
 * contrast. These thresholds in DAC steps are own values. With a "gaf" section
 * in the pdaf tuning the decisions of gAF replace them (GafPd).
 *
 * Not Android: no phase detection (the PD data of the GN1 would force the
 * CSIS to 8 bits without the PDP behind it), no face/gyro logic.
 *
 * The statistics come every second frame. The lens moves right after a
 * statistics frame and has one frame (about 33 ms, gAF settle times
 * 18..53 ms) to settle before the next one, like gAF's
 * lens_move_frame_skip 1.
 */

#include "af.h"

#include <algorithm>
#include <cmath>

#include <libcamera/base/log.h>
#include <libcamera/base/utils.h>

#include <libcamera/control_ids.h>

namespace libcamera {

namespace ipa::softisp::algorithms {

LOG_DEFINE_CATEGORY(IPASoftAf)

/*
 * Smallest window for the phase detection, which splits it into tiles and
 * compares the two halves of the pixels in each of them. The library of the
 * HAL refuses a window of 0.2 x 0.2.
 */
static constexpr float kPdMinWindow = 0.25f;

/* Estimates in focus after which a changed scene needs no new search */
static constexpr unsigned int kPdHits = 3;

int Af::init(IPAContext &context, const ValueNode &tuningData)
{
	infinityDac_ = tuningData["infinity"].get<int32_t>(infinityDac_);
	macroDac_ = tuningData["macro"].get<int32_t>(macroDac_);
	range_ = tuningData["range"].get<int>(range_);
	macroLogical_ = tuningData["macroLogical"].get<int>(macroLogical_);
	infinityLogical_ = tuningData["infinityLogical"].get<int>(infinityLogical_);
	hyperfocalLogical_ = tuningData["hyperfocalLogical"].get<int>(hyperfocalLogical_);
	flatRatio_ = tuningData["flatCurveRatio"].get<double>(flatRatio_);
	macroDistance_ = tuningData["macroDistance"].get<float>(macroDistance_);
	searchMin_ = tuningData["searchMin"].get<int>(searchMin_);
	searchMax_ = tuningData["searchMax"].get<int>(searchMax_);
	start_ = tuningData["start"].get<int>(start_);
	centre_ = tuningData["centre"].get<int>(centre_);
	fineStep_ = tuningData["fineStep"].get<int>(fineStep_);

	if (tuningData.contains("pdaf")) {
		const ValueNode &pd = tuningData["pdaf"];
		if (pdaf_.init(pd))
			return -EINVAL;
		pdInFocus_ = pd["inFocus"].get<double>(pdInFocus_);
		pdRefocus_ = pd["refocus"].get<double>(pdRefocus_);
		pdMaxJumps_ = pd["maxJumps"].get<unsigned int>(pdMaxJumps_);
		startFrames_ = pd["startFrames"].get<unsigned int>(startFrames_);
		pdSkipFine_ = pd["skipFineConfidence"].get<double>(pdSkipFine_);
		pdSkipTiles_ = pd["skipFineTiles"].get<unsigned int>(pdSkipTiles_);
		if (pd.contains("gaf") && gaf_.init(pd["gaf"]))
			return -EINVAL;
	}

	std::vector<int> from = tuningData["coarseFrom"].get<std::vector<int>>()
					.value_or(std::vector<int>{ 0, 156, 226, 259, 282 });
	std::vector<int> step = tuningData["coarseStep"].get<std::vector<int>>()
					.value_or(std::vector<int>{ 25, 24, 24, 17, 17 });
	for (size_t i = 0; i < std::min(from.size(), step.size()); i++)
		coarseZones_.emplace_back(from[i], step[i]);
	if (coarseZones_.empty())
		coarseZones_.emplace_back(0, 25);

	context.ctrlMap[&controls::AfMode] =
		ControlInfo(controls::AfModeValues, controls::AfModeContinuous);
	context.ctrlMap[&controls::AfTrigger] = ControlInfo(controls::AfTriggerValues);
	MeteringRegion::addControls(context.ctrlMap, context.sensorInfo.analogCrop);
	context.ctrlMap[&controls::LensPosition] =
		ControlInfo(0.0f, 1.0f / macroDistance_, 0.0f);

	return 0;
}

int Af::configure(IPAContext &context, const IPAConfigInfo &configInfo)
{
	/* Also with a fixed focus: the exposure takes the same windows */
	MeteringRegion::addControls(context.ctrlMap, context.sensorInfo.analogCrop);

	enabled_ = context.configuration.lens.present;
	if (!enabled_)
		return 0;

	region_.configure(context.sensorInfo.analogCrop);
	window_ = {};
	pdaf_.configure(configInfo);
	pdaf_.setWindow({});
	settle_ = startFrames_;

	mode_ = controls::AfModeContinuous;
	state_ = controls::AfStateIdle;
	phase_ = Phase::Idle;
	position_ = start_;
	startSearch(context);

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
			startSearch(context);
	}

	if (region_.update(controls))
		setRegion(context);

	const auto &lensPos = controls.get(controls::LensPosition);
	if (mode_ == controls::AfModeManual && lensPos) {
		/* Dioptres are linear in the logical position (lens travel) */
		const float d = std::clamp(*lensPos * macroDistance_, 0.0f, 1.0f);
		moveTo(context, std::lround(infinityLogical_ - d * (infinityLogical_ - macroLogical_)));
	}

	const auto &trigger = controls.get(controls::AfTrigger);
	if (mode_ == controls::AfModeAuto && trigger) {
		if (*trigger == controls::AfTriggerStart)
			startSearch(context);
		else if (*trigger == controls::AfTriggerCancel) {
			phase_ = Phase::Idle;
			state_ = controls::AfStateIdle;
		}
	}
}

/*
 * A new place to focus at, e.g. a tap. Android's camera applications search
 * there right away. When the application takes the window back, the lens stays
 * where it is until the scene changes or the phase detection says otherwise.
 */
void Af::setRegion(IPAContext &context)
{
	const auto &region = region_.region();

	window_ = MeteringRegion::afWindow(region);
	if (region)
		pdaf_.setWindow(region->atLeast(kPdMinWindow, kPdMinWindow));
	else
		pdaf_.setWindow({});

	LOG(IPASoftAf, Debug) << "Focus window " << +window_.x0 << "-" << +window_.x1 << " x "
			      << +window_.y0 << "-" << +window_.y1
			      << (region ? " (application)" : "");

	if (mode_ != controls::AfModeContinuous)
		return;
	if (region || phase_ != Phase::Focused)
		startSearch(context);
	else
		watch();
}

/* Take the next measurement as the reference of the focused scene */
void Af::watch()
{
	gaf_.reset();
	focusedFv_ = 0.0;
	changed_ = 0;
	pdOff_ = 0;
}

void Af::prepare([[maybe_unused]] IPAContext &context,
		 [[maybe_unused]] const uint32_t frame,
		 [[maybe_unused]] IPAFrameContext &frameContext,
		 DebayerParams *params)
{
	params->afWindow = window_;
}

/* Focus value of the window, normalised by its level, and the level */
double Af::measure(const SwIspStats *stats, double *luma)
{
	const SwIspStats::AfWindow &w = stats->afWindow;
	uint64_t fv = 0, count = 0;

	for (unsigned int y = w.y0; y < w.y1; y++) {
		for (unsigned int x = w.x0; x < w.x1; x++) {
			const unsigned int z = y * SwIspStats::kAfGridWidth + x;
			fv += stats->afSharp[z];
			count += stats->afCount[z];
		}
	}

	/* Mean green level (8 bit) of the same window in the downscaled image */
	uint64_t gSum = 0, gCount = 0;
	for (unsigned int y = w.y0 * SwIspStats::kThumbHeight / SwIspStats::kAfGridHeight;
	     y < w.y1 * SwIspStats::kThumbHeight / SwIspStats::kAfGridHeight; y++) {
		for (unsigned int x = w.x0 * SwIspStats::kThumbWidth / SwIspStats::kAfGridWidth;
		     x < w.x1 * SwIspStats::kThumbWidth / SwIspStats::kAfGridWidth; x++) {
			const unsigned int t = y * SwIspStats::kThumbWidth + x;
			gSum += stats->thumbSum[1][t];
			gCount += stats->thumbCount[t];
		}
	}
	*luma = gCount ? static_cast<double>(gSum) / gCount : 0.0;
	if (!count)
		return 0.0;

	/* The filter energy scales with the square of the brightness */
	const double l = std::max(*luma, 4.0);
	return static_cast<double>(fv) / count / (l * l);
}

int Af::coarseStep(int position) const
{
	int step = coarseZones_.front().second;
	for (const auto &[from, s] : coarseZones_)
		if (position >= from)
			step = s;
	return step;
}

int32_t Af::dac(int position) const
{
	const double slope = static_cast<double>(infinityDac_ - macroDac_) /
			     (infinityLogical_ - macroLogical_);
	return std::lround(macroDac_ + (position - macroLogical_) * slope);
}

float Af::dioptres(int position) const
{
	const float f = static_cast<float>(infinityLogical_ - position) /
			(infinityLogical_ - macroLogical_);
	return std::max(f, 0.0f) / macroDistance_;
}

void Af::moveTo(IPAContext &context, int position)
{
	const auto &lens = context.configuration.lens;

	position_ = std::clamp(position, 0, range_);
	context.activeState.lens.position = std::clamp(dac(position_), lens.min, lens.max);
	context.activeState.lens.valid = true;
}

/* Logical position of the maximum, parabola through the best three */
int Af::peak(const std::vector<Sample> &samples)
{
	std::vector<Sample> s = samples;
	std::sort(s.begin(), s.end(), [](const Sample &a, const Sample &b) {
		return a.position < b.position;
	});
	auto best = std::max_element(s.begin(), s.end(), [](const Sample &a, const Sample &b) {
		return a.fv < b.fv;
	});
	if (best == s.begin() || best + 1 == s.end())
		return best->position;

	const Sample &a = *(best - 1), &b = *best, &c = *(best + 1);
	/* Unequal spacing: fit through the three points */
	const double x0 = a.position, x1 = b.position, x2 = c.position;
	const double d0 = (a.fv - b.fv) / (x0 - x1), d1 = (c.fv - b.fv) / (x2 - x1);
	const double curv = (d1 - d0) / (x2 - x0);
	if (curv >= 0.0)
		return b.position;
	const double vertex = 0.5 * (x0 + x1) - d0 / (2.0 * curv);
	return std::lround(std::clamp(vertex, x0, x2));
}

void Af::startSearch(IPAContext &context)
{
	changed_ = 0;
	pdOff_ = 0;
	if (!pdaf_.available()) {
		startCoarse(context);
		return;
	}

	/* Phase detection first, from the current position */
	pdMisses_ = 0;
	pdJumps_ = 0;
	gaf_.reset();
	phase_ = Phase::Pd;
	state_ = controls::AfStateScanning;
	moveTo(context, position_);
}

void Af::startCoarse(IPAContext &context)
{
	samples_.clear();
	origin_ = std::clamp(position_, searchMin_, searchMax_);
	direction_ = origin_ < centre_ ? 1 : -1;
	reversed_ = false;
	turned_ = false;
	aeRef_ = false;
	fvMin_ = 0.0;
	fvMax_ = 0.0;
	phase_ = Phase::Coarse;
	state_ = controls::AfStateScanning;
	changed_ = 0;
	moveTo(context, origin_);
}

void Af::startFine(IPAContext &context)
{
	const int centre = peak(samples_);

	startFineAt(context, centre, coarseStep(centre), fineStep_, fineOver_);
}

void Af::startFineAt(IPAContext &context, int centre, int span, int step, int over)
{
	aeRef_ = false;
	samples_.clear();
	fineSum_ = 0.0;
	fineCount_ = 0;
	phase_ = Phase::Fine;
	fineStepNow_ = step;
	fineEnd_ = std::min(centre + span + over * step, searchMax_);
	moveTo(context, std::max(centre - span, searchMin_));
}

/* Logical position of an actuator code, the inverse of dac() */
double Af::logicalExact(double code) const
{
	const double slope = static_cast<double>(infinityLogical_ - macroLogical_) /
			     (infinityDac_ - macroDac_);
	return macroLogical_ + (code - macroDac_) * slope;
}

int Af::logical(double code) const
{
	return std::lround(logicalExact(code));
}

GafPd::Input Af::gafInput(const PdafClient::Estimate &e,
			  const IPAFrameContext &frameContext) const
{
	/* Without an estimate the confidence is 0 and the steps do not count */
	return {
		.steps = e.valid ? logicalExact(dac(position_) - e.defocus) - position_ : 0.0,
		.confidence = e.valid ? e.confidence * 1000.0 : 0.0,
		.position = position_,
		.gain = frameContext.sensor.gain * frameContext.sensor.dgain,
	};
}

/* Search with phase detection, decided like gAF does */
void Af::searchGaf(IPAContext &context, const PdafClient::Estimate &e,
		   const IPAFrameContext &frameContext)
{
	GafPd::Result r = gaf_.search(gafInput(e, frameContext));
	const int target = std::clamp(r.target, searchMin_, searchMax_);

	LOG(IPASoftAf, Debug) << "PD at " << position_ << ": defocus " << e.defocus
			      << " DAC, confidence " << e.confidence << ", " << e.tiles
			      << " tiles, steps " << gaf_.steps() << ", factor "
			      << gaf_.factor() << " -> action " << static_cast<int>(r.action)
			      << " target " << target;

	/* The lens cannot get any closer at the end of its range */
	if (r.action == GafPd::Action::Move && target == position_)
		r.action = GafPd::Action::Focused;

	switch (r.action) {
	case GafPd::Action::Hold:
		break;
	case GafPd::Action::Move:
		moveTo(context, target);
		pdWait_ = 1;
		break;
	case GafPd::Action::Focused:
		endSearch(context, target, controls::AfStateFocused);
		break;
	case GafPd::Action::FineScan:
		startFineAt(context, target, 2 * r.step, r.step, 0);
		break;
	case GafPd::Action::GiveUp:
		startCoarse(context);
		break;
	}
}

/* Watch the focus between two searches */
Af::PdState Af::pdMonitor(IPAContext &context, uint32_t frame,
			  const IPAFrameContext &frameContext)
{
	if (!pdaf_.available())
		return PdState::Unknown;

	const PdafClient::Estimate e = pdEstimate(context, frame, frameContext);
	bool off, focused;

	if (gaf_.enabled()) {
		off = gaf_.defocused(gafInput(e, frameContext),
				     statsInterval(context, frameContext));
		focused = gaf_.focused();
	} else {
		if (e.valid && std::abs(e.defocus) > pdRefocus_)
			pdOff_++;
		else if (e.valid)
			pdOff_ = 0;
		off = pdOff_ >= 2;
		focused = e.valid && std::abs(e.defocus) <= pdInFocus_;
	}

	if (off) {
		LOG(IPASoftAf, Debug) << "PD out of focus: defocus " << e.defocus;
		return PdState::Defocused;
	}

	return focused ? PdState::Focused : PdState::Unknown;
}

/* Frame duration in ms, 0 if it is not known */
double Af::frameDuration(const IPAContext &context, const IPAFrameContext &frameContext)
{
	const auto &agc = context.configuration.agc;

	if (!agc.vblankDefault)
		return 0.0;
	const int32_t height = agc.frameLengthDefault - *agc.vblankDefault;
	return agc.lineDuration.get<std::milli>() * (height + frameContext.sensor.vblank);
}

/* Time between two statistics, which come with every second frame */
double Af::statsInterval(const IPAContext &context, const IPAFrameContext &frameContext)
{
	const double ms = frameDuration(context, frameContext);

	return 2.0 * (ms > 0.0 ? ms : 1000.0 / 30.0);
}

PdafClient::Estimate Af::pdEstimate(IPAContext &context, uint32_t frame,
				    const IPAFrameContext &frameContext)
{
	const auto &agc = context.configuration.agc;
	const double lineNs = agc.lineDuration.get<std::nano>();
	PdafClient::FrameInfo info;

	const double frameMs = frameDuration(context, frameContext);
	info.fps = frameMs > 0.0 ? std::lround(1000.0 / frameMs) : 30;
	info.lensLogical = position_;
	info.gain = frameContext.sensor.gain * frameContext.sensor.dgain;
	info.exposureNs = lineNs * frameContext.sensor.exposure;

	return pdaf_.estimate(frame, info);
}

void Af::endSearch(IPAContext &context, int position, int32_t state, bool contrast)
{
	moveTo(context, position);
	phase_ = Phase::Focused;
	gaf_.reset(contrast);
	focusedFv_ = 0.0;
	state_ = state;
}

void Af::process(IPAContext &context, const uint32_t frame,
		 IPAFrameContext &frameContext,
		 const SwIspStats *stats, ControlList &metadata)
{
	if (!enabled_)
		return;

	/* With the light of the pre-flash, unless the application has the focus */
	auto &lens = context.activeState.lens;
	if (lens.search && mode_ == controls::AfModeContinuous) {
		LOG(IPASoftAf, Debug) << "Search with pre-flash";
		startSearch(context);
	}
	lens.search = false;
	utils::scope_exit update([&] {
		lens.searching = phase_ == Phase::Pd || phase_ == Phase::Coarse ||
				 phase_ == Phase::Fine;
	});

	metadata.set(controls::AfState, state_);
	metadata.set(controls::LensPosition, dioptres(position_));

	if (!stats->valid || !stats->aeValid || phase_ == Phase::Idle)
		return;

	/* Lens powering up and settling after the start */
	if (settle_) {
		settle_--;
		return;
	}

	/* Statistics from before the window moved */
	if (!(stats->afWindow == window_))
		return;

	double luma;
	const double fv = measure(stats, &luma);

	/* A search is only valid at a constant exposure */
	if (phase_ == Phase::Coarse || phase_ == Phase::Fine) {
		const double gain = frameContext.sensor.gain * frameContext.sensor.dgain;
		const double exposure = frameContext.sensor.exposure;
		if (!aeRef_) {
			aeRef_ = true;
			aeGain_ = gain;
			aeExposure_ = exposure;
		} else if (gain > gainRatio_ * aeGain_ || gain * gainRatio_ < aeGain_ ||
			   exposure > exposureRatio_ * aeExposure_ ||
			   exposure * exposureRatio_ < aeExposure_) {
			LOG(IPASoftAf, Debug) << "Exposure changed (" << aeExposure_ << " x "
					      << aeGain_ << " -> " << exposure << " x " << gain
					      << "), search again";
			startSearch(context);
			return;
		}
	}

	switch (phase_) {
	case Phase::Coarse: {
		LOG(IPASoftAf, Debug) << "Coarse " << position_ << " FV " << fv
				      << " level " << luma;
		samples_.push_back({ position_, fv });
		fvMin_ = samples_.size() == 1 ? fv : std::min(fvMin_, fv);
		fvMax_ = std::max(fvMax_, fv);
		const double best = std::max_element(samples_.begin(), samples_.end(),
						     [](const Sample &a, const Sample &b) {
							     return a.fv < b.fv;
						     })->fv;
		const size_t n = samples_.size();
		auto below = [&](unsigned int k, double ratio) {
			if (n < k + 1)
				return false;
			for (unsigned int i = 1; i <= k; i++)
				if (samples_[n - i].fv >= ratio * best)
					return false;
			return true;
		};

		/* Falling right away: search the other way from the origin */
		if (n == 2 && !reversed_ && fv < fallRatio_ * samples_[0].fv) {
			reversed_ = true;
			direction_ = -direction_;
			moveTo(context, origin_ + direction_ * coarseStep(origin_));
			break;
		}

		const int next = position_ + direction_ * coarseStep(position_);
		const bool atEnd = next < searchMin_ || next > searchMax_;
		if (below(2, stop2_) || below(3, stop3_)) {
			startFine(context);
			break;
		}
		if (!atEnd) {
			moveTo(context, next);
			break;
		}

		/*
		 * First end of the range: continue behind the samples on the
		 * other side of the origin.
		 */
		if (!turned_) {
			turned_ = true;
			reversed_ = true;
			direction_ = -direction_;
			const auto [lo, hi] = std::minmax_element(samples_.begin(), samples_.end(),
								  [](const Sample &a, const Sample &b) {
									  return a.position < b.position;
								  });
			const int edge = direction_ > 0 ? hi->position : lo->position;
			const int back = edge + direction_ * coarseStep(edge);
			if (back >= searchMin_ && back <= searchMax_) {
				moveTo(context, back);
				break;
			}
		}

		/* Both ends reached: a peak only if the curve is not flat */
		const double ratio = fvMin_ > 0.0 ? fvMax_ / fvMin_ : fvMax_;
		if (ratio >= flatRatio_) {
			startFine(context);
		} else {
			LOG(IPASoftAf, Debug) << "Search failed: flat curve " << ratio;
			endSearch(context, hyperfocalLogical_, controls::AfStateFailed);
		}
		break;
	}

	case Phase::Fine: {
		LOG(IPASoftAf, Debug) << "Fine " << position_ << " FV " << fv;
		fineSum_ += fv;
		if (++fineCount_ < fineSamples_)
			break;
		samples_.push_back({ position_, fineSum_ / fineCount_ });
		fineSum_ = 0.0;
		fineCount_ = 0;
		const double best = std::max_element(samples_.begin(), samples_.end(),
						     [](const Sample &a, const Sample &b) {
							     return a.fv < b.fv;
						     })->fv;
		const size_t n = samples_.size();
		const bool dropped = n >= 3 &&
				     samples_[n - 1].fv < (1.0 - fineDrop_) * best &&
				     samples_[n - 2].fv < (1.0 - fineDrop_) * best &&
				     samples_[n - 3].fv >= samples_[n - 2].fv;
		if (dropped || position_ + fineStepNow_ > fineEnd_)
			endSearch(context, peak(samples_), controls::AfStateFocused, true);
		else
			moveTo(context, position_ + fineStepNow_);
		break;
	}

	case Phase::Pd: {
		/*
		 * The statistics right after a jump may come from a frame taken
		 * before the lens moved (the IPA can lag behind the sensor).
		 */
		if (pdWait_) {
			pdWait_--;
			break;
		}
		const PdafClient::Estimate e = pdEstimate(context, frame, frameContext);
		if (gaf_.enabled()) {
			searchGaf(context, e, frameContext);
			break;
		}
		if (!e.valid) {
			if (++pdMisses_ >= 2) {
				LOG(IPASoftAf, Debug) << "No phase detection, contrast search";
				startCoarse(context);
			}
			break;
		}
		pdMisses_ = 0;
		LOG(IPASoftAf, Debug) << "PD at " << position_ << " (DAC " << dac(position_)
				      << "): defocus " << e.defocus << ", " << e.tiles << " tiles";
		/* The defocus has to follow the lens, else the estimate is not usable */
		if (pdJumps_ && std::abs(e.defocus - (pdLastDefocus_ + pdLastJump_)) >
				0.5 * std::abs(pdLastJump_) + pdInFocus_) {
			LOG(IPASoftAf, Debug) << "PD did not follow the lens, contrast search";
			startCoarse(context);
			break;
		}
		if (std::abs(e.defocus) <= pdInFocus_ && e.confidence >= pdSkipFine_ &&
		    e.tiles >= pdSkipTiles_) {
			endSearch(context, std::clamp(logical(dac(position_) - e.defocus),
						      searchMin_, searchMax_),
				  controls::AfStateFocused);
		} else if (std::abs(e.defocus) <= pdInFocus_) {
			startFineAt(context, position_, 2 * fineStep_, fineStep_, fineOver_);
		} else if (pdJumps_ < pdMaxJumps_) {
			/* The defocus is the current code minus the one in focus */
			const int32_t from = dac(position_);
			pdJumps_++;
			moveTo(context, std::clamp(logical(from - e.defocus), searchMin_, searchMax_));
			pdLastDefocus_ = e.defocus;
			pdLastJump_ = dac(position_) - from;
			pdWait_ = 1;
		} else {
			startCoarse(context);
		}
		break;
	}

	case Phase::Focused:
		/* The first measurement at the final position is the reference */
		if (focusedFv_ == 0.0) {
			focusedFv_ = fv;
			focusedLuma_ = luma;
			LOG(IPASoftAf, Debug) << (state_ == controls::AfStateFailed ? "Failed" : "Focused")
					      << " at " << position_ << " (DAC "
					      << dac(position_) << "), FV " << fv
					      << ", level " << luma;
			break;
		}
		if (mode_ != controls::AfModeContinuous)
			break;
		if (pdMonitor(context, frame, frameContext) == PdState::Defocused) {
			startSearch(context);
			break;
		}
		if (std::abs(fv - focusedFv_) > sceneChange_ * focusedFv_ ||
		    std::abs(luma - focusedLuma_) > lumaChange_ * std::max(focusedLuma_, 1.0))
			changed_++;
		else
			changed_ = 0;
		if (changed_ >= sceneFrames_) {
			LOG(IPASoftAf, Debug) << "Scene changed: FV " << fv << " (focused "
					      << focusedFv_ << "), level " << luma << " (focused "
					      << focusedLuma_ << ")";
			phase_ = Phase::Changed;
			/* The lens is probably at the wrong position now */
			state_ = controls::AfStateScanning;
			stable_ = 0;
			pdHits_ = 0;
			prevFv_ = fv;
			prevLuma_ = luma;
		}
		break;

	case Phase::Changed:
		/*
		 * The phase detection knows the way right after a pan, only
		 * without it the scene has to come to rest for a contrast search.
		 */
		switch (pdMonitor(context, frame, frameContext)) {
		case PdState::Defocused:
			startSearch(context);
			return;
		case PdState::Focused:
			if (++pdHits_ < kPdHits)
				break;
			LOG(IPASoftAf, Debug) << "PD still in focus";
			phase_ = Phase::Focused;
			state_ = controls::AfStateFocused;
			focusedFv_ = 0.0;
			changed_ = 0;
			return;
		case PdState::Unknown:
			pdHits_ = 0;
			break;
		}

		if (std::abs(fv - prevFv_) < stableChange_ * prevFv_ &&
		    std::abs(luma - prevLuma_) < stableChange_ * std::max(prevLuma_, 1.0))
			stable_++;
		else
			stable_ = 0;
		prevFv_ = fv;
		prevLuma_ = luma;
		if (stable_ >= stableFrames_) {
			LOG(IPASoftAf, Debug) << "Scene stable, search";
			startSearch(context);
		}
		break;

	case Phase::Idle:
		break;
	}
}

REGISTER_IPA_ALGORITHM(Af, "Af")

} /* namespace ipa::softisp::algorithms */

} /* namespace libcamera */
