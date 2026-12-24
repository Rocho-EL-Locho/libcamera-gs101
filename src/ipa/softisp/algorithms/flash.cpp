/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Flash control (Pixel 6 port, local)
 *
 * The sequence of the camera HAL of the Pixel 6: AePrecaptureTriggerStart
 * lights the LED with a low current (pre-flash). Once the exposure has settled
 * on that light the autofocus searches, which it may not be able to do without
 * it. When exposure and white balance have settled after that, the exposure for
 * the main flash is computed (FlashMeter) and the LED goes off again. The next
 * request with FlashModeSingle uses that exposure and white balance; the
 * pipeline handler fires the flash when they are in effect.
 *
 * Without a metering sequence FlashModeSingle fires at the current exposure,
 * like ANDROID_FLASH_MODE_SINGLE with the plain auto exposure.
 *
 *   - Flash:
 *       preCurrent: ...          # uA per LED
 *       mainCurrent: ...
 *       torchCurrent: ...
 *       target: ...              # level of the image, 10 bit linear
 *       flashGain: ...           # main flash / pre-flash
 *       roiThreshold: ...
 *       roiWeight: ...
 *       centreWeight: 0          # of a lit region, 0 = all blocks the same
 *       saturation: 940          # level, 956 is the highest one
 *       settleFrames: 3
 *       timeout: 700             # ms, before and after the focus
 *       focusTimeout: 2000       # ms, 0 = no autofocus
 *       tolerance: 0.03
 *
 * Not from Android: the convergence test and its limits, and the split of the
 * exposure, which first uses the time up to the frame length of the mode and
 * then the gain. Left out: metering on faces and touch, the weights of the
 * auto exposure for the mean over the image, and the decision whether a scene
 * needs the flash, which is up to the application.
 */

#include "flash.h"

#include <algorithm>
#include <chrono>
#include <cmath>

#include <libcamera/base/log.h>

#include <libcamera/control_ids.h>

namespace libcamera {

namespace ipa::softisp::algorithms {

LOG_DEFINE_CATEGORY(IPASoftFlash)

/* Blocks of the measurement, 4 x 4 zones of the exposure statistics each */
static constexpr unsigned int kBlock = 4;
static constexpr unsigned int kBlocksX = SwIspStats::kAeGridWidth / kBlock;
static constexpr unsigned int kBlocksY = SwIspStats::kAeGridHeight / kBlock;

/* Without statistics for this long the sensor format does not deliver any */
static constexpr utils::Duration kNoStatistics = std::chrono::seconds(4);

int Flash::init(IPAContext &context, const ValueNode &tuningData)
{
	auto required = [&](const char *name, auto *value) {
		using T = std::remove_pointer_t<decltype(value)>;
		auto v = tuningData[name].get<T>();
		if (!v || *v <= 0) {
			LOG(IPASoftFlash, Error) << "Missing or invalid " << name;
			return false;
		}
		*value = *v;
		return true;
	};

	if (!required("preCurrent", &preCurrent_) ||
	    !required("mainCurrent", &mainCurrent_) ||
	    !required("torchCurrent", &torchCurrent_) ||
	    !required("target", &meterTuning_.target) ||
	    !required("flashGain", &meterTuning_.gain) ||
	    !required("roiThreshold", &meterTuning_.roiThreshold) ||
	    !required("roiWeight", &meterTuning_.roiWeight))
		return -EINVAL;

	meterTuning_.centreWeight =
		std::clamp(tuningData["centreWeight"].get<double>(0.0), 0.0, 1.0);
	meterTuning_.saturation = tuningData["saturation"].get<double>(940.0);
	settleFrames_ = tuningData["settleFrames"].get<unsigned int>(3);
	/* In milliseconds: the software ISP does not measure every frame */
	timeout_ = std::chrono::milliseconds(tuningData["timeout"].get<unsigned int>(700));
	focusTimeout_ =
		std::chrono::milliseconds(tuningData["focusTimeout"].get<unsigned int>(2000));
	tolerance_ = tuningData["tolerance"].get<double>(0.03);

	context.ctrlMap[&controls::draft::FlashMode] =
		ControlInfo(controls::draft::FlashModeValues,
			    controls::draft::FlashModeOff);
	context.ctrlMap[&controls::draft::AePrecaptureTrigger] =
		ControlInfo(controls::draft::AePrecaptureTriggerValues,
			    controls::draft::AePrecaptureTriggerIdle);

	return 0;
}

int Flash::configure([[maybe_unused]] IPAContext &context,
		     [[maybe_unused]] const IPAConfigInfo &configInfo)
{
	/* The pipeline handler has switched the LED off with the stream */
	phase_ = Phase::Idle;
	mode_ = controls::draft::FlashModeOff;
	return 0;
}

void Flash::led(IPAContext &context, int32_t mode, int32_t current)
{
	context.activeState.flash.mode = mode;
	context.activeState.flash.current = current;
	context.activeState.flash.changed = true;
}

void Flash::queueRequest(IPAContext &context, [[maybe_unused]] const uint32_t frame,
			 IPAFrameContext &frameContext, const ControlList &controls)
{
	const auto &mode = controls.get(controls::draft::FlashMode);
	const auto &trigger = controls.get(controls::draft::AePrecaptureTrigger);

	if (mode && *mode == controls::draft::FlashModeSingle) {
		frameContext.flash = true;
		context.activeState.flash.mainCurrent = mainCurrent_;
		/* Too late to wait for a measurement that is still running */
		if (phase_ != Phase::Idle)
			led(context, controls::draft::FlashModeOff, 0);
		phase_ = Phase::Idle;
		return;
	}
	if (mode && *mode != mode_) {
		mode_ = *mode;
		phase_ = Phase::Idle;
		led(context, mode_, mode_ == controls::draft::FlashModeTorch ? torchCurrent_ : 0);
	}

	if (!trigger)
		return;
	if (*trigger == controls::draft::AePrecaptureTriggerStart) {
		if (phase_ != Phase::Idle)
			return;
		/* The torch would spoil the measurement without light */
		if (mode_ == controls::draft::FlashModeTorch) {
			LOG(IPASoftFlash, Warning) << "No metering while the torch is on";
			return;
		}
		context.activeState.flash.metered = false;
		enter(Phase::Ambient);
		focused_ = !focusTimeout_ || !context.configuration.lens.present;
	} else if (*trigger == controls::draft::AePrecaptureTriggerCancel) {
		if (phase_ != Phase::Idle && phase_ != Phase::Ambient)
			led(context, controls::draft::FlashModeOff, 0);
		context.activeState.flash.metered = false;
		phase_ = Phase::Idle;
	}
}

/* Mean green level per block, 10 bit linear without black level */
std::vector<double> Flash::levels(const IPAContext &context, const SwIspStats *stats) const
{
	const double black = context.activeState.blc.level;
	std::vector<double> out(kBlocksX * kBlocksY);

	for (unsigned int b = 0; b < out.size(); b++) {
		const unsigned int x0 = b % kBlocksX * kBlock, y0 = b / kBlocksX * kBlock;
		uint64_t sum = 0, count = 0;

		for (unsigned int y = y0; y < y0 + kBlock; y++) {
			for (unsigned int x = x0; x < x0 + kBlock; x++) {
				const unsigned int z = y * SwIspStats::kAeGridWidth + x;
				for (unsigned int c : { 1, 2 }) {
					sum += stats->aeSum[c][z] + stats->aeSatSum[c][z];
					count += stats->aeCount[c][z] + stats->aeSatCount[c][z];
				}
			}
		}
		if (count)
			out[b] = std::max(static_cast<double>(sum) / count - black, 0.0) * 4.0;
	}

	return out;
}

/*
 * Exposure and gain for the main flash. The frames keep the shortest length of
 * the mode, the flash has to last for the whole exposure of all lines.
 */
void Flash::split(IPAContext &context, double tet) const
{
	const auto &config = context.configuration.agc;
	auto &flash = context.activeState.flash;
	const double lineMs = config.lineDuration.get<std::milli>();
	const int32_t longest = config.vblankDefault
					? config.frameLengthDefault - config.exposureMargin
					: config.exposureMax;

	flash.exposure = std::clamp<int32_t>(std::lround(tet / lineMs),
					     config.exposureMin, longest);
	const double gain = std::max(tet / (flash.exposure * lineMs), 1.0);
	flash.gain = std::clamp(gain, config.againMin, config.againMax);
	flash.dgain = 1.0;
	if (config.dgainUnity)
		flash.dgain = std::clamp(gain / flash.gain, 1.0, config.dgainMax);
}

void Flash::enter(Phase phase)
{
	phase_ = phase;
	frames_ = 0;
	start_ = utils::clock::now();
}

/* Start to wait for exposure and white balance */
void Flash::converge()
{
	enter(Phase::Converge);
	stable_ = 0;
	lastTet_ = 0.0;
}

void Flash::finish(IPAContext &context, const IPAFrameContext &frameContext,
		   const std::vector<double> &level, double tet)
{
	auto &flash = context.activeState.flash;
	const double flashTet = meter_.flashTet(level, tet, meterTuning_);

	led(context, controls::draft::FlashModeOff, 0);
	phase_ = Phase::Idle;
	if (flashTet <= 0.0) {
		LOG(IPASoftFlash, Warning) << "No exposure for the flash found";
		return;
	}

	split(context, flashTet);
	flash.awb = context.activeState.awb.automatic;
	flash.metered = true;

	LOG(IPASoftFlash, Debug)
		<< "Metered after " << frames_ << " frames, "
		<< utils::Duration(utils::clock::now() - start_) << ": TET " << tet << " -> " << flashTet
		<< " = " << flash.exposure << " lines x " << flash.gain << " x " << flash.dgain
		<< ", " << flash.awb.colourTemperature << " K, gain "
		<< frameContext.captured.gain << " before";
}

void Flash::process(IPAContext &context, [[maybe_unused]] const uint32_t frame,
		    IPAFrameContext &frameContext, const SwIspStats *stats,
		    ControlList &metadata)
{
	const bool active = phase_ != Phase::Idle;

	metadata.set(controls::draft::AePrecaptureTrigger,
		     active ? controls::draft::AePrecaptureTriggerStart
			    : controls::draft::AePrecaptureTriggerIdle);
	if (!active)
		return;

	frames_++;
	const utils::Duration elapsed = utils::clock::now() - start_;
	const bool late = elapsed > (phase_ == Phase::Focus ? focusTimeout_ : timeout_);
	if (elapsed > kNoStatistics && !(stats->valid && stats->aeValid)) {
		/* No statistics for the exposure from this sensor format */
		LOG(IPASoftFlash, Warning) << "Metering timed out";
		led(context, controls::draft::FlashModeOff, 0);
		phase_ = Phase::Idle;
		return;
	}
	if (phase_ == Phase::Settle && frames_ >= settleFrames_)
		converge();
	if (!stats->valid || !stats->aeValid || phase_ == Phase::Settle)
		return;

	/* The exposure of this frame, the AE may have set the next one already */
	const auto &captured = frameContext.captured;
	const double tet = context.configuration.agc.lineDuration.get<std::milli>() *
			   captured.exposure * captured.gain * captured.dgain;

	if (phase_ == Phase::Ambient) {
		meter_.setAmbient(levels(context, stats), kBlocksX, tet);
		led(context, controls::draft::FlashModeTorch, preCurrent_);
		enter(Phase::Settle);
		return;
	}

	/* The autofocus starts with the frame after the request */
	if (phase_ == Phase::Focus) {
		if ((frames_ < 3 || context.activeState.lens.searching) && !late)
			return;
		LOG(IPASoftFlash, Debug)
			<< "Focus after " << frames_ << " frames, " << elapsed
			<< (late ? ", still searching" : "");
		converge();
		return;
	}

	const auto &gains = context.activeState.awb.automatic.gains;
	auto near = [this](double a, double b) { return std::abs(a - b) <= tolerance_ * b; };
	const bool stable = near(tet, lastTet_) && near(gains.r(), lastGains_[0]) &&
			    near(gains.b(), lastGains_[1]);
	stable_ = stable ? stable_ + 1 : 0;
	lastTet_ = tet;
	lastGains_[0] = gains.r();
	lastGains_[1] = gains.b();

	if (stable_ < 2 && !late)
		return;
	if (focused_) {
		finish(context, frameContext, levels(context, stats), tet);
		return;
	}
	context.activeState.lens.search = true;
	focused_ = true;
	enter(Phase::Focus);
}

REGISTER_IPA_ALGORITHM(Flash, "Flash")

} /* namespace ipa::softisp::algorithms */

} /* namespace libcamera */
