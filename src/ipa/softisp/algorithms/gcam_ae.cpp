/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Exposure control by the gcam AE of the Pixel 6 camera HAL
 */

#include "gcam_ae.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <errno.h>
#include <filesystem>
#include <string.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <system_error>
#include <unistd.h>

#include <libcamera/base/log.h>

#include <libcamera/control_ids.h>

#include "softisp/ipa_context.h"

namespace libcamera {

using namespace std::literals::chrono_literals;

LOG_DEFINE_CATEGORY(IPASoftGcamAe)

namespace {

/* Another scene: look again whether the light flickers */
constexpr double kFlickerSceneRatio = 2.0;
constexpr double kFlickerRecheckMs = 10000.0;

/* Android's camera application meters a larger place than it focuses at */
constexpr float kRegionFactor = 1.5f;

} /* namespace */

namespace ipa::softisp::algorithms {

/*
 * The Pixel 6 camera HAL lets the gcam AE of libgcam_ae.so decide the
 * exposure: from AE statistics (a grid of per Bayer channel sums of the
 * unsaturated and saturated pixels, after the lens shading correction, without
 * white balance) it computes a short total exposure time (TET = exposure time
 * in ms x gain) that keeps the highlights and a long one for the brightness
 * of the image. The sensor gets the short TET, smoothed by a proportional
 * controller and split into exposure time and gain by the same library; the
 * tone mapping brightens the image by long / short.
 *
 * libgcam_ae.so is an Android (bionic) library: a small service runs it and
 * answers over a Unix socket (protocol in gcam_ae_protokoll.h).
 *
 *   - GcamAe:
 *       socket: /run/gcam-ae.sock
 *       sensorId: 1
 *       uxMode: 5               # third party app
 *       minIso: 100
 *       fNumber: 2.0
 *       minExposureTime: 13     # us
 *       maxExposureTime: 66667  # us, preview down to 15 fps
 *       lowLightGain: 4.0       # above it longer frames before more gain
 *       kp: 0.43
 *       tolerance: 0.03
 *       maxHdrRatio: 4.0
 *       maxDigitalGain: 4.0     # of the sensor, beyond the analogue gain
 *       mainsFrequency: 0       # Hz, 0 = by the time zone, -1 = ignore lamps
 *       timeout: 50             # ms
 *       fallback:               # Agc tuning, used without the service
 *         highlightQuantile: 0.02
 *
 * While the service does not answer, the Agc algorithm with the fallback
 * tuning controls the exposure.
 */
GcamAe::~GcamAe()
{
	disconnectService();
}

int GcamAe::init(IPAContext &context, const ValueNode &tuningData)
{
	socketPath_ = tuningData["socket"].get<std::string>("/run/gcam-ae.sock");
	sensorId_ = tuningData["sensorId"].get<int>(1);
	uxMode_ = tuningData["uxMode"].get<int>(5);
	minIso_ = tuningData["minIso"].get<float>(100.0f);
	fNumber_ = tuningData["fNumber"].get<float>(2.0f);
	minExposureMs_ = tuningData["minExposureTime"].get<float>(13.0f) / 1000.0f;
	maxExposureMs_ = tuningData["maxExposureTime"].get<float>(66667.0f) / 1000.0f;
	lowLightGain_ = tuningData["lowLightGain"].get<double>(0.0);
	kp_ = tuningData["kp"].get<double>(0.43);
	tolerance_ = tuningData["tolerance"].get<double>(0.03);
	maxHdrRatio_ = tuningData["maxHdrRatio"].get<double>(4.0);
	maxDigitalGain_ = tuningData["maxDigitalGain"].get<double>(4.0);
	timeoutMs_ = tuningData["timeout"].get<int>(50);

	int mains = tuningData["mainsFrequency"].get<int>(0);
	if (!mains) {
		std::error_code error;
		const std::string zone = std::filesystem::read_symlink("/etc/localtime", error).string();
		const size_t start = zone.find("zoneinfo/");
		mains = mainsFrequency(start == std::string::npos ? "" : zone.substr(start + 9));
	}
	flickerPeriodMs_ = mains > 0 ? 500.0 / mains : 0.0;
	if (mains > 0)
		flickerDetector_.setFrequency(2.0 * mains);
	LOG(IPASoftGcamAe, Debug) << "Mains frequency " << mains << " Hz";

	if (socketPath_.size() >= sizeof(sockaddr_un::sun_path) || kp_ <= 0.0 ||
	    maxExposureMs_ <= minExposureMs_) {
		LOG(IPASoftGcamAe, Error) << "Invalid tuning data";
		return -EINVAL;
	}

	payload_.resize(GCAM_AE_MAX_ZONEN * 48);
	MeteringRegion::addControls(context.ctrlMap, context.sensorInfo.analogCrop);

	return fallback_.init(context, tuningData["fallback"]);
}

int GcamAe::configure(IPAContext &context, const IPAConfigInfo &configInfo)
{
	context.activeState.gcamAe = {};
	context.activeState.gcamAe.hdrRatio = 1.0;
	context.activeState.agc.dgain = 1.0;

	flickerDetector_.reset();
	flickerExposure_.reset();
	flickerFrame_ = 0;
	flickerTimeMs_ = 0.0;
	flickerSeenMs_ = 0.0;
	flickerSeenTet_ = 1.0;

	/* The Af algorithm has them as well, but not every camera has a lens to move */
	region_.configure(context.sensorInfo.analogCrop);
	MeteringRegion::addControls(context.ctrlMap, context.sensorInfo.analogCrop);

	return fallback_.configure(context, configInfo);
}

/*
 * The library of the HAL takes the places to meter itself, that is what
 * Android's camera applications use when the user taps on the picture.
 */
void GcamAe::queueRequest([[maybe_unused]] IPAContext &context,
			  [[maybe_unused]] const uint32_t frame,
			  [[maybe_unused]] IPAFrameContext &frameContext,
			  const ControlList &controls)
{
	if (region_.update(controls))
		LOG(IPASoftGcamAe, Debug) << "Exposure for "
					  << (region_.region() ? "a place of the application" : "the whole picture");
}

bool GcamAe::connectService()
{
	if (fd_ >= 0)
		return true;

	auto now = utils::clock::now();
	if (now < nextConnect_)
		return false;
	nextConnect_ = now + 1s;

	int fd = socket(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC, 0);
	if (fd < 0)
		return false;

	struct timeval tv = { timeoutMs_ / 1000, (timeoutMs_ % 1000) * 1000 };
	setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
	setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));

	sockaddr_un addr = {};
	addr.sun_family = AF_UNIX;
	memcpy(addr.sun_path, socketPath_.c_str(), socketPath_.size() + 1);
	if (::connect(fd, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)) < 0) {
		LOG(IPASoftGcamAe, Warning)
			<< "No gcam AE service at " << socketPath_ << ": "
			<< strerror(errno);
		close(fd);
		return false;
	}

	fd_ = fd;
	LOG(IPASoftGcamAe, Debug) << "Connected to " << socketPath_;
	return true;
}

void GcamAe::disconnectService()
{
	if (fd_ >= 0)
		close(fd_);
	fd_ = -1;
}

bool GcamAe::ask(const gcam_ae_anfrage &request, const void *data, size_t size,
		 gcam_ae_antwort &answer)
{
	if (!connectService())
		return false;

	auto sendAll = [this](const void *buffer, size_t n) {
		const uint8_t *p = static_cast<const uint8_t *>(buffer);
		while (n) {
			ssize_t r = send(fd_, p, n, MSG_NOSIGNAL);
			if (r < 0 && errno == EINTR)
				continue;
			if (r <= 0)
				return false;
			p += r;
			n -= r;
		}
		return true;
	};

	bool ok = sendAll(&request, sizeof(request)) && (!size || sendAll(data, size));

	uint8_t *p = reinterpret_cast<uint8_t *>(&answer);
	size_t n = sizeof(answer);
	while (ok && n) {
		ssize_t r = recv(fd_, p, n, 0);
		if (r < 0 && errno == EINTR)
			continue;
		if (r <= 0) {
			ok = false;
			break;
		}
		p += r;
		n -= r;
	}

	if (!ok || answer.magie != GCAM_AE_MAGIE) {
		LOG(IPASoftGcamAe, Warning) << "No answer from the gcam AE service";
		disconnectService();
		return false;
	}

	return true;
}

void GcamAe::fillRequest(const IPAContext &context, const IPAFrameContext &frameContext,
			 gcam_ae_anfrage &request) const
{
	const auto &config = context.configuration.agc;
	const double exposureMs = config.lineDuration.get<std::milli>() *
				  frameContext.sensor.exposure;
	const double gain = std::max(frameContext.sensor.gain * frameContext.sensor.dgain, 1.0);

	request = {};
	request.magie = GCAM_AE_MAGIE;
	request.sensor_id = sensorId_;
	request.ux_mode = uxMode_;
	request.max_analog_gain = config.againMax;
	request.frame_readout_time_ms = -1.0f;
	request.min_iso = minIso_;
	request.f_number = fNumber_;

	/* The TET shown in the viewfinder: short TET times the tone mapping gain. */
	const auto &ae = context.activeState.gcamAe;
	request.viewfinder_display_tet = ae.shortTet > 0.0
						 ? ae.shortTet * ae.hdrRatio
						 : exposureMs * gain;
	request.max_underexposure = 24.0f;
	request.night_factor = -1.0f;
	request.exposure_time_ms = exposureMs;
	request.gain_applied_so_far = gain;

	const auto &wb = frameContext.awb.gains;
	request.wb_rggb[0] = wb.r();
	request.wb_rggb[1] = wb.g();
	request.wb_rggb[2] = wb.g();
	request.wb_rggb[3] = wb.b();
	for (unsigned int i = 0; i < 9; i++)
		request.rgb2rgb[i] = context.ccmEnabled ? frameContext.ccm.ccm[i / 3][i % 3]
							: (i % 4 == 0 ? 1.0f : 0.0f);

	request.min_exposure_time_ms = minExposureMs_;
	request.max_exposure_time_ms = maxExposureMs_;

	if (region_.region()) {
		const Region r = region_.region()->grown(kRegionFactor);
		request.bereich = GCAM_AE_BEREICH(std::lround(r.x0 * 255), std::lround(r.x1 * 255),
						  std::lround(r.y0 * 255), std::lround(r.y1 * 255));
		request.bereich_gewicht = 1.0f;
	}
}

/*
 * The statistics count the 8 bit values with the black level; the service wants
 * sums without it, scaled to 10 bit, after the lens shading correction.
 */
size_t GcamAe::fillStats(const IPAContext &context, const SwIspStats *stats)
{
	constexpr unsigned int zones = SwIspStats::kAeZones;
	const unsigned int black = context.activeState.blc.level;
	const auto &lsc = context.activeState.lsc;

	uint32_t *sum = reinterpret_cast<uint32_t *>(payload_.data());
	uint16_t *count = reinterpret_cast<uint16_t *>(sum + 4 * zones);
	uint32_t *satSum = reinterpret_cast<uint32_t *>(count + 4 * zones);
	uint16_t *satCount = reinterpret_cast<uint16_t *>(satSum + 4 * zones);

	for (unsigned int z = 0; z < zones; z++) {
		RGB<float> lscGain{ { 1.0f, 1.0f, 1.0f } };
		if (!lsc.gains.empty()) {
			const unsigned int zx = z % SwIspStats::kAeGridWidth;
			const unsigned int zy = z / SwIspStats::kAeGridWidth;
			const unsigned int i = std::lround((zx + 0.5) / SwIspStats::kAeGridWidth *
							   (lsc.grid.width - 1));
			const unsigned int j = std::lround((zy + 0.5) / SwIspStats::kAeGridHeight *
							   (lsc.grid.height - 1));
			lscGain = lsc.gains[j * lsc.grid.width + i];
		}

		for (unsigned int c = 0; c < 4; c++) {
			const float g = c == 0 ? lscGain.r() : c == 3 ? lscGain.b() : lscGain.g();
			auto scaled = [&](uint32_t s, uint16_t n) {
				const int64_t v = static_cast<int64_t>(s) - static_cast<int64_t>(n) * black;
				return static_cast<uint32_t>(std::max<int64_t>(v, 0) * 4 * g);
			};
			sum[c * zones + z] = scaled(stats->aeSum[c][z], stats->aeCount[c][z]);
			count[c * zones + z] = stats->aeCount[c][z];
			satSum[c * zones + z] = scaled(stats->aeSatSum[c][z], stats->aeSatCount[c][z]);
			satCount[c * zones + z] = stats->aeSatCount[c][z];
		}
	}

	return static_cast<size_t>(zones) * 48;
}

/*
 * Brightness of the rows for the search for flickering lamps. There is no time
 * stamp here: the frames follow each other without a gap, only their length
 * changes with the exposure.
 */
void GcamAe::detectFlicker(const IPAContext &context, const uint32_t frame,
			   const IPAFrameContext &frameContext, const SwIspStats *stats)
{
	constexpr unsigned int width = SwIspStats::kAeGridWidth;
	static_assert(FlickerDetector::kRows == SwIspStats::kAeGridHeight);

	const auto &config = context.configuration.agc;
	if (!flickerPeriodMs_ || !config.vblankDefault || frameContext.flash)
		return;

	const double lineMs = config.lineDuration.get<std::milli>();
	const int32_t height = config.frameLengthDefault - *config.vblankDefault;
	flickerTimeMs_ += (frame - flickerFrame_) * (height + frameContext.captured.vblank) * lineMs;
	flickerFrame_ = frame;

	FlickerDetector::Frame rows;
	rows.timeMs = flickerTimeMs_;
	rows.readoutMs = height * lineMs;
	rows.exposureMs = frameContext.captured.exposure * lineMs;

	const double black = context.activeState.blc.level;
	for (unsigned int y = 0; y < FlickerDetector::kRows; y++) {
		uint64_t sum = 0, count = 0;
		for (unsigned int z = y * width; z < (y + 1) * width; z++) {
			for (unsigned int c : { 1, 2 }) {
				sum += stats->aeSum[c][z] + stats->aeSatSum[c][z];
				count += stats->aeCount[c][z] + stats->aeSatCount[c][z];
			}
		}
		const double mean = count ? static_cast<double>(sum) / count - black : 0.0;
		rows.rows[y] = std::log(std::max(mean, 0.5));
	}

	const FlickerDetector::State before = flickerDetector_.state();
	const FlickerDetector::State state = flickerDetector_.add(rows);
	if (state != before && state == FlickerDetector::State::Flickering) {
		flickerSeenMs_ = flickerTimeMs_;
		flickerSeenTet_ = std::max(context.activeState.gcamAe.longTet, 1e-3);
	}
	if (state != before)
		LOG(IPASoftGcamAe, Debug)
			<< (state == FlickerDetector::State::Flickering ? "Flickering" : "Steady")
			<< " light, " << flickerDetector_.modulation();
}

void GcamAe::applyExposure(IPAContext &context, IPAFrameContext &frameContext,
			   double exposureMs, double gain)
{
	const auto &config = context.configuration.agc;
	const double lineMs = config.lineDuration.get<std::milli>();

	int32_t exposure = std::max<int32_t>(std::lround(exposureMs / lineMs),
					     config.exposureMin);

	/* Analogue gain first, the rest as digital gain of the sensor. */
	const double again = std::clamp(gain, config.againMin, config.againMax);
	double dgain = 1.0;
	if (config.dgainUnity)
		dgain = std::clamp(gain / again, 1.0, std::min(maxDigitalGain_, config.dgainMax));

	/* Long exposures need long frames: down to maxExposureMs_ (15 fps). */
	if (config.vblankDefault) {
		const int32_t height = config.frameLengthDefault - *config.vblankDefault;
		const int32_t frameLength = std::clamp(exposure + config.exposureMargin,
						       config.frameLengthDefault,
						       height + config.vblankMax);
		exposure = std::min(exposure, frameLength - config.exposureMargin);
		frameContext.sensor.vblank = frameLength - height;
	} else {
		exposure = std::min(exposure, config.exposureMax);
	}

	frameContext.sensor.exposure = exposure;
	frameContext.sensor.gain = again;
	frameContext.sensor.dgain = dgain;

	context.activeState.agc.exposure = exposure;
	context.activeState.agc.again = again;
	context.activeState.agc.dgain = dgain;
	context.activeState.agc.vblank = frameContext.sensor.vblank;
}

void GcamAe::process(IPAContext &context,
		     const uint32_t frame,
		     IPAFrameContext &frameContext,
		     const SwIspStats *stats,
		     ControlList &metadata)
{
	const auto &config = context.configuration.agc;
	utils::Duration exposureTime = config.lineDuration * frameContext.sensor.exposure;
	metadata.set(controls::ExposureTime, exposureTime.get<std::micro>());
	metadata.set(controls::AnalogueGain, frameContext.sensor.gain);
	metadata.set(controls::DigitalGain, frameContext.sensor.dgain);
	if (config.vblankDefault) {
		const int32_t height = config.frameLengthDefault - *config.vblankDefault;
		utils::Duration frameDuration = config.lineDuration *
						(height + frameContext.sensor.vblank);
		metadata.set(controls::FrameDuration, frameDuration.get<std::micro>());
	}

	if (!context.activeState.agc.valid) {
		context.activeState.agc.exposure = frameContext.sensor.exposure;
		context.activeState.agc.again = frameContext.sensor.gain;
		context.activeState.agc.dgain = frameContext.sensor.dgain;
		if (config.vblankDefault)
			context.activeState.agc.vblank = frameContext.sensor.vblank;
		context.activeState.agc.valid = true;
	}

	auto hold = [&]() {
		frameContext.sensor.exposure = context.activeState.agc.exposure;
		frameContext.sensor.gain = context.activeState.agc.again;
		frameContext.sensor.dgain = context.activeState.agc.dgain;
		frameContext.sensor.vblank = context.activeState.agc.vblank;
	};

	/* Without the service the fallback controls the exposure. */
	auto fallback = [&]() {
		context.activeState.gcamAe.shortTet = 0.0;
		context.activeState.gcamAe.targetShortTet = 0.0;
		context.activeState.gcamAe.statsTet = 0.0;
		context.activeState.gcamAe.hdrRatio = 1.0;
		context.activeState.agc.dgain = 1.0;
		fallback_.process(context, frame, frameContext, stats, metadata);
	};

	if (!connectService()) {
		fallback();
		return;
	}

	if (!stats->valid || !stats->aeValid) {
		hold();
		return;
	}

	detectFlicker(context, frame, frameContext, stats);

	gcam_ae_anfrage request;
	fillRequest(context, frameContext, request);
	request.art = GCAM_AE_VOLL;
	request.zonen_h = SwIspStats::kAeGridWidth;
	request.zonen_v = SwIspStats::kAeGridHeight;
	request.white_level = (255 - context.activeState.blc.level) * 4;
	const size_t size = fillStats(context, stats);

	gcam_ae_antwort answer;
	if (!ask(request, payload_.data(), size, answer)) {
		fallback();
		return;
	}
	if (answer.rc_process || answer.final_short_tet <= 0.0f) {
		LOG(IPASoftGcamAe, Warning) << "gcam AE failed: " << answer.rc_process;
		hold();
		return;
	}

	/*
	 * Smooth the short TET like the HAL's proportional controller: move
	 * by (target / current)^kp, not at all within the tolerance.
	 */
	auto &ae = context.activeState.gcamAe;
	if (flickerDetector_.state() == FlickerDetector::State::Flickering) {
		/*
		 * Exposures without bands say nothing about the light any more.
		 * Forget it in a much brighter or darker scene; if there are
		 * bands again, they are found in less than a second.
		 */
		const double change = answer.final_long_tet / flickerSeenTet_;
		if (flickerTimeMs_ - flickerSeenMs_ > kFlickerRecheckMs &&
		    (change > kFlickerSceneRatio || change < 1.0 / kFlickerSceneRatio))
			flickerDetector_.reset();
		else
			/* A bit more, the controller stops within the tolerance */
			answer.final_short_tet = flickerShortTet(answer.final_short_tet,
								 answer.final_long_tet,
								 flickerPeriodMs_ * config.againMin *
									 (1.0 + 2.0 * tolerance_),
								 flickerDetector_.modulation());
	}
	ae.statsTet = request.exposure_time_ms * request.gain_applied_so_far;
	const double current = ae.shortTet > 0.0
				       ? ae.shortTet
				       : request.exposure_time_ms * request.gain_applied_so_far;
	const double ratio = answer.final_short_tet / current;
	double next = current;
	if (std::abs(ratio - 1.0) > tolerance_)
		next = current * std::pow(ratio, kp_);

	ae.shortTet = next;
	ae.targetShortTet = answer.final_short_tet;
	ae.longTet = answer.final_long_tet;
	ae.hdrRatio = std::clamp(static_cast<double>(answer.final_long_tet /
						     answer.final_short_tet),
				 1.0, maxHdrRatio_);

	/* Split the TET into exposure time and gain as the HAL does. */
	request.art = GCAM_AE_ZERLEGEN;
	request.zerlege_tet = next;
	gcam_ae_antwort split;
	double exposureMs = std::min<double>(next, maxExposureMs_);
	double gain = next / exposureMs;
	if (ask(request, nullptr, 0, split) && !split.rc_factorize &&
	    split.exposure_time_ms > 0.0f) {
		exposureMs = split.exposure_time_ms;
		gain = split.overall_gain;
	}

	/*
	 * The viewfinder split keeps 1/30 s and raises the gain in the dark.
	 * Above lowLightGain_ prefer longer frames, down to maxExposureMs_,
	 * until the gain is back at lowLightGain_ (Android's 15 fps front
	 * viewfinder): half the gain, less noise.
	 */
	if (lowLightGain_ > 0.0 && gain > lowLightGain_ && exposureMs < maxExposureMs_) {
		double longer = std::min<double>(next / lowLightGain_, maxExposureMs_);
		if (longer > exposureMs) {
			exposureMs = longer;
			gain = next / exposureMs;
		}
	}

	/*
	 * Whole periods of the light, also as long as it is not known whether
	 * it flickers. Without lamps the shorter time freezes motion better.
	 */
	if (flickerDetector_.state() != FlickerDetector::State::Steady)
		flickerExposure_.adjust(flickerPeriodMs_,
					{ maxExposureMs_, config.againMin,
					  config.againMax * (config.dgainUnity ? std::min(maxDigitalGain_, config.dgainMax) : 1.0) },
					exposureMs, gain);
	else
		flickerExposure_.reset();

	applyExposure(context, frameContext, exposureMs, gain);

	LOG(IPASoftGcamAe, Debug)
		<< "short " << answer.final_short_tet << " long " << answer.final_long_tet
		<< " brightness " << answer.predicted_image_brightness
		<< " -> TET " << next << " = " << exposureMs << " ms x " << gain
		<< " (sensor " << frameContext.sensor.gain << " x " << frameContext.sensor.dgain << ")"
		<< ", hdr ratio " << ae.hdrRatio
		<< " (" << answer.dauer_ms << " ms)";
}

REGISTER_IPA_ALGORITHM(GcamAe, "GcamAe")

} /* namespace ipa::softisp::algorithms */

} /* namespace libcamera */
