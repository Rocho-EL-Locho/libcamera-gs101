/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2023, Linaro Ltd
 *
 * Software ISP Image Processing Algorithm module
 */

#include <chrono>
#include <cmath>
#include <stdint.h>
#include <sys/mman.h>

#include <linux/v4l2-controls.h>

#include <libcamera/base/file.h>
#include <libcamera/base/log.h>
#include <libcamera/base/shared_fd.h>

#include <libcamera/control_ids.h>
#include <libcamera/controls.h>

#include <libcamera/ipa/ipa_interface.h>
#include <libcamera/ipa/ipa_module_info.h>
#include <libcamera/ipa/softisp_ipa_interface.h>

#include "libcamera/internal/software_isp/debayer_params.h"
#include "libcamera/internal/software_isp/swisp_stats.h"
#include "libcamera/internal/yaml_parser.h"

#include "algorithms/adjust.h"
#include "libipa/camera_sensor_helper.h"

#include "module.h"

namespace libcamera {
LOG_DEFINE_CATEGORY(IPASoftIsp)

using namespace std::literals::chrono_literals;

namespace ipa::softisp {

/* Maximum number of frame contexts to be held */
static constexpr uint32_t kMaxFrameContexts = 16;

/*
 * Frames after a flash whose statistics are ignored: the flash lasts up to
 * 200 ms, and the previous exposure is back after three frames.
 */
static constexpr unsigned int kFlashSkipFrames = 6;

class IPASoftIsp : public ipa::softisp::IPASoftIspInterface, public Module
{
public:
	IPASoftIsp()
		: context_(kMaxFrameContexts)
	{
	}

	~IPASoftIsp();

	int init(const IPASettings &settings,
		 const SharedFD &fdStats,
		 const SharedFD &fdParams,
		 const IPACameraSensorInfo &sensorInfo,
		 const ControlInfoMap &sensorControls,
		 ControlInfoMap *ipaControls,
		 bool *ccmEnabled,
		 bool *lscEnabled) override;
	int configure(const IPAConfigInfo &configInfo,
		      ControlInfoMap *ipaControls) override;

	int start() override;
	void stop() override;

	void queueRequest(const uint32_t frame, const ControlList &controls) override;
	void computeParams(const uint32_t frame) override;
	void prepareFlash(const uint32_t frame) override;
	void processStats(const uint32_t frame, const uint32_t bufferId,
			  const ControlList &sensorControls) override;

protected:
	std::string logPrefix() const override;

private:
	void updateExposure(double exposureMSV);
	ControlList sensorControlList(const IPAFrameContext::Sensor &sensor) const;
	IPAFrameContext::Sensor flashExposure() const;
	void applyFlash();

	DebayerParams *params_;
	std::unique_ptr<SwIspStats> statsCopy_ = std::make_unique<SwIspStats>();
	SwIspStats *stats_;
	ControlInfoMap lensInfoMap_;
	std::optional<uint32_t> ltmSequence_;

	/* Exposure for the image with flash, from its preparation to its end */
	std::optional<IPAFrameContext::Sensor> flashSensor_;
	uint32_t flashFrame_ = 0;

	/* Local parameter storage */
	struct IPAContext context_;
};

IPASoftIsp::~IPASoftIsp()
{
	if (stats_)
		munmap(stats_, sizeof(SwIspStats));
	if (params_)
		munmap(params_, sizeof(DebayerParams));
}

int IPASoftIsp::init(const IPASettings &settings,
		     const SharedFD &fdStats,
		     const SharedFD &fdParams,
		     const IPACameraSensorInfo &sensorInfo,
		     const ControlInfoMap &sensorControls,
		     ControlInfoMap *ipaControls,
		     bool *ccmEnabled,
		     bool *lscEnabled)
{
	context_.camHelper = CameraSensorHelperFactoryBase::create(settings.sensorModel);
	if (!context_.camHelper) {
		LOG(IPASoftIsp, Warning)
			<< "Failed to create camera sensor helper for "
			<< settings.sensorModel;
	}

	context_.sensorInfo = sensorInfo;
	context_.sensorControls = sensorControls;

	/* Load the tuning data file */
	File file(settings.configurationFile);
	if (!file.open(File::OpenModeFlag::ReadOnly)) {
		int ret = file.error();
		LOG(IPASoftIsp, Error)
			<< "Failed to open configuration file "
			<< settings.configurationFile << ": " << strerror(-ret);
		return ret;
	}

	std::unique_ptr<ValueNode> data = YamlParser::parse(file);
	if (!data)
		return -EINVAL;

	/* \todo Use the IPA configuration file for real. */
	unsigned int version = (*data)["version"].get<uint32_t>(0);
	LOG(IPASoftIsp, Debug) << "Tuning file version " << version;

	if (!data->contains("algorithms")) {
		LOG(IPASoftIsp, Error) << "Tuning file doesn't contain algorithms";
		return -EINVAL;
	}

	int ret = createAlgorithms(context_, (*data)["algorithms"]);
	if (ret)
		return ret;

	*ccmEnabled = context_.ccmEnabled;
	*lscEnabled = context_.lscEnabled;

	params_ = nullptr;
	stats_ = nullptr;

	if (!fdStats.isValid()) {
		LOG(IPASoftIsp, Error) << "Invalid Statistics handle";
		return -ENODEV;
	}

	if (!fdParams.isValid()) {
		LOG(IPASoftIsp, Error) << "Invalid Parameters handle";
		return -ENODEV;
	}

	{
		void *mem = mmap(nullptr, sizeof(DebayerParams), PROT_WRITE,
				 MAP_SHARED, fdParams.get(), 0);
		if (mem == MAP_FAILED) {
			LOG(IPASoftIsp, Error) << "Unable to map Parameters";
			return -errno;
		}

		params_ = static_cast<DebayerParams *>(mem);
		params_->blackLevel = { { 0.0, 0.0, 0.0 } };
		params_->gamma = 1.0 / algorithms::kDefaultGamma;
		params_->contrastExp = 1.0;
		params_->gains = { { 1.0, 1.0, 1.0 } };
		params_->lscSequence = 0;
		params_->toneCurveSequence = 0;
		params_->clutSequence = 0;
		params_->clutStrength = 0.0f;
		params_->ltmSequence = 0;
		/* combinedMatrix is reset for each frame. */
	}

	{
		void *mem = mmap(nullptr, sizeof(SwIspStats), PROT_READ,
				 MAP_SHARED, fdStats.get(), 0);
		if (mem == MAP_FAILED) {
			LOG(IPASoftIsp, Error) << "Unable to map Statistics";
			return -errno;
		}

		stats_ = static_cast<SwIspStats *>(mem);
	}

	ControlInfoMap::Map ctrlMap = context_.ctrlMap;
	*ipaControls = ControlInfoMap(std::move(ctrlMap), controls::controls);

	/*
	 * Check if the sensor driver supports the controls required by the
	 * AGC. Don't save the min and max control values yet, as e.g. the
	 * limits for V4L2_CID_EXPOSURE depend on the configured sensor mode.
	 */
	if (sensorControls.find(V4L2_CID_EXPOSURE) == sensorControls.end()) {
		LOG(IPASoftIsp, Error) << "Don't have exposure control";
		return -EINVAL;
	}

	if (sensorControls.find(V4L2_CID_ANALOGUE_GAIN) == sensorControls.end()) {
		LOG(IPASoftIsp, Error) << "Don't have gain control";
		return -EINVAL;
	}

	return 0;
}

int IPASoftIsp::configure(const IPAConfigInfo &configInfo, ControlInfoMap *ipaControls)
{
	context_.sensorControls = configInfo.sensorControls;
	lensInfoMap_ = configInfo.lensControls;
	context_.sensorInfo = configInfo.sensorInfo;

	const ControlInfo &exposureInfo = context_.sensorControls.find(V4L2_CID_EXPOSURE)->second;
	const ControlInfo &gainInfo = context_.sensorControls.find(V4L2_CID_ANALOGUE_GAIN)->second;

	/* Clear the IPA context before the streaming session. */
	context_.configuration = {};
	context_.activeState = {};
	context_.frameContexts.clear();
	ltmSequence_.reset();
	flashSensor_.reset();

	const auto focusInfo = lensInfoMap_.find(V4L2_CID_FOCUS_ABSOLUTE);
	if (focusInfo != lensInfoMap_.end()) {
		context_.configuration.lens.present = true;
		context_.configuration.lens.min = focusInfo->second.min().get<int32_t>();
		context_.configuration.lens.max = focusInfo->second.max().get<int32_t>();
		context_.configuration.lens.def = focusInfo->second.def().get<int32_t>();
	}

	auto &agc = context_.configuration.agc;
	agc.lineDuration = context_.sensorInfo.minLineLength * 1.0s / context_.sensorInfo.pixelRate;

	/*
	 * With vertical blanking control the AGC can make the frames longer in
	 * the dark. The sensor keeps the exposure a margin below the frame
	 * length; derive it from the limits of the configured mode.
	 */
	/*
	 * The sensor's digital gain can extend the gain beyond the analogue
	 * one. The default code of the control is taken as unity gain.
	 */
	const auto dgainInfo = context_.sensorControls.find(V4L2_CID_DIGITAL_GAIN);
	if (dgainInfo != context_.sensorControls.end()) {
		int32_t unity = dgainInfo->second.def().get<int32_t>();
		if (unity > 0) {
			agc.dgainUnity = unity;
			agc.dgainMax =
				static_cast<double>(dgainInfo->second.max().get<int32_t>()) / unity;
		}
	}

	const auto vblankInfo = context_.sensorControls.find(V4L2_CID_VBLANK);
	if (vblankInfo != context_.sensorControls.end()) {
		int32_t vblank = vblankInfo->second.def().get<int32_t>();
		agc.vblankDefault = vblank;
		agc.vblankMax = vblankInfo->second.max().get<int32_t>();
		agc.frameLengthDefault =
			context_.sensorInfo.outputSize.height + vblank;
		agc.exposureMargin =
			agc.frameLengthDefault -
			exposureInfo.max().get<int32_t>();
	}
	agc.exposureMin = exposureInfo.min().get<int32_t>();
	agc.exposureMax = exposureInfo.max().get<int32_t>();
	if (!agc.exposureMin) {
		LOG(IPASoftIsp, Warning) << "Minimum exposure is zero, that can't be linear";
		agc.exposureMin = 1;
	}

	int32_t againMin = gainInfo.min().get<int32_t>();
	int32_t againMax = gainInfo.max().get<int32_t>();
	int32_t againDef = gainInfo.def().get<int32_t>();

	const CameraSensorHelper *camHelper = context_.camHelper.get();
	if (camHelper) {
		agc.againMin = camHelper->gain(againMin);
		agc.againMax = camHelper->gain(againMax);
		agc.again10 = std::max(agc.againMin, 1.0);
		/*
		 * The minimum gain step must reflect what the sensor can
		 * actually resolve. Deriving it from a fraction of the gain
		 * range yields a huge step for sensors with a wide range.
		 * Sample the step at both ends of the range and take the
		 * smaller one, so that non-uniform gain models are covered.
		 */
		agc.againMinStep = std::min(
			std::abs(camHelper->gain(againMin + 1) - camHelper->gain(againMin)),
			std::abs(camHelper->gain(againMax) - camHelper->gain(againMax - 1)));
	} else {
		agc.againMax = againMax;
		agc.again10 = againDef;
		agc.againMin = againMin;
		agc.againMinStep = 1.0;
	}

	for (const auto &algo : algorithms()) {
		int ret = algo->configure(context_, configInfo);
		if (ret)
			return ret;
	}

	LOG(IPASoftIsp, Info)
		<< "Exposure " << agc.exposureMin << "-" << agc.exposureMax
		<< ", gain " << agc.againMin << "-" << agc.againMax
		<< " (" << agc.againMinStep << ")";

	*ipaControls = { ControlInfoMap::Map(context_.ctrlMap), controls::controls };

	return 0;
}

int IPASoftIsp::start()
{
	return 0;
}

void IPASoftIsp::stop()
{
	context_.frameContexts.clear();
}

void IPASoftIsp::queueRequest(const uint32_t frame, const ControlList &controls)
{
	IPAFrameContext &frameContext = context_.frameContexts.alloc(frame);
	frameContext.flash = false;

	for (const auto &algo : algorithms())
		algo->queueRequest(context_, frame, frameContext, controls);

	applyFlash();
}

/* Pass a change of the LED to the pipeline handler */
void IPASoftIsp::applyFlash()
{
	auto &flash = context_.activeState.flash;

	if (flash.changed)
		setFlash.emit(flash.mode, flash.current);
	flash.changed = false;
}

/*
 * Exposure for an image with flash: the metered one, else the current one in a
 * frame of the shortest length.
 */
IPAFrameContext::Sensor IPASoftIsp::flashExposure() const
{
	const auto &agc = context_.configuration.agc;
	const auto &flash = context_.activeState.flash;
	const auto &current = context_.activeState.agc;
	IPAFrameContext::Sensor sensor = {};

	if (flash.metered) {
		sensor.exposure = flash.exposure;
		sensor.gain = flash.gain;
		sensor.dgain = flash.dgain;
	} else {
		sensor.exposure = current.exposure;
		sensor.gain = current.again;
		sensor.dgain = std::max(current.dgain, 1.0);
	}
	if (agc.vblankDefault) {
		sensor.vblank = *agc.vblankDefault;
		sensor.exposure = std::min(sensor.exposure,
					   agc.frameLengthDefault - agc.exposureMargin);
	}

	return sensor;
}

/*
 * The parameters can reach the software ISP one frame late, so compute them now
 * and again with the frame.
 */
void IPASoftIsp::prepareFlash(const uint32_t frame)
{
	setFlash.emit(controls::draft::FlashModeSingle, context_.activeState.flash.mainCurrent);
	flashSensor_ = flashExposure();
	flashFrame_ = frame;
	setSensorControls.emit(sensorControlList(*flashSensor_), ControlList(lensInfoMap_));
	computeParams(frame);
}

void IPASoftIsp::computeParams(const uint32_t frame)
{
	context_.activeState.combinedMatrix = Matrix<float, 3, 3>::identity();

	if (ltmSequence_)
		params_->ltmSequence = *ltmSequence_;
	ltmSequence_.reset();

	IPAFrameContext &frameContext = context_.frameContexts.get(frame);
	/* With flash: the white balance of the pre-flash */
	const bool flash = frameContext.flash && context_.activeState.flash.metered;
	auto &awb = context_.activeState.awb.automatic;
	const auto ambient = awb;
	if (flash)
		awb = context_.activeState.flash.awb;
	for (const auto &algo : algorithms())
		algo->prepare(context_, frame, frameContext, params_);
	params_->combinedMatrix = context_.activeState.combinedMatrix;
	if (flash) {
		awb = ambient;
		/*
		 * The tone mapping grid belongs to the scene without flash,
		 * and the exposure leaves nothing for it to brighten. The next
		 * frame gets it back.
		 */
		ltmSequence_ = params_->ltmSequence;
		params_->ltmSequence = 0;
	}

	paramsComputed.emit(frame);
}

void IPASoftIsp::processStats(const uint32_t frame,
			      [[maybe_unused]] const uint32_t bufferId,
			      const ControlList &sensorControls)
{
	IPAFrameContext &frameContext = context_.frameContexts.get(frame);

	const CameraSensorHelper *camHelper = context_.camHelper.get();

	/* Sanity check */
	if (!sensorControls.contains(V4L2_CID_EXPOSURE) ||
	    !sensorControls.contains(V4L2_CID_ANALOGUE_GAIN)) {
		LOG(IPASoftIsp, Error) << "Control(s) missing";
		return;
	}

	frameContext.sensor.exposure =
		sensorControls.get(V4L2_CID_EXPOSURE).get<int32_t>();
	int32_t again = sensorControls.get(V4L2_CID_ANALOGUE_GAIN).get<int32_t>();
	frameContext.sensor.gain = camHelper ? camHelper->gain(again) : again;
	frameContext.sensor.dgain = 1.0;
	if (context_.configuration.agc.dgainUnity && sensorControls.contains(V4L2_CID_DIGITAL_GAIN))
		frameContext.sensor.dgain =
			static_cast<double>(sensorControls.get(V4L2_CID_DIGITAL_GAIN).get<int32_t>()) /
			*context_.configuration.agc.dgainUnity;
	if (context_.configuration.agc.vblankDefault)
		frameContext.sensor.vblank = sensorControls.contains(V4L2_CID_VBLANK)
						     ? sensorControls.get(V4L2_CID_VBLANK).get<int32_t>()
						     : *context_.configuration.agc.vblankDefault;

	/*
	 * The frame with the flash and those after it, which can still be lit
	 * and have its exposure, say nothing about the scene.
	 */
	auto &flash = context_.activeState.flash;
	if (frameContext.flash) {
		if (flashSensor_)
			frameContext.sensor = *flashSensor_;
		flash.skipStats = kFlashSkipFrames;
	} else if (flash.skipStats) {
		flash.skipStats--;
		/* Valid for one image or several in a row */
		flash.metered = false;
	}
	frameContext.captured = frameContext.sensor;
	if (frame >= flashFrame_)
		flashSensor_.reset();

	/*
	 * Statistics are gathered every kStatPerNumFrames frames
	 * (SwStatsCpu); the shared flag stays set, so decide by frame number.
	 */
	static constexpr uint32_t kStatPerNumFrames = 2;
	/*
	 * Snapshot of the shared statistics. It is large (exposure grid and
	 * downscaled image), so it lives in the IPA object rather than on the
	 * thread stack, and is only copied for frames with statistics.
	 */
	const bool statsFrame = stats_->valid && !(frame % kStatPerNumFrames) &&
				!frameContext.flash && !flash.skipStats;
	if (statsFrame)
		*statsCopy_ = *stats_;
	statsCopy_->valid = statsFrame;

	ControlList metadata(controls::controls);
	for (const auto &algo : algorithms())
		algo->process(context_, frame, frameContext, statsCopy_.get(), metadata);
	metadataReady.emit(frame, metadata);
	applyFlash();

	ControlList lensCtrls(lensInfoMap_);
	if (context_.configuration.lens.present && context_.activeState.lens.valid)
		lensCtrls.set(V4L2_CID_FOCUS_ABSOLUTE, context_.activeState.lens.position);

	/* A frame from before the flash must not take its exposure away again */
	setSensorControls.emit(sensorControlList(flashSensor_ ? *flashSensor_
							      : frameContext.sensor),
			       lensCtrls);
}

ControlList IPASoftIsp::sensorControlList(const IPAFrameContext::Sensor &sensor) const
{
	const CameraSensorHelper *camHelper = context_.camHelper.get();
	ControlList ctrls(context_.sensorControls);

	ctrls.set(V4L2_CID_EXPOSURE, sensor.exposure);
	ctrls.set(V4L2_CID_ANALOGUE_GAIN,
		  static_cast<int32_t>(camHelper ? camHelper->gainCode(sensor.gain)
						 : sensor.gain));
	if (context_.configuration.agc.vblankDefault)
		ctrls.set(V4L2_CID_VBLANK, sensor.vblank);
	if (context_.configuration.agc.dgainUnity)
		ctrls.set(V4L2_CID_DIGITAL_GAIN,
			  static_cast<int32_t>(std::lround(sensor.dgain *
							   *context_.configuration.agc.dgainUnity)));

	return ctrls;
}

std::string IPASoftIsp::logPrefix() const
{
	return "IPASoftIsp";
}

} /* namespace ipa::softisp */

/*
 * External IPA module interface
 */
extern "C" {
const struct IPAModuleInfo ipaModuleInfo = {
	IPA_MODULE_API_VERSION,
	0,
	"softisp",
};

IPAInterface *ipaCreate()
{
	return new ipa::softisp::IPASoftIsp();
}

} /* extern "C" */

} /* namespace libcamera */
