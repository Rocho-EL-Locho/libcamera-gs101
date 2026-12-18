/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2023, Linaro Ltd
 *
 * Simple Software Image Processing Algorithm module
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
#include <libcamera/ipa/soft_ipa_interface.h>

#include "libcamera/internal/software_isp/debayer_params.h"
#include "libcamera/internal/software_isp/swisp_stats.h"
#include "libcamera/internal/yaml_parser.h"

#include "algorithms/adjust.h"
#include "libipa/camera_sensor_helper.h"

#include "module.h"

namespace libcamera {
LOG_DEFINE_CATEGORY(IPASoft)

using namespace std::literals::chrono_literals;

namespace ipa::soft {

/* Maximum number of frame contexts to be held */
static constexpr uint32_t kMaxFrameContexts = 16;

class IPASoftSimple : public ipa::soft::IPASoftInterface, public Module
{
public:
	IPASoftSimple()
		: context_(kMaxFrameContexts)
	{
	}

	~IPASoftSimple();

	int init(const IPASettings &settings,
		 const SharedFD &fdStats,
		 const SharedFD &fdParams,
		 const IPACameraSensorInfo &sensorInfo,
		 const ControlInfoMap &sensorControls,
		 ControlInfoMap *ipaControls,
		 bool *ccmEnabled) override;
	int configure(const IPAConfigInfo &configInfo) override;

	int start() override;
	void stop() override;

	void queueRequest(const uint32_t frame, const ControlList &controls) override;
	void computeParams(const uint32_t frame) override;
	void processStats(const uint32_t frame, const uint32_t bufferId,
			  const ControlList &sensorControls) override;

protected:
	std::string logPrefix() const override;

private:
	void updateExposure(double exposureMSV);

	DebayerParams *params_;
	std::unique_ptr<SwIspStats> statsCopy_ = std::make_unique<SwIspStats>();
	SwIspStats *stats_;
	std::unique_ptr<CameraSensorHelper> camHelper_;
	ControlInfoMap sensorInfoMap_;
	ControlInfoMap lensInfoMap_;

	/* Local parameter storage */
	struct IPAContext context_;
};

IPASoftSimple::~IPASoftSimple()
{
	if (stats_)
		munmap(stats_, sizeof(SwIspStats));
	if (params_)
		munmap(params_, sizeof(DebayerParams));
}

int IPASoftSimple::init(const IPASettings &settings,
			const SharedFD &fdStats,
			const SharedFD &fdParams,
			const IPACameraSensorInfo &sensorInfo,
			const ControlInfoMap &sensorControls,
			ControlInfoMap *ipaControls,
			bool *ccmEnabled)
{
	camHelper_ = CameraSensorHelperFactoryBase::create(settings.sensorModel);
	if (!camHelper_) {
		LOG(IPASoft, Warning)
			<< "Failed to create camera sensor helper for "
			<< settings.sensorModel;
	}

	context_.sensorInfo = sensorInfo;

	/* Load the tuning data file */
	File file(settings.configurationFile);
	if (!file.open(File::OpenModeFlag::ReadOnly)) {
		int ret = file.error();
		LOG(IPASoft, Error)
			<< "Failed to open configuration file "
			<< settings.configurationFile << ": " << strerror(-ret);
		return ret;
	}

	std::unique_ptr<ValueNode> data = YamlParser::parse(file);
	if (!data)
		return -EINVAL;

	/* \todo Use the IPA configuration file for real. */
	unsigned int version = (*data)["version"].get<uint32_t>(0);
	LOG(IPASoft, Debug) << "Tuning file version " << version;

	if (!data->contains("algorithms")) {
		LOG(IPASoft, Error) << "Tuning file doesn't contain algorithms";
		return -EINVAL;
	}

	int ret = createAlgorithms(context_, (*data)["algorithms"]);
	if (ret)
		return ret;

	*ccmEnabled = context_.ccmEnabled;

	params_ = nullptr;
	stats_ = nullptr;

	if (!fdStats.isValid()) {
		LOG(IPASoft, Error) << "Invalid Statistics handle";
		return -ENODEV;
	}

	if (!fdParams.isValid()) {
		LOG(IPASoft, Error) << "Invalid Parameters handle";
		return -ENODEV;
	}

	{
		void *mem = mmap(nullptr, sizeof(DebayerParams), PROT_WRITE,
				 MAP_SHARED, fdParams.get(), 0);
		if (mem == MAP_FAILED) {
			LOG(IPASoft, Error) << "Unable to map Parameters";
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
			LOG(IPASoft, Error) << "Unable to map Statistics";
			return -errno;
		}

		stats_ = static_cast<SwIspStats *>(mem);
	}

	ControlInfoMap::Map ctrlMap = context_.ctrlMap;
	*ipaControls = ControlInfoMap(std::move(ctrlMap), controls::controls);

	/*
	 * Check if the sensor driver supports the controls required by the
	 * Soft IPA.
	 * Don't save the min and max control values yet, as e.g. the limits
	 * for V4L2_CID_EXPOSURE depend on the configured sensor resolution.
	 */
	if (sensorControls.find(V4L2_CID_EXPOSURE) == sensorControls.end()) {
		LOG(IPASoft, Error) << "Don't have exposure control";
		return -EINVAL;
	}

	if (sensorControls.find(V4L2_CID_ANALOGUE_GAIN) == sensorControls.end()) {
		LOG(IPASoft, Error) << "Don't have gain control";
		return -EINVAL;
	}

	return 0;
}

int IPASoftSimple::configure(const IPAConfigInfo &configInfo)
{
	sensorInfoMap_ = configInfo.sensorControls;
	lensInfoMap_ = configInfo.lensControls;
	context_.sensorInfo = configInfo.sensorInfo;

	const ControlInfo &exposureInfo = sensorInfoMap_.find(V4L2_CID_EXPOSURE)->second;
	const ControlInfo &gainInfo = sensorInfoMap_.find(V4L2_CID_ANALOGUE_GAIN)->second;

	/* Clear the IPA context before the streaming session. */
	context_.configuration = {};
	context_.activeState = {};
	context_.frameContexts.clear();

	const auto focusInfo = lensInfoMap_.find(V4L2_CID_FOCUS_ABSOLUTE);
	if (focusInfo != lensInfoMap_.end()) {
		context_.configuration.lens.present = true;
		context_.configuration.lens.min = focusInfo->second.min().get<int32_t>();
		context_.configuration.lens.max = focusInfo->second.max().get<int32_t>();
		context_.configuration.lens.def = focusInfo->second.def().get<int32_t>();
	}

	context_.configuration.agc.lineDuration =
		context_.sensorInfo.minLineLength * 1.0s / context_.sensorInfo.pixelRate;

	/*
	 * With vertical blanking control the AGC can make the frames longer in
	 * the dark. The sensor keeps the exposure a margin below the frame
	 * length; derive it from the limits of the configured mode.
	 */
	/*
	 * The sensor's digital gain can extend the gain beyond the analogue
	 * one. The default code of the control is taken as unity gain.
	 */
	const auto dgainInfo = sensorInfoMap_.find(V4L2_CID_DIGITAL_GAIN);
	if (dgainInfo != sensorInfoMap_.end()) {
		int32_t unity = dgainInfo->second.def().get<int32_t>();
		if (unity > 0) {
			context_.configuration.agc.dgainUnity = unity;
			context_.configuration.agc.dgainMax =
				static_cast<double>(dgainInfo->second.max().get<int32_t>()) / unity;
		}
	}

	const auto vblankInfo = sensorInfoMap_.find(V4L2_CID_VBLANK);
	if (vblankInfo != sensorInfoMap_.end()) {
		int32_t vblank = vblankInfo->second.def().get<int32_t>();
		context_.configuration.agc.vblankDefault = vblank;
		context_.configuration.agc.vblankMax = vblankInfo->second.max().get<int32_t>();
		context_.configuration.agc.frameLengthDefault =
			context_.sensorInfo.outputSize.height + vblank;
		context_.configuration.agc.exposureMargin =
			context_.configuration.agc.frameLengthDefault -
			exposureInfo.max().get<int32_t>();
	}
	context_.configuration.agc.exposureMin = exposureInfo.min().get<int32_t>();
	context_.configuration.agc.exposureMax = exposureInfo.max().get<int32_t>();
	if (!context_.configuration.agc.exposureMin) {
		LOG(IPASoft, Warning) << "Minimum exposure is zero, that can't be linear";
		context_.configuration.agc.exposureMin = 1;
	}

	int32_t againMin = gainInfo.min().get<int32_t>();
	int32_t againMax = gainInfo.max().get<int32_t>();
	int32_t againDef = gainInfo.def().get<int32_t>();

	if (camHelper_) {
		context_.configuration.agc.againMin = camHelper_->gain(againMin);
		context_.configuration.agc.againMax = camHelper_->gain(againMax);
		context_.configuration.agc.again10 = std::max(context_.configuration.agc.againMin, 1.0);
		/*
		 * The minimum gain step must reflect what the sensor can
		 * actually resolve. Deriving it from a fraction of the gain
		 * range yields a huge step for sensors with a wide range: the
		 * OV01A10 spans 1-63.9961, giving 0.63 at unity gain where the
		 * hardware resolves 1/256. The AGC can then make no correction
		 * smaller than 63%, and oscillates around the target once the
		 * exposure saturates and gain is the only remaining control.
		 *
		 * Sample the step at both ends of the range and take the
		 * smaller one, so that non-uniform gain models are covered.
		 */
		context_.configuration.agc.againMinStep = std::min(
			std::abs(camHelper_->gain(againMin + 1) - camHelper_->gain(againMin)),
			std::abs(camHelper_->gain(againMax) - camHelper_->gain(againMax - 1)));
		if (camHelper_->blackLevel().has_value()) {
			/*
			 * The black level from camHelper_ is a 16 bit value, software ISP
			 * works with 8 bit pixel values, both regardless of the actual
			 * sensor pixel width. Hence we obtain the pixel-based black value
			 * by dividing the value from the helper by 256.
			 */
			context_.configuration.black.level =
				camHelper_->blackLevel().value() / 256;
		}
	} else {
		context_.configuration.agc.againMax = againMax;
		context_.configuration.agc.again10 = againDef;
		context_.configuration.agc.againMin = againMin;
		context_.configuration.agc.againMinStep = 1.0;
	}

	for (const auto &algo : algorithms()) {
		int ret = algo->configure(context_, configInfo);
		if (ret)
			return ret;
	}

	LOG(IPASoft, Info)
		<< "Exposure " << context_.configuration.agc.exposureMin << "-"
		<< context_.configuration.agc.exposureMax
		<< ", gain " << context_.configuration.agc.againMin << "-"
		<< context_.configuration.agc.againMax
		<< " (" << context_.configuration.agc.againMinStep << ")";

	return 0;
}

int IPASoftSimple::start()
{
	return 0;
}

void IPASoftSimple::stop()
{
	context_.frameContexts.clear();
}

void IPASoftSimple::queueRequest(const uint32_t frame, const ControlList &controls)
{
	IPAFrameContext &frameContext = context_.frameContexts.alloc(frame);

	for (const auto &algo : algorithms())
		algo->queueRequest(context_, frame, frameContext, controls);
}

void IPASoftSimple::computeParams(const uint32_t frame)
{
	context_.activeState.combinedMatrix = Matrix<float, 3, 3>::identity();

	IPAFrameContext &frameContext = context_.frameContexts.get(frame);
	for (const auto &algo : algorithms())
		algo->prepare(context_, frame, frameContext, params_);
	params_->combinedMatrix = context_.activeState.combinedMatrix;

	setIspParams.emit();
}

void IPASoftSimple::processStats(const uint32_t frame,
				 [[maybe_unused]] const uint32_t bufferId,
				 const ControlList &sensorControls)
{
	IPAFrameContext &frameContext = context_.frameContexts.get(frame);

	frameContext.sensor.exposure =
		sensorControls.get(V4L2_CID_EXPOSURE).get<int32_t>();
	int32_t again = sensorControls.get(V4L2_CID_ANALOGUE_GAIN).get<int32_t>();
	frameContext.sensor.gain = camHelper_ ? camHelper_->gain(again) : again;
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
	 * Statistics are gathered every kStatPerNumFrames frames
	 * (SwStatsCpu); the shared flag stays set, so decide by frame number.
	 */
	static constexpr uint32_t kStatPerNumFrames = 2;
	/*
	 * Snapshot of the shared statistics. It is large (exposure grid and
	 * downscaled image), so it lives in the IPA object rather than on the
	 * thread stack, and is only copied for frames with statistics.
	 */
	const bool statsFrame = stats_->valid && !(frame % kStatPerNumFrames);
	if (statsFrame)
		*statsCopy_ = *stats_;
	statsCopy_->valid = statsFrame;

	ControlList metadata(controls::controls);
	for (const auto &algo : algorithms())
		algo->process(context_, frame, frameContext, statsCopy_.get(), metadata);
	metadataReady.emit(frame, metadata);

	/* Sanity check */
	if (!sensorControls.contains(V4L2_CID_EXPOSURE) ||
	    !sensorControls.contains(V4L2_CID_ANALOGUE_GAIN)) {
		LOG(IPASoft, Error) << "Control(s) missing";
		return;
	}

	ControlList ctrls(sensorInfoMap_);

	auto &againNew = frameContext.sensor.gain;
	ctrls.set(V4L2_CID_EXPOSURE, frameContext.sensor.exposure);
	ctrls.set(V4L2_CID_ANALOGUE_GAIN,
		  static_cast<int32_t>(camHelper_ ? camHelper_->gainCode(againNew) : againNew));
	if (context_.configuration.agc.vblankDefault)
		ctrls.set(V4L2_CID_VBLANK, frameContext.sensor.vblank);
	if (context_.configuration.agc.dgainUnity)
		ctrls.set(V4L2_CID_DIGITAL_GAIN,
			  static_cast<int32_t>(std::lround(frameContext.sensor.dgain *
							   *context_.configuration.agc.dgainUnity)));

	ControlList lensCtrls(lensInfoMap_);
	if (context_.configuration.lens.present && context_.activeState.lens.valid)
		lensCtrls.set(V4L2_CID_FOCUS_ABSOLUTE, context_.activeState.lens.position);

	setSensorControls.emit(ctrls, lensCtrls);
}

std::string IPASoftSimple::logPrefix() const
{
	return "IPASoft";
}

} /* namespace ipa::soft */

/*
 * External IPA module interface
 */
extern "C" {
const struct IPAModuleInfo ipaModuleInfo = {
	IPA_MODULE_API_VERSION,
	0,
	"simple",
	"simple",
};

IPAInterface *ipaCreate()
{
	return new ipa::soft::IPASoftSimple();
}

} /* extern "C" */

} /* namespace libcamera */
