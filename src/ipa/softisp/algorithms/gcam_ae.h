/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Exposure control by the gcam AE of the Pixel 6 camera HAL
 */

#pragma once

#include <string>
#include <vector>

#include <libcamera/base/utils.h>

#include "agc.h"
#include "algorithm.h"
#include "gcam_ae_protokoll.h"

namespace libcamera {

namespace ipa::softisp::algorithms {

class GcamAe : public Algorithm
{
public:
	GcamAe() = default;
	~GcamAe();

	int init(IPAContext &context, const ValueNode &tuningData) override;
	int configure(IPAContext &context, const IPAConfigInfo &configInfo) override;
	void process(IPAContext &context, const uint32_t frame,
		     IPAFrameContext &frameContext,
		     const SwIspStats *stats,
		     ControlList &metadata) override;

private:
	bool connectService();
	void disconnectService();
	bool ask(const gcam_ae_anfrage &request, const void *data, size_t size,
		 gcam_ae_antwort &answer);
	void fillRequest(const IPAContext &context, const IPAFrameContext &frameContext,
			 gcam_ae_anfrage &request) const;
	size_t fillStats(const IPAContext &context, const SwIspStats *stats);
	void applyExposure(IPAContext &context, IPAFrameContext &frameContext,
			   double exposureMs, double gain);

	/* Tuning */
	std::string socketPath_;
	int sensorId_;
	int uxMode_;
	float minIso_;
	float fNumber_;
	float minExposureMs_;
	float maxExposureMs_;
	double lowLightGain_;
	double kp_;
	double tolerance_;
	double maxHdrRatio_;
	double maxDigitalGain_;
	int timeoutMs_;

	int fd_ = -1;
	utils::time_point nextConnect_;
	std::vector<uint8_t> payload_;

	/* Exposure control while the service does not answer */
	Agc fallback_;
};

} /* namespace ipa::softisp::algorithms */

} /* namespace libcamera */
