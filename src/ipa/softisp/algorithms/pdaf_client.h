/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Phase detection through the PDAF library of the Pixel 6 camera HAL
 * (Pixel 6 port, local)
 */

#pragma once

#include <chrono>
#include <optional>
#include <stdint.h>
#include <string>
#include <vector>

#include <libcamera/base/utils.h>

#include "libcamera/internal/software_isp/swisp_stats.h"

#include "metering_region.h"
#include "pdaf_protokoll.h"

namespace libcamera {

class ValueNode;

namespace ipa::softisp {

struct IPAConfigInfo;

namespace algorithms {

class PdafClient
{
public:
	struct Estimate {
		bool valid = false;
		double defocus = 0.0;		/* actuator DAC steps, target = current - defocus */
		unsigned int tiles = 0;		/* confident tiles */
		double confidence = 0.0;	/* median of the confident tiles */
	};

	struct FrameInfo {
		int fps;
		int lensLogical;
		double gain;
		double exposureNs;
	};

	~PdafClient();

	int init(const ValueNode &tuningData);
	void configure(const IPAConfigInfo &configInfo);
	void setWindow(const std::optional<Region> &region) { region_ = region; }
	void stop();

	bool available() const { return pd_ && enabled_; }
	Estimate estimate(uint32_t frame, const FrameInfo &info);

private:
	bool connectService();
	void disconnectService();
	bool sendAll(const void *data, size_t size);
	bool recvAll(void *data, size_t size);
	bool start();

	bool enabled_ = false;
	std::string socketPath_;
	int timeoutMs_ = 200;
	std::vector<float> dcc_;		/* slope, then offset */
	unsigned int dccWidth_ = 0;
	unsigned int dccHeight_ = 0;
	bool dccOffset_ = false;
	int infinityDac_ = 0;
	int macroDac_ = 0;
	unsigned int sensorPdWidth_ = 0;	/* full frame PD pairs per line */
	unsigned int sensorPdHeight_ = 0;
	unsigned int grid_ = 4;
	float window_[4] = {};			/* left, top, right, bottom */
	std::optional<Region> region_;		/* instead of window_ */
	double minConfidence_ = 0.8;
	unsigned int minTiles_ = 4;

	const SwIspPd *pd_ = nullptr;
	unsigned int pdWidth_ = 0;		/* pixels per line, left and right */
	unsigned int pdHeight_ = 0;
	int fd_ = -1;
	bool started_ = false;
	utils::time_point nextConnect_;
};

} /* namespace algorithms */

} /* namespace ipa::softisp */

} /* namespace libcamera */
