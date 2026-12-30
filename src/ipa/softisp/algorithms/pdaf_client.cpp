/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Phase detection through the PDAF library of the Pixel 6 camera HAL
 * (Pixel 6 port, local)
 */

#include "pdaf_client.h"

#include <algorithm>
#include <errno.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>

#include <libcamera/base/log.h>

#include <libcamera/ipa/softisp_ipa_interface.h>

#include "libcamera/internal/value_node.h"

#include "softisp/ipa_context.h"

namespace libcamera {

using namespace std::literals::chrono_literals;

LOG_DEFINE_CATEGORY(IPASoftPdaf)

namespace ipa::softisp::algorithms {

/*
 * The Pixel 6 camera HAL computes the defocus of the main camera (GN1) from
 * the raw dual pixel lines with libgoog_pdaf2_core.so (PdafFrameToDefocus,
 * docs/kamera/k6/2026-10-25-k6e-pdaf-abi.md). That library is an Android
 * (bionic) library: a small service runs it and answers over a Unix socket
 * (protocol in pdaf_protokoll.h). The calibration of the module (DCC maps of
 * the LC898128 flash) comes with the tuning:
 *
 *   pdaf:
 *     socket: /run/pdaf.sock
 *     infinity: 416            # infinity/macro_lens_position_physical
 *     macro: 3443
 *     sensorPd: [ 2032, 768 ]  # full frame PD pairs per line, lines
 *     dccSize: [ 8, 6 ]
 *     dccSlope: [ ... ]        # 48 values
 *     dccOffset: [ ... ]       # 48 values, optional
 *     grid: 4                  # n x n tiles over the window
 *     window: [ 0.3125, 0.3333, 0.6875, 0.6667 ]
 *     minConfidence: 0.8
 *     minTiles: 4
 */
int PdafClient::init(const ValueNode &tuningData)
{
	socketPath_ = tuningData["socket"].get<std::string>("/run/pdaf.sock");
	timeoutMs_ = tuningData["timeout"].get<int>(200);
	infinityDac_ = tuningData["infinity"].get<int>(0);
	macroDac_ = tuningData["macro"].get<int>(0);
	grid_ = tuningData["grid"].get<unsigned int>(4);
	minConfidence_ = tuningData["minConfidence"].get<double>(0.8);
	minTiles_ = tuningData["minTiles"].get<unsigned int>(4);

	std::vector<unsigned int> sensorPd =
		tuningData["sensorPd"].get<std::vector<unsigned int>>().value_or(std::vector<unsigned int>{});
	std::vector<unsigned int> dccSize =
		tuningData["dccSize"].get<std::vector<unsigned int>>().value_or(std::vector<unsigned int>{});
	std::vector<float> slope =
		tuningData["dccSlope"].get<std::vector<float>>().value_or(std::vector<float>{});
	std::vector<float> offset =
		tuningData["dccOffset"].get<std::vector<float>>().value_or(std::vector<float>{});
	std::vector<float> window =
		tuningData["window"].get<std::vector<float>>().value_or(
			std::vector<float>{ 0.3125f, 1.0f / 3, 0.6875f, 2.0f / 3 });

	if (sensorPd.size() != 2 || dccSize.size() != 2 || window.size() != 4 ||
	    !grid_ || grid_ * grid_ > PDAF_MAX_KACHELN) {
		LOG(IPASoftPdaf, Error) << "Invalid 'pdaf' tuning";
		return -EINVAL;
	}
	sensorPdWidth_ = sensorPd[0];
	sensorPdHeight_ = sensorPd[1];
	dccWidth_ = dccSize[0];
	dccHeight_ = dccSize[1];
	const size_t fields = dccWidth_ * dccHeight_;
	if (!fields || fields > PDAF_MAX_DCC || slope.size() != fields ||
	    (!offset.empty() && offset.size() != fields)) {
		LOG(IPASoftPdaf, Error) << "Invalid DCC maps, expected " << fields << " values";
		return -EINVAL;
	}
	dcc_ = slope;
	dccOffset_ = !offset.empty();
	dcc_.insert(dcc_.end(), offset.begin(), offset.end());
	std::copy(window.begin(), window.end(), window_);

	enabled_ = true;
	return 0;
}

PdafClient::~PdafClient()
{
	stop();
}

void PdafClient::stop()
{
	disconnectService();
	if (pd_)
		munmap(const_cast<SwIspPd *>(pd_), sizeof(SwIspPd));
	pd_ = nullptr;
}

void PdafClient::configure(const IPAConfigInfo &configInfo)
{
	stop();
	if (!enabled_ || !configInfo.pdFd.isValid() || !configInfo.pdWidth || !configInfo.pdHeight)
		return;

	void *mem = mmap(nullptr, sizeof(SwIspPd), PROT_READ, MAP_SHARED,
			 configInfo.pdFd.get(), 0);
	if (mem == MAP_FAILED) {
		LOG(IPASoftPdaf, Error) << "Unable to map the PD lines: " << strerror(errno);
		return;
	}
	pd_ = static_cast<const SwIspPd *>(mem);
	pdWidth_ = configInfo.pdWidth;
	pdHeight_ = configInfo.pdHeight;
	LOG(IPASoftPdaf, Debug) << "PD lines " << pdWidth_ << "x" << pdHeight_;
}

bool PdafClient::connectService()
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
	memcpy(addr.sun_path, socketPath_.c_str(),
	       std::min(socketPath_.size() + 1, sizeof(addr.sun_path) - 1));
	if (::connect(fd, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)) < 0) {
		LOG(IPASoftPdaf, Warning)
			<< "No PDAF service at " << socketPath_ << ": " << strerror(errno);
		close(fd);
		return false;
	}

	fd_ = fd;
	started_ = false;
	LOG(IPASoftPdaf, Debug) << "Connected to " << socketPath_;
	return true;
}

void PdafClient::disconnectService()
{
	if (fd_ >= 0)
		close(fd_);
	fd_ = -1;
	started_ = false;
}

bool PdafClient::sendAll(const void *data, size_t size)
{
	const uint8_t *p = static_cast<const uint8_t *>(data);
	while (size) {
		ssize_t r = send(fd_, p, size, MSG_NOSIGNAL);
		if (r < 0 && errno == EINTR)
			continue;
		if (r <= 0)
			return false;
		p += r;
		size -= r;
	}
	return true;
}

bool PdafClient::recvAll(void *data, size_t size)
{
	uint8_t *p = static_cast<uint8_t *>(data);
	while (size) {
		ssize_t r = recv(fd_, p, size, 0);
		if (r < 0 && errno == EINTR)
			continue;
		if (r <= 0)
			return false;
		p += r;
		size -= r;
	}
	return true;
}

/* An instance of the library for the PD lines of this configuration */
bool PdafClient::start()
{
	pdaf_anfrage request = {};
	request.magie = PDAF_MAGIE;
	request.art = PDAF_START;
	request.pd_breite = pdWidth_ / 2;
	request.pd_hoehe = pdHeight_;
	request.pd_sensor_breite = sensorPdWidth_;
	request.pd_sensor_hoehe = sensorPdHeight_;
	request.downsample = std::max(1u, (sensorPdWidth_ + pdWidth_ / 4) / (pdWidth_ / 2));
	request.unendlich_dac = infinityDac_;
	request.makro_dac = macroDac_;
	request.dcc_breite = dccWidth_;
	request.dcc_hoehe = dccHeight_;
	request.dcc_versatz = dccOffset_;

	pdaf_antwort answer;
	if (!sendAll(&request, sizeof(request)) ||
	    !sendAll(dcc_.data(), dcc_.size() * sizeof(float)) ||
	    !recvAll(&answer, sizeof(answer)) || answer.magie != PDAF_MAGIE || answer.rc) {
		LOG(IPASoftPdaf, Warning) << "PDAF service did not start";
		disconnectService();
		return false;
	}

	started_ = true;
	LOG(IPASoftPdaf, Debug) << "PDAF started, downsample " << request.downsample;
	return true;
}

/*
 * Defocus of the window for the statistics frame: median of the tiles with a
 * confidence of at least minConfidence, if there are at least minTiles.
 */
PdafClient::Estimate PdafClient::estimate(uint32_t frame, const FrameInfo &info)
{
	Estimate e;
	const size_t bytes = static_cast<size_t>(pdWidth_) * pdHeight_ * 5 / 4;

	if (!available() || pd_->frame != frame || pd_->bytes != bytes)
		return e;
	if (!connectService() || (!started_ && !start()))
		return e;

	pdaf_anfrage request = {};
	request.magie = PDAF_MAGIE;
	request.art = PDAF_BILD;
	request.kacheln = grid_;
	request.links = region_ ? region_->x0 : window_[0];
	request.oben = region_ ? region_->y0 : window_[1];
	request.rechts = region_ ? region_->x1 : window_[2];
	request.unten = region_ ? region_->y1 : window_[3];
	request.fps = info.fps;
	request.linse_logisch = info.lensLogical;
	request.verstaerkung = info.gain;
	request.belichtung_ns = info.exposureNs;
	request.helligkeit_bv = 0.0f;

	pdaf_antwort answer;
	if (!sendAll(&request, sizeof(request)) || !sendAll(pd_->data, bytes) ||
	    !recvAll(&answer, sizeof(answer)) || answer.magie != PDAF_MAGIE ||
	    answer.kacheln > PDAF_MAX_KACHELN) {
		LOG(IPASoftPdaf, Warning) << "No answer from the PDAF service";
		disconnectService();
		return e;
	}

	std::vector<float> values(answer.kacheln * 3);
	if (!recvAll(values.data(), values.size() * sizeof(float))) {
		disconnectService();
		return e;
	}
	if (answer.rc || !answer.kacheln)
		return e;

	/* The PD data was not overwritten by a newer statistics frame meanwhile */
	if (pd_->frame != frame)
		return e;

	std::vector<std::pair<float, float>> good;	/* defocus, confidence */
	for (unsigned int i = 0; i < answer.kacheln; i++) {
		const float confidence = values[3 * i + 1];
		if (confidence >= minConfidence_)
			good.emplace_back(values[3 * i + 2], confidence);
	}
	e.tiles = good.size();
	if (e.tiles < minTiles_)
		return e;

	std::sort(good.begin(), good.end());
	e.defocus = good[good.size() / 2].first;
	std::vector<float> conf;
	for (const auto &g : good)
		conf.push_back(g.second);
	std::sort(conf.begin(), conf.end());
	e.confidence = conf[conf.size() / 2];
	e.valid = true;

	LOG(IPASoftPdaf, Debug) << "Frame " << frame << ": defocus " << e.defocus
				<< ", " << e.tiles << " tiles, confidence " << e.confidence
				<< ", " << answer.dauer_ms << " ms";
	return e;
}

} /* namespace ipa::softisp::algorithms */

} /* namespace libcamera */
