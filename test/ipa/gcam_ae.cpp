/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * Exposure control of the Pixel 6 (GcamAe) under lamps and in daylight, with a
 * camera with rolling shutter and a stand-in for the gcam AE service
 */

#include <atomic>
#include <cmath>
#include <deque>
#include <iostream>
#include <memory>
#include <span>
#include <string.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <thread>
#include <unistd.h>

#include <libcamera/base/file.h>

#include <libcamera/control_ids.h>

#include "libcamera/internal/yaml_parser.h"

#include "../src/ipa/softisp/algorithms/gcam_ae.h"
#include "../src/ipa/softisp/ipa_context.h"

#include "test.h"

using namespace std;
using namespace std::literals::chrono_literals;
using namespace libcamera;
using namespace libcamera::ipa::softisp;

/* Always wants the same exposures, and splits them into 2/3 time, 1/3 gain */
class Service
{
public:
	Service(const string &path)
	{
		fd_ = socket(AF_UNIX, SOCK_STREAM, 0);
		sockaddr_un addr = {};
		addr.sun_family = AF_UNIX;
		strncpy(addr.sun_path, path.c_str(), sizeof(addr.sun_path) - 1);
		unlink(path.c_str());
		if (::bind(fd_, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)) || listen(fd_, 4))
			cerr << "No socket at " << path << endl;
		thread_ = thread([this] { run(); });
	}

	~Service()
	{
		shutdown(fd_, SHUT_RDWR);
		thread_.join();
		close(fd_);
	}

	atomic<float> shortTet = 0;
	atomic<float> longTet = 0;
	/* Place to meter in the last request */
	atomic<uint32_t> region = 0;
	atomic<float> weight = -1;

private:
	static bool receive(int fd, void *data, size_t size)
	{
		return recv(fd, data, size, MSG_WAITALL) == static_cast<ssize_t>(size);
	}

	void run()
	{
		vector<uint8_t> zones(GCAM_AE_MAX_ZONEN * 48);
		int fd;
		while ((fd = accept(fd_, nullptr, nullptr)) >= 0) {
			gcam_ae_anfrage request;
			while (receive(fd, &request, sizeof(request))) {
				if (request.art == GCAM_AE_VOLL && !receive(fd, zones.data(), zones.size()))
					break;
				if (request.art == GCAM_AE_VOLL) {
					region = request.bereich;
					weight = request.bereich_gewicht;
				}
				gcam_ae_antwort answer = {};
				answer.magie = GCAM_AE_MAGIE;
				answer.final_short_tet = shortTet;
				answer.final_long_tet = longTet;
				answer.exposure_time_ms = min(request.zerlege_tet / 1.5f, request.max_exposure_time_ms);
				answer.overall_gain = request.zerlege_tet / answer.exposure_time_ms;
				if (request.zerlege_tet < 2) {
					answer.exposure_time_ms = request.zerlege_tet;
					answer.overall_gain = 1;
				}
				if (send(fd, &answer, sizeof(answer), MSG_NOSIGNAL) != sizeof(answer))
					break;
			}
			close(fd);
		}
	}

	int fd_;
	thread thread_;
};

class GcamAeTest : public Test
{
protected:
	struct Result {
		double exposureMs;
		double gain;
		double hdrRatio;
		double bands;		/* depth of the bands in the last image */
		unsigned int bandFrames;	/* images with visible bands */
	};

	static constexpr int32_t kHeight = 3072;
	static constexpr int32_t kVblank = 4474;
	static constexpr double kLineMs = 5776 / 1307660.0;

	/* lampHz: flicker of the light, depth: how deep; frames: how long */
	Result film(double shortTet, double longTet, double lampHz, double depth, const string &mains, unsigned int frames = 150,
		    const ControlList *controls = nullptr)
	{
		service_->shortTet = shortTet;
		service_->longTet = longTet;

		algorithms::GcamAe ae;
		IPAContext context(16);
		auto &agc = context.configuration.agc;
		agc.exposureMin = 4;
		agc.exposureMax = kHeight + kVblank - 32;
		agc.againMin = 1.0;
		agc.againMax = 16.0;
		agc.again10 = 1.0;
		agc.againMinStep = 0.01;
		agc.lineDuration = kLineMs * 1ms;
		agc.vblankDefault = kVblank;
		agc.vblankMax = 60000;
		agc.frameLengthDefault = kHeight + kVblank;
		agc.exposureMargin = 32;
		context.activeState = {};
		context.activeState.blc.level = 16;
		context.sensorInfo.analogCrop = Rectangle(0, 0, 4000, 3000);

		const string yaml = "socket: " + path_ + "\nmainsFrequency: " + mains + "\nfallback: {}\n";
		const string file = path_ + ".yaml";
		FILE *f = fopen(file.c_str(), "w+");
		fputs(yaml.c_str(), f);
		fclose(f);
		File tuning(file);
		(void)tuning.open(File::OpenModeFlag::ReadOnly);
		unique_ptr<ValueNode> data = YamlParser::parse(tuning);
		unlink(file.c_str());
		if (!data || ae.init(context, *data) || ae.configure(context, {})) {
			cerr << "Algorithm does not start" << endl;
			return {};
		}

		if (controls) {
			IPAFrameContext frameContext{};
			ae.queueRequest(context, 0, frameContext, *controls);
		}

		/* What is set takes effect two frames later */
		const IPAFrameContext::Sensor start{ static_cast<int32_t>(lround(7.3 / kLineMs)), 1.0, 1.0, kVblank };
		deque<IPAFrameContext::Sensor> pipeline{ start, start };
		auto stats = make_unique<SwIspStats>();
		double timeMs = 0;
		Result result = {};

		for (unsigned int frame = 0; frame < frames; frame++) {
			IPAFrameContext frameContext{};
			frameContext.sensor = pipeline.front();
			frameContext.captured = frameContext.sensor;
			pipeline.pop_front();
			const auto captured = frameContext.captured;

			const double exposureMs = captured.exposure * kLineMs;
			const double tet = exposureMs * captured.gain * captured.dgain;
			*stats = {};
			stats->valid = stats->aeValid = !(frame % 2);
			double lowest = 1e9, highest = 0;
			for (unsigned int y = 0; y < SwIspStats::kAeGridHeight; y++) {
				double light = 0;
				for (unsigned int k = 0; k < 30; k++) {
					const double t = timeMs + (y + 0.5) / SwIspStats::kAeGridHeight * kHeight * kLineMs - exposureMs * (k + 0.5) / 30;
					light += (1 + depth * cos(2 * M_PI * lampHz * t / 1000 + 1)) / 30;
				}
				lowest = min(lowest, light);
				highest = max(highest, light);
				for (unsigned int x = 0; x < SwIspStats::kAeGridWidth; x++) {
					const double scene = 90 + 50 * sin(y / 7.0) + 20 * cos(x / 5.0);
					const unsigned int value = 16 + min(scene * light * tet / shortTet, 239.0);
					for (unsigned int c = 0; c < 4; c++) {
						const unsigned int z = y * SwIspStats::kAeGridWidth + x;
						stats->aeSum[c][z] = value * 256;
						stats->aeCount[c][z] = 256;
					}
				}
			}

			result.bands = (highest - lowest) / 2;
			result.bandFrames += result.bands > 0.01;
			timeMs += (kHeight + captured.vblank) * kLineMs;

			ControlList metadata;
			ae.process(context, frame, frameContext, stats.get(), metadata);
			pipeline.push_back(frameContext.sensor);
		}

		const auto &last = pipeline.back();
		result.exposureMs = last.exposure * kLineMs;
		result.gain = last.gain * last.dgain;
		result.hdrRatio = context.activeState.gcamAe.hdrRatio;
		return result;
	}

	int check(int line, const Result &r, double exposureMs, double gain, double hdrRatio, double bands, unsigned int bandFrames)
	{
		if (abs(r.exposureMs - exposureMs) < 0.05 * exposureMs && abs(r.gain - gain) < 0.05 * gain &&
		    abs(r.hdrRatio - hdrRatio) < 0.05 * hdrRatio && r.bands <= bands && r.bandFrames <= bandFrames)
			return 0;
		cerr << "Line " << line << ": " << r.exposureMs << " ms x " << r.gain << ", HDR " << r.hdrRatio << ", bands "
		     << r.bands << ", in " << r.bandFrames << " images" << endl;
		return 1;
	}

	int run() override
	{
		path_ = "/tmp/gcam-ae-test." + to_string(getpid());
		service_ = make_unique<Service>(path_);
		int bad = 0;

		/* Tube, a lamp in the image: the short exposure would show bands, found within a second */
		bad += check(__LINE__, film(4, 40, 100, 0.3, "50"), 10, 1.04, 40 / 10.6, 0.005, 40);
		/* The same scene in daylight stays short */
		bad += check(__LINE__, film(4, 40, 100, 0, "50"), 4 / 1.5, 1.5, 4, 0, 0);
		/* Evening: longer than a period, whole periods from the start */
		bad += check(__LINE__, film(50, 60, 100, 0.3, "50"), 30, 50.0 / 30, 1.2, 0.005, 15);
		/* Weak LED lamp: only a part of the highlights is given up */
		bad += check(__LINE__, film(4, 16, 100, 0.05, "50"), 5.8 / 1.5, 1.5, 16 / 5.8, 0.05, 150);
		/* Sun: too bright for a whole period, stays as it is */
		bad += check(__LINE__, film(0.5, 1.5, 100, 0, "50"), 0.5, 1, 3, 0, 0);
		/* Switched off */
		bad += check(__LINE__, film(4, 40, 100, 0.3, "-1"), 4 / 1.5, 1.5, 4, 0.4, 150);
		/* 60 Hz */
		bad += check(__LINE__, film(50, 60, 120, 0.3, "60"), 1000.0 / 120 * 3, 2, 1.2, 0.005, 15);

		/* The place the user tapped at goes to the library, with some surroundings */
		if (service_->weight != 0.0f || service_->region != 0) {
			cerr << "A place without a tap" << endl;
			bad++;
		}
		ControlList tap(controls::controls);
		const Rectangle spot(2000, 0, 800, 600);
		tap.set(controls::AfMetering, controls::AfMeteringWindows);
		tap.set(controls::AfWindows, std::span<const Rectangle>(&spot, 1));
		film(4, 16, 100, 0, "50", 4, &tap);
		if (service_->weight != 1.0f || service_->region != GCAM_AE_BEREICH(115, 191, 0, 64)) {
			cerr << "Wrong place " << hex << service_->region << endl;
			bad++;
		}

		service_.reset();
		unlink(path_.c_str());
		return bad ? TestFail : TestPass;
	}

private:
	string path_;
	unique_ptr<Service> service_;
};

TEST_REGISTER(GcamAeTest)
