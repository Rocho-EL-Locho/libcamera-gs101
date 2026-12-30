/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * Exposures without bands under flickering light (flicker.h)
 */

#include <cmath>
#include <functional>
#include <iostream>
#include <random>

#include "../src/ipa/softisp/algorithms/flicker.h"

#include "test.h"

using namespace std;
using namespace libcamera::ipa::softisp::algorithms;

/* Rolling shutter camera, 64 zones per row like the statistics */
struct Camera {
	const char *name;
	double readoutMs;
	double frameMs;
	bool upsideDown;
};

static const Camera kCameras[] = {
	{ "GN1", 13.57, 1000.0 / 30, false },
	{ "IMX386", 32.4, 1000.0 / 30, false },
	{ "IMX355", 31.4, 1000.0 / 30, true },
	{ "GN1 small", 3.52, 1000.0 / 60, false },
};

/* Brightness of the scene at row y (0..1), column x (0..1) and time (s) */
using Scene = function<double(double y, double x, double t)>;

static const pair<const char *, Scene> kScenes[] = {
	{ "smooth", [](double y, double x, double) { return 80 + 20 * sin(5 * y) + 10 * cos(9 * x); } },
	{ "stripes", [](double y, double, double) { return sin(2 * M_PI * 1.36 * y) > 0 ? 110.0 : 20.0; } },
	{ "panned stripes", [](double y, double, double t) { return sin(2 * M_PI * 3.2 * (y + 0.4 * t)) > 0 ? 110.0 : 20.0; } },
	{ "walker", [](double y, double x, double t) {
		 return abs(y - 0.5) < 0.38 && abs(x - fmod(0.8 * t, 1.0)) < 0.12 ? 150.0 : 60.0;
	 } },
	{ "falling", [](double y, double, double t) { return abs(y - fmod(0.9 * t, 1.0)) < 0.1 ? 190.0 : 60.0; } },
	{ "lamp", [](double y, double x, double) { return hypot(y - 0.3, x - 0.6) < 0.1 ? 900.0 : 40.0; } },
};

class FlickerTest : public Test
{
protected:
	int fail(int line, const string &what)
	{
		cerr << "Line " << line << ": " << what << endl;
		return 1;
	}

	struct Lamp {
		double hz;
		double depth;
	};

	/* Runs the detector over frames, exposure given by the frame number */
	void film(FlickerDetector &detector, const Camera &camera, const Scene &scene, Lamp lamp,
		  const function<double(unsigned int)> &exposureMs, unsigned int from, unsigned int to)
	{
		normal_distribution<double> noise(0.0, 0.3);

		for (unsigned int n = from; n < to; n += 2) {
			FlickerDetector::Frame frame;
			frame.exposureMs = exposureMs(n);
			frame.readoutMs = camera.readoutMs;
			frame.timeMs = n * camera.frameMs;
			for (unsigned int r = 0; r < FlickerDetector::kRows; r++) {
				const double y = (r + 0.5) / FlickerDetector::kRows;
				const double read = frame.timeMs + camera.readoutMs * (camera.upsideDown ? 1 - y : y);
				double light = 0;
				for (unsigned int k = 0; k < 40; k++)
					light += 1 + lamp.depth * cos(2 * M_PI * lamp.hz * (read - frame.exposureMs * (k + 0.5) / 40) / 1000 + 0.7);
				light *= frame.exposureMs / 8.0 / 40;
				double sum = 0;
				for (unsigned int c = 0; c < 64; c++)
					sum += min(scene(y, (c + 0.5) / 64, frame.timeMs / 1000) * light, 255.0) + noise(random_);
				frame.rows[r] = log(max(sum / 64, 0.5));
			}
			detector.add(frame);
		}
	}

	int detection()
	{
		using State = FlickerDetector::State;
		int bad = 0;

		for (const Camera &camera : kCameras) {
			for (const auto &[sceneName, scene] : kScenes) {
				auto state = [&](Lamp lamp, double exposure, double *depth = nullptr) {
					FlickerDetector detector;
					film(detector, camera, scene, lamp, [&](unsigned int) { return exposure; }, 0, 120);
					if (depth)
						*depth = detector.modulation();
					return detector.state();
				};
				const string where = string(camera.name) + ", " + sceneName;
				const bool moving = scene(0.31, 0.5, 0.0) != scene(0.31, 0.5, 0.37) ||
						    string(sceneName) == "walker";

				/* Never flicker where there is none */
				for (double exposure : { 2.0, 4.0, 8.0, 12.0 })
					if (state({ 100, 0 }, exposure) == State::Flickering)
						bad += fail(__LINE__, where + ": flicker in daylight");
				if (state({ 120, 0.3 }, 4) == State::Flickering && camera.frameMs > 30)
					bad += fail(__LINE__, where + ": 60 Hz taken for 50 Hz");

				/* Whole periods hide it: no statement in either direction */
				if (state({ 100, 0.3 }, 10) != State::Unknown || state({ 100, 0 }, 20) != State::Unknown)
					bad += fail(__LINE__, where + ": a statement about hidden flicker");
				/*
				 * A third of a period from top to bottom hardly differs from
				 * a gradient: must work with a plain scene only, see below.
				 */
				if (moving || camera.readoutMs < 5)
					continue;

				double depth;
				if (state({ 100, 0 }, 4) != State::Steady)
					bad += fail(__LINE__, where + ": daylight not recognized");
				if (state({ 100, 0.3 }, 4, &depth) != State::Flickering || abs(depth - 0.3) > 0.06)
					bad += fail(__LINE__, where + ": tube not recognized, depth " + to_string(depth));
				if (state({ 100, 0.3 }, 14, &depth) != State::Flickering || abs(depth - 0.3) > 0.06)
					bad += fail(__LINE__, where + ": tube not recognized at 14 ms, depth " + to_string(depth));
				if (state({ 100, 0.05 }, 4) != State::Flickering)
					bad += fail(__LINE__, where + ": LED lamp not recognized");
			}
		}

		/* The exposure changes all the time, and the light goes on and off */
		for (const Camera &camera : kCameras) {
			FlickerDetector detector;
			auto wander = [](unsigned int n) { return 5.0 + 2.0 * sin(n / 9.0); };
			film(detector, camera, kScenes[0].second, { 100, 0.2 }, wander, 0, 80);
			if (detector.state() != State::Flickering)
				bad += fail(__LINE__, string(camera.name) + ": not with changing exposures");
			film(detector, camera, kScenes[0].second, { 100, 0 }, wander, 80, 160);
			if (detector.state() != State::Steady)
				bad += fail(__LINE__, string(camera.name) + ": light off not recognized");
			film(detector, camera, kScenes[0].second, { 100, 0.2 }, wander, 160, 200);
			if (detector.state() != State::Flickering)
				bad += fail(__LINE__, string(camera.name) + ": light on not recognized");
			/* Whole periods from now on: what is known stays */
			film(detector, camera, kScenes[0].second, { 100, 0.2 }, [](unsigned int) { return 10.0; }, 200, 400);
			if (detector.state() != State::Flickering)
				bad += fail(__LINE__, string(camera.name) + ": forgotten");
		}

		/* 60 Hz with 30 frames per second stands still: nothing to see */
		FlickerDetector detector;
		detector.setFrequency(120);
		film(detector, kCameras[0], kScenes[0].second, { 120, 0.3 }, [](unsigned int) { return 4.0; }, 0, 100);
		if (detector.state() != State::Unknown)
			bad += fail(__LINE__, "a statement about 60 Hz at 30 frames per second");
		detector.setFrequency(120);
		const Camera fps24{ "24 fps", 31.4, 1000.0 / 24.5, false };
		film(detector, fps24, kScenes[0].second, { 120, 0.3 }, [](unsigned int) { return 4.0; }, 0, 100);
		if (detector.state() != State::Flickering)
			bad += fail(__LINE__, "60 Hz not recognized");

		return bad;
	}

	int exposures()
	{
		const FlickerExposure::Limits limits{ 66.667, 1.0, 16.0 };
		int bad = 0;

		struct {
			double exposure, gain, newExposure, newGain;
		} cases[] = {
			{ 11.1, 4.6, 10, 5.106 },	/* rounded down */
			{ 16.7, 8, 20, 6.68 },		/* rounded up */
			{ 33.3, 10, 30, 11.1 },
			{ 66.7, 15.5, 60, 16 },		/* too little gain, but within the tolerance */
			{ 5, 2, 10, 1 },		/* one period at least, if the gain allows it */
			{ 5, 1.5, 5, 1.5 },		/* too bright for that */
			{ 16, 1.1, 10, 1.76 },		/* 20 ms would need a gain below 1 */
			{ 0.1, 1, 0.1, 1 },		/* sun */
			{ 10, 3, 10, 3 },
		};
		for (const auto &c : cases) {
			FlickerExposure flicker;
			double exposure = c.exposure, gain = c.gain;
			flicker.adjust(10, limits, exposure, gain);
			if (abs(exposure - c.newExposure) > 1e-6 || abs(gain - c.newGain) > 1e-3)
				bad += fail(__LINE__, to_string(c.exposure) + " ms x " + to_string(c.gain) + " became " +
							      to_string(exposure) + " ms x " + to_string(gain));
		}

		/* Far too little gain, frames too short for a period, no frequency */
		FlickerExposure flicker;
		double exposure = 14, gain = 15.9;
		if (flicker.adjust(10, limits, exposure, gain) || exposure != 14)
			bad += fail(__LINE__, "image got much darker");
		if (flicker.adjust(10, { 8, 1, 16 }, exposure, gain) || flicker.adjust(0, limits, exposure, gain))
			bad += fail(__LINE__, "adjusted without need");

		/* Around the middle it does not jump back and forth */
		flicker.reset();
		int jumps = 0;
		double last = 0;
		for (unsigned int i = 0; i < 100; i++) {
			exposure = 15 + 0.5 * sin(i * 1.7);
			gain = 4;
			flicker.adjust(10, limits, exposure, gain);
			jumps += i && exposure != last;
			last = exposure;
			if (abs(exposure * gain - 4 * (15 + 0.5 * sin(i * 1.7))) > 1e-6)
				bad += fail(__LINE__, "brightness changed");
		}
		if (jumps > 1)
			bad += fail(__LINE__, to_string(jumps) + " jumps");

		return bad;
	}

	int shortTets()
	{
		int bad = 0;
		auto check = [&](int line, double value, double expected) {
			if (abs(value - expected) > 1e-6)
				bad += fail(line, to_string(value) + " instead of " + to_string(expected));
		};

		check(__LINE__, flickerShortTet(4, 40, 10, 0.3), 10);	/* tube */
		check(__LINE__, flickerShortTet(4, 40, 10, 0.0), 4);	/* daylight */
		check(__LINE__, flickerShortTet(4, 40, 10, 0.05), 40 / (0.5 * 4 + 0.5 * 10));
		check(__LINE__, flickerShortTet(12, 40, 10, 0.3), 12);
		check(__LINE__, flickerShortTet(2, 6, 10, 0.3), 6);	/* never above the long one */
		check(__LINE__, flickerShortTet(0, 0, 10, 0.3), 0);

		return bad;
	}

	int zones()
	{
		int bad = 0;
		for (const char *zone : { "Europe/Berlin", "", "UTC", "Asia/Tokyo", "Africa/Cairo", "Australia/Sydney",
					  "America/Argentina/Ushuaia", "America/Montevideo", "Pacific/Auckland" })
			if (mainsFrequency(zone) != 50)
				bad += fail(__LINE__, string(zone) + " is not 50 Hz");
		for (const char *zone : { "America/New_York", "America/Sao_Paulo", "US/Pacific", "Asia/Seoul", "Asia/Taipei",
					  "Pacific/Honolulu" })
			if (mainsFrequency(zone) != 60)
				bad += fail(__LINE__, string(zone) + " is not 60 Hz");
		return bad;
	}

	int run() override
	{
		return detection() + exposures() + shortTets() + zones() ? TestFail : TestPass;
	}

private:
	mt19937 random_{ 1 };
};

TEST_REGISTER(FlickerTest)
