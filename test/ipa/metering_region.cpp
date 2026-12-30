/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * Focus window from the AfMetering and AfWindows controls, and the autofocus
 * of the Pixel 6 with it: a near object at the left before a far background
 */

#include <cmath>
#include <iostream>
#include <memory>
#include <span>
#include <vector>

#include <libcamera/control_ids.h>

#include "libcamera/internal/yaml_parser.h"

#include "../src/ipa/softisp/algorithms/af.h"
#include "../src/ipa/softisp/algorithms/metering_region.h"
#include "../src/ipa/softisp/ipa_context.h"

#include "test.h"

using namespace std;
using namespace libcamera;
using namespace libcamera::ipa::softisp;
using algorithms::MeteringRegion;

#define CHECK(condition) \
	do { \
		if (!(condition)) { \
			cerr << "Line " << __LINE__ << ": " #condition << endl; \
			bad_++; \
		} \
	} while (0)

class MeteringRegionTest : public Test
{
protected:
	static ControlList windows(const vector<Rectangle> &w, int32_t metering = controls::AfMeteringWindows)
	{
		ControlList list(controls::controls);
		list.set(controls::AfMetering, metering);
		if (!w.empty())
			list.set(controls::AfWindows, std::span<const Rectangle>(w));
		return list;
	}

	void controlsToWindow()
	{
		const Rectangle crop(8, 16, 4000, 3000);
		MeteringRegion m;
		m.configure(crop);
		auto is = [&](unsigned int x0, unsigned int x1, unsigned int y0, unsigned int y1) {
			const SwIspStats::AfWindow w = MeteringRegion::afWindow(m.region());
			if (w.x0 == x0 && w.x1 == x1 && w.y0 == y0 && w.y1 == y1)
				return true;
			cerr << "Window " << +w.x0 << "-" << +w.x1 << " x " << +w.y0 << "-" << +w.y1 << endl;
			return false;
		};

		/* Without a request the middle third, as before */
		CHECK(!m.update(ControlList(controls::controls)) && !m.region() && is(5, 11, 4, 8));
		/* Windows only count with AfMeteringWindows */
		ControlList only(controls::controls);
		const Rectangle right(3008, 1016, 1000, 1000);
		only.set(controls::AfWindows, std::span<const Rectangle>(&right, 1));
		CHECK(!m.update(only) && !m.region());
		CHECK(m.update(windows({})) && m.region() && is(12, 16, 4, 8));
		CHECK(abs(m.region()->x0 - 0.75) < 1e-6 && abs(m.region()->x1 - 1) < 1e-6 && abs(m.region()->y0 - 1.0 / 3) < 1e-6);
		/* The same request again: the user tapped again */
		CHECK(m.update(windows({ right })));
		CHECK(!m.update(windows({})));
		/* Small ones grow to three zones, at the edges they stay inside */
		CHECK(m.update(windows({ { 8, 16, 1, 1 } })) && is(0, 3, 0, 3));
		CHECK(m.update(windows({ { 4007, 3015, 1, 1 } })) && is(13, 16, 9, 12));
		CHECK(m.update(windows({ { 2008, 1516, 1, 1 } })) && is(7, 10, 5, 8));
		/* Several: all of them; outside of the picture: cut off or ignored */
		CHECK(m.update(windows({ { 8, 16, 500, 500 }, { 2008, 1516, 1000, 750 } })) && is(0, 12, 0, 9));
		CHECK(m.update(windows({ { 3508, 16, 9000, 1500 }, { 9000, 9000, 10, 10 } })) && is(13, 16, 0, 6));
		CHECK(m.update(windows({ { 9000, 9000, 10, 10 } })) && !m.region() && is(5, 11, 4, 8));
		/* The whole picture */
		CHECK(m.update(windows({ crop })) && is(0, 16, 0, 12));
		/* Back */
		CHECK(m.update(windows({}, controls::AfMeteringAuto)) && !m.region() && is(5, 11, 4, 8));
		CHECK(!m.update(windows({}, controls::AfMeteringAuto)));
		/* A new session starts without a region */
		m.update(windows({ right }));
		m.configure(crop);
		CHECK(!m.region());

		const algorithms::Region r{ 0.0f, 0.4f, 0.2f, 0.6f };
		const algorithms::Region g = r.grown(1.5);
		CHECK(abs(g.x0) < 1e-6 && abs(g.x1 - 0.25) < 1e-6 && abs(g.y0 - 0.35) < 1e-6 && abs(g.y1 - 0.65) < 1e-6);
		/* The phase detection needs a minimum, also in the corners */
		const algorithms::Region c = algorithms::Region{ 0.9f, 0.0f, 1.0f, 0.1f }.atLeast(0.25f, 0.25f);
		CHECK(abs(c.x0 - 0.75) < 1e-6 && abs(c.x1 - 1) < 1e-6 && abs(c.y0) < 1e-6 && abs(c.y1 - 0.25) < 1e-6);
		const algorithms::Region m2 = r.atLeast(0.1f, 0.3f);
		CHECK(abs(m2.x1 - 0.2) < 1e-6 && abs(m2.y0 - 0.35) < 1e-6 && abs(m2.y1 - 0.65) < 1e-6);
	}

	/* One frame: the scene as the lens sees it at its current position */
	void film(unsigned int frames)
	{
		for (unsigned int i = 0; i < frames; i++, frame_++) {
			IPAFrameContext frameContext{};
			frameContext.sensor = { 1000, 1.0, 1.0, 100 };
			ControlList metadata(controls::controls);
			DebayerParams params;
			af_->prepare(*context_, frame_, frameContext, &params);

			auto stats = make_unique<SwIspStats>();
			*stats = {};
			stats->valid = stats->aeValid = true;
			/* The statistics come one frame later than the window */
			stats->afWindow = window_;
			window_ = params.afWindow;
			const double lens = context_->activeState.lens.position;
			for (unsigned int y = stats->afWindow.y0; y < stats->afWindow.y1; y++) {
				for (unsigned int x = stats->afWindow.x0; x < stats->afWindow.x1; x++) {
					const double away = (lens - (x < nearUntil_ ? kNear : kFar)) / 250;
					const unsigned int z = y * SwIspStats::kAfGridWidth + x;
					stats->afSharp[z] = 1000 * (20 + 400 / (1 + away * away));
					stats->afCount[z] = 1000;
				}
			}
			stats->thumbSum[1].fill(100);
			stats->thumbCount.fill(1);

			af_->process(*context_, frame_, frameContext, stats.get(), metadata);
			state_ = metadata.get(controls::AfState).value_or(-1);
		}
	}

	void request(const ControlList &list)
	{
		IPAFrameContext frameContext{};
		af_->queueRequest(*context_, frame_, frameContext, list);
	}

	bool focused(double lens) const
	{
		if (state_ == controls::AfStateFocused && abs(context_->activeState.lens.position - lens) < 60)
			return true;
		cerr << "State " << state_ << ", lens at " << context_->activeState.lens.position << endl;
		return false;
	}

	void focusThere()
	{
		context_ = make_unique<IPAContext>(16);
		context_->sensorInfo.analogCrop = Rectangle(0, 0, 4000, 3000);
		auto &lens = context_->configuration.lens;
		lens.present = true;
		lens.min = 0;
		lens.max = 4095;
		context_->activeState = {};
		af_ = make_unique<algorithms::Af>();
		CHECK(!af_->init(*context_, ValueNode()) && !af_->configure(*context_, {}));
		CHECK(context_->ctrlMap.count(&controls::AfWindows) && context_->ctrlMap.count(&controls::AfMetering));

		/* The middle shows the background */
		film(60);
		CHECK(focused(kFar));
		/* Tap on the near object */
		const ControlList tap = windows({ { 200, 1200, 600, 600 } });
		request(tap);
		film(3);
		CHECK(state_ == controls::AfStateScanning);
		film(60);
		CHECK(focused(kNear));
		/* The place back to the middle: stays, nothing has changed */
		const double before = context_->activeState.lens.position;
		request(windows({}, controls::AfMeteringAuto));
		film(60);
		CHECK(focused(kNear) && context_->activeState.lens.position == before);
		/* The near object moves into the middle, then away: follows as always */
		nearUntil_ = 16;
		film(80);
		nearUntil_ = 0;
		film(80);
		CHECK(focused(kFar));
		nearUntil_ = 5;

		/* An application that has the focus: only the trigger starts the search */
		ControlList manual = tap;
		manual.set(controls::AfMode, controls::AfModeAuto);
		request(manual);
		film(30);
		CHECK(state_ == controls::AfStateIdle && abs(context_->activeState.lens.position - kFar) < 60);
		ControlList trigger(controls::controls);
		trigger.set(controls::AfTrigger, controls::AfTriggerStart);
		request(trigger);
		film(60);
		CHECK(focused(kNear));
	}

	int run() override
	{
		controlsToWindow();
		focusThere();
		return bad_ ? TestFail : TestPass;
	}

private:
	/* Codes of the lens at which each is in focus */
	static constexpr double kNear = 2900;
	static constexpr double kFar = 1100;

	unique_ptr<IPAContext> context_;
	unique_ptr<algorithms::Af> af_;
	SwIspStats::AfWindow window_;
	unsigned int nearUntil_ = 5;		/* zones of the near object from the left */
	uint32_t frame_ = 0;
	int32_t state_ = -1;
	unsigned int bad_ = 0;
};

TEST_REGISTER(MeteringRegionTest)
