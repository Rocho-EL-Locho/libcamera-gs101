/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * Exposure for an image with flash (FlashMeter), with a simulated scene
 */

#include <cmath>
#include <iostream>

#include "../src/ipa/softisp/algorithms/flash_meter.h"

#include "test.h"

using namespace std;
using libcamera::ipa::softisp::algorithms::FlashMeter;

class FlashMeterTest : public Test
{
protected:
	static bool near(double a, double b)
	{
		return abs(a - b) <= 1e-6 * abs(b);
	}

	/* Levels of blocks with the given ambient and pre-flash light */
	static vector<double> image(const vector<double> &ambient, const vector<double> &pre,
				    double tet)
	{
		vector<double> out(ambient.size());
		for (size_t i = 0; i < out.size(); i++)
			out[i] = (ambient[i] + pre[i]) * tet;
		return out;
	}

	int check(int line, bool ok)
	{
		if (!ok)
			cerr << "Line " << line << " failed" << endl;
		return ok ? 0 : 1;
	}

	int run() override
	{
		const FlashMeter::Tuning tuning{ 130.0, 5.0, 1.5, 0.7 };
		const vector<double> none(4, 0.0);
		FlashMeter meter;
		int bad = 0;

		/* The main flash gives the target level on an even scene */
		vector<double> ambient(4, 0.5), pre(4, 2.0);
		meter.setAmbient(image(ambient, none, 40.0), 40.0);
		double tet = meter.flashTet(image(ambient, pre, 10.0), 10.0, tuning);
		bad += check(__LINE__, near((0.5 + 5.0 * 2.0) * tet, 130.0));

		/* Independent of the exposures of the two measurements */
		meter.setAmbient(image(ambient, none, 7.0), 7.0);
		bad += check(__LINE__, near(meter.flashTet(image(ambient, pre, 3.0), 3.0, tuning), tet));

		/* Out of reach of the flash: exposed for the ambient light */
		bad += check(__LINE__, near(meter.flashTet(image(ambient, none, 9.0), 9.0, tuning),
					    130.0 / 0.5));

		/* A lit subject counts more than the background */
		pre = { 2.0, 0.0, 0.0, 0.0 };
		meter.setAmbient(image(ambient, none, 40.0), 40.0);
		tet = meter.flashTet(image(ambient, pre, 10.0), 10.0, tuning);
		bad += check(__LINE__, near(tet, 130.0 / (0.7 * 10.5 + 0.3 * 0.5)));

		/* Darker with the LED (the scene has changed): never negative */
		tet = meter.flashTet(image({ 0.1, 0.1, 0.1, 0.1 }, none, 10.0), 10.0, tuning);
		bad += check(__LINE__, near(tet, 130.0 / 0.5));

		/* Nothing to measure */
		bad += check(__LINE__, meter.flashTet({}, 10.0, tuning) == 0.0);
		meter.setAmbient(none, 10.0);
		bad += check(__LINE__, meter.flashTet(none, 10.0, tuning) == 0.0);

		return bad ? TestFail : TestPass;
	}
};

TEST_REGISTER(FlashMeterTest)
