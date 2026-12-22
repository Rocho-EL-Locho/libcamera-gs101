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
	static constexpr unsigned int kWidth = 6, kHeight = 5;
	using Image = vector<double>;

	/* Levels of blocks with the given ambient and pre-flash light */
	static Image image(const Image &ambient, const Image &pre, double tet)
	{
		Image out(ambient.size());
		for (size_t i = 0; i < out.size(); i++)
			out[i] = (ambient[i] + pre[i]) * tet;
		return out;
	}

	/* A value inside of a box, another one outside */
	static Image box(unsigned int x0, unsigned int y0, unsigned int x1, unsigned int y1,
			 double inside, double outside = 0.0)
	{
		Image out(kWidth * kHeight, outside);
		for (unsigned int y = y0; y <= y1; y++)
			for (unsigned int x = x0; x <= x1; x++)
				out[y * kWidth + x] = inside;
		return out;
	}

	int check(int line, double value, double expected)
	{
		if (abs(value - expected) <= 1e-6 * abs(expected))
			return 0;
		cerr << "Line " << line << ": " << value << " instead of " << expected << endl;
		return 1;
	}

	int run() override
	{
		const FlashMeter::Tuning tuning{ 130.0, 5.0, 1.5, 0.7, 0.0, 900.0 };
		const Image none(kWidth * kHeight, 0.0), even(kWidth * kHeight, 0.5);
		FlashMeter meter;
		int bad = 0;

		/* The main flash gives the target level on an even scene */
		Image pre(kWidth * kHeight, 2.0);
		meter.setAmbient(image(even, none, 40.0), kWidth, 40.0);
		const double tet = meter.flashTet(image(even, pre, 10.0), 10.0, tuning);
		bad += check(__LINE__, (0.5 + 5.0 * 2.0) * tet, 130.0);

		/* Independent of the exposures of the two measurements */
		meter.setAmbient(image(even, none, 7.0), kWidth, 7.0);
		bad += check(__LINE__, meter.flashTet(image(even, pre, 3.0), 3.0, tuning), tet);

		/* Out of reach of the flash, or darker with it: the exposure stays */
		bad += check(__LINE__, meter.flashTet(image(even, none, 9.0), 9.0, tuning), 7.0);
		bad += check(__LINE__, meter.flashTet(Image(kWidth * kHeight, 1.0), 10.0, tuning), 7.0);

		/* A lit subject counts more than the background */
		pre = box(2, 1, 3, 3, 2.0);
		bad += check(__LINE__, meter.flashTet(image(even, pre, 10.0), 10.0, tuning),
			     130.0 / (0.5 + 5.0 * 0.7 * 2.0));

		/* The first row and column do not make a region */
		const Image border = image(even, box(0, 0, 0, 4, 2.0), 10.0);
		bad += check(__LINE__, meter.flashTet(border, 10.0, tuning),
			     130.0 / (0.5 + 5.0 * 2.0 / kWidth));

		/*
		 * Bounding box of an L of three blocks, the fourth one unlit. Two
		 * regions count by their size.
		 */
		pre = box(2, 1, 3, 2, 2.0);
		pre[2 * kWidth + 3] = 0.0;
		bad += check(__LINE__, meter.flashTet(image(even, pre, 10.0), 10.0, tuning),
			     130.0 / (0.5 + 5.0 * 0.7 * 1.5));
		pre[4 * kWidth + 5] = 7.0;
		bad += check(__LINE__, meter.flashTet(image(even, pre, 10.0), 10.0, tuning),
			     130.0 / (0.5 + 5.0 * 0.7 * (4 * 1.5 + 7.0) / 5));

		/* Saturated blocks do not count, unless there is nothing else */
		pre = box(2, 1, 3, 1, 2.0);
		pre[1 * kWidth + 3] = 200.0;
		bad += check(__LINE__, meter.flashTet(image(even, pre, 10.0), 10.0, tuning),
			     130.0 / (0.5 + 5.0 * 0.7 * 2.0));
		pre[1 * kWidth + 2] = 200.0;
		bad += check(__LINE__, meter.flashTet(image(even, pre, 10.0), 10.0, tuning),
			     130.0 / (0.5 + 5.0 * 0.7 * 200.0));

		/* Weight by distance from the centre: 1 - 0.5 (corner) and 1 (centre) */
		FlashMeter::Tuning centred = tuning;
		centred.centreWeight = 0.5;
		pre = box(2, 1, 3, 2, 2.0);
		pre[2 * kWidth + 3] = 8.0;
		const double side = 1.0 - 0.5 * 0.5 / M_SQRT1_2;
		bad += check(__LINE__, meter.flashTet(image(even, pre, 10.0), 10.0, centred),
			     130.0 / (0.5 + 5.0 * 0.7 * (0.5 * 2.0 + 2 * side * 2.0 + 8.0) /
						    (0.5 + 2 * side + 1.0)));

		/* Nothing to measure */
		bad += check(__LINE__, meter.flashTet({}, 10.0, tuning), 0.0);
		meter.setAmbient(none, kWidth, 10.0);
		bad += check(__LINE__, meter.flashTet(none, 10.0, tuning), 0.0);

		return bad ? TestFail : TestPass;
	}
};

TEST_REGISTER(FlashMeterTest)
