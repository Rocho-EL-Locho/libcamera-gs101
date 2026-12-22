/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * Smoothing of the exposures for the tone mapping (TetFilter)
 */

#include <cmath>
#include <iostream>

#include "../src/ipa/softisp/algorithms/tet_filter.h"

#include "test.h"

using namespace std;
using libcamera::ipa::softisp::algorithms::TetFilter;

class TetFilterTest : public Test
{
protected:
	int check(int line, double value, double expected)
	{
		if (abs(value - expected) <= 1e-9 * abs(expected))
			return 0;
		cerr << "Line " << line << ": " << value << " instead of " << expected << endl;
		return 1;
	}

	int run() override
	{
		TetFilter filter;
		int bad = 0;

		if (filter.enabled())
			return TestFail;
		filter.setStrength(0.5);
		if (!filter.enabled())
			return TestFail;

		/* The first values count as they are, and stay if nothing changes */
		bad += check(__LINE__, filter.hdrRatio(10, 30, 10, 1), 3);
		bad += check(__LINE__, filter.hdrRatio(10, 30, 10, 1), 3);

		/* Half of the way in the log domain with every frame */
		bad += check(__LINE__, filter.hdrRatio(10, 120, 10, 1), 6);
		bad += check(__LINE__, filter.hdrRatio(10, 120, 10, 1), 3 * pow(4, 0.75));

		/* Two frames at once are the same as one after the other */
		filter.reset();
		filter.hdrRatio(10, 30, 10, 1);
		bad += check(__LINE__, filter.hdrRatio(10, 120, 10, 2), 3 * pow(4, 0.75));

		/* A frame brighter than the short TET leaves less to brighten */
		filter.reset();
		bad += check(__LINE__, filter.hdrRatio(10, 40, 20, 1), 2);
		filter.reset();
		bad += check(__LINE__, filter.hdrRatio(10, 40, 80, 1), 1);

		/* Nothing known: no tone mapping, and a new start afterwards */
		bad += check(__LINE__, filter.hdrRatio(0, 0, 10, 1), 1);
		bad += check(__LINE__, filter.hdrRatio(5, 20, 5, 1), 4);

		/* The long TET is never below the short one */
		filter.reset();
		bad += check(__LINE__, filter.hdrRatio(10, 8, 5, 1), 1);

		return bad ? TestFail : TestPass;
	}
};

TEST_REGISTER(TetFilterTest)
