/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * Decisions on phase detection estimates (GafPd), with made up tuning data
 */

#include <cmath>
#include <iostream>

#include <libcamera/base/file.h>

#include "libcamera/internal/value_node.h"
#include "libcamera/internal/yaml_parser.h"

#include "../src/ipa/softisp/algorithms/gaf_pd.h"

#include "test.h"

#include <stdlib.h>
#include <unistd.h>

using namespace std;
using namespace libcamera;
using ipa::softisp::algorithms::GafPd;

#define CHECK(cond)                                                          \
	do {                                                                 \
		if (!(cond)) {                                               \
			cerr << __LINE__ << ": " << #cond << " failed" << endl; \
			return TestFail;                                     \
		}                                                            \
	} while (0)

static const char *tuning = R"(
confidenceMin: 300
confidenceMax: 700
skipFineConfidence: 700
weight: 0.5
inFocus: 10
trigger: 5
triggerCount: 1
stableRange: 20
stableTime: 60
maxNoMove: 4
fineStep: 3
noiseGain: [ 1, 3 ]
noiseFactor: [ 1.0, 2.0 ]
dofPosition: [ 50, 100 ]
dofFactor: [ 1.5, 1.0 ]
rateSteps: [ 15, 16, 100 ]
rate: [ 1.0, 0.7, 0.9 ]
fineConfidence: [ 300, 700 ]
fineFactor: [ 2.0, 1.0 ]
)";

class GafPdTest : public Test
{
protected:
	std::unique_ptr<ValueNode> parse(const string &text)
	{
		char name[] = "/tmp/gaf_pd.XXXXXX";
		int fd = mkstemp(name);
		if (fd < 0)
			return nullptr;
		bool ok = write(fd, text.data(), text.size()) == static_cast<ssize_t>(text.size());
		close(fd);

		File file(name);
		std::unique_ptr<ValueNode> data;
		if (ok && file.open(File::OpenModeFlag::ReadOnly))
			data = YamlParser::parse(file);
		unlink(name);
		return data;
	}

	int run() override
	{
		using A = GafPd::Action;
		std::unique_ptr<ValueNode> data = parse(tuning);
		CHECK(data);
		GafPd pd;
		CHECK(!pd.enabled() && !pd.init(*data) && pd.enabled());

		/* Incomplete and inconsistent tuning data is refused */
		GafPd bad;
		std::unique_ptr<ValueNode> less = parse("confidenceMin: 300\n");
		CHECK(less && bad.init(*less) < 0 && !bad.enabled());
		std::unique_ptr<ValueNode> table = parse(string(tuning) + "maxMoves: 3\n");
		CHECK(table && !bad.init(*table));

		/* A perfect sensor: converges from both sides, never past the target */
		for (int target : { 40, 150, 290 }) {
			for (int start : { 30, 160, 300 }) {
				pd.reset();
				int pos = start;
				GafPd::Result r{};
				unsigned int n = 0;
				do {
					r = pd.search({ double(target - pos), 900, pos, 1.0 });
					CHECK(r.action == A::Move || r.action == A::Focused);
					CHECK((r.target - target) * (start - target) >= 0);
					pos = r.target;
				} while (r.action == A::Move && ++n < 20);
				CHECK(r.action == A::Focused);
				CHECK(abs(pos - target) <= 10);
			}
		}

		/* Medium confidence needs three estimates and a fine scan */
		pd.reset();
		CHECK(pd.search({ 4, 500, 200, 1.0 }).action == A::Hold);
		CHECK(pd.search({ 4, 500, 200, 1.0 }).action == A::Hold);
		GafPd::Result fine = pd.search({ 4, 500, 200, 1.0 });
		CHECK(fine.action == A::FineScan);
		CHECK(fine.step == 4);		/* 3 x 1.5, by confidence */
		/* ... wider with more noise */
		CHECK(pd.search({ 4, 500, 200, 3.0 }).step == 6);

		/* One bad estimate starts the count again */
		pd.reset();
		CHECK(pd.search({ 4, 500, 200, 1.0 }).action == A::Hold);
		CHECK(pd.search({ 4, 500, 200, 1.0 }).action == A::Hold);
		CHECK(pd.search({ 4, 100, 200, 1.0 }).action == A::Hold);
		CHECK(pd.search({ 4, 500, 200, 1.0 }).action == A::GiveUp);

		/* No confidence at all: hold, then give up */
		pd.reset();
		for (unsigned int i = 0; i < 3; i++)
			CHECK(pd.search({ 0, 0, 200, 1.0 }).action == A::Hold);
		CHECK(pd.search({ 0, 0, 200, 1.0 }).action == A::GiveUp);

		/* The defocus does not follow the lens */
		pd.reset();
		int pos = 200;
		unsigned int n = 0;
		GafPd::Result r{};
		while ((r = pd.search({ 60, 900, pos, 1.0 })).action == A::Move && n++ < 50)
			pos = r.target;
		CHECK(r.action == A::GiveUp && n == 12);

		/* Focused: small errors and single outliers do not start a search */
		pd.reset();
		for (unsigned int i = 0; i < 20; i++)
			CHECK(!pd.defocused({ i % 2 ? 4.0 : -4.0, 900, 200, 1.0 }, 66));
		CHECK(pd.focused());
		CHECK(!pd.defocused({ 40, 200, 200, 1.0 }, 66));
		CHECK(!pd.focused());
		CHECK(!pd.defocused({ 0, 900, 200, 1.0 }, 66));
		CHECK(pd.focused());
		/* A lasting one does */
		n = 0;
		while (!pd.defocused({ 30, 900, 200, 1.0 }, 66) && ++n < 10)
			;
		CHECK(n >= 1 && n <= 4);
		CHECK(!pd.focused());
		/* The threshold follows the depth of field: 5 x 1.5 at position 50 */
		pd.reset();
		for (unsigned int i = 0; i < 20; i++)
			CHECK(!pd.defocused({ 7, 900, 50, 1.0 }, 66));
		pd.reset();
		n = 0;
		while (!pd.defocused({ 7, 900, 200, 1.0 }, 66) && ++n < 10)
			;
		CHECK(n < 10);

		/*
		 * A constant defocus at the contrast peak does not start the next
		 * search, a change of it does. One that is too large counts.
		 */
		pd.reset(true);
		for (unsigned int i = 0; i < 20; i++)
			CHECK(!pd.defocused({ 13, 500, 200, 1.0 }, 66));
		n = 0;
		while (!pd.defocused({ 13 + 12, 900, 200, 1.0 }, 66) && ++n < 10)
			;
		CHECK(n < 10);
		pd.reset(true);
		n = 0;
		while (!pd.defocused({ 30, 900, 200, 1.0 }, 66) && ++n < 12)
			;
		CHECK(n >= 3 && n < 12);
		/* Not after a search that ended at the PD target */
		pd.reset();
		n = 0;
		while (!pd.defocused({ 13, 900, 200, 1.0 }, 66) && ++n < 10)
			;
		CHECK(n < 10);

		return TestPass;
	}
};

TEST_REGISTER(GafPdTest)
