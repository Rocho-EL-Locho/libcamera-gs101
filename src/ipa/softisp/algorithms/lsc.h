/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Lens shading correction
 */

#pragma once

#include <vector>

#include <libcamera/geometry.h>

#include "algorithm.h"

namespace libcamera {

namespace ipa::softisp::algorithms {

class Lsc : public Algorithm
{
public:
	Lsc() = default;
	~Lsc() = default;

	int init(IPAContext &context, const ValueNode &tuningData) override;
	int configure(IPAContext &context, const IPAConfigInfo &configInfo) override;
	void prepare(IPAContext &context,
		     const uint32_t frame,
		     IPAFrameContext &frameContext,
		     DebayerParams *params) override;

private:
	struct Table {
		unsigned int ct;
		std::vector<RGB<float>> gains;
	};

	static RGB<float> sample(const Table &table, const Size &grid,
				 double x, double y);

	/* Tables over the full pixel array, sorted by colour temperature */
	Size grid_;
	std::vector<Table> tables_;
	/* The same tables resampled to the grid over the sensor output frame */
	std::vector<Table> frameTables_;

	double gainFadeStart_;
	double gainFadeEnd_;

	bool update_ = true;
	unsigned int lastCt_ = 0;
	float lastStrength_ = 0.0f;
	uint32_t sequence_ = 0;
};

} /* namespace ipa::softisp::algorithms */

} /* namespace libcamera */
