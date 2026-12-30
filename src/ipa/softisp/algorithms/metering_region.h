/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * The place the application wants focus and exposure measured at, e.g. where
 * the user tapped (Pixel 6 port, local)
 */

#pragma once

#include <optional>

#include <libcamera/controls.h>
#include <libcamera/geometry.h>

#include "libcamera/internal/software_isp/swisp_stats.h"

namespace libcamera {

namespace ipa::softisp::algorithms {

/* Part of the picture, 0 to 1 from the top left */
struct Region {
	float x0;
	float y0;
	float x1;
	float y1;

	bool operator==(const Region &other) const
	{
		return x0 == other.x0 && y0 == other.y0 && x1 == other.x1 && y1 == other.y1;
	}

	/* Larger around the same centre; cut off at the edges of the picture */
	Region grown(float factor) const;
	/* At least that large; at the edges it moves instead */
	Region atLeast(float width, float height) const;
};

class MeteringRegion
{
public:
	static void addControls(ControlInfoMap::Map &map, const Rectangle &crop);

	void configure(const Rectangle &crop);
	bool update(const ControlList &controls);

	const std::optional<Region> &region() const { return region_; }

	static SwIspStats::AfWindow afWindow(const std::optional<Region> &region);

private:
	Rectangle crop_;
	bool windows_ = false;
	std::optional<Region> window_;
	std::optional<Region> region_;
};

} /* namespace ipa::softisp::algorithms */

} /* namespace libcamera */
