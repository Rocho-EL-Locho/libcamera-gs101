/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * The place the application wants focus and exposure measured at, e.g. where
 * the user tapped (Pixel 6 port, local)
 *
 * The application sets AfMetering to AfMeteringWindows and one or more
 * AfWindows, in pixels of the ScalerCropMaximum property; AfMeteringAuto
 * goes back to the whole picture. libcamera has no such control for the
 * exposure. Android's camera applications always set both to the same place,
 * so the windows apply to the exposure as well, also with a fixed focus.
 */

#include "metering_region.h"

#include <algorithm>
#include <cmath>
#include <tuple>
#include <utility>

#include <libcamera/control_ids.h>

namespace libcamera {

namespace ipa::softisp::algorithms {

namespace {

/*
 * Smallest focus window in zones of the grid. The filters of the focus value
 * need some picture, and hands are not that still.
 */
constexpr unsigned int kMinZones = 3;

std::pair<float, float> grow(float from, float to, float factor)
{
	const float more = (to - from) * (factor - 1.0f) / 2;
	return { std::max(from - more, 0.0f), std::min(to + more, 1.0f) };
}

std::pair<float, float> widen(float from, float to, float least)
{
	const float size = std::clamp(to - from, least, 1.0f);
	const float start = std::clamp((from + to - size) / 2, 0.0f, 1.0f - size);
	return { start, start + size };
}

/* The size stays, at the edge the window moves */
std::pair<uint8_t, uint8_t> zones(float from, float to, unsigned int grid)
{
	const unsigned int size = std::clamp<long>(std::lround((to - from) * grid), kMinZones, grid);
	const long first = std::lround((from + to) / 2 * grid - size / 2.0f);
	const unsigned int start = std::clamp<long>(first, 0, grid - size);
	return { start, start + size };
}

} /* namespace */

Region Region::grown(float factor) const
{
	const auto [left, right] = grow(x0, x1, factor);
	const auto [top, bottom] = grow(y0, y1, factor);
	return { left, top, right, bottom };
}

Region Region::atLeast(float width, float height) const
{
	const auto [left, right] = widen(x0, x1, width);
	const auto [top, bottom] = widen(y0, y1, height);
	return { left, top, right, bottom };
}

/* The maximum of AfWindows tells the application what the windows refer to */
void MeteringRegion::addControls(ControlInfoMap::Map &map, const Rectangle &crop)
{
	map[&controls::AfMetering] =
		ControlInfo(controls::AfMeteringValues, controls::AfMeteringAuto);
	map[&controls::AfWindows] = ControlInfo(Rectangle{}, crop, Rectangle{});
}

/* A new session starts without a region */
void MeteringRegion::configure(const Rectangle &crop)
{
	crop_ = crop;
	windows_ = false;
	window_.reset();
	region_.reset();
}

/* True if the region changes, or if the application asks for the same one again */
bool MeteringRegion::update(const ControlList &controls)
{
	const auto metering = controls.get(controls::AfMetering);
	const auto windows = controls.get(controls::AfWindows);

	if (!metering && !windows)
		return false;

	if (metering)
		windows_ = *metering == controls::AfMeteringWindows;

	if (windows) {
		window_.reset();
		std::optional<Rectangle> box;
		for (const Rectangle &w : *windows) {
			const Rectangle inside = w.boundedTo(crop_);
			if (inside.isNull() || !inside.width || !inside.height)
				continue;
			if (!box) {
				box = inside;
				continue;
			}
			const int left = std::min(box->x, inside.x);
			const int top = std::min(box->y, inside.y);
			const int right = std::max(box->x + static_cast<int>(box->width),
						   inside.x + static_cast<int>(inside.width));
			const int bottom = std::max(box->y + static_cast<int>(box->height),
						    inside.y + static_cast<int>(inside.height));
			box = Rectangle(left, top, right - left, bottom - top);
		}
		if (box)
			window_ = Region{
				static_cast<float>(box->x - crop_.x) / crop_.width,
				static_cast<float>(box->y - crop_.y) / crop_.height,
				static_cast<float>(box->x - crop_.x + static_cast<int>(box->width)) / crop_.width,
				static_cast<float>(box->y - crop_.y + static_cast<int>(box->height)) / crop_.height,
			};
	}

	const std::optional<Region> before = region_;
	region_ = windows_ ? window_ : std::nullopt;

	return region_ != before || (region_ && windows);
}

/* Focus window in zones of the grid; without a region the default */
SwIspStats::AfWindow MeteringRegion::afWindow(const std::optional<Region> &region)
{
	SwIspStats::AfWindow w;
	if (!region)
		return w;

	std::tie(w.x0, w.x1) = zones(region->x0, region->x1, SwIspStats::kAfGridWidth);
	std::tie(w.y0, w.y1) = zones(region->y0, region->y1, SwIspStats::kAfGridHeight);
	return w;
}

} /* namespace ipa::softisp::algorithms */

} /* namespace libcamera */
