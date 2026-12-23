/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Optical image stabilizer of a camera (Pixel 6 port, local)
 *
 * The LC898128 next to the S5KGN1 works on its own, it only has to know the
 * operating mode and the focus position. Its driver has private controls for
 * both, as V4L2 has no standard ones. Like in the camera HAL of the Pixel 6 the
 * mode is set before the sensor starts, the focus position follows every
 * movement of the lens, and the stabilizer goes to standby after the sensor has
 * stopped.
 *
 * The driver switches the stabilizer off when nobody has the device open any
 * more, for applications that crash. Services keep a camera open for as long as
 * they run, so only open the device while the camera is running.
 */

#include "stabilizer.h"

#include <map>
#include <string>

#include <linux/v4l2-controls.h>

#include <libcamera/base/log.h>

#include <libcamera/control_ids.h>

#include "libcamera/internal/camera_sensor.h"
#include "libcamera/internal/media_device.h"
#include "libcamera/internal/media_object.h"
#include "libcamera/internal/v4l2_subdevice.h"

namespace libcamera {

LOG_DECLARE_CATEGORY(SimplePipeline)

/* Private controls of the lc898128 driver */
static constexpr uint32_t kCidMode = V4L2_CID_USER_BASE + 0x1f00;
static constexpr uint32_t kCidFocus = V4L2_CID_USER_BASE + 0x1f01;

/* Entries of the mode control */
enum : int32_t {
	kStandby = 0,
	kOff = 1,
	kStill = 2,
	kMovie = 3,
};

/*
 * The media graph does not tell which sensor the stabilizer belongs to: list
 * the pairs, sensor model and driver of the stabilizer.
 */
static const std::map<std::string, std::string> kStabilizers = {
	{ "s5kgn1", "lc898128 " },
};

Stabilizer::Stabilizer(const MediaEntity *entity)
	: entity_(entity), mode_(controls::draft::OpticalStabilizationModeStill)
{
}

/* Closing the device puts the stabilizer into standby */
Stabilizer::~Stabilizer() = default;

/* The camera works without, so a missing stabilizer is not an error */
std::unique_ptr<Stabilizer> Stabilizer::create(const CameraSensor *sensor)
{
	const auto it = kStabilizers.find(sensor->model());
	if (it == kStabilizers.end())
		return nullptr;

	for (const MediaEntity *entity : sensor->entity()->device()->entities()) {
		if (entity->name().compare(0, it->second.size(), it->second))
			continue;

		V4L2Subdevice subdev(entity);
		if (subdev.open() < 0)
			return nullptr;
		if (!subdev.controls().count(kCidMode) || !subdev.controls().count(kCidFocus)) {
			LOG(SimplePipeline, Warning)
				<< "Unknown controls of stabilizer " << entity->name();
			return nullptr;
		}

		LOG(SimplePipeline, Info) << "Using stabilizer " << entity->name();
		return std::unique_ptr<Stabilizer>(new Stabilizer(entity));
	}

	return nullptr;
}

void Stabilizer::set(uint32_t id, int32_t value)
{
	ControlList ctrls(subdev_->controls());
	ctrls.set(id, value);
	if (subdev_->setControls(&ctrls))
		LOG(SimplePipeline, Warning) << "Stabilizer control " << utils::hex(id)
					     << " = " << value << " failed";
}

void Stabilizer::start()
{
	if (subdev_)
		return;

	subdev_ = std::make_unique<V4L2Subdevice>(entity_);
	if (subdev_->open() < 0) {
		LOG(SimplePipeline, Warning) << "Can't open stabilizer " << entity_->name();
		subdev_.reset();
		return;
	}

	if (focus_ >= 0)
		set(kCidFocus, focus_);
	setMode(mode_);
}

void Stabilizer::stop()
{
	mode_ = controls::draft::OpticalStabilizationModeStill;
	if (!subdev_)
		return;

	set(kCidMode, kStandby);
	subdev_.reset();
}

void Stabilizer::setMode(int32_t mode)
{
	mode_ = mode;
	if (!subdev_)
		return;

	switch (mode) {
	case controls::draft::OpticalStabilizationModeOff:
		set(kCidMode, kOff);
		break;
	case controls::draft::OpticalStabilizationModeMovie:
		set(kCidMode, kMovie);
		break;
	default:
		set(kCidMode, kStill);
		break;
	}
}

void Stabilizer::setFocus(int32_t position)
{
	if (position == focus_)
		return;

	focus_ = position;
	if (subdev_)
		set(kCidFocus, position);
}

} /* namespace libcamera */
