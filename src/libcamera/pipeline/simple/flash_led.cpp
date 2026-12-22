/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Flash LED of a camera (Pixel 6 port, local)
 *
 * While the V4L2 device of a flash is open, the kernel locks the LED class
 * device, which is the flashlight of the phone. Camera applications and
 * services can keep a camera open for as long as they run, so only open the
 * device while the LED is in use.
 */

#include "flash_led.h"

#include <algorithm>

#include <linux/media.h>
#include <linux/v4l2-controls.h>

#include <libcamera/base/log.h>

#include <libcamera/property_ids.h>

#include "libcamera/internal/camera_sensor.h"
#include "libcamera/internal/media_device.h"
#include "libcamera/internal/media_object.h"
#include "libcamera/internal/v4l2_subdevice.h"

namespace libcamera {

LOG_DECLARE_CATEGORY(SimplePipeline)

FlashLed::FlashLed(const MediaEntity *entity)
	: entity_(entity)
{
}

FlashLed::~FlashLed()
{
	off();
}

/* All cameras on the back share the flash next to them */
std::unique_ptr<FlashLed> FlashLed::create(const CameraSensor *sensor)
{
	const auto location = sensor->properties().get(properties::Location);
	if (location != properties::LocationBack)
		return nullptr;

	for (const MediaEntity *entity : sensor->entity()->device()->entities())
		if (entity->function() == MEDIA_ENT_F_FLASH)
			return std::unique_ptr<FlashLed>(new FlashLed(entity));

	return nullptr;
}

bool FlashLed::open()
{
	if (subdev_)
		return true;

	subdev_ = std::make_unique<V4L2Subdevice>(entity_);
	if (subdev_->open() >= 0)
		return true;

	LOG(SimplePipeline, Warning) << "Can't open flash " << entity_->name();
	subdev_.reset();
	return false;
}

/* The current is limited to the range of the driver */
bool FlashLed::set(uint32_t id, int32_t value)
{
	const auto info = subdev_->controls().find(id);
	if (info == subdev_->controls().end())
		return false;
	if (id == V4L2_CID_FLASH_INTENSITY || id == V4L2_CID_FLASH_TORCH_INTENSITY)
		value = std::clamp(value, info->second.min().get<int32_t>(),
				   info->second.max().get<int32_t>());

	ControlList ctrls(subdev_->controls());
	ctrls.set(id, value);
	if (!subdev_->setControls(&ctrls))
		return true;

	LOG(SimplePipeline, Warning) << "Flash control " << utils::hex(id) << " = "
				     << value << " failed";
	return false;
}

void FlashLed::torch(int32_t current)
{
	if (!open())
		return;
	set(V4L2_CID_FLASH_TORCH_INTENSITY, current);
	set(V4L2_CID_FLASH_LED_MODE, V4L2_FLASH_LED_MODE_TORCH);
}

/* Everything but the start of the flash, which should take no time */
void FlashLed::prepare(int32_t current)
{
	if (!open())
		return;
	set(V4L2_CID_FLASH_LED_MODE, V4L2_FLASH_LED_MODE_FLASH);
	set(V4L2_CID_FLASH_INTENSITY, current);
}

/* The driver refuses it while the LEDs still have to rest from the last flash */
bool FlashLed::fire()
{
	return subdev_ && set(V4L2_CID_FLASH_STROBE, 1);
}

void FlashLed::off()
{
	if (!subdev_)
		return;
	set(V4L2_CID_FLASH_LED_MODE, V4L2_FLASH_LED_MODE_NONE);
	subdev_.reset();
}

} /* namespace libcamera */
