/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Flash LED of a camera (Pixel 6 port, local)
 */

#pragma once

#include <memory>
#include <stdint.h>

namespace libcamera {

class CameraSensor;
class MediaEntity;
class V4L2Subdevice;

class FlashLed
{
public:
	static std::unique_ptr<FlashLed> create(const CameraSensor *sensor);

	~FlashLed();

	void torch(int32_t current);
	void prepare(int32_t current);
	bool fire();
	void off();

private:
	explicit FlashLed(const MediaEntity *entity);

	bool open();
	bool set(uint32_t id, int32_t value);

	const MediaEntity *entity_;
	std::unique_ptr<V4L2Subdevice> subdev_;
};

} /* namespace libcamera */
