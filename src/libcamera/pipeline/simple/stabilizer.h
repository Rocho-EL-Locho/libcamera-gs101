/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Optical image stabilizer of a camera (Pixel 6 port, local)
 */

#pragma once

#include <memory>
#include <stdint.h>

namespace libcamera {

class CameraSensor;
class MediaEntity;
class V4L2Subdevice;

class Stabilizer
{
public:
	static std::unique_ptr<Stabilizer> create(const CameraSensor *sensor);

	~Stabilizer();

	void start();
	void stop();
	void setMode(int32_t mode);
	void setFocus(int32_t position);

private:
	explicit Stabilizer(const MediaEntity *entity);

	void set(uint32_t id, int32_t value);

	const MediaEntity *entity_;
	std::unique_ptr<V4L2Subdevice> subdev_;		/* open while running */
	int32_t mode_;
	int32_t focus_ = -1;
};

} /* namespace libcamera */
