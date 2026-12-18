/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2023-2026 Red Hat Inc.
 *
 * Authors:
 * Hans de Goede <hdegoede@redhat.com>
 *
 * DebayerParams header
 */

#pragma once

#include <array>
#include <stdint.h>

#include "libcamera/internal/matrix.h"
#include "libcamera/internal/vector.h"

namespace libcamera {

struct DebayerParams {
	Matrix<float, 3, 3> combinedMatrix = { { 1.0, 0.0, 0.0,
						 0.0, 1.0, 0.0,
						 0.0, 0.0, 1.0 } };
	RGB<double> blackLevel = RGB<double>({ 0.0, 0.0, 0.0 });
	float gamma = 1.0;
	float contrastExp = 1.0;
	RGB<double> gains = RGB<double>({ 1.0, 1.0, 1.0 });

	/*
	 * Lens shading correction: gains on a grid over the sensor output
	 * frame, the outer nodes lie on the frame edges. The GPU debayer
	 * uploads the grid again whenever lscSequence changes; 0 means no
	 * correction.
	 */
	static constexpr unsigned int kLscGridWidth = 33;
	static constexpr unsigned int kLscGridHeight = 25;
	uint32_t lscSequence = 0;
	std::array<RGB<float>, kLscGridWidth * kLscGridHeight> lscGains;
};

} /* namespace libcamera */
