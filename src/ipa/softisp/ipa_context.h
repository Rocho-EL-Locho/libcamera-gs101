/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2024-2026 Red Hat, Inc.
 *
 * Software ISP IPA Context
 */

#pragma once

#include <array>
#include <memory>
#include <optional>
#include <vector>
#include <stdint.h>

#include <libcamera/controls.h>

#include <libcamera/base/utils.h>

#include "libcamera/internal/matrix.h"
#include "libcamera/internal/vector.h"

#include <libipa/awb.h>
#include <libipa/camera_sensor_helper.h>
#include <libipa/ccm.h>
#include <libipa/fc_queue.h>

#include "core_ipa_interface.h"

namespace libcamera {

namespace ipa::softisp {

struct IPASessionConfiguration {
	struct {
		int32_t exposureMin, exposureMax;
		double againMin, againMax, again10, againMinStep;
		utils::Duration lineDuration;
		/*
		 * Frame length in lines (output height + vertical blanking)
		 * of the sensor mode, the exposure stays exposureMargin lines
		 * below it. vblank is only set if the sensor has the control.
		 */
		std::optional<int32_t> vblankDefault;
		int32_t vblankMax;
		int32_t frameLengthDefault;
		int32_t exposureMargin;
		/*
		 * Digital gain of the sensor, if it has the control: code for
		 * unity gain and largest gain.
		 */
		std::optional<int32_t> dgainUnity;
		double dgainMax;
	} agc;
	struct {
		std::optional<uint8_t> level;
	} black;
	/* Focus lens (V4L2_CID_FOCUS_ABSOLUTE), if the camera has one */
	struct {
		bool present;
		int32_t min, max, def;
	} lens;
};

struct IPAActiveState {
	/* Lens position to apply, set by the Af algorithm */
	struct {
		int32_t position;
		bool valid;
		/* A search is running, and the Flash algorithm asks for one */
		bool searching;
		bool search;
	} lens;

	ipa::awb::ActiveState awb;
	ipa::ccm::ActiveState ccm;
	struct {
		int32_t exposure;
		double again;
		double dgain;
		int32_t vblank;
		bool valid;
	} agc;

	/* Results of the gcam AE: total exposure times (ms x gain) */
	struct {
		double shortTet;
		double longTet;
		/* Result of the AE for shortTet, which follows it with a delay */
		double targetShortTet;
		/* TET of the frame the statistics come from */
		double statsTet;
		/* Long over short TET: digital gain of the tone mapping */
		double hdrRatio;
	} gcamAe;

	/* Flash LED, set by the Flash algorithm */
	struct {
		/* LED state to apply */
		int32_t mode;
		int32_t current;
		bool changed;
		/* Main flash; exposure and white balance only if metered */
		int32_t mainCurrent;
		bool metered;
		int32_t exposure;
		double gain;
		double dgain;
		ipa::awb::Context awb;
		/* Frames after the flash whose statistics do not count */
		unsigned int skipStats;
	} flash;

	/* Current lens shading grid over the sensor output frame */
	struct {
		Size grid;
		std::vector<RGB<float>> gains;
	} lsc;

	struct {
		uint8_t level;
		int32_t lastExposure;
		double lastGain;
	} blc;

	Matrix<float, 3, 3> combinedMatrix;

	struct {
		float gamma;
		/* 0..2 range, 1.0 = normal */
		std::optional<float> contrast;
		std::optional<float> saturation;
	} knobs;

};

struct IPAFrameContext : public FrameContext {
	ipa::awb::FrameContext awb;
	ipa::ccm::FrameContext ccm;

	struct Sensor {
		int32_t exposure;
		double gain;
		double dgain;
		int32_t vblank;
	} sensor;
	/* The values the frame was captured with, the AE changes sensor */
	Sensor captured;

	/* Lit by the main flash */
	bool flash;

	/* Noise reduction in the full size, for photos */
	bool highQuality;

	float gamma;
	std::optional<float> contrast;
	std::optional<float> saturation;
};

struct IPAContext {
	IPAContext(unsigned int frameContextSize)
		: frameContexts(frameContextSize)
	{
	}

	IPACameraSensorInfo sensorInfo;
	ControlInfoMap sensorControls;
	std::unique_ptr<CameraSensorHelper> camHelper;
	IPASessionConfiguration configuration;
	IPAActiveState activeState;
	FCQueue<IPAFrameContext> frameContexts;
	ControlInfoMap::Map ctrlMap;
	bool ccmEnabled = false;
	bool lscEnabled = false;
};

} /* namespace ipa::softisp */

} /* namespace libcamera */
