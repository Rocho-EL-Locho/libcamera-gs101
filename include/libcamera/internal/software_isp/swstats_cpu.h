/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2023, Linaro Ltd
 * Copyright (C) 2023, Red Hat Inc.
 *
 * Authors:
 * Hans de Goede <hdegoede@redhat.com>
 *
 * CPU based software statistics implementation
 */

#pragma once

#include <stdint.h>
#include <vector>

#include <libcamera/base/signal.h>

#include <libcamera/framebuffer.h>
#include <libcamera/geometry.h>

#include "libcamera/internal/bayer_format.h"
#include "libcamera/internal/shared_mem_object.h"
#include "libcamera/internal/software_isp/swisp_stats.h"

#include "benchmark.h"

namespace libcamera {

class CameraManager;
class MappedFrameBuffer;
class PixelFormat;
struct StreamConfiguration;

class SwStatsCpu
{
public:
	SwStatsCpu(const CameraManager &cm, bool quadBayer = false);
	~SwStatsCpu() = default;

	/*
	 * The combination of pipeline + sensor delays means that
	 * exposure changes can take up to 3 frames to get applied.
	 * The IPA gets the sensor controls each frame was taken with, so
	 * run stats every second frame like Google's gAF, which skips one
	 * frame after each lens move (lens_move_frame_skip, local).
	 */
	static constexpr uint32_t kStatPerNumFrames = 2;

	bool isValid() const { return sharedStats_.fd().isValid(); }

	const SharedFD &getStatsFD() { return sharedStats_.fd(); }
	const SharedFD &getPdFD() { return sharedPd_.fd(); }

	const Size &patternSize() { return patternSize_; }

	int configure(const StreamConfiguration &inputCfg, unsigned int statsBufferCount = 1);
	static bool pdGeometry(const StreamConfiguration &inputCfg, unsigned int *offset,
			       unsigned int *bytes, Size *size);
	void setWindow(const Rectangle &window);
	void setAfWindow(const SwIspStats::AfWindow &window);
	void startFrame(uint32_t frame);
	void finishFrame(uint32_t frame, uint32_t bufferId);
	void processFrame(uint32_t frame, uint32_t bufferId, MappedFrameBuffer &input);

	void processLine0(uint32_t frame, unsigned int y, const uint8_t *src[], unsigned int statsBufferIndex = 0)
	{
		if (frame % kStatPerNumFrames)
			return;

		if ((y & ySkipMask_) || y < static_cast<unsigned int>(window_.y) ||
		    y >= (window_.y + window_.height))
			return;

		setAeRow(y - window_.y, statsBufferIndex);
		(this->*stats0_)(src, stats_[statsBufferIndex]);
	}

	void processLine2(uint32_t frame, unsigned int y, const uint8_t *src[], unsigned int statsBufferIndex = 0)
	{
		if (frame % kStatPerNumFrames)
			return;

		if ((y & ySkipMask_) || y < static_cast<unsigned int>(window_.y) ||
		    y >= (window_.y + window_.height))
			return;

		(this->*stats2_)(src, stats_[statsBufferIndex]);
	}

	Signal<uint32_t, uint32_t> statsReady;

private:
	using statsProcessFn = void (SwStatsCpu::*)(const uint8_t *src[], SwIspStats &stats);
	using processFrameFn = void (SwStatsCpu::*)(MappedFrameBuffer &in);

	int setupStandardBayerOrder(BayerFormat::Order order);
	/* Bayer 8 bpp unpacked */
	void statsBGGR8Line0(const uint8_t *src[], SwIspStats &stats);
	/* Bayer 10 bpp unpacked */
	void statsBGGR10Line0(const uint8_t *src[], SwIspStats &stats);
	/* Bayer 12 bpp unpacked */
	void statsBGGR12Line0(const uint8_t *src[], SwIspStats &stats);
	/* Bayer 10 bpp packed */
	void statsBGGR10PLine0(const uint8_t *src[], SwIspStats &stats);
	void statsGBRG10PLine0(const uint8_t *src[], SwIspStats &stats);
	void statsQuadRGGB10P(const uint8_t *src[], SwIspStats &stats);
	/* Bayer 12 bpp packed */
	void statsBGGR12PLine0(const uint8_t *src[], SwIspStats &stats);
	void statsGBRG12PLine0(const uint8_t *src[], SwIspStats &stats);

	void processBayerFrame2(MappedFrameBuffer &in);

	/* Exposure grid and downscaled image, for the packed 10 bit formats */
	void setupAeGrid();
	void setupAfColumns();
	void setAeRow(unsigned int y, unsigned int statsBufferIndex);
	void accumulateAe(SwIspStats &stats, unsigned int block, unsigned int r,
			  unsigned int gr, unsigned int gb, unsigned int b);
	void processQuadBayerFrame(MappedFrameBuffer &in);
	void accumulateAf(SwIspStats &stats, const uint8_t *line0, const uint8_t *line1,
			  unsigned int widthInBytes);

	processFrameFn processFrame_;

	/* Variables set by configure(), used every line */
	statsProcessFn stats0_;
	statsProcessFn stats2_;
	bool swapLines_;

	unsigned int ySkipMask_;

	Rectangle window_;

	Size patternSize_;

	unsigned int xShift_;
	unsigned int stride_;
	unsigned int sumShift_;
	bool quadBayer_;
	BayerFormat::Order quadBayerOrder_ = BayerFormat::RGGB;

	bool aeGrid_ = false;
	/* Zone and thumbnail column per sampled block */
	std::vector<uint16_t> aeZoneX_;
	std::vector<uint16_t> thumbX_;
	/* Contrast grid column per 4-pixel group */
	std::vector<uint16_t> afZoneX_;
	/* Row offsets of the current line, one set per entry of stats_ (thread) */
	struct AeRow {
		unsigned int zone;
		unsigned int thumb;
		unsigned int af;
		bool afActive;
	};
	std::vector<AeRow> aeRows_;
	SwIspStats::AfWindow afWindow_;
	unsigned int afGroupBegin_ = 0;
	unsigned int afGroupEnd_ = 0;

	std::vector<SwIspStats> stats_;
	SharedMemObject<SwIspStats> sharedStats_;
	/* PD lines behind the image (Pixel 6 GN1, local) */
	SharedMemObject<SwIspPd> sharedPd_;
	unsigned int pdOffset_ = 0;
	unsigned int pdBytes_ = 0;
	Benchmark bench_;
};

} /* namespace libcamera */
