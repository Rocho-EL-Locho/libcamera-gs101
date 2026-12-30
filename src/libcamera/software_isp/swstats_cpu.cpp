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

#include "libcamera/internal/software_isp/swstats_cpu.h"

#include <algorithm>
#include <string.h>

#include <libcamera/base/log.h>

#include <libcamera/stream.h>

#include "libcamera/internal/bayer_format.h"
#include "libcamera/internal/mapped_framebuffer.h"
#include "libcamera/internal/software_isp/quad_bayer.h"

namespace libcamera {

/**
 * \class SwStatsCpu
 * \brief Class for gathering statistics on the CPU
 *
 * CPU based software ISP statistics implementation.
 *
 * This class offers a configure function + functions to gather statistics on a
 * line by line basis. This allows CPU based software debayering to interleave
 * debayering and statistics gathering on a line by line basis while the input
 * data is still hot in the cache.
 *
 * It is also possible to specify a window over which to gather statistics
 * instead of processing the whole frame.
 */

/**
 * \fn SwStatsCpu::SwStatsCpu(const CameraManager &cm)
 * \brief Construct a SwStatsCpu object
 * \param[in] cm The camera manager
 *
 * Creates a SwStatsCpu object and initialises shared memory for statistics
 * exchange.
 */

/**
 * \fn bool SwStatsCpu::isValid() const
 * \brief Gets whether the statistics object is valid
 *
 * \return True if it's valid, false otherwise
 */

/**
 * \fn const SharedFD &SwStatsCpu::getStatsFD()
 * \brief Get the file descriptor for the statistics
 *
 * \return The file descriptor
 */

/**
 * \fn const Size &SwStatsCpu::patternSize()
 * \brief Get the pattern size
 *
 * For some input-formats, e.g. Bayer data, processing is done multiple lines
 * and/or columns at a time. Get width and height at which the (bayer) pattern
 * repeats. Window values are rounded down to a multiple of this and the height
 * also indicates if processLine2() should be called or not.
 * This may only be called after a successful configure() call.
 *
 * Valid sizes are: 1x1, 2x2, 4x2 or 4x4.
 *
 * \return The pattern size
 */

/**
 * \fn void SwStatsCpu::processLine0(uint32_t frame, unsigned int y, const uint8_t *src[], unsigned int statsBufferIndex = 0)
 * \brief Process line 0
 * \param[in] frame The frame number
 * \param[in] y The y coordinate
 * \param[in] src The input data
 * \param[in] statsBufferIndex Index of stats buffer to use for multi-threading
 *
 * This function processes line 0 for input formats with
 * patternSize height == 1.
 * It'll process line 0 and 1 for input formats with patternSize height >= 2.
 * This function may only be called after a successful setWindow() call.
 *
 * This function takes an array of src pointers each pointing to a line in
 * the source image.
 *
 * Bayer input data requires (patternSize_.height + 1) src pointers, with
 * the middle element of the array pointing to the actual line being processed.
 * Earlier element(s) will point to the previous line(s) and later element(s)
 * to the next line(s). See the DebayerCpu::debayerFn documentation for details.
 *
 * Planar input data requires a src pointer for each plane, with src[0] pointing
 * to the line in plane 0, etc.
 *
 * For non Bayer single plane input data only a single src pointer is required.
 *
 * The statsBufferIndex value must be less than the statsBufferCount value passed
 * to configure().
 */

/**
 * \fn void SwStatsCpu::processLine2(uint32_t frame, unsigned int y, const uint8_t *src[], unsigned int statsBufferIndex = 0)
 * \brief Process line 2 and 3
 * \param[in] frame The frame number
 * \param[in] y The y coordinate
 * \param[in] src The input data
 * \param[in] statsBufferIndex Index of stats buffer to use for multi-threading
 *
 * This function processes line 2 and 3 for input formats with
 * patternSize height == 4.
 * This function may only be called after a successful setWindow() call.
 */

/**
 * \var Signal<> SwStatsCpu::statsReady
 * \brief Signals that the statistics are ready
 */

/**
 * \var SwStatsCpu::kStatPerNumFrames
 * \brief Run stats once every kStatPerNumFrames frames
 */

/**
 * \typedef SwStatsCpu::statsProcessFn
 * \brief Called when there is data to get statistics from
 * \param[in] src The input data
 *
 * These functions take an array of (patternSize_.height + 1) src
 * pointers each pointing to a line in the source image. The middle
 * element of the array will point to the actual line being processed.
 * Earlier element(s) will point to the previous line(s) and later
 * element(s) to the next line(s).
 *
 * See the documentation of DebayerCpu::debayerFn for more details.
 */

/**
 * \var unsigned int SwStatsCpu::ySkipMask_
 * \brief Skip lines where this bitmask is set in y
 */

/**
 * \var Rectangle SwStatsCpu::window_
 * \brief Statistics window, set by setWindow(), used every line
 */

/**
 * \var unsigned int SwStatsCpu::xShift_
 * \brief The offset of x, applied to window_.x for bayer variants
 *
 * This can either be 0 or 1.
 */

LOG_DEFINE_CATEGORY(SwStatsCpu)

SwStatsCpu::SwStatsCpu(const CameraManager &cm, bool quadBayer)
	: quadBayer_(quadBayer), sharedStats_("softIsp_stats"), sharedPd_("softIsp_pd"),
	  bench_(cm, "CPU stats")
{
	if (!sharedStats_)
		LOG(SwStatsCpu, Error)
			<< "Failed to create shared memory for statistics";
}

/*
 * Blocks with a channel at or above this level (in 8-bit units) are left out
 * of the colour sums: clipped pixels read as grey and pull the grey-world AWB
 * gains towards 1.0, so a light source in view turned the whole image green
 * (Pixel 6 front camera). 240 instead of 95% of the range also leaves out the
 * non-linear range just below the clipping point of these sensors.
 */
static constexpr unsigned int kSaturationThreshold = 240;

static constexpr unsigned int kRedYMul = 77; /* 0.299 * 256 */
static constexpr unsigned int kGreenYMul = 150; /* 0.587 * 256 */
static constexpr unsigned int kBlueYMul = 29; /* 0.114 * 256 */

#define SWSTATS_START_LINE_STATS(pixel_t) \
	pixel_t r, g, g2, b;              \
	uint64_t yVal;                    \
                                          \
	uint64_t sumR = 0;                \
	uint64_t sumG = 0;                \
	uint64_t sumB = 0;                \
	uint64_t nSamples = 0;

#define SWSTATS_ACCUMULATE_LINE_STATS(div)      \
	if (r < kSaturationThreshold * (div) && \
	    g < kSaturationThreshold * (div) && \
	    b < kSaturationThreshold * (div)) { \
		sumR += r;                      \
		sumG += g;                      \
		sumB += b;                      \
		nSamples++;                     \
	}                                       \
                                                \
	yVal = r * kRedYMul;                    \
	yVal += g * kGreenYMul;                 \
	yVal += b * kBlueYMul;                  \
	stats.yHistogram[yVal * SwIspStats::kYHistogramSize / (256 * 256 * (div))]++;

#define SWSTATS_FINISH_LINE_STATS() \
	stats.sum_.r() += sumR;     \
	stats.sum_.g() += sumG;     \
	stats.sum_.b() += sumB;     \
	stats.numPixels_ += nSamples;

void SwStatsCpu::statsBGGR8Line0(const uint8_t *src[], SwIspStats &stats)
{
	const uint8_t *src0 = src[1] + window_.x;
	const uint8_t *src1 = src[2] + window_.x;

	SWSTATS_START_LINE_STATS(uint8_t)

	if (swapLines_)
		std::swap(src0, src1);

	/* x += 4 sample every other 2x2 block */
	for (unsigned int x = 0; x < window_.width; x += 4) {
		b = src0[x];
		g = src0[x + 1];
		g2 = src1[x];
		r = src1[x + 1];

		g = (g + g2) / 2;

		SWSTATS_ACCUMULATE_LINE_STATS(1)
	}

	SWSTATS_FINISH_LINE_STATS()
}

void SwStatsCpu::statsBGGR10Line0(const uint8_t *src[], SwIspStats &stats)
{
	const uint16_t *src0 = (const uint16_t *)src[1] + window_.x;
	const uint16_t *src1 = (const uint16_t *)src[2] + window_.x;

	SWSTATS_START_LINE_STATS(uint16_t)

	if (swapLines_)
		std::swap(src0, src1);

	/* x += 4 sample every other 2x2 block */
	for (unsigned int x = 0; x < window_.width; x += 4) {
		b = src0[x];
		g = src0[x + 1];
		g2 = src1[x];
		r = src1[x + 1];

		g = (g + g2) / 2;

		/* divide Y by 4 for 10 -> 8 bpp value */
		SWSTATS_ACCUMULATE_LINE_STATS(4)
	}

	SWSTATS_FINISH_LINE_STATS()
}

void SwStatsCpu::statsBGGR12Line0(const uint8_t *src[], SwIspStats &stats)
{
	const uint16_t *src0 = (const uint16_t *)src[1] + window_.x;
	const uint16_t *src1 = (const uint16_t *)src[2] + window_.x;

	SWSTATS_START_LINE_STATS(uint16_t)

	if (swapLines_)
		std::swap(src0, src1);

	/* x += 4 sample every other 2x2 block */
	for (unsigned int x = 0; x < window_.width; x += 4) {
		b = src0[x];
		g = src0[x + 1];
		g2 = src1[x];
		r = src1[x + 1];

		g = (g + g2) / 2;

		/* divide Y by 16 for 12 -> 8 bpp value */
		SWSTATS_ACCUMULATE_LINE_STATS(16)
	}

	SWSTATS_FINISH_LINE_STATS()
}

void SwStatsCpu::statsBGGR10PLine0(const uint8_t *src[], SwIspStats &stats)
{
	const uint8_t *src0 = src[1] + window_.x * 5 / 4;
	const uint8_t *src1 = src[2] + window_.x * 5 / 4;
	const unsigned int widthInBytes = window_.width * 5 / 4;

	if (swapLines_)
		std::swap(src0, src1);

	SWSTATS_START_LINE_STATS(uint8_t)

	/* x += 5 sample every other 2x2 block */
	for (unsigned int x = 0; x < widthInBytes; x += 5) {
		/* BGGR */
		b = src0[x];
		g = src0[x + 1];
		g2 = src1[x];
		r = src1[x + 1];
		if (aeGrid_)
			accumulateAe(stats, x / 5, r, g2, g, b);
		g = (g + g2) / 2;
		/* Data is already 8 bits, divide by 1 */
		SWSTATS_ACCUMULATE_LINE_STATS(1)
	}

	if (aeGrid_) {
		accumulateAf(stats, src0, src1, widthInBytes);
	}

	SWSTATS_FINISH_LINE_STATS()
}

void SwStatsCpu::statsGBRG10PLine0(const uint8_t *src[], SwIspStats &stats)
{
	const uint8_t *src0 = src[1] + window_.x * 5 / 4;
	const uint8_t *src1 = src[2] + window_.x * 5 / 4;
	const unsigned int widthInBytes = window_.width * 5 / 4;

	if (swapLines_)
		std::swap(src0, src1);

	SWSTATS_START_LINE_STATS(uint8_t)

	/* x += 5 sample every other 2x2 block */
	for (unsigned int x = 0; x < widthInBytes; x += 5) {
		/* GBRG */
		g = src0[x];
		b = src0[x + 1];
		r = src1[x];
		g2 = src1[x + 1];
		if (aeGrid_)
			accumulateAe(stats, x / 5, r, g2, g, b);
		g = (g + g2) / 2;
		/* Data is already 8 bits, divide by 1 */
		SWSTATS_ACCUMULATE_LINE_STATS(1)
	}

	if (aeGrid_) {
		accumulateAf(stats, src0, src1, widthInBytes);
	}

	SWSTATS_FINISH_LINE_STATS()
}

void SwStatsCpu::statsQuadRGGB10P(const uint8_t *src[], SwIspStats &stats)
{
	const unsigned int widthInBytes = window_.width * 5 / 4;

	SWSTATS_START_LINE_STATS(uint8_t)
	(void)g2;

	/* One logical RGGB tile occupies a 4x4 physical quad-cell block. */
	for (unsigned int x = 0; x + 4 < widthInBytes; x += 10) {
		auto rgb = normalizeQuadBayerTile(
			[&](unsigned int cellX, unsigned int cellY) {
				const unsigned int row = cellY * 2;
				const unsigned int column = x + cellX * 2;
				return static_cast<uint8_t>(
					(src[row][column] + src[row][column + 1] +
					 src[row + 1][column] + src[row + 1][column + 1]) /
					4);
			},
			quadBayerOrder_);
		r = rgb[0];
		g = rgb[1];
		b = rgb[2];
		SWSTATS_ACCUMULATE_LINE_STATS(1)
	}

	SWSTATS_FINISH_LINE_STATS()
}

void SwStatsCpu::statsBGGR12PLine0(const uint8_t *src[], SwIspStats &stats)
{
	const uint8_t *src0 = src[1] + window_.x * 3 / 2;
	const uint8_t *src1 = src[2] + window_.x * 3 / 2;
	const unsigned int widthInBytes = window_.width * 3 / 2;

	SWSTATS_START_LINE_STATS(uint8_t)

	if (swapLines_)
		std::swap(src0, src1);

	/* x += 6 sample every other 2x2 block */
	for (unsigned int x = 0; x < widthInBytes; x += 6) {
		b = src0[x];
		g = src0[x + 1];
		g2 = src1[x];
		r = src1[x + 1];

		g = (g + g2) / 2;

		SWSTATS_ACCUMULATE_LINE_STATS(1)
	}

	SWSTATS_FINISH_LINE_STATS()
}

void SwStatsCpu::statsGBRG12PLine0(const uint8_t *src[], SwIspStats &stats)
{
	const uint8_t *src0 = src[1] + window_.x * 3 / 2;
	const uint8_t *src1 = src[2] + window_.x * 3 / 2;
	const unsigned int widthInBytes = window_.width * 3 / 2;

	SWSTATS_START_LINE_STATS(uint8_t)

	if (swapLines_)
		std::swap(src0, src1);

	/* x += 6 sample every other 2x2 block */
	for (unsigned int x = 0; x < widthInBytes; x += 6) {
		g = src0[x];
		b = src0[x + 1];
		r = src1[x];
		g2 = src1[x + 1];

		g = (g + g2) / 2;

		SWSTATS_ACCUMULATE_LINE_STATS(1)
	}

	SWSTATS_FINISH_LINE_STATS()
}

/**
 * \brief Reset state to start statistics gathering for a new frame
 * \param[in] frame The frame number
 *
 * This may only be called after a successful setWindow() call.
 */
void SwStatsCpu::startFrame(uint32_t frame)
{
	if (frame % kStatPerNumFrames)
		return;

	if (window_.width == 0)
		LOG(SwStatsCpu, Error) << "Calling startFrame() without setWindow()";

	for (auto &s : stats_) {
		s.sum_ = RGB<uint64_t>({ 0, 0, 0 });
		s.numPixels_ = 0;
		s.yHistogram.fill(0);
		if (aeGrid_) {
			for (unsigned int c = 0; c < 4; c++) {
				s.aeSum[c].fill(0);
				s.aeCount[c].fill(0);
				s.aeSatSum[c].fill(0);
				s.aeSatCount[c].fill(0);
			}
			for (auto &plane : s.thumbSum)
				plane.fill(0);
			s.thumbCount.fill(0);
			s.afSharp.fill(0);
			s.afCount.fill(0);
		}
	}
}

/**
 * \brief Finish statistics calculation for the current frame
 * \param[in] frame The frame number
 * \param[in] bufferId ID of the statistics buffer
 *
 * This may only be called after a successful setWindow() call.
 */
void SwStatsCpu::finishFrame(uint32_t frame, uint32_t bufferId)
{
	bool valid = frame % kStatPerNumFrames == 0;

	if (valid) {
		sharedStats_->sum_ = RGB<uint64_t>({ 0, 0, 0 });
		sharedStats_->numPixels_ = 0;
		sharedStats_->yHistogram.fill(0);
		for (const auto &s : stats_) {
			sharedStats_->sum_ += s.sum_;
			sharedStats_->numPixels_ += s.numPixels_;
			for (unsigned int j = 0; j < SwIspStats::kYHistogramSize; j++)
				sharedStats_->yHistogram[j] += s.yHistogram[j];
		}

		sharedStats_->aeValid = aeGrid_;
		if (aeGrid_) {
			const SwIspStats &first = stats_[0];
			sharedStats_->afWindow = afWindow_;
			sharedStats_->aeSum = first.aeSum;
			sharedStats_->aeCount = first.aeCount;
			sharedStats_->aeSatSum = first.aeSatSum;
			sharedStats_->aeSatCount = first.aeSatCount;
			sharedStats_->thumbSum = first.thumbSum;
			sharedStats_->thumbCount = first.thumbCount;
			sharedStats_->afSharp = first.afSharp;
			sharedStats_->afCount = first.afCount;
			for (size_t i = 1; i < stats_.size(); i++) {
				const SwIspStats &s = stats_[i];
				for (unsigned int c = 0; c < 4; c++) {
					for (unsigned int z = 0; z < SwIspStats::kAeZones; z++) {
						sharedStats_->aeSum[c][z] += s.aeSum[c][z];
						sharedStats_->aeCount[c][z] += s.aeCount[c][z];
						sharedStats_->aeSatSum[c][z] += s.aeSatSum[c][z];
						sharedStats_->aeSatCount[c][z] += s.aeSatCount[c][z];
					}
				}
				for (unsigned int z = 0; z < SwIspStats::kAfZones; z++) {
					sharedStats_->afSharp[z] += s.afSharp[z];
					sharedStats_->afCount[z] += s.afCount[z];
				}
				for (unsigned int t = 0; t < s.thumbCount.size(); t++) {
					for (unsigned int c = 0; c < 3; c++)
						sharedStats_->thumbSum[c][t] += s.thumbSum[c][t];
					sharedStats_->thumbCount[t] += s.thumbCount[t];
				}
			}
		}

		sharedStats_->sum_ >>= sumShift_;
	}

	/*
	 * Only ever set the flag: a frame without statistics must not clear
	 * it before the IPA has consumed the previous statistics. The IPA
	 * handles statsReady asynchronously; with the GPU debayer the next
	 * frame finished first and the AGC never saw valid statistics. The
	 * IPA checks the frame number itself.
	 */
	if (valid)
		sharedStats_->valid = true;
	statsReady.emit(frame, bufferId);
}

/**
 * \brief Setup SwStatsCpu object for standard Bayer orders
 * \param[in] order The Bayer order
 *
 * Check if order is a standard Bayer order and setup xShift_ and swapLines_
 * so that a single BGGR stats function can be used for all 4 standard orders.
 */
int SwStatsCpu::setupStandardBayerOrder(BayerFormat::Order order)
{
	switch (order) {
	case BayerFormat::BGGR:
		xShift_ = 0;
		swapLines_ = false;
		break;
	case BayerFormat::GBRG:
		xShift_ = 1; /* BGGR -> GBRG */
		swapLines_ = false;
		break;
	case BayerFormat::GRBG:
		xShift_ = 0;
		swapLines_ = true; /* BGGR -> GRBG */
		break;
	case BayerFormat::RGGB:
		xShift_ = 1; /* BGGR -> GBRG */
		swapLines_ = true; /* GBRG -> RGGB */
		break;
	default:
		return -EINVAL;
	}

	patternSize_.height = 2;
	patternSize_.width = 2;
	ySkipMask_ = 0x02; /* Skip every 3th and 4th line */
	return 0;
}

/**
 * \brief Configure the statistics object for the passed in input format
 * \param[in] inputCfg The input format
 * \param[in] statsBufferCount number of internal stats buffers to use for multi-threading
 *
 * \return 0 on success, a negative errno value on failure
 */
/**
 * \brief Find the phase detection lines behind the image (Pixel 6 GN1, local)
 * \param[in] inputCfg The input format, frameSize as reported by the driver
 * \param[out] offset Byte offset of the PD lines in the buffer
 * \param[out] bytes Size of the PD lines
 * \param[out] size PD pixels per line (left and right) and lines
 *
 * The gs101 CSIS driver writes the PD lines of the GN1 (a quarter of the image
 * lines, densely packed RAW10) from the next multiple of 256 bytes after the
 * image, the frame size covers both.
 *
 * \return True if the buffer carries PD lines
 */
bool SwStatsCpu::pdGeometry(const StreamConfiguration &inputCfg, unsigned int *offset,
			    unsigned int *bytes, Size *size)
{
	const BayerFormat bayer = BayerFormat::fromPixelFormat(inputCfg.pixelFormat);
	const unsigned int image = inputCfg.stride * inputCfg.size.height;
	const unsigned int lines = inputCfg.size.height / 4;
	const unsigned int start = (image + 255) & ~255u;

	if (bayer.bitDepth != 10 || bayer.packing != BayerFormat::Packing::CSI2 ||
	    !lines || inputCfg.frameSize <= start)
		return false;

	const unsigned int pd = inputCfg.frameSize - start;
	const unsigned int stride = pd / lines;
	if (pd % lines || stride % 5 || pd > SwIspPd::kMaxBytes)
		return false;

	*offset = start;
	*bytes = pd;
	*size = Size(stride / 5 * 4, lines);
	return true;
}

int SwStatsCpu::configure(const StreamConfiguration &inputCfg, unsigned int statsBufferCount)
{
	Size pdSize;
	if (!sharedPd_ || !pdGeometry(inputCfg, &pdOffset_, &pdBytes_, &pdSize))
		pdBytes_ = 0;
	if (sharedPd_)
		sharedPd_->bytes = 0;

	stride_ = inputCfg.stride;
	stats_.resize(statsBufferCount);
	aeRows_.assign(statsBufferCount, {});

	BayerFormat bayerFormat =
		BayerFormat::fromPixelFormat(inputCfg.pixelFormat);

	if (quadBayer_) {
		if (!isQuadBayerInputFormatSupported(inputCfg.pixelFormat) ||
		    !isQuadBayerInputSizeSupported(inputCfg.size))
			return -EINVAL;
		quadBayerOrder_ = bayerFormat.order;
		patternSize_ = { 4, 4 };
		xShift_ = 0;
		sumShift_ = 0;
		processFrame_ = &SwStatsCpu::processQuadBayerFrame;
		return 0;
	}

	if (bayerFormat.packing == BayerFormat::Packing::None &&
	    setupStandardBayerOrder(bayerFormat.order) == 0) {
		processFrame_ = &SwStatsCpu::processBayerFrame2;
		switch (bayerFormat.bitDepth) {
		case 8:
			stats0_ = &SwStatsCpu::statsBGGR8Line0;
			sumShift_ = 0;
			return 0;
		case 10:
			stats0_ = &SwStatsCpu::statsBGGR10Line0;
			sumShift_ = 2;
			return 0;
		case 12:
			stats0_ = &SwStatsCpu::statsBGGR12Line0;
			sumShift_ = 4;
			return 0;
		}
	}

	uint8_t bitDepth = bayerFormat.bitDepth;

	if ((bitDepth == 10 || bitDepth == 12) &&
	    bayerFormat.packing == BayerFormat::Packing::CSI2) {
		if (bitDepth == 10)
			patternSize_.width = 4; /* 5 bytes per *4* pixels */
		else
			patternSize_.width = 2; /* 3 bytes for *2* pixels */

		patternSize_.height = 2;

		/* Skip every 3th and 4th line, sample every other 2x2 block */
		ySkipMask_ = 0x02;
		aeGrid_ = bitDepth == 10;
		xShift_ = 0;
		sumShift_ = 0;
		processFrame_ = &SwStatsCpu::processBayerFrame2;

		switch (bayerFormat.order) {
		case BayerFormat::BGGR:
		case BayerFormat::GRBG:
			stats0_ = (bitDepth == 10) ? &SwStatsCpu::statsBGGR10PLine0 : &SwStatsCpu::statsBGGR12PLine0;
			swapLines_ = bayerFormat.order == BayerFormat::GRBG;
			return 0;
		case BayerFormat::GBRG:
		case BayerFormat::RGGB:
			stats0_ = (bitDepth == 10) ? &SwStatsCpu::statsGBRG10PLine0 : &SwStatsCpu::statsGBRG12PLine0;
			swapLines_ = bayerFormat.order == BayerFormat::RGGB;
			return 0;
		default:
			break;
		}
	}

	LOG(SwStatsCpu, Info)
		<< "Unsupported input format " << inputCfg.pixelFormat.toString();
	return -EINVAL;
}

/**
 * \brief Specify window coordinates over which to gather statistics
 * \param[in] window The window object.
 *
 * This method specifies the image area over which to gather the statistics.
 * It must be called to set the area, otherwise the default zero-sized
 * \a Rectangle is used and no statistics is gathered.
 *
 * The specified \a window is relative to what is passed to the processLine*
 * methods. For example, if statistics are to be gathered from the entire
 * processed area, then \a window should be a rectangle with the top-left corner
 * of (0,0) and the same size as the processed area. If only a part of the
 * processed area (e.g. its centre) is to be considered for statistics, then
 * \a window should specify such a restriction accordingly.
 *
 * It is the responsibility of the callers to provide sensible \a window values,
 * most notably not exceeding the original image boundaries. This means, among
 * other, that neither coordinate of the top-left corner shall be negative.
 *
 * Due to limitations of the implementation, the method may adjust the window
 * slightly if it is not aligned according to the bayer pattern determined in
 * \a SwStatsCpu::configure(). In that case the window will be modified such that
 * the sides are no larger than the original, and that the new bottom-left
 * corner will be no further from (0,0) (along either axis) than the original
 * was.
 */
void SwStatsCpu::setWindow(const Rectangle &window)
{
	ASSERT(window.x >= 0 && window.y >= 0);

	window_ = window;

	window_.x &= ~(patternSize_.width - 1);
	window_.x += xShift_;
	window_.y &= ~(patternSize_.height - 1);

	/* width_ - xShift_ to make sure the window fits */
	window_.width = (window_.width > xShift_ ? window_.width - xShift_ : 0);
	window_.width &= ~(patternSize_.width - 1);
	window_.height &= ~(patternSize_.height - 1);

	/*
	 * Large sensors (the 12.5 MP GN1): every fourth line pair is plenty
	 * for the grids and halves the CPU time (local).
	 */
	if (aeGrid_)
		ySkipMask_ = window_.height >= 2048 ? 0x06 : 0x02;

	setupAeGrid();
}

/*
 * The exposure grid and the downscaled image take the sampled 2x2 blocks of
 * the packed 10 bit formats: every other block of a line (4 pixels apart),
 * every other line pair. The tables give the zone and thumbnail column of each
 * block, setAeRow() the row offsets of a line.
 */
void SwStatsCpu::setupAeGrid()
{
	aeZoneX_.clear();
	thumbX_.clear();
	afZoneX_.clear();
	if (!aeGrid_ || !window_.width || !window_.height)
		return;

	const unsigned int blocks = window_.width / 4;
	aeZoneX_.resize(blocks);
	thumbX_.resize(blocks);
	for (unsigned int i = 0; i < blocks; i++) {
		aeZoneX_[i] = std::min(4 * i * SwIspStats::kAeGridWidth / window_.width,
				       SwIspStats::kAeGridWidth - 1);
		thumbX_[i] = std::min(4 * i * SwIspStats::kThumbWidth / window_.width,
				      SwIspStats::kThumbWidth - 1);
	}

	/* One entry per 4-pixel group (5 bytes) of the packed line */
	afZoneX_.resize(blocks);
	for (unsigned int i = 0; i < blocks; i++)
		afZoneX_[i] = std::min(4 * i * SwIspStats::kAfGridWidth / window_.width,
				       SwIspStats::kAfGridWidth - 1);
	setupAfColumns();
}

/* First group of the focus window and the first one behind it */
void SwStatsCpu::setupAfColumns()
{
	afGroupBegin_ = std::lower_bound(afZoneX_.begin(), afZoneX_.end(), afWindow_.x0) -
			afZoneX_.begin();
	afGroupEnd_ = std::lower_bound(afZoneX_.begin(), afZoneX_.end(), afWindow_.x1) -
		      afZoneX_.begin();
}

/**
 * \brief Choose the zones to gather the focus statistics in
 * \param[in] window The window, in zones of the focus grid
 *
 * Takes effect with the next startFrame() and must not be called between
 * startFrame() and finishFrame(). The statistics tell the window they were
 * gathered with. (local)
 */
void SwStatsCpu::setAfWindow(const SwIspStats::AfWindow &window)
{
	if (window == afWindow_)
		return;

	afWindow_ = window;
	setupAfColumns();
}

void SwStatsCpu::setAeRow(unsigned int y, unsigned int statsBufferIndex)
{
	if (!aeGrid_ || !window_.height)
		return;

	AeRow &row = aeRows_[statsBufferIndex];
	row.zone = std::min(y * SwIspStats::kAeGridHeight / window_.height,
			    SwIspStats::kAeGridHeight - 1) *
		   SwIspStats::kAeGridWidth;
	row.thumb = std::min(y * SwIspStats::kThumbHeight / window_.height,
			     SwIspStats::kThumbHeight - 1) *
		    SwIspStats::kThumbWidth;
	const unsigned int afY = std::min(y * SwIspStats::kAfGridHeight / window_.height,
					  SwIspStats::kAfGridHeight - 1);
	row.af = afY * SwIspStats::kAfGridWidth;
	row.afActive = afY >= afWindow_.y0 && afY < afWindow_.y1;
}

/*
 * Focus value of one line pair of packed 10-bit data, like Google's gAF
 * (libg3a, gaf_rear_normal tuning): the luminance of each 2x2 block (8-bit
 * MSBs) runs through the two band-pass biquads of the tuning along the
 * line, the energies of both outputs add up per grid zone. That the filters
 * run on the luminance of the line is an assumption (REA K.6d, section 10).
 */
void SwStatsCpu::accumulateAf(SwIspStats &stats, const uint8_t *line0, const uint8_t *line1,
			      unsigned int widthInBytes)
{
	/* y[n] = b0 x[n] + b2 x[n-2] - a1 y[n-1] - a2 y[n-2], b1 = 0, b2 = -b0 */
	static constexpr float kA1[2] = { -1.3642f, -0.8725f };
	static constexpr float kA2[2] = { 0.7548f, 0.6809f };
	static constexpr float kB0[2] = { 0.1226f, 0.3366f };
	/* Start-up of the filters, in groups of two blocks, left of the window */
	static constexpr unsigned int kWarmupGroups = 8;

	/* Only the focus window: the filters cost most of the statistics time */
	const AeRow &row = aeRows_[&stats - stats_.data()];
	if (!row.afActive)
		return;

	const unsigned int groups = std::min<size_t>({ widthInBytes / 5, afZoneX_.size(),
						       afGroupEnd_ });
	const unsigned int begin = afGroupBegin_ > kWarmupGroups ? afGroupBegin_ - kWarmupGroups : 0;
	if (begin >= groups)
		return;

	/*
	 * Start as if the line had always been as bright as its first block.
	 * From black the step rings into the window and adds a value of its
	 * own there, more than the picture in scenes with little contrast.
	 */
	const uint8_t *first0 = line0 + 5 * begin, *first1 = line1 + 5 * begin;
	float x1 = first0[0] + first0[1] + first1[0] + first1[1];
	float x2 = x1;
	float y1[2] = {}, y2[2] = {};

	for (unsigned int i = begin; i < groups; i++) {
		const uint8_t *p0 = line0 + 5 * i;
		const uint8_t *p1 = line1 + 5 * i;
		const unsigned int zone = row.af + afZoneX_[i];
		/* Two 2x2 blocks per group of four pixels */
		const float blocks[2] = {
			static_cast<float>(p0[0] + p0[1] + p1[0] + p1[1]),
			static_cast<float>(p0[2] + p0[3] + p1[2] + p1[3]),
		};

		for (float x : blocks) {
			float e = 0.0f;
			for (unsigned int f = 0; f < 2; f++) {
				const float y = kB0[f] * (x - x2) - kA1[f] * y1[f] - kA2[f] * y2[f];
				y2[f] = y1[f];
				y1[f] = y;
				e += y * y;
			}
			x2 = x1;
			x1 = x;
			if (i >= afGroupBegin_) {
				stats.afSharp[zone] += static_cast<uint64_t>(e);
				stats.afCount[zone]++;
			}
		}
	}
}

void SwStatsCpu::accumulateAe(SwIspStats &stats, unsigned int block, unsigned int r,
			      unsigned int gr, unsigned int gb, unsigned int b)
{
	if (block >= aeZoneX_.size())
		return;

	const AeRow &row = aeRows_[&stats - stats_.data()];
	const unsigned int zone = row.zone + aeZoneX_[block];
	const unsigned int values[4] = { r, gr, gb, b };
	for (unsigned int c = 0; c < 4; c++) {
		if (values[c] >= SwIspStats::kAeSaturatedLevel) {
			stats.aeSatSum[c][zone] += values[c];
			stats.aeSatCount[c][zone]++;
		} else {
			stats.aeSum[c][zone] += values[c];
			stats.aeCount[c][zone]++;
		}
	}

	const unsigned int t = row.thumb + thumbX_[block];
	stats.thumbSum[0][t] += r;
	stats.thumbSum[1][t] += (gr + gb) / 2;
	stats.thumbSum[2][t] += b;
	stats.thumbCount[t]++;
}

void SwStatsCpu::processBayerFrame2(MappedFrameBuffer &in)
{
	const uint8_t *src = in.planes()[0].data();
	const uint8_t *linePointers[3];

	/* Adjust src for starting at window_.y */
	src += window_.y * stride_;

	for (unsigned int y = 0; y < window_.height; y += 2) {
		if (y & ySkipMask_) {
			src += stride_ * 2;
			continue;
		}

		/* linePointers[0] is not used by any stats0_ functions */
		linePointers[1] = src;
		linePointers[2] = src + stride_;
		setAeRow(y, 0);
		(this->*stats0_)(linePointers, stats_[0]);
		src += stride_ * 2;
	}
}

void SwStatsCpu::processQuadBayerFrame(MappedFrameBuffer &in)
{
	const uint8_t *src = in.planes()[0].data() + window_.y * stride_;
	const uint8_t *rows[4];

	for (unsigned int y = 0; y + 3 < window_.height; y += 8) {
		for (unsigned int row = 0; row < 4; ++row)
			rows[row] = src + row * stride_ + window_.x * 5 / 4;
		statsQuadRGGB10P(rows, stats_[0]);
		src += stride_ * 8;
	}
}

/**
 * \brief Calculate statistics for a frame in one go
 * \param[in] frame The frame number
 * \param[in] bufferId ID of the statistics buffer
 * \param[in] input The frame to process
 *
 * This may only be called after a successful setWindow() call.
 */
void SwStatsCpu::processFrame(uint32_t frame, uint32_t bufferId, MappedFrameBuffer &input)
{
	if (frame % kStatPerNumFrames) {
		finishFrame(frame, bufferId);
		return;
	}

	bench_.startFrame();
	startFrame(frame);
	(this->*processFrame_)(input);

	/* PD lines for the AF of the IPA (Pixel 6 GN1, local) */
	if (pdBytes_ && input.planes()[0].size() >= pdOffset_ + pdBytes_) {
		memcpy(sharedPd_->data, input.planes()[0].data() + pdOffset_, pdBytes_);
		sharedPd_->frame = frame;
		sharedPd_->bytes = pdBytes_;
	}

	finishFrame(frame, bufferId);
	bench_.finishFrame();
}

} /* namespace libcamera */
