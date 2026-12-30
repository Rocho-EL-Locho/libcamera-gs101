/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * Focus statistics of the software ISP in a window that moves: only its zones
 * are filled, and with the same values wherever the window starts
 */

#include <iostream>
#include <memory>
#include <sys/mman.h>
#include <unistd.h>
#include <vector>

#include <libcamera/camera_manager.h>
#include <libcamera/formats.h>
#include <libcamera/framebuffer.h>
#include <libcamera/stream.h>

#include "libcamera/internal/mapped_framebuffer.h"
#include "libcamera/internal/software_isp/swstats_cpu.h"

#include "test.h"

using namespace std;
using namespace libcamera;

class SwStatsAfWindowTest : public Test
{
protected:
	static constexpr unsigned int kWidth = 1600;
	static constexpr unsigned int kHeight = 1200;
	static constexpr unsigned int kStride = kWidth * 5 / 4;

	int init() override
	{
		int fd = memfd_create("swstats-af-window", MFD_CLOEXEC);
		if (fd < 0 || ftruncate(fd, kStride * kHeight))
			return TestFail;
		void *memory = mmap(nullptr, kStride * kHeight, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
		if (memory == MAP_FAILED)
			return TestFail;

		/* Noise with a contrast that grows to the right and downwards */
		uint8_t *p = static_cast<uint8_t *>(memory);
		uint32_t random = 1;
		for (unsigned int y = 0; y < kHeight; y++) {
			for (unsigned int x = 0; x < kStride; x++) {
				random = random * 1103515245 + 12345;
				const unsigned int depth = 4 + 60 * x / kStride + 40 * y / kHeight;
				*p++ = x % 5 == 4 ? 0 : 100 + (random >> 16) % depth;
			}
		}
		munmap(memory, kStride * kHeight);

		FrameBuffer::Plane plane{ SharedFD(std::move(fd)), 0, kStride * kHeight };
		buffer_ = make_unique<FrameBuffer>(vector<FrameBuffer::Plane>{ plane });
		return TestPass;
	}

	SwIspStats measure(SwStatsCpu &stats, const SwIspStats *result, unsigned int frame)
	{
		MappedFrameBuffer in(buffer_.get(), MappedFrameBuffer::MapFlag::Read);
		stats.processFrame(frame, 0, in);
		return *result;
	}

	int run() override
	{
		CameraManager manager;
		SwStatsCpu stats(manager);
		StreamConfiguration config;
		config.pixelFormat = formats::SRGGB10_CSI2P;
		config.size = Size(kWidth, kHeight);
		config.stride = kStride;
		if (stats.configure(config))
			return TestFail;
		stats.setWindow(Rectangle(config.size));
		const void *memory = mmap(nullptr, sizeof(SwIspStats), PROT_READ, MAP_SHARED, stats.getStatsFD().get(), 0);
		if (memory == MAP_FAILED)
			return TestFail;
		const SwIspStats *result = static_cast<const SwIspStats *>(memory);

		constexpr unsigned int width = SwIspStats::kAfGridWidth, height = SwIspStats::kAfGridHeight;
		int bad = 0;
		/* Everything, then parts of it, among them the default and the edges */
		SwIspStats::AfWindow whole;
		whole = { 0, width, 0, height };
		SwIspStats::AfWindow standard;
		const SwIspStats first = measure(stats, result, 0);
		stats.setAfWindow(whole);
		const SwIspStats all = measure(stats, result, 2);
		if (!(first.afWindow == standard) || !(all.afWindow == whole)) {
			cerr << "The statistics do not name their window" << endl;
			bad++;
		}
		unsigned int frame = 4;
		for (const SwIspStats::AfWindow &w : { standard, { 0, 3, 0, 3 }, { 13, 16, 9, 12 }, { 13, 16, 0, 3 }, { 2, 14, 5, 6 }, whole }) {
			stats.setAfWindow(w);
			const SwIspStats s = measure(stats, result, frame);
			frame += 2;
			for (unsigned int y = 0; y < height; y++) {
				for (unsigned int x = 0; x < width; x++) {
					const unsigned int z = y * width + x;
					const bool inside = x >= w.x0 && x < w.x1 && y >= w.y0 && y < w.y1;
					/* The filters start a bit to the left of the window */
					const double part = static_cast<double>(s.afSharp[z]) / all.afSharp[z];
					if (inside ? s.afCount[z] != all.afCount[z] || part < 0.99 || part > 1.01
						   : s.afCount[z] || s.afSharp[z]) {
						cerr << "Window " << +w.x0 << "-" << +w.x1 << " x " << +w.y0 << "-" << +w.y1
						     << ", zone " << x << " x " << y << ": " << s.afSharp[z] << " of "
						     << all.afSharp[z] << " from " << s.afCount[z] << endl;
						bad++;
					}
				}
			}
			/* The exposure does not care */
			if (s.aeSum != all.aeSum || s.thumbSum != all.thumbSum)
				bad++;
		}
		if (!all.afSharp[0] || !all.afSharp[width * height - 1] || all.afSharp[width * height - 1] < 2 * all.afSharp[0])
			bad++;

		munmap(const_cast<void *>(memory), sizeof(SwIspStats));
		return bad ? TestFail : TestPass;
	}

private:
	unique_ptr<FrameBuffer> buffer_;
};

TEST_REGISTER(SwStatsAfWindowTest)
