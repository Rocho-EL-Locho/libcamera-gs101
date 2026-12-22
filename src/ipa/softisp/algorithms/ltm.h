/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Local tone mapping with an HDRnet grid
 */

#pragma once

#include <condition_variable>
#include <mutex>
#include <stdint.h>
#include <string>
#include <thread>
#include <vector>

#include "algorithm.h"
#include "hdrnet.h"
#include "tet_filter.h"

namespace libcamera {

namespace ipa::softisp::algorithms {

class Ltm : public Algorithm
{
public:
	Ltm() = default;
	~Ltm();

	int init(IPAContext &context, const ValueNode &tuningData) override;
	int configure(IPAContext &context, const IPAConfigInfo &configInfo) override;
	void prepare(IPAContext &context, const uint32_t frame,
		     IPAFrameContext &frameContext, DebayerParams *params) override;
	void process(IPAContext &context, const uint32_t frame,
		     IPAFrameContext &frameContext, const SwIspStats *stats,
		     ControlList &metadata) override;

private:
	/* Interpolation position in the lens shading grid: cell and weight. */
	struct Tap {
		unsigned int index;
		float weight;
	};

	/* Everything the worker needs for one grid, set up by the IPA thread. */
	struct Job {
		std::vector<uint16_t> sum[3];
		std::vector<uint8_t> count;
		float black;
		float matrix[3][3];
		bool shading;
		unsigned int gridWidth;
		std::vector<float> lscGains;
		std::vector<Tap> columns;
		std::vector<Tap> rows;
		double hdrRatio;
	};

	void setUpJob(const IPAContext &context, const uint32_t frame,
		      const IPAFrameContext &frameContext, const SwIspStats *stats);
	void buildInput();
	void postProcess();
	void worker();
	void fetchResult();

	Hdrnet net_;
	double gridFilter_;
	TetFilter tetFilter_;

	/* The worker thread; the flags are protected by mutex_. */
	std::thread thread_;
	std::mutex mutex_;
	std::condition_variable cv_;
	bool start_ = false;
	bool abort_ = false;
	bool busy_ = false;
	bool done_ = false;

	/* Used by the worker while busy_ is set, by the IPA thread otherwise. */
	Job job_;
	std::vector<float> input_;
	std::vector<float> raw_;
	std::vector<float> result_;
	std::vector<float> previous_;
	double previousHdrRatio_ = 1.0;
	bool havePrevious_ = false;
	double inputMs_ = 0.0;
	double networkMs_ = 0.0;

	/* Used by the IPA thread only. */
	std::vector<float> grid_;
	uint32_t sequence_ = 0;
	uint32_t written_ = 0;
	uint32_t jobFrame_ = 0;
};

} /* namespace ipa::softisp::algorithms */

} /* namespace libcamera */
