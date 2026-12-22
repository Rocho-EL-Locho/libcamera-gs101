/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Local tone mapping with an HDRnet grid
 */

#include "ltm.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <pthread.h>

#include <libcamera/base/log.h>
#include <libcamera/base/utils.h>

#include "softisp/ipa_context.h"

namespace libcamera {

LOG_DEFINE_CATEGORY(IPASoftLtm)

namespace ipa::softisp::algorithms {

/*
 * The local tone mapping of the Pixel 6 camera HAL: the sensor is exposed with
 * the short TET of the gcam AE, an HDRnet network predicts from a downscaled
 * image a bilateral grid that brightens the image locally towards the long TET
 * (hdr ratio = long / short). The grid is post-processed like the HAL does it
 * (slope A = s (hdr ratio - 1) + 1, 3x3 Gaussian, temporal blending with the
 * previous grid rescaled to the new ratio) and applied by the GPU debayer.
 *
 *   - Ltm:
 *       model: /usr/lib/gcam-oriole/hdrnet0.hdrw
 *       gridFilter: 0.75       # weight of the previous grid
 *       tetFilter: ...         # weight of the previous exposures (TetFilter)
 *
 * Without the model file there is no local tone mapping. The algorithm must
 * come after GcamAe, which provides the hdr ratio.
 *
 * The network takes tens of milliseconds on a small core, so it runs in a
 * worker thread: a statistics frame starts a grid when the worker is idle, and
 * the next frame after it has finished picks the grid up.
 */
Ltm::~Ltm()
{
	if (!thread_.joinable())
		return;

	{
		std::lock_guard<std::mutex> lock(mutex_);
		abort_ = true;
	}
	cv_.notify_all();
	thread_.join();
}

int Ltm::init([[maybe_unused]] IPAContext &context, const ValueNode &tuningData)
{
	gridFilter_ = std::clamp(tuningData["gridFilter"].get<double>(0.75), 0.0, 0.99);
	tetFilter_.setStrength(std::clamp(tuningData["tetFilter"].get<double>(0.0), 0.0, 0.99));

	std::string model = tuningData["model"].get<std::string>("");
	if (model.empty() || net_.load(model)) {
		LOG(IPASoftLtm, Warning)
			<< "No HDRnet model, no local tone mapping";
		return 0;
	}

	input_.resize(Hdrnet::kInputWidth * Hdrnet::kInputHeight * Hdrnet::kInputChannels);
	raw_.resize(Hdrnet::kGridSize);
	result_.resize(Hdrnet::kGridSize);
	previous_.resize(Hdrnet::kGridSize);
	grid_.resize(Hdrnet::kGridSize);

	thread_ = std::thread(&Ltm::worker, this);
	pthread_setname_np(thread_.native_handle(), "IPASoftLtm");

	return 0;
}

int Ltm::configure([[maybe_unused]] IPAContext &context,
		   [[maybe_unused]] const IPAConfigInfo &configInfo)
{
	/* Drop a grid of the previous configuration. */
	std::unique_lock<std::mutex> lock(mutex_);
	cv_.wait(lock, [&] { return !busy_ || done_; });
	busy_ = false;
	done_ = false;

	havePrevious_ = false;
	written_ = 0;
	tetFilter_.reset();
	return 0;
}

/*
 * The network input: the downscaled image in linear RGB after black level,
 * lens shading, white balance and colour correction, normalised to the short
 * TET, and the luminance times the hdr ratio.
 *
 * The IPA thread copies the downscaled image and folds white balance,
 * normalisation and exposure into the colour correction matrix; the per pixel
 * loop in the worker works on plain floats (packages are built with -Os), with
 * the lens shading interpolation positions computed per column and per row.
 */
void Ltm::setUpJob(const IPAContext &context, const uint32_t frame,
		   const IPAFrameContext &frameContext, const SwIspStats *stats)
{
	constexpr unsigned int w = Hdrnet::kInputWidth, h = Hdrnet::kInputHeight;
	const auto &lsc = context.activeState.lsc;
	const auto &awb = frameContext.awb.gains;
	const auto &ae = context.activeState.gcamAe;
	const double exposureGain = ae.shortTet > 0.0 && ae.statsTet > 0.0
					    ? ae.shortTet / ae.statsTet
					    : 1.0;

	job_.black = context.activeState.blc.level;
	job_.hdrRatio = std::max(ae.hdrRatio, 1.0);
	if (tetFilter_.enabled()) {
		/* The hdr ratio of the AE has the limit for the long TET */
		job_.hdrRatio = tetFilter_.hdrRatio(ae.targetShortTet,
						    ae.targetShortTet * job_.hdrRatio,
						    ae.statsTet, frame - jobFrame_);
		jobFrame_ = frame;
	}

	const float scale = exposureGain / (255.0 - job_.black);
	for (unsigned int i = 0; i < 3; i++) {
		for (unsigned int j = 0; j < 3; j++) {
			const float ccm = context.ccmEnabled ? frameContext.ccm.ccm[i][j]
							     : (i == j ? 1.0f : 0.0f);
			job_.matrix[i][j] = ccm * awb[j] * scale;
		}
	}

	const unsigned int gw = lsc.grid.width, gh = lsc.grid.height;
	job_.shading = gw >= 2 && gh >= 2 && lsc.gains.size() == gw * gh;
	job_.gridWidth = gw;
	if (job_.shading) {
		job_.lscGains.resize(lsc.gains.size() * 3);
		for (unsigned int i = 0; i < lsc.gains.size(); i++)
			for (unsigned int c = 0; c < 3; c++)
				job_.lscGains[i * 3 + c] = lsc.gains[i][c];

		auto taps = [](unsigned int n, unsigned int cells, std::vector<Tap> &out) {
			out.resize(n);
			for (unsigned int k = 0; k < n; k++) {
				const float g = (k + 0.5f) / n * (cells - 1);
				const unsigned int i = std::min<unsigned int>(g, cells - 2);
				out[k] = { i, g - i };
			}
		};
		taps(w, gw, job_.columns);
		taps(h, gh, job_.rows);
	}

	for (unsigned int c = 0; c < 3; c++)
		job_.sum[c].assign(stats->thumbSum[c].begin(), stats->thumbSum[c].end());
	job_.count.assign(stats->thumbCount.begin(), stats->thumbCount.end());
}

void Ltm::buildInput()
{
	constexpr unsigned int w = Hdrnet::kInputWidth, h = Hdrnet::kInputHeight;
	const float black = job_.black;
	const float (&m)[3][3] = job_.matrix;
	const bool shading = job_.shading;
	const unsigned int gw = job_.gridWidth;
	const float hdrRatio = job_.hdrRatio;

	const uint16_t *sumR = job_.sum[0].data();
	const uint16_t *sumG = job_.sum[1].data();
	const uint16_t *sumB = job_.sum[2].data();
	const uint8_t *count = job_.count.data();
	const float *gains = job_.lscGains.data();
	const Tap *columns = job_.columns.data();
	const Tap *rows = job_.rows.data();
	float *out = input_.data();

	for (unsigned int y = 0; y < h; y++) {
		const float *gainRow = shading ? gains + rows[y].index * gw * 3 : nullptr;
		const float fy = shading ? rows[y].weight : 0.0f;

		for (unsigned int x = 0; x < w; x++, out += Hdrnet::kInputChannels) {
			const unsigned int t = y * w + x;
			const unsigned int n = count[t];
			if (!n) {
				out[0] = out[1] = out[2] = out[3] = 0.0f;
				continue;
			}

			const float inv = 1.0f / n;
			float v[3] = { sumR[t] * inv - black, sumG[t] * inv - black,
				       sumB[t] * inv - black };

			if (shading) {
				const float fx = columns[x].weight;
				const float *g00 = gainRow + columns[x].index * 3;
				const float *g01 = g00 + 3;
				const float *g10 = g00 + gw * 3;
				const float *g11 = g10 + 3;
				for (unsigned int c = 0; c < 3; c++) {
					const float top = g00[c] + (g01[c] - g00[c]) * fx;
					const float bottom = g10[c] + (g11[c] - g10[c]) * fx;
					v[c] *= top + (bottom - top) * fy;
				}
			}

			for (unsigned int c = 0; c < 3; c++)
				out[c] = std::clamp(m[c][0] * v[0] + m[c][1] * v[1] + m[c][2] * v[2],
						    0.0f, 1.0f);
			const float luma = 0.298828f * out[0] + 0.586914f * out[1] + 0.114258f * out[2];
			out[3] = luma * hdrRatio;
		}
	}
}

void Ltm::postProcess()
{
	constexpr unsigned int gw = Hdrnet::kGridWidth, gh = Hdrnet::kGridHeight;
	constexpr unsigned int depth = Hdrnet::kGridDepth * 2;
	const double hdrRatio = job_.hdrRatio;

	/* Slope relative to the hdr ratio, offset as predicted. */
	for (unsigned int i = 0; i < Hdrnet::kGridSize; i += 2) {
		raw_[i] = raw_[i] * (hdrRatio - 1.0) + 1.0;
	}

	/* 3x3 Gaussian over the cells, edges repeated. */
	static constexpr float kWeights[3] = { 0.1221f, 0.3319f, 0.1221f };
	static constexpr float kCorner = 0.0449f;
	const float total = 4 * kCorner + 4 * 0.1221f + 0.3319f;
	for (unsigned int y = 0; y < gh; y++) {
		for (unsigned int x = 0; x < gw; x++) {
			for (unsigned int k = 0; k < depth; k++) {
				float sum = 0.0f;
				for (int dy = -1; dy <= 1; dy++) {
					const unsigned int yy = std::clamp<int>(y + dy, 0, gh - 1);
					for (int dx = -1; dx <= 1; dx++) {
						const unsigned int xx = std::clamp<int>(x + dx, 0, gw - 1);
						const float wgt = (dx && dy) ? kCorner
							       : (dx || dy) ? kWeights[0]
									    : kWeights[1];
						sum += wgt * raw_[(yy * gw + xx) * depth + k];
					}
				}
				result_[(y * gw + x) * depth + k] = sum / total;
			}
		}
	}

	/* Temporal blending, the previous slope rescaled to the new ratio. */
	if (havePrevious_ && previousHdrRatio_ > 1.0) {
		const float rescale = (hdrRatio - 1.0) / (previousHdrRatio_ - 1.0);
		for (unsigned int i = 0; i < Hdrnet::kGridSize; i += 2) {
			const float oldA = (previous_[i] - 1.0f) * rescale + 1.0f;
			result_[i] = result_[i] * (1.0f - gridFilter_) + oldA * gridFilter_;
			result_[i + 1] = result_[i + 1] * (1.0f - gridFilter_) +
					 previous_[i + 1] * gridFilter_;
		}
	}

	previous_ = result_;
	previousHdrRatio_ = hdrRatio;
	havePrevious_ = true;
}

void Ltm::worker()
{
	while (true) {
		{
			std::unique_lock<std::mutex> lock(mutex_);
			cv_.wait(lock, [&] { return start_ || abort_; });
			if (abort_)
				return;
			start_ = false;
		}

		const auto start = utils::clock::now();
		buildInput();
		const auto built = utils::clock::now();
		net_.run(input_.data(), raw_.data());
		postProcess();
		const auto end = utils::clock::now();

		{
			std::lock_guard<std::mutex> lock(mutex_);
			inputMs_ = std::chrono::duration<double, std::milli>(built - start).count();
			networkMs_ = std::chrono::duration<double, std::milli>(end - built).count();
			done_ = true;
		}
		cv_.notify_all();
	}
}

/* Take over the finished grid of the worker, with mutex_ held. */
void Ltm::fetchResult()
{
	grid_ = result_;
	if (++sequence_ == 0)
		sequence_ = 1;

	float minA = grid_[0], maxA = grid_[0];
	for (unsigned int i = 0; i < Hdrnet::kGridSize; i += 2) {
		minA = std::min(minA, grid_[i]);
		maxA = std::max(maxA, grid_[i]);
	}
	LOG(IPASoftLtm, Debug)
		<< "Grid " << sequence_ << " for hdr ratio " << job_.hdrRatio
		<< ", slope " << minA << ".." << maxA << ", input " << inputMs_
		<< " ms, network " << networkMs_ << " ms";
}

void Ltm::process(IPAContext &context, const uint32_t frame,
		  IPAFrameContext &frameContext, const SwIspStats *stats,
		  [[maybe_unused]] ControlList &metadata)
{
	if (!net_.loaded())
		return;

	{
		std::lock_guard<std::mutex> lock(mutex_);
		if (done_) {
			fetchResult();
			busy_ = false;
			done_ = false;
		}
		if (busy_)
			return;
	}

	if (!stats->valid || !stats->aeValid)
		return;

	/* The worker is idle and does not touch the job until started. */
	setUpJob(context, frame, frameContext, stats);
	{
		std::lock_guard<std::mutex> lock(mutex_);
		busy_ = true;
		start_ = true;
	}
	cv_.notify_all();
}

void Ltm::prepare([[maybe_unused]] IPAContext &context,
		  [[maybe_unused]] const uint32_t frame,
		  [[maybe_unused]] IPAFrameContext &frameContext,
		  DebayerParams *params)
{
	if (!net_.loaded() || !sequence_) {
		params->ltmSequence = 0;
		return;
	}
	if (written_ == sequence_)
		return;

	std::copy(grid_.begin(), grid_.end(), params->ltmGrid.begin());
	params->ltmSequence = sequence_;
	written_ = sequence_;
}

REGISTER_IPA_ALGORITHM(Ltm, "Ltm")

} /* namespace ipa::softisp::algorithms */

} /* namespace libcamera */
