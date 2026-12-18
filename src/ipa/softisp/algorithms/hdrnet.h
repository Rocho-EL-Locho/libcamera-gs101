/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Forward pass of an HDRnet coefficient network (local tone mapping grid)
 */

#pragma once

#include <map>
#include <string>
#include <vector>

namespace libcamera {

namespace ipa::softisp::algorithms {

/*
 * The network of HDRnet (Gharbi et al., "Deep bilateral learning for
 * real-time image enhancement"), as the Pixel 6 camera HAL uses it for its
 * local tone mapping: from a downscaled image (RGB and the luminance times the
 * HDR ratio) it predicts a bilateral grid of affine coefficients. Layers:
 * splat (4 x 3x3 conv, stride 2), local (2 x 3x3 conv), global (2 x 3x3 conv
 * stride 2, 3 fully connected), fusion (relu(local + global)), prediction (1x1
 * conv). The weights come from a file (see load()); TensorFlow semantics, NHWC,
 * SAME padding.
 */
class Hdrnet
{
public:
	static constexpr unsigned int kInputWidth = 256;
	static constexpr unsigned int kInputHeight = 192;
	static constexpr unsigned int kInputChannels = 4;
	static constexpr unsigned int kGridWidth = 16;
	static constexpr unsigned int kGridHeight = 12;
	static constexpr unsigned int kGridDepth = 8;
	static constexpr unsigned int kGridSize = kGridWidth * kGridHeight * kGridDepth * 2;

	int load(const std::string &path);
	bool loaded() const { return !tensors_.empty(); }

	/*
	 * input: kInputHeight x kInputWidth x kInputChannels (row-major, HWC);
	 * grid: [y][x][depth][2] with the slope and the offset.
	 */
	void run(const float *input, float *grid);

private:
	struct Tensor {
		std::vector<unsigned int> dims;
		std::vector<float> data;
	};

	struct Layer {
		const Tensor *weights = nullptr;
		const Tensor *biases = nullptr;
	};

	int layer(const std::string &name, std::vector<unsigned int> dims,
		  bool biases, Layer &layer);

	static void conv(const float *in, unsigned int height, unsigned int width,
			 const Layer &layer, unsigned int stride, bool relu, float *out,
			 unsigned int &outHeight, unsigned int &outWidth);
	static void dense(const float *in, const Layer &layer, bool relu, float *out);

	std::map<std::string, Tensor> tensors_;
	Layer splat_[4];
	Layer local_[2];
	Layer global_[2];
	Layer fc_[3];
	Layer prediction_;

	std::vector<float> a_;
	std::vector<float> b_;
	std::vector<float> localOut_;
};

} /* namespace ipa::softisp::algorithms */

} /* namespace libcamera */
