/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Forward pass of an HDRnet coefficient network (local tone mapping grid)
 */

#include "hdrnet.h"

#include <algorithm>
#include <errno.h>
#include <fstream>
#include <stdint.h>
#include <string.h>

#include <libcamera/base/log.h>

namespace libcamera {

LOG_DEFINE_CATEGORY(IPASoftHdrnet)

namespace ipa::softisp::algorithms {

namespace {

/*
 * Four floats per operation. Packages are built with -Os, which does not
 * vectorise, so the inner loops use vector types explicitly; the output
 * channels of convolutions are multiples of eight, those of fully connected
 * layers multiples of four (checked when loading).
 */
typedef float Float4 __attribute__((vector_size(16)));

/* Four floats anywhere in a float array. */
typedef float Float4Unaligned __attribute__((vector_size(16), aligned(4), may_alias));

/*
 * Forced inline: -Os otherwise keeps some of these as functions, and the
 * calls push the accumulators out of the vector registers.
 */
[[gnu::always_inline]] inline Float4 load4(const float *p)
{
	return *reinterpret_cast<const Float4Unaligned *>(p);
}

[[gnu::always_inline]] inline void store4(float *p, Float4 v)
{
	*reinterpret_cast<Float4Unaligned *>(p) = v;
}

[[gnu::always_inline]] inline Float4 splat4(float x)
{
	return Float4{ x, x, x, x };
}

[[gnu::always_inline]] inline Float4 bias4(const float *biases, unsigned int i)
{
	return biases ? load4(biases + i * 4) : splat4(0.0f);
}

[[gnu::always_inline]] inline void put4(float *dst, unsigned int i, Float4 a, bool relu)
{
	const Float4 zero = splat4(0.0f);
	store4(dst + i * 4, relu ? (a > zero ? a : zero) : a);
}

/*
 * The input pixels under the kernel for one output pixel: pixel (0, 0) of
 * the kernel at in, valid kernel rows [ky0, ky1) and columns [kx0, kx1).
 */
struct Window {
	const float *in;
	unsigned int width;
	unsigned int ci;
	unsigned int co;
	unsigned int kw;
	int ky0, ky1, kx0, kx1;
};

/*
 * N * 4 output channels of one output pixel. The accumulators are separate
 * variables, so that they stay in registers at -Os too and the additions of
 * different channels do not wait for each other.
 */
template<unsigned int N>
void accumulate(const Window &win, const float *w, const float *biases,
		bool relu, float *dst)
{
	static_assert(N == 2 || N == 4 || N == 8);

	const Float4 zero = splat4(0.0f);
	Float4 a0 = bias4(biases, 0), a1 = bias4(biases, 1), a2 = zero, a3 = zero;
	Float4 a4 = zero, a5 = zero, a6 = zero, a7 = zero;
	if constexpr (N >= 4) {
		a2 = bias4(biases, 2);
		a3 = bias4(biases, 3);
	}
	if constexpr (N == 8) {
		a4 = bias4(biases, 4);
		a5 = bias4(biases, 5);
		a6 = bias4(biases, 6);
		a7 = bias4(biases, 7);
	}

	for (int ky = win.ky0; ky < win.ky1; ky++) {
		for (int kx = win.kx0; kx < win.kx1; kx++) {
			const float *px = win.in + (ky * win.width + kx) * win.ci;
			const float *wr = w + (ky * win.kw + kx) * win.ci * win.co;
			for (unsigned int c = 0; c < win.ci; c++, wr += win.co) {
				const Float4 v = splat4(px[c]);
				a0 += v * load4(wr);
				a1 += v * load4(wr + 4);
				if constexpr (N >= 4) {
					a2 += v * load4(wr + 8);
					a3 += v * load4(wr + 12);
				}
				if constexpr (N == 8) {
					a4 += v * load4(wr + 16);
					a5 += v * load4(wr + 20);
					a6 += v * load4(wr + 24);
					a7 += v * load4(wr + 28);
				}
			}
		}
	}

	put4(dst, 0, a0, relu);
	put4(dst, 1, a1, relu);
	if constexpr (N >= 4) {
		put4(dst, 2, a2, relu);
		put4(dst, 3, a3, relu);
	}
	if constexpr (N == 8) {
		put4(dst, 4, a4, relu);
		put4(dst, 5, a5, relu);
		put4(dst, 6, a6, relu);
		put4(dst, 7, a7, relu);
	}
}

} /* namespace */

/*
 * Weights file: "HDRW", u32 version 1, u32 count; per tensor u32 name length,
 * name, u32 rank, u32 dimensions[rank], float32 data in TensorFlow order
 * (convolutions [kh, kw, ci, co], fully connected [in, out]), little endian.
 */
int Hdrnet::load(const std::string &path)
{
	tensors_.clear();

	std::ifstream file(path, std::ios::binary);
	auto read = [&](void *p, size_t n) {
		file.read(static_cast<char *>(p), n);
		return file.good();
	};

	char magic[4];
	uint32_t version, count;
	if (!read(magic, 4) || memcmp(magic, "HDRW", 4) || !read(&version, 4) ||
	    version != 1 || !read(&count, 4) || count > 256) {
		LOG(IPASoftHdrnet, Error) << "Invalid weights file " << path;
		return -EINVAL;
	}

	for (uint32_t i = 0; i < count; i++) {
		uint32_t length, rank;
		if (!read(&length, 4) || length > 256)
			return -EINVAL;
		std::string name(length, '\0');
		if (!read(name.data(), length) || !read(&rank, 4) || rank > 4)
			return -EINVAL;

		Tensor tensor;
		size_t size = 1;
		for (uint32_t d = 0; d < rank; d++) {
			uint32_t dim;
			if (!read(&dim, 4) || !dim || dim > 4096)
				return -EINVAL;
			tensor.dims.push_back(dim);
			size *= dim;
		}
		if (size > (1u << 22))
			return -EINVAL;
		tensor.data.resize(size);
		if (!read(tensor.data.data(), size * sizeof(float)))
			return -EINVAL;
		tensors_[name] = std::move(tensor);
	}

	/* Channel counts as the weights give them, checked layer by layer. */
	int ret = 0;
	ret |= layer("splat/conv1", { 3, 3, kInputChannels, 0 }, true, splat_[0]);
	for (unsigned int l = 1; l < 4 && !ret; l++)
		ret |= layer("splat/conv" + std::to_string(l + 1),
			     { 3, 3, splat_[l - 1].weights->dims[3], 0 }, true, splat_[l]);
	if (ret)
		goto invalid;

	{
		const unsigned int splat = splat_[3].weights->dims[3];
		ret |= layer("local/conv1", { 3, 3, splat, 0 }, true, local_[0]);
		if (ret)
			goto invalid;
		const unsigned int local = local_[0].weights->dims[3];
		ret |= layer("local/conv2", { 3, 3, local, local }, false, local_[1]);
		ret |= layer("global/conv1", { 3, 3, splat, 0 }, true, global_[0]);
		if (ret)
			goto invalid;
		const unsigned int global = global_[0].weights->dims[3];
		ret |= layer("global/conv2", { 3, 3, global, global }, true, global_[1]);

		/* Two stride 2 convolutions from the 12x16 splat output: 3x4. */
		const unsigned int flat = (kGridHeight / 4) * (kGridWidth / 4) * global;
		ret |= layer("global/fc1", { flat, 0 }, true, fc_[0]);
		if (ret)
			goto invalid;
		ret |= layer("global/fc2", { fc_[0].weights->dims[1], 0 }, true, fc_[1]);
		if (ret)
			goto invalid;
		ret |= layer("global/fc3", { fc_[1].weights->dims[1], local }, true, fc_[2]);
		ret |= layer("prediction/conv1", { 1, 1, local, kGridDepth * 2 }, true, prediction_);
	}
	if (ret)
		goto invalid;

	LOG(IPASoftHdrnet, Debug) << "Loaded " << count << " tensors from " << path;
	return 0;

invalid:
	LOG(IPASoftHdrnet, Error) << "Unexpected network layout in " << path;
	tensors_.clear();
	return -EINVAL;
}

/* A layer's weights must match dims (0 = any), its biases the output channels. */
int Hdrnet::layer(const std::string &name, std::vector<unsigned int> dims, bool biases,
		  Layer &layer)
{
	auto weights = tensors_.find(name + "/weights");
	if (weights == tensors_.end() || weights->second.dims.size() != dims.size() ||
	    weights->second.dims.back() % (dims.size() == 4 ? 8 : 4))
		return -EINVAL;
	for (unsigned int i = 0; i < dims.size(); i++)
		if (dims[i] && weights->second.dims[i] != dims[i])
			return -EINVAL;
	layer.weights = &weights->second;

	layer.biases = nullptr;
	if (biases) {
		auto b = tensors_.find(name + "/biases");
		if (b == tensors_.end() || b->second.dims.size() != 1 ||
		    b->second.dims[0] != weights->second.dims.back())
			return -EINVAL;
		layer.biases = &b->second;
	}

	return 0;
}

/* Convolution with TensorFlow's SAME padding (the extra row/column at the end). */
void Hdrnet::conv(const float *in, unsigned int height, unsigned int width,
		  const Layer &layer, unsigned int stride, bool relu, float *out,
		  unsigned int &outHeight, unsigned int &outWidth)
{
	const auto &dims = layer.weights->dims;
	const unsigned int kh = dims[0], kw = dims[1], ci = dims[2], co = dims[3];
	const float *w = layer.weights->data.data();
	const float *biases = layer.biases ? layer.biases->data.data() : nullptr;

	outHeight = (height + stride - 1) / stride;
	outWidth = (width + stride - 1) / stride;
	const int padTop = std::max<int>((outHeight - 1) * stride + kh - height, 0) / 2;
	const int padLeft = std::max<int>((outWidth - 1) * stride + kw - width, 0) / 2;

	/* Output channels per pass, in vectors of four. */
	const unsigned int vectors = co % 32 == 0 ? 8 : co % 16 == 0 ? 4 : 2;

	for (unsigned int oy = 0; oy < outHeight; oy++) {
		const int iy = static_cast<int>(oy * stride) - padTop;
		const int ky0 = std::max(-iy, 0);
		const int ky1 = std::min<int>(kh, static_cast<int>(height) - iy);

		for (unsigned int ox = 0; ox < outWidth; ox++) {
			const int ix = static_cast<int>(ox * stride) - padLeft;
			const Window win = {
				in + (iy * static_cast<int>(width) + ix) * static_cast<int>(ci),
				width, ci, co, kw,
				ky0, ky1, std::max(-ix, 0),
				std::min<int>(kw, static_cast<int>(width) - ix),
			};
			float *dst = out + (oy * outWidth + ox) * co;

			for (unsigned int o = 0; o < co; o += vectors * 4) {
				const float *b = biases ? biases + o : nullptr;
				switch (vectors) {
				case 8:
					accumulate<8>(win, w + o, b, relu, dst + o);
					break;
				case 4:
					accumulate<4>(win, w + o, b, relu, dst + o);
					break;
				default:
					accumulate<2>(win, w + o, b, relu, dst + o);
					break;
				}
			}
		}
	}
}

void Hdrnet::dense(const float *in, const Layer &layer, bool relu, float *out)
{
	const unsigned int n = layer.weights->dims[0], m = layer.weights->dims[1];
	const float *w = layer.weights->data.data();

	memcpy(out, layer.biases->data.data(), m * sizeof(float));
	for (unsigned int i = 0; i < n; i++) {
		const Float4 v = splat4(in[i]);
		const float *wr = w + i * m;
		for (unsigned int j = 0; j < m; j += 4)
			store4(out + j, load4(out + j) + v * load4(wr + j));
	}
	if (relu)
		for (unsigned int j = 0; j < m; j++)
			out[j] = std::max(out[j], 0.0f);
}

void Hdrnet::run(const float *input, float *grid)
{
	unsigned int h = kInputHeight, w = kInputWidth, oh, ow;

	/* The splat outputs halve in size, the local path stays at the last one. */
	size_t largest = 0;
	for (unsigned int l = 0; l < 4; l++)
		largest = std::max<size_t>(largest, (kInputHeight >> (l + 1)) * (kInputWidth >> (l + 1)) *
							    splat_[l].weights->dims[3]);
	largest = std::max<size_t>(largest, (kInputHeight >> 4) * (kInputWidth >> 4) *
						    local_[0].weights->dims[3]);
	a_.resize(largest);
	b_.resize(largest);

	/* Splat: four stride 2 convolutions down to the grid resolution. */
	conv(input, h, w, splat_[0], 2, true, a_.data(), oh, ow);
	h = oh;
	w = ow;
	float *src = a_.data(), *dst = b_.data();
	for (unsigned int l = 1; l < 4; l++) {
		conv(src, h, w, splat_[l], 2, true, dst, oh, ow);
		h = oh;
		w = ow;
		std::swap(src, dst);
	}
	const float *splat = src;
	const unsigned int sh = h, sw = w;

	/* Local path, the second convolution without bias and relu. */
	const unsigned int local = local_[0].weights->dims[3];
	localOut_.resize(sh * sw * local);
	conv(splat, sh, sw, local_[0], 1, true, dst, oh, ow);
	conv(dst, sh, sw, local_[1], 1, false, localOut_.data(), oh, ow);

	/* Global path: two stride 2 convolutions, three fully connected layers. */
	std::vector<float> g1, g2;
	g1.resize(sh * sw * global_[0].weights->dims[3]);
	conv(splat, sh, sw, global_[0], 2, true, g1.data(), oh, ow);
	g2.resize(oh * ow * global_[1].weights->dims[3]);
	unsigned int gh = oh, gw = ow;
	conv(g1.data(), gh, gw, global_[1], 2, true, g2.data(), oh, ow);

	std::vector<float> f1(fc_[0].weights->dims[1]), f2(fc_[1].weights->dims[1]),
		f3(fc_[2].weights->dims[1]);
	dense(g2.data(), fc_[0], true, f1.data());
	dense(f1.data(), fc_[1], true, f2.data());
	dense(f2.data(), fc_[2], false, f3.data());

	/* Fusion: relu(local + global), the global features for every cell. */
	for (unsigned int i = 0; i < sh * sw; i++)
		for (unsigned int c = 0; c < local; c++)
			localOut_[i * local + c] = std::max(localOut_[i * local + c] + f3[c], 0.0f);

	/* Prediction: 1x1 convolution to depth x (slope, offset) per cell. */
	conv(localOut_.data(), sh, sw, prediction_, 1, false, grid, oh, ow);
}

} /* namespace ipa::softisp::algorithms */

} /* namespace libcamera */
