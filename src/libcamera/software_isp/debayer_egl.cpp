/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2024, Linaro Ltd.
 *
 * Authors:
 * Bryan O'Donoghue <bryan.odonoghue@linaro.org>
 *
 */

#include "debayer_egl.h"

#include <algorithm>
#include <assert.h>
#include <cmath>
#include <memory>
#include <span>
#include <stdlib.h>
#include <string.h>
#include <string>
#include <tuple>
#include <vector>

#include <libcamera/base/utils.h>

#include <libcamera/formats.h>

#include "libcamera/internal/formats.h"
#include "libcamera/internal/framebuffer.h"
#include "libcamera/internal/software_isp/quad_bayer.h"

#include "../shaders/glsl_shaders.h"

namespace libcamera {

/**
 * \class DebayerEGL
 * \brief Class for debayering using an EGL Shader
 *
 * Implements an EGL shader based debayering solution.
 */

/**
 * \brief Construct a DebayerEGL object
 * \param[in] stats Statistics processing object
 * \param[in] cm The camera manager
 * \param[in] display The EGL display to use
 * \param[in] quadBayer Whether the sensor uses 2x2 same-colour cells
 */
DebayerEGL::DebayerEGL(std::unique_ptr<SwStatsCpu> stats, const CameraManager &cm,
		       EGLDisplay display, bool quadBayer)
	: Debayer(cm, quadBayer), stats_(std::move(stats)), egl_(display)
{
}

DebayerEGL::~DebayerEGL()
{
}

int DebayerEGL::getInputConfig(PixelFormat inputFormat, DebayerInputConfig &config)
{
	BayerFormat bayerFormat =
		BayerFormat::fromPixelFormat(inputFormat);

	std::vector<PixelFormat> outputFormats = { formats::XRGB8888,
						   formats::ARGB8888,
						   formats::XBGR8888,
						   formats::ABGR8888 };

	if ((bayerFormat.bitDepth == 8 || bayerFormat.bitDepth == 10) &&
	    bayerFormat.packing == BayerFormat::Packing::None &&
	    isStandardBayerOrder(bayerFormat.order)) {
		config.bpp = (bayerFormat.bitDepth + 7) & ~7;
		config.patternSize.width = 2;
		config.patternSize.height = 2;
		config.outputFormats = outputFormats;
		return 0;
	}

	if (bayerFormat.bitDepth == 10 &&
	    bayerFormat.packing == BayerFormat::Packing::CSI2 &&
	    isStandardBayerOrder(bayerFormat.order)) {
		config.bpp = 10;
		config.patternSize.width = 4; /* 5 bytes per *4* pixels */
		config.patternSize.height = 2;
		config.outputFormats = outputFormats;
		return 0;
	}

	if (bayerFormat.bitDepth == 12 &&
	    bayerFormat.packing == BayerFormat::Packing::CSI2 &&
	    isStandardBayerOrder(bayerFormat.order)) {
		config.bpp = 12;
		config.patternSize.width = 2; /* 3 bytes per *2* pixels */
		config.patternSize.height = 2;
		config.outputFormats = outputFormats;
		return 0;
	}

	LOG(Debayer, Debug)
		<< "Unsupported input format " << inputFormat;

	return -EINVAL;
}

int DebayerEGL::getShaderVariableLocations(void)
{
	attributeVertex_ = glGetAttribLocation(programId_, "vertexIn");
	attributeTexture_ = glGetAttribLocation(programId_, "textureIn");

	textureUniformBayerDataIn_ = glGetUniformLocation(programId_, "tex_y");
	awbUniformDataIn_ = glGetUniformLocation(programId_, "awb");
	ccmUniformDataIn_ = glGetUniformLocation(programId_, "ccm");
	blackLevelUniformDataIn_ = glGetUniformLocation(programId_, "blacklevel");
	gammaUniformDataIn_ = glGetUniformLocation(programId_, "gamma");
	contrastExpUniformDataIn_ = glGetUniformLocation(programId_, "contrastExp");
	lscUniformDataIn_ = glGetUniformLocation(programId_, "tex_lsc");
	lscGridUniform_ = glGetUniformLocation(programId_, "lsc_grid");
	lscScaleUniform_ = glGetUniformLocation(programId_, "lsc_scale");
	toneUniformDataIn_ = glGetUniformLocation(programId_, "tex_tone");
	toneEnableUniform_ = glGetUniformLocation(programId_, "tone_enable");
	clutUniformDataIn_ = glGetUniformLocation(programId_, "tex_clut");
	clutLsbUniform_ = glGetUniformLocation(programId_, "clut_lsb");
	clutStrengthUniform_ = glGetUniformLocation(programId_, "clut_strength");
	ltmUniformDataIn_ = glGetUniformLocation(programId_, "tex_ltm");
	ltmEnableUniform_ = glGetUniformLocation(programId_, "ltm_enable");
	chromaUniformDataIn_ = glGetUniformLocation(programId_, "tex_chroma");
	chromaStrengthUniform_ = glGetUniformLocation(programId_, "chroma_strength");
	demosaicHpfUniform_ = glGetUniformLocation(programId_, "dm_hpf");

	textureUniformStep_ = glGetUniformLocation(programId_, "tex_step");
	textureUniformSize_ = glGetUniformLocation(programId_, "tex_size");
	textureUniformStrideFactor_ = glGetUniformLocation(programId_, "stride_factor");
	textureUniformBayerFirstRed_ = glGetUniformLocation(programId_, "tex_bayer_first_red");
	textureUniformProjMatrix_ = glGetUniformLocation(programId_, "proj_matrix");

	LOG(Debayer, Debug) << "vertexIn " << attributeVertex_ << " textureIn " << attributeTexture_
			    << " tex_y " << textureUniformBayerDataIn_
			    << " awb " << awbUniformDataIn_
			    << " ccm " << ccmUniformDataIn_
			    << " blacklevel " << blackLevelUniformDataIn_
			    << " gamma " << gammaUniformDataIn_
			    << " contrastExp " << contrastExpUniformDataIn_
			    << " tex_step " << textureUniformStep_
			    << " tex_size " << textureUniformSize_
			    << " stride_factor " << textureUniformStrideFactor_
			    << " tex_bayer_first_red " << textureUniformBayerFirstRed_
			    << " proj_matrix " << textureUniformProjMatrix_
			    << " tex_lsc " << lscUniformDataIn_;
	return 0;
}

int DebayerEGL::initBayerShaders(PixelFormat inputFormat, PixelFormat outputFormat)
{
	std::span<const unsigned char> fragmentShaderData;
	std::span<const unsigned char> vertexShaderData;
	std::vector<std::string> shaderEnv;
	GLenum err;

	/* Target gles 100 glsl requires "#version x" as first directive in shader */
	egl_.pushEnv(shaderEnv, "#version 100");
	if (quadBayer_)
		egl_.pushEnv(shaderEnv, "#define QUAD_BAYER");

	/* Specify GL_OES_EGL_image_external */
	egl_.pushEnv(shaderEnv, "#extension GL_OES_EGL_image_external: enable");

	/*
	 * Tell shaders how to re-order output taking account of how the pixels
	 * are actually stored by EGL.
	 */
	switch (outputFormat) {
	case formats::ARGB8888:
	case formats::XRGB8888:
		break;
	case formats::ABGR8888:
	case formats::XBGR8888:
		egl_.pushEnv(shaderEnv, "#define SWAP_BLUE");
		break;
	default:
		LOG(Debayer, Error) << "Unsupported output format";
		return -EINVAL;
	}

	/* Pixel location parameters */
	glFormat_ = GL_LUMINANCE;
	bytesPerPixel_ = 1;
	shaderStridePixels_ = inputConfig_.stride;

	switch (inputFormat) {
	case libcamera::formats::SBGGR8:
	case libcamera::formats::SBGGR10_CSI2P:
	case libcamera::formats::SBGGR12_CSI2P:
		firstRed_x_ = 1.0;
		firstRed_y_ = 1.0;
		break;
	case libcamera::formats::SGBRG8:
	case libcamera::formats::SGBRG10_CSI2P:
	case libcamera::formats::SGBRG12_CSI2P:
		firstRed_x_ = 0.0;
		firstRed_y_ = 1.0;
		break;
	case libcamera::formats::SGRBG8:
	case libcamera::formats::SGRBG10_CSI2P:
	case libcamera::formats::SGRBG12_CSI2P:
		firstRed_x_ = 1.0;
		firstRed_y_ = 0.0;
		break;
	case libcamera::formats::SRGGB8:
	case libcamera::formats::SRGGB10_CSI2P:
	case libcamera::formats::SRGGB12_CSI2P:
		firstRed_x_ = 0.0;
		firstRed_y_ = 0.0;
		break;
	default:
		LOG(Debayer, Error) << "Unsupported input format";
		return -EINVAL;
	};

	/* Shader selection */
	switch (inputFormat) {
	case libcamera::formats::SBGGR8:
	case libcamera::formats::SGBRG8:
	case libcamera::formats::SGRBG8:
	case libcamera::formats::SRGGB8:
		fragmentShaderData = bayer_unpacked_frag;
		vertexShaderData = bayer_unpacked_vert;
		break;
	case libcamera::formats::SBGGR10_CSI2P:
	case libcamera::formats::SGBRG10_CSI2P:
	case libcamera::formats::SGRBG10_CSI2P:
	case libcamera::formats::SRGGB10_CSI2P:
		egl_.pushEnv(shaderEnv, "#define RAW10P");
		if (BayerFormat::fromPixelFormat(inputFormat).packing == BayerFormat::Packing::None) {
			fragmentShaderData = bayer_unpacked_frag;
			vertexShaderData = bayer_unpacked_vert;
			glFormat_ = GL_RG;
			bytesPerPixel_ = 2;
		} else {
			fragmentShaderData = bayer_1x_packed_frag;
			vertexShaderData = identity_vert;
			shaderStridePixels_ = width_;
			denoise_ = !quadBayer_;
			if (denoise_)
				egl_.pushEnv(shaderEnv, "#define DENOISED");
		}
		break;
	case libcamera::formats::SBGGR12_CSI2P:
	case libcamera::formats::SGBRG12_CSI2P:
	case libcamera::formats::SGRBG12_CSI2P:
	case libcamera::formats::SRGGB12_CSI2P:
		egl_.pushEnv(shaderEnv, "#define RAW12P");
		if (BayerFormat::fromPixelFormat(inputFormat).packing == BayerFormat::Packing::None) {
			fragmentShaderData = bayer_unpacked_frag;
			vertexShaderData = bayer_unpacked_vert;
			glFormat_ = GL_RG;
			bytesPerPixel_ = 2;
		} else {
			fragmentShaderData = bayer_1x_packed_frag;
			vertexShaderData = identity_vert;
			shaderStridePixels_ = width_;
		}
		break;
	};

	if (egl_.compileVertexShader(vertexShaderId_, vertexShaderData,
				     shaderEnv)) {
		LOG(Debayer, Error) << "Compile vertex shader fail";
		return -ENODEV;
	}
	utils::scope_exit vShaderGuard([&] { glDeleteShader(vertexShaderId_); });

	if (egl_.compileFragmentShader(fragmentShaderId_, fragmentShaderData,
				       shaderEnv)) {
		LOG(Debayer, Error) << "Compile fragment shader fail";
		return -ENODEV;
	}
	utils::scope_exit fShaderGuard([&] { glDeleteShader(fragmentShaderId_); });

	if (egl_.linkProgram(programId_, vertexShaderId_, fragmentShaderId_)) {
		LOG(Debayer, Error) << "Linking program fail";
		return -ENODEV;
	}

	egl_.dumpShaderSource(vertexShaderId_);
	egl_.dumpShaderSource(fragmentShaderId_);

	/* Ensure we set the programId_ */
	glUseProgram(programId_);
	err = glGetError();
	if (err != GL_NO_ERROR) {
		LOG(Debayer, Error) << "Use program error " << err;
		return -ENODEV;
	}

	std::vector<std::string> passEnv;
	egl_.pushEnv(passEnv, "#version 100");
	if (denoise_ && (initDenoiseShader(passEnv) || initTnrShader(passEnv) ||
			 initSharpenShader(passEnv)))
		return -ENODEV;

	chroma_ = denoise_ && chromaSupported_;
	if (chroma_ && initChromaShaders(passEnv))
		return -ENODEV;

	glUseProgram(programId_);

	return getShaderVariableLocations();
}

int DebayerEGL::initPassProgram(GLuint &programId, std::span<const unsigned char> fragmentShaderData,
				const std::vector<std::string> &shaderEnv)
{
	GLuint vertexShaderId;
	GLuint fragmentShaderId;

	if (egl_.compileVertexShader(vertexShaderId, identity_vert, shaderEnv)) {
		LOG(Debayer, Error) << "Compile pass vertex shader fail";
		return -ENODEV;
	}
	utils::scope_exit vShaderGuard([&] { glDeleteShader(vertexShaderId); });

	if (egl_.compileFragmentShader(fragmentShaderId, fragmentShaderData, shaderEnv)) {
		LOG(Debayer, Error) << "Compile pass fragment shader fail";
		return -ENODEV;
	}
	utils::scope_exit fShaderGuard([&] { glDeleteShader(fragmentShaderId); });

	if (egl_.linkProgram(programId, vertexShaderId, fragmentShaderId)) {
		LOG(Debayer, Error) << "Linking pass program fail";
		return -ENODEV;
	}

	return 0;
}

int DebayerEGL::initDenoiseShader(const std::vector<std::string> &shaderEnv)
{
	std::vector<std::string> binnedEnv = shaderEnv;
	egl_.pushEnv(binnedEnv, "#define BINNED");

	for (unsigned int halved : { 0, 1 }) {
		DenoiseProgram &program = dnPrograms_[halved];

		if (initPassProgram(program.id, denoise_frag, halved ? binnedEnv : shaderEnv))
			return -ENODEV;

		program.texSize = glGetUniformLocation(program.id, "tex_size");
		program.rawSize = glGetUniformLocation(program.id, "raw_size");
		program.firstRed = glGetUniformLocation(program.id, "tex_bayer_first_red");
		program.texRaw = glGetUniformLocation(program.id, "tex_raw");
		program.blackLevel = glGetUniformLocation(program.id, "black_level");
		program.model = glGetUniformLocation(program.id, "dn_model");
	}

	if (initPassProgram(binProgramId_, bin_frag, shaderEnv))
		return -ENODEV;

	binTexSize_ = glGetUniformLocation(binProgramId_, "tex_size");
	binRawSize_ = glGetUniformLocation(binProgramId_, "raw_size");
	binTexRaw_ = glGetUniformLocation(binProgramId_, "tex_raw");

	return 0;
}

int DebayerEGL::initChromaShaders(const std::vector<std::string> &shaderEnv)
{
	std::vector<std::string> quadEnv = shaderEnv;
	egl_.pushEnv(quadEnv, "#define CHROMA_QUAD");

	if (initPassProgram(cqProgramId_, chroma_frag, quadEnv) ||
	    initPassProgram(cbProgramId_, chroma_frag, shaderEnv))
		return -ENODEV;

	cqTexIn_ = glGetUniformLocation(cqProgramId_, "tex_in");
	cqTexSize_ = glGetUniformLocation(cqProgramId_, "tex_size");
	cqFirstRed_ = glGetUniformLocation(cqProgramId_, "tex_bayer_first_red");
	cqBlackLevel_ = glGetUniformLocation(cqProgramId_, "black_level");
	cbTexIn_ = glGetUniformLocation(cbProgramId_, "tex_in");
	cbStep_ = glGetUniformLocation(cbProgramId_, "tex_step");
	cbModel_ = glGetUniformLocation(cbProgramId_, "cn_model");

	return 0;
}

int DebayerEGL::initTnrShader(const std::vector<std::string> &shaderEnv)
{
	if (initPassProgram(tnrProgramId_, tnr_frag, shaderEnv))
		return -ENODEV;

	tnrTexCur_ = glGetUniformLocation(tnrProgramId_, "tex_cur");
	tnrTexPrev_ = glGetUniformLocation(tnrProgramId_, "tex_prev");
	tnrTexSize_ = glGetUniformLocation(tnrProgramId_, "tex_size");
	tnrBlackLevel_ = glGetUniformLocation(tnrProgramId_, "black_level");
	tnrModel_ = glGetUniformLocation(tnrProgramId_, "tnr_model");
	tnrMotion_ = glGetUniformLocation(tnrProgramId_, "tnr_motion");

	return 0;
}

int DebayerEGL::initSharpenShader(const std::vector<std::string> &shaderEnv)
{
	if (initPassProgram(shProgramId_, sharpen_frag, shaderEnv))
		return -ENODEV;

	shTexIn_ = glGetUniformLocation(shProgramId_, "tex_in");
	shStep_ = glGetUniformLocation(shProgramId_, "tex_step");
	shParams_ = glGetUniformLocation(shProgramId_, "sh_params");

	return 0;
}

int DebayerEGL::configure(const StreamConfiguration &inputCfg,
			  const std::vector<std::reference_wrapper<const StreamConfiguration>> &outputCfgs,
			  [[maybe_unused]] bool ccmEnabled,
			  bool lscEnabled)
{
	if (getInputConfig(inputCfg.pixelFormat, inputConfig_) != 0) {
		LOG(Debayer, Error)
			<< "Unsupported input format " << inputCfg.pixelFormat;
		return -EINVAL;
	}

	if (quadBayer_)
		inputConfig_.patternSize = { 4, 4 };

	if (stats_->configure(inputCfg) != 0)
		return -EINVAL;

	const Size &stats_pattern_size = stats_->patternSize();
	if (inputConfig_.patternSize.width != stats_pattern_size.width ||
	    inputConfig_.patternSize.height != stats_pattern_size.height) {
		LOG(Debayer, Error)
			<< "mismatching stats and debayer pattern sizes for "
			<< inputCfg.pixelFormat;
		return -EINVAL;
	}

	lscEnabled_ = lscEnabled;

	inputConfig_.stride = inputCfg.stride;
	inputPixelFormat_ = inputCfg.pixelFormat;
	width_ = inputCfg.size.width;
	height_ = inputCfg.size.height;

	if (outputCfgs.empty() || outputCfgs.size() > maxOutputs()) {
		LOG(Debayer, Error)
			<< "Unsupported number of output streams: "
			<< outputCfgs.size();
		return -EINVAL;
	}

	const SizeRange outSizeRange = sizes(inputCfg.pixelFormat, inputCfg.size);
	const Size &native = outSizeRange.max;
	Size largest;

	outputPixelFormat_ = outputCfgs[0].get().pixelFormat;
	outputs_.clear();

	for (const StreamConfiguration &outputCfg : outputCfgs) {
		Output &output = outputs_.emplace_back();

		std::tie(output.stride, output.frameSize) =
			strideAndFrameSize(outputCfg.pixelFormat, outputCfg.size);

		if (!outSizeRange.contains(outputCfg.size) || output.stride != outputCfg.stride) {
			LOG(Debayer, Error)
				<< "Invalid output size/stride: "
				<< "\n  " << outputCfg.size << " (" << outSizeRange << ")"
				<< "\n  " << outputCfg.stride << " (" << output.stride << ")";
			return -EINVAL;
		}

		/* All outputs are rendered by the same shaders */
		if (outputCfg.pixelFormat != outputPixelFormat_) {
			LOG(Debayer, Error) << "Output streams with different pixel formats";
			return -EINVAL;
		}

		output.size = outputCfg.size;
		output.bufferCount = outputCfg.bufferCount;
		largest.expandTo(output.size);

		/*
		 * Scale the output size from the native size the algorithm produces for
		 * the input size. Keep the aspect ratio and prefer cropping over black
		 * bars, the same amount on both sides.
		 */
		const Size &size = output.size;
		output.scale = quadBayer_
				       ? 1.0f
				       : std::max((GLfloat)size.width / native.width,
						  (GLfloat)size.height / native.height);
		output.translate[0] = output.translate[1] = output.scale - 1.0f;
		if (!quadBayer_) {
			output.translate[0] -= output.scale - (GLfloat)size.width / width_;
			output.translate[1] -= output.scale - (GLfloat)size.height / height_;
		}

		output.textureCoordinates =
			softwareIspTextureCoordinates({ width_, height_ },
						      quadBayer_ ? quadBayerStatsWindow(inputCfg.size, size)
								 : Rectangle(size),
						      quadBayer_);
	}

	/*
	 * Measure the whole picture whatever the size of the outputs, they only
	 * show it scaled. The grids of the IPA for the tone mapping and the lens
	 * shading refer to the whole picture as well.
	 */
	stats_->setWindow(quadBayer_ ? quadBayerStatsWindow(inputCfg.size, largest)
				     : Rectangle(native));

	full_.width = width_;
	full_.height = height_;
	full_.halved = false;
	full_.variance = 1.0f;
	halved_.width = width_ / 4 * 2;
	halved_.height = height_ / 4 * 2;
	halved_.halved = true;
	halved_.variance = 0.39f;

	inputBufferCount_ = inputCfg.bufferCount;

	return 0;
}

Size DebayerEGL::patternSize(PixelFormat inputFormat)
{
	DebayerEGL::DebayerInputConfig config;

	if (getInputConfig(inputFormat, config) != 0)
		return {};

	return config.patternSize;
}

std::vector<PixelFormat> DebayerEGL::formats(PixelFormat inputFormat)
{
	if (quadBayer_ && !isQuadBayerInputFormatSupported(inputFormat))
		return {};

	DebayerEGL::DebayerInputConfig config;

	if (getInputConfig(inputFormat, config) != 0)
		return std::vector<PixelFormat>();

	return config.outputFormats;
}

std::tuple<unsigned int, unsigned int>
DebayerEGL::strideAndFrameSize(const PixelFormat &outputFormat, const Size &size)
{
	/* Align stride to 256 bytes as a generic GPU memory access alignment */
	const PixelFormatInfo &info = PixelFormatInfo::info(outputFormat);
	return std::make_tuple(info.stride(size.width, 0, 256), info.frameSize(size, 256));
}

uint32_t DebayerEGL::preferredInputStride(const PixelFormat &inputFormat, const Size &size)
{
	const PixelFormatInfo &info = PixelFormatInfo::info(inputFormat);
	return info.stride(size.width, 0, 256);
}

void DebayerEGL::setShaderVariableValues(eGLImage &eglImageIn, const Output &output,
					 const DebayerParams &params)
{
	/*
	 * Raw Bayer 8-bit, and packed raw Bayer 10-bit/12-bit formats
	 * are stored in a GL_LUMINANCE texture. The texture width is
	 * equal to the stride.
	 */
	GLfloat firstRed[] = { firstRed_x_, firstRed_y_ };
	const RawPath &path = rawPath(output);
	GLfloat imgSize[] = { (GLfloat)path.width,
			      (GLfloat)path.height };
	GLfloat Step[] = { static_cast<float>(bytesPerPixel_) / (inputConfig_.stride - 1),
			   1.0f / (height_ - 1) };
	GLfloat Stride = (GLfloat)width_ / (shaderStridePixels_ / bytesPerPixel_);
	const GLfloat scale = output.scale;
	GLfloat projMatrix[] = {
		scale, 0, 0, 0,
		0, scale, 0, 0,
		0, 0, 1, 0,
		output.translate[0], output.translate[1], 0, 1
	};
	/* Static const coordinates */
	static const GLfloat vcoordinates[4][2] = {
		{ -1.0f, -1.0f },
		{ -1.0f, +1.0f },
		{ +1.0f, +1.0f },
		{ +1.0f, -1.0f },
	};
	/* vertexIn - bayer_8.vert */
	glEnableVertexAttribArray(attributeVertex_);
	glVertexAttribPointer(attributeVertex_, 2, GL_FLOAT, GL_TRUE,
			      2 * sizeof(GLfloat), vcoordinates);

	/* textureIn - bayer_8.vert */
	glEnableVertexAttribArray(attributeTexture_);
	glVertexAttribPointer(attributeTexture_, 2, GL_FLOAT, GL_TRUE,
			      2 * sizeof(GLfloat), output.textureCoordinates.data());

	/*
	 * Set the sampler2D to the respective texture unit for each texutre
	 * To simultaneously sample multiple textures we need to use multiple
	 * texture units
	 */
	useImage(textureUniformBayerDataIn_, denoise_ ? *path.bayerImage : eglImageIn);

	/*
	 * These values are:
	 * firstRed = tex_bayer_first_red - bayer_8.vert
	 * imgSize = tex_size - bayer_8.vert
	 * step = tex_step - bayer_8.vert
	 * Stride = stride_factor identity.vert
	 * textureUniformProjMatri = No scaling
	 */
	glUniform2fv(textureUniformBayerFirstRed_, 1, firstRed);
	glUniform2fv(textureUniformSize_, 1, imgSize);
	glUniform2fv(textureUniformStep_, 1, Step);
	glUniform1f(textureUniformStrideFactor_, Stride);
	glUniformMatrix4fv(textureUniformProjMatrix_, 1, GL_FALSE, projMatrix);

	LOG(Debayer, Debug) << "vertexIn " << attributeVertex_ << " textureIn " << attributeTexture_
			    << " tex_y " << textureUniformBayerDataIn_
			    << " tex_step " << textureUniformStep_
			    << " tex_size " << textureUniformSize_
			    << " stride_factor " << textureUniformStrideFactor_
			    << " tex_bayer_first_red " << textureUniformBayerFirstRed_;

	LOG(Debayer, Debug) << "textureUniformY_ = 0 "
			    << " firstRed.x " << firstRed[0]
			    << " firstRed.y " << firstRed[1]
			    << " textureUniformSize_.width " << imgSize[0]
			    << " textureUniformSize_.height " << imgSize[1]
			    << " textureUniformStep_.x " << Step[0]
			    << " textureUniformStep_.y " << Step[1]
			    << " textureUniformStrideFactor_ " << Stride
			    << " textureUniformProjMatrix_ " << textureUniformProjMatrix_;

	/* Pre-transpose matrix for GLES 2.0. */
	Matrix<float, 3, 3> ccm = params.combinedMatrix.transpose();
	glUniformMatrix3fv(ccmUniformDataIn_, 1, GL_FALSE, ccm.data().data());
	LOG(Debayer, Debug) << " ccmUniformDataIn_ " << ccmUniformDataIn_ << " data " << params.combinedMatrix;

	/*
	 * 0 = Red, 1 = Green, 2 = Blue
	 */
	glUniform3f(blackLevelUniformDataIn_, params.blackLevel[0], params.blackLevel[1], params.blackLevel[2]);
	LOG(Debayer, Debug) << " blackLevelUniformDataIn_ " << blackLevelUniformDataIn_ << " data " << params.blackLevel;

	glUniform3f(awbUniformDataIn_, params.gains[0], params.gains[1], params.gains[2]);
	LOG(Debayer, Debug) << " awbUniformDataIn_ " << awbUniformDataIn_ << " data " << params.gains;

	/*
	 * Gamma
	 */
	glUniform1f(gammaUniformDataIn_, params.gamma);
	LOG(Debayer, Debug) << " gammaUniformDataIn_ " << gammaUniformDataIn_ << " data " << params.gamma;

	/*
	 * Contrast
	 */
	glUniform1f(contrastExpUniformDataIn_, params.contrastExp);
	LOG(Debayer, Debug) << " contrastExpUniformDataIn_ " << contrastExpUniformDataIn_ << " data " << params.contrastExp;

	/*
	 * Lens shading correction
	 */
	updateLensShading(params);
	glUniform1i(lscUniformDataIn_, lscImage_->texture_unit_uniform_id_);
	glUniform2fv(lscGridUniform_, 1, lscGrid_);
	glUniform1f(lscScaleUniform_, lscScale_);

	/*
	 * Tone curve and colour lookup table
	 */
	updateLook(params);
	glUniform1i(toneUniformDataIn_, toneImage_->texture_unit_uniform_id_);
	glUniform1f(toneEnableUniform_, params.toneCurveSequence ? 1.0f : 0.0f);
	glUniform1i(clutUniformDataIn_, clutImage_->texture_unit_uniform_id_);
	glUniform1f(clutLsbUniform_, params.clutLsb);
	glUniform1f(clutStrengthUniform_, params.clutSequence ? params.clutStrength : 0.0f);

	/*
	 * Local tone mapping
	 */
	updateLtm(params);
	glUniform1i(ltmUniformDataIn_, ltmImage_->texture_unit_uniform_id_);
	glUniform1f(ltmEnableUniform_, ltmSupported_ && params.ltmSequence ? 1.0f : 0.0f);

	/*
	 * Chroma noise reduction
	 */
	if (chroma_ && path.chromaA)
		useImage(chromaUniformDataIn_, *path.chromaA);
	glUniform1f(chromaStrengthUniform_, chroma_ && path.chromaA ? params.chromaStrength : 0.0f);
	glUniform1f(demosaicHpfUniform_, params.demosaicHpf);

	return;
}

/*
 * The grid needs more than 8 bits: a float texture (OES_texture_float with
 * linear filtering). The depth slices of kLtmGridWidth x kLtmGridHeight lie
 * side by side, A and B in red and green.
 */
void DebayerEGL::updateLtm(const DebayerParams &params)
{
	if (ltmImage_ && params.ltmSequence == ltmSequence_)
		return;
	ltmSequence_ = params.ltmSequence;

	constexpr unsigned int gw = DebayerParams::kLtmGridWidth;
	constexpr unsigned int gh = DebayerParams::kLtmGridHeight;
	constexpr unsigned int gd = DebayerParams::kLtmGridDepth;
	const bool grid = ltmSupported_ && ltmSequence_;
	const unsigned int width = grid ? gw * gd : 1;
	const unsigned int height = grid ? gh : 1;

	std::vector<float> texels(width * height * 4, 0.0f);
	if (grid) {
		for (unsigned int y = 0; y < gh; y++) {
			for (unsigned int x = 0; x < gw; x++) {
				for (unsigned int d = 0; d < gd; d++) {
					const float *ab = &params.ltmGrid[((y * gw + x) * gd + d) * 2];
					float *t = &texels[(y * width + d * gw + x) * 4];
					t[0] = ab[0];
					t[1] = ab[1];
					t[3] = 1.0f;
				}
			}
		}
	} else {
		texels[0] = 1.0f;
		texels[3] = 1.0f;
	}

	if (!ltmImage_ || ltmImage_->width_ != width)
		ltmImage_ = std::make_unique<eGLImage>(GL_RGBA, width, height, width * 16,
						       GL_TEXTURE5, 5);
	egl_.activateBindTexture(*ltmImage_);
	glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, width, height, 0, GL_RGBA, GL_FLOAT,
		     texels.data());
	glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, ltmSupported_ ? GL_LINEAR : GL_NEAREST);
	glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, ltmSupported_ ? GL_LINEAR : GL_NEAREST);
	glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
	glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
}

void DebayerEGL::updateLook(const DebayerParams &params)
{
	/*
	 * Tone curve: kToneCurveSize x 1 texels, the output in all channels.
	 * Without a curve a single texel keeps the texture valid, the shader
	 * uses the gamma then.
	 */
	if (!toneImage_ || params.toneCurveSequence != toneCurveSequence_) {
		toneCurveSequence_ = params.toneCurveSequence;
		unsigned int width = toneCurveSequence_ ? DebayerParams::kToneCurveSize : 1;
		std::vector<uint8_t> texels(width * 4, 255);
		for (unsigned int i = 0; toneCurveSequence_ && i < width; i++) {
			uint8_t value = std::clamp<int>(std::lround(params.toneCurve[i] * 255.0f), 0, 255);
			texels[i * 4] = texels[i * 4 + 1] = texels[i * 4 + 2] = value;
		}

		if (!toneImage_ || toneImage_->width_ != width)
			toneImage_ = std::make_unique<eGLImage>(GL_RGBA, width, 1, width * 4,
								GL_TEXTURE3, 3);
		egl_.createTexture2D(*toneImage_, texels.data(), GL_LINEAR);
	}

	/*
	 * Colour lookup table: GLES 2.0 has no 3D textures, the R slices of
	 * kClutSize x kClutSize (B across, G down) lie side by side. The
	 * corrections are stored offset by 128 in R (Cb) and G (Cr).
	 */
	if (!clutImage_ || params.clutSequence != clutSequence_) {
		clutSequence_ = params.clutSequence;
		constexpr unsigned int n = DebayerParams::kClutSize;
		unsigned int width = clutSequence_ ? n * n : 1;
		unsigned int height = clutSequence_ ? n : 1;
		std::vector<uint8_t> texels(width * height * 4, 128);
		for (unsigned int i = 0; clutSequence_ && i < n * n * n; i++) {
			unsigned int r = i / (n * n), g = (i / n) % n, b = i % n;
			unsigned int texel = g * width + r * n + b;
			texels[texel * 4] = params.clutDelta[i * 2] + 128;
			texels[texel * 4 + 1] = params.clutDelta[i * 2 + 1] + 128;
		}

		if (!clutImage_ || clutImage_->width_ != width)
			clutImage_ = std::make_unique<eGLImage>(GL_RGBA, width, height, width * 4,
								GL_TEXTURE4, 4);
		egl_.createTexture2D(*clutImage_, texels.data(), GL_LINEAR);

		LOG(Debayer, Debug) << "Colour lookup table " << width << "x" << height
				    << ", sequence " << clutSequence_;
	}
}

void DebayerEGL::updateLensShading(const DebayerParams &params)
{
	if (lscImage_ && params.lscSequence == lscSequence_)
		return;

	lscSequence_ = params.lscSequence;

	/*
	 * Without a correction a single white texel gives the gain 1.0. The
	 * grid is stored as 8 bit per channel relative to its largest gain,
	 * the GPU interpolates linearly between the nodes.
	 */
	unsigned int width = 1;
	unsigned int height = 1;
	float scale = 1.0f;
	std::vector<uint8_t> texels(4, 255);

	if (lscSequence_) {
		width = DebayerParams::kLscGridWidth;
		height = DebayerParams::kLscGridHeight;
		scale = 0.0f;
		for (const RGB<float> &gains : params.lscGains)
			scale = std::max({ scale, gains.r(), gains.g(), gains.b() });

		texels.resize(width * height * 4);
		for (unsigned int i = 0; i < width * height; i++) {
			const RGB<float> &gains = params.lscGains[i];
			for (unsigned int c = 0; c < 3; c++)
				texels[i * 4 + c] = std::clamp<int>(std::lround(gains[c] / scale * 255.0f), 0, 255);
			texels[i * 4 + 3] = 255;
		}
	}

	if (!lscImage_ || lscImage_->width_ != width || lscImage_->height_ != height)
		lscImage_ = std::make_unique<eGLImage>(GL_RGBA, width, height, width * 4,
						       GL_TEXTURE2, 2);

	egl_.createTexture2D(*lscImage_, texels.data(), GL_LINEAR);

	lscGrid_[0] = width;
	lscGrid_[1] = height;
	lscScale_ = scale;

	LOG(Debayer, Debug) << "Lens shading grid " << width << "x" << height
			    << ", sequence " << lscSequence_ << ", max gain " << scale;
}

eGLImage *DebayerEGL::getCachedInputFrameBuffer(FrameBuffer *input, std::optional<MappedFrameBuffer> *inMapped, std::optional<DmaSyncer> *inDmaSyncer)
{
	const SharedFD &fd = input->planes()[0].fd;
	bool cache_miss = true;
	eGLImage *eglImageIn;

	for (auto &[ifd, img] : eglImageInCache_) {
		if (ifd == fd) {
			eglImageIn = img.get();
			cache_miss = false;
			break;
		}
	}

	if (cache_miss) {
		if (eglImageInCache_.size() >= inputBufferCount_) {
			eglImageInCache_.pop_front();
			LOG(Debayer, Debug) << "Input cache " << inputBufferCount_ << " exceeded evicted entry";
		}

		eglImageInCache_.emplace_back(fd, std::make_unique<eGLImage>(glFormat_, inputConfig_.stride / bytesPerPixel_, height_, inputConfig_.stride, GL_TEXTURE0, 0));
		eglImageIn = eglImageInCache_.back().second.get();

		if (egl_.createInputDMABufTexture2D(*eglImageIn, input->planes()[0].fd.get()) == 0)
			return eglImageIn;

		if (eglImageInCache_.size() == 1)
			LOG(Debayer, Info)
				<< "Importing input DMABuf failed, falling back to upload";
	} else if (!eglImageIn->dmabuf_import_failed_) {
		egl_.activateBindTexture(*eglImageIn);
		return eglImageIn;
	}

	/* DMA mode fail create/update an existing texture using the slow path */
	inDmaSyncer->emplace(input->planes()[0].fd, DmaSyncer::SyncType::Read);
	inMapped->emplace(input, MappedFrameBuffer::MapFlag::Read);
	if (!inMapped->value().isValid()) {
		LOG(Debayer, Error) << "mmap-ing buffer(s) failed";
		if (cache_miss) {
			eglImageInCache_.pop_back();
		}
		return nullptr;
	}
	if (cache_miss)
		egl_.createTexture2D(*eglImageIn, inMapped->value().planes()[0].data(), GL_NEAREST);
	else
		egl_.updateTexture2D(*eglImageIn, inMapped->value().planes()[0].data());

	return eglImageIn;
}

eGLImage *DebayerEGL::getCachedOutputFrameBuffer(Output &output, FrameBuffer *buffer)
{
	const SharedFD &fd = buffer->planes()[0].fd;
	bool cache_miss = true;
	eGLImage *eglImageOut;

	for (auto &[ifd, img] : output.images) {
		if (ifd == fd) {
			eglImageOut = img.get();
			cache_miss = false;
			break;
		}
	}

	if (cache_miss) {
		if (output.images.size() >= output.bufferCount) {
			output.images.pop_front();
			LOG(Debayer, Debug) << "Output cache " << output.bufferCount << " exceeded evicted entry";
		}

		output.images.emplace_back(fd, std::make_unique<eGLImage>(GL_RGBA, output.size.width,
									  output.size.height, output.stride, GL_TEXTURE1, 1));
		eglImageOut = output.images.back().second.get();

		if (egl_.createOutputDMABufTexture2D(*eglImageOut, buffer->planes()[0].fd.get())) {
			output.images.pop_back();
			return nullptr;
		}
	}

	return eglImageOut;
}

/*
 * Draw a full screen quad with the current program into the whole of the
 * target texture, the texture coordinates span [0, 1].
 */
int DebayerEGL::drawPass(GLuint programId, eGLImage &target)
{
	static const GLfloat vcoordinates[4][2] = {
		{ -1.0f, -1.0f },
		{ -1.0f, +1.0f },
		{ +1.0f, +1.0f },
		{ +1.0f, -1.0f },
	};
	static const GLfloat tcoordinates[4][2] = {
		{ 0.0f, 0.0f },
		{ 0.0f, 1.0f },
		{ 1.0f, 1.0f },
		{ 1.0f, 0.0f },
	};
	static const GLfloat identity[] = {
		1, 0, 0, 0,
		0, 1, 0, 0,
		0, 0, 1, 0,
		0, 0, 0, 1
	};

	GLint attributeVertex = glGetAttribLocation(programId, "vertexIn");
	GLint attributeTexture = glGetAttribLocation(programId, "textureIn");

	if (egl_.attachTextureToFBO(target))
		return -ENODEV;

	glEnableVertexAttribArray(attributeVertex);
	glVertexAttribPointer(attributeVertex, 2, GL_FLOAT, GL_TRUE,
			      2 * sizeof(GLfloat), vcoordinates);
	glEnableVertexAttribArray(attributeTexture);
	glVertexAttribPointer(attributeTexture, 2, GL_FLOAT, GL_TRUE,
			      2 * sizeof(GLfloat), tcoordinates);

	glUniformMatrix4fv(glGetUniformLocation(programId, "proj_matrix"), 1, GL_FALSE, identity);
	glUniform1f(glGetUniformLocation(programId, "stride_factor"), 1.0f);

	glViewport(0, 0, target.width_, target.height_);
	glDrawArrays(GL_TRIANGLE_FAN, 0, DEBAYER_OPENGL_COORDS);

	GLenum err = glGetError();
	if (err != GL_NO_ERROR) {
		LOG(eGL, Error) << "Drawing pass fail " << err;
		return -ENODEV;
	}

	return 0;
}

/* Use an image that shares its texture unit with others */
void DebayerEGL::useImage(GLint uniform, eGLImage &image)
{
	egl_.activateBindTexture(image);
	glUniform1i(uniform, image.texture_unit_uniform_id_);
}

/* The path with enough pixels for the output */
DebayerEGL::RawPath &DebayerEGL::rawPath(const Output &output)
{
	return denoise_ && output.size.width <= halved_.width &&
			       output.size.height <= halved_.height
		       ? halved_
		       : full_;
}

/* Halve the packed raw input, for the path with a quarter of the pixels */
int DebayerEGL::binGPU(eGLImage &eglImageIn)
{
	if (!binImage_) {
		binImage_ = std::make_unique<eGLImage>(GL_RGBA, halved_.width, halved_.height,
						       halved_.width * 4, GL_TEXTURE12, 12);
		egl_.createTexture2D(*binImage_, nullptr, GL_NEAREST);
	}

	glUseProgram(binProgramId_);
	useImage(binTexRaw_, eglImageIn);
	glUniform2f(binTexSize_, halved_.width, halved_.height);
	glUniform2f(binRawSize_, inputConfig_.stride, height_);

	return drawPass(binProgramId_, *binImage_);
}

/*
 * Noise reduction pass: the packed raw input to one 16-bit value per pixel in
 * an RGBA8 texture of the input size, which the debayer pass then samples.
 * With the noise reduction off it only unpacks the full 10 bits.
 */
int DebayerEGL::denoiseGPU(eGLImage &eglImageIn, RawPath &path, const DebayerParams &params)
{
	if (!path.dnImage) {
		path.dnImage = std::make_unique<eGLImage>(GL_RGBA, path.width, path.height,
							  path.width * 4, GL_TEXTURE6, 6);
		egl_.createTexture2D(*path.dnImage, nullptr, GL_NEAREST);
	}

	const DenoiseProgram &program = dnPrograms_[path.halved];
	glUseProgram(program.id);
	useImage(program.texRaw, path.halved ? *binImage_ : eglImageIn);
	glUniform2f(program.texSize, path.width, path.height);
	glUniform2f(program.rawSize, inputConfig_.stride, height_);
	glUniform2f(program.firstRed, firstRed_x_, firstRed_y_);
	glUniform1f(program.blackLevel, params.blackLevel[1]);
	glUniform3f(program.model, params.denoiseSlope * path.variance,
		    params.denoiseOffset * path.variance, params.denoiseRbScale);

	return drawPass(program.id, *path.dnImage);
}

/*
 * Chroma noise reduction: the quads of the noise reduced raw data to Y, u, v
 * in a half resolution half float texture, then blur u and v horizontally
 * and vertically. The result ends up in chromaA, which the debayer pass
 * samples with linear filtering.
 */
int DebayerEGL::chromaGPU(RawPath &path, const DebayerParams &params)
{
	if (!path.chromaA) {
		uint32_t w = (path.width + 1) / 2;
		uint32_t h = (path.height + 1) / 2;

		path.chromaA = std::make_unique<eGLImage>(GL_RGBA, w, h, w * 8, GL_TEXTURE7, 7);
		path.chromaB = std::make_unique<eGLImage>(GL_RGBA, w, h, w * 8, GL_TEXTURE8, 8);
		for (eGLImage *image : { path.chromaA.get(), path.chromaB.get() }) {
			egl_.activateBindTexture(*image);
			glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, w, h, 0, GL_RGBA,
				     GL_HALF_FLOAT_OES, nullptr);
			glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
			glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
			glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
			glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
		}
	}

	glUseProgram(cqProgramId_);
	useImage(cqTexIn_, *path.bayerImage);
	glUniform2f(cqTexSize_, path.width, path.height);
	glUniform2f(cqFirstRed_, firstRed_x_, firstRed_y_);
	glUniform1f(cqBlackLevel_, params.blackLevel[1]);
	if (drawPass(cqProgramId_, *path.chromaA))
		return -ENODEV;

	glUseProgram(cbProgramId_);
	glUniform4f(cbModel_, params.noiseSlope * path.variance, params.noiseOffset * path.variance,
		    0.5f / (params.chromaGuide * params.chromaGuide),
		    0.5f / (params.chromaRange * params.chromaRange));

	useImage(cbTexIn_, *path.chromaA);
	glUniform2f(cbStep_, 1.0f / path.chromaA->width_, 0.0f);
	if (drawPass(cbProgramId_, *path.chromaB))
		return -ENODEV;

	useImage(cbTexIn_, *path.chromaB);
	glUniform2f(cbStep_, 0.0f, 1.0f / path.chromaA->height_);
	return drawPass(cbProgramId_, *path.chromaA);
}

/*
 * Temporal noise reduction: blend the noise reduced frame with the previous
 * result where nothing moved, into the other of two textures. Without a valid
 * previous result (first frame, after a pause) the current frame passes.
 */
int DebayerEGL::sharpenGPU(eGLImage &source, eGLImage &target, const DebayerParams &params)
{
	/* Each output has such an image, all at the same texture unit */
	egl_.activateBindTexture(source);

	glUseProgram(shProgramId_);
	glUniform1i(shTexIn_, source.texture_unit_uniform_id_);
	glUniform2f(shStep_, 1.0f / source.width_, 1.0f / source.height_);
	glUniform3f(shParams_, params.sharpenAmount, params.sharpenCoring, params.sharpenHalo);

	return drawPass(shProgramId_, target);
}

int DebayerEGL::tnrGPU(RawPath &path, const DebayerParams &params)
{
	for (unsigned int i = 0; i < 2; i++) {
		if (path.tnrImage[i])
			continue;
		path.tnrImage[i] = std::make_unique<eGLImage>(GL_RGBA, path.width, path.height,
							      path.width * 4, GL_TEXTURE9 + i, 9 + i);
		egl_.createTexture2D(*path.tnrImage[i], nullptr, GL_NEAREST);
		path.tnrValid = false;
	}

	eGLImage &prev = path.tnrValid ? *path.tnrImage[path.tnrIndex] : *path.dnImage;
	path.tnrIndex ^= 1;
	eGLImage &out = *path.tnrImage[path.tnrIndex];

	glUseProgram(tnrProgramId_);
	useImage(tnrTexCur_, *path.dnImage);
	useImage(tnrTexPrev_, prev);
	glUniform2f(tnrTexSize_, path.width, path.height);
	glUniform1f(tnrBlackLevel_, params.blackLevel[1]);
	glUniform4f(tnrModel_, params.noiseSlope * path.variance, params.noiseOffset * path.variance,
		    params.tnrScale, params.tnrCurrent);
	glUniform2f(tnrMotion_, params.tnrMotionLow, params.tnrMotionHigh);
	if (drawPass(tnrProgramId_, out))
		return -ENODEV;

	path.tnrValid = true;
	path.bayerImage = &out;
	return 0;
}

/* The passes on the raw data, before those that depend on the output */
int DebayerEGL::runRawPath(eGLImage &eglImageIn, RawPath &path, const DebayerParams &params)
{
	if (path.halved && binGPU(eglImageIn))
		return -ENODEV;

	if (denoiseGPU(eglImageIn, path, params))
		return -ENODEV;

	path.bayerImage = path.dnImage.get();
	if (params.tnrCurrent < 1.0f) {
		if (tnrGPU(path, params))
			return -ENODEV;
	} else {
		path.tnrValid = false;
	}

	if (chroma_ && params.chromaStrength > 0.0f && chromaGPU(path, params))
		return -ENODEV;

	return 0;
}

/* The passes that depend on the size of the output: debayering and sharpening */
int DebayerEGL::renderOutput(eGLImage &eglImageIn, Output &output, FrameBuffer *buffer,
			     const DebayerParams &params)
{
	eGLImage *eglImageOut = getCachedOutputFrameBuffer(output, buffer);
	if (!eglImageOut)
		return -ENOMEM;

	const bool sharpen = denoise_ && params.sharpenAmount > 0.0f;
	if (sharpen && !output.sharpImage) {
		output.sharpImage = std::make_unique<eGLImage>(GL_RGBA, output.size.width, output.size.height,
							       output.size.width * 4, GL_TEXTURE11, 11);
		egl_.createTexture2D(*output.sharpImage, nullptr, GL_NEAREST);
	}

	glUseProgram(programId_);
	egl_.attachTextureToFBO(sharpen ? *output.sharpImage : *eglImageOut);
	setShaderVariableValues(eglImageIn, output, params);

	const Rectangle viewport = softwareIspViewport({ width_, height_ }, output.size,
						       quadBayer_);
	glViewport(viewport.x, viewport.y, viewport.width, viewport.height);
	glClear(GL_COLOR_BUFFER_BIT);
	glDrawArrays(GL_TRIANGLE_FAN, 0, DEBAYER_OPENGL_COORDS);

	GLenum err = glGetError();
	if (err != GL_NO_ERROR) {
		LOG(eGL, Error) << "Drawing scene fail " << err;
		return -ENODEV;
	}

	if (sharpen && sharpenGPU(*output.sharpImage, *eglImageOut, params))
		return -ENODEV;

	return 0;
}

int DebayerEGL::debayerGPU(FrameBuffer *input, const std::vector<FrameBuffer *> &outputs, const DebayerParams &params, std::optional<MappedFrameBuffer> *inMapped, std::optional<DmaSyncer> *inDmaSyncer)
{
	eGLImage *eglImageIn = getCachedInputFrameBuffer(input, inMapped, inDmaSyncer);
	if (!eglImageIn)
		return -ENOMEM;

	if (denoise_) {
		/* In high quality the full size keeps its history for the next frames */
		bool full = params.highQuality, halved = false;
		for (unsigned int i = 0; i < outputs.size(); i++) {
			if (outputs[i])
				(rawPath(outputs_[i]).halved ? halved : full) = true;
		}

		for (auto [path, wanted] : { std::pair{ &halved_, halved }, std::pair{ &full_, full } }) {
			if (!wanted)
				path->tnrValid = false;
			else if (runRawPath(*eglImageIn, *path, params))
				return -ENODEV;
		}
	}

	for (unsigned int i = 0; i < outputs.size(); i++) {
		if (outputs[i] && renderOutput(*eglImageIn, outputs_[i], outputs[i], params))
			return -ENODEV;
	}

	egl_.flushOutput();

	return 0;
}

void DebayerEGL::process(uint32_t frame, FrameBuffer *input, const std::vector<FrameBuffer *> &outputs, const DebayerParams &params)
{
	egl_.assertThread();
	bench_.startFrame();

	/* Copy metadata from the input buffer */
	for (FrameBuffer *output : outputs) {
		if (!output)
			continue;
		FrameMetadata &metadata = output->_d()->metadata();
		metadata.status = input->metadata().status;
		metadata.sequence = input->metadata().sequence;
		metadata.timestamp = input->metadata().timestamp;
	}

	std::optional<MappedFrameBuffer> inMapped;
	std::optional<DmaSyncer> inDmaSyncer;

	if (debayerGPU(input, outputs, params, &inMapped, &inDmaSyncer)) {
		LOG(Debayer, Error) << "debayerGPU failed";
		goto error;
	}

	for (FrameBuffer *output : outputs) {
		if (output)
			output->_d()->metadata().planes()[0].bytesused = output->planes()[0].length;
	}

	/* Calculate stats for the whole frame */
	if (frame % SwStatsCpu::kStatPerNumFrames) {
		stats_->finishFrame(frame, 0);
	} else {
		if (!inMapped) {
			/*
			 * The buffer was directly imported into EGL and thus
			 * not mapped for texture upload. Do it now for the
			 * CPU-based stats calculation.
			 */
			assert(!inDmaSyncer);
			inDmaSyncer.emplace(input->planes()[0].fd, DmaSyncer::SyncType::Read);
			inMapped.emplace(input, MappedFrameBuffer::MapFlag::Read);
		}
		stats_->setAfWindow(params.afWindow);
		stats_->processFrame(frame, 0, inMapped.value());
	}
	inDmaSyncer.reset();

	egl_.syncOutput();
	bench_.finishFrame();

	for (FrameBuffer *output : outputs) {
		if (output)
			outputBufferReady.emit(output);
	}
	inputBufferReady.emit(input);

	return;

error:
	bench_.finishFrame();
	for (FrameBuffer *output : outputs) {
		if (output)
			output->_d()->metadata().status = FrameMetadata::FrameError;
	}
	return;
}

int DebayerEGL::start()
{
	GLint maxTextureImageUnits;

	if (egl_.initEGLContext())
		return -ENODEV;

	glGetIntegerv(GL_MAX_TEXTURE_IMAGE_UNITS, &maxTextureImageUnits);

	LOG(Debayer, Debug) << "Available fragment shader texture units " << maxTextureImageUnits;

	const char *extensions = reinterpret_cast<const char *>(glGetString(GL_EXTENSIONS));
	ltmSupported_ = extensions && strstr(extensions, "GL_OES_texture_float") &&
			strstr(extensions, "GL_OES_texture_float_linear");
	if (!ltmSupported_)
		LOG(Debayer, Info) << "No float textures, no local tone mapping";

	chromaSupported_ = extensions && strstr(extensions, "GL_EXT_color_buffer_half_float") &&
			   strstr(extensions, "GL_OES_texture_half_float_linear");
	if (!chromaSupported_)
		LOG(Debayer, Info) << "No half float render targets, no chroma noise reduction";

	if (initBayerShaders(inputPixelFormat_, outputPixelFormat_))
		return -EINVAL;

	return 0;
}

void DebayerEGL::stop()
{
	for (Output &output : outputs_) {
		output.images.clear();
		output.sharpImage.reset();
	}
	eglImageInCache_.clear();
	lscImage_.reset();
	toneImage_.reset();
	clutImage_.reset();
	ltmImage_.reset();
	binImage_.reset();
	for (RawPath *path : { &full_, &halved_ }) {
		path->dnImage.reset();
		path->tnrImage[0].reset();
		path->tnrImage[1].reset();
		path->chromaA.reset();
		path->chromaB.reset();
		path->tnrValid = false;
		path->bayerImage = nullptr;
	}

	for (GLuint *id : { &dnPrograms_[0].id, &dnPrograms_[1].id, &binProgramId_, &cqProgramId_, &cbProgramId_, &tnrProgramId_,
			    &shProgramId_ }) {
		if (*id)
			glDeleteProgram(*id);
		*id = 0;
	}
	if (programId_)
		glDeleteProgram(programId_);

	egl_.resetEGLContext();
}

SizeRange DebayerEGL::sizes(PixelFormat inputFormat, const Size &inputSize)
{
	if (quadBayer_) {
		if (!isQuadBayerInputFormatSupported(inputFormat) ||
		    !isQuadBayerInputSizeSupported(inputSize))
			return {};

		Size logicalSize = quadBayerLogicalSize(inputSize);
		return SizeRange(Size(2, 2), logicalSize, 2, 2);
	}

	Size patternSize = this->patternSize(inputFormat);
	unsigned int borderHeight = patternSize.height;

	if (patternSize.isNull())
		return {};

	/* No need for top/bottom border with a pattern height of 2 */
	if (patternSize.height == 2)
		borderHeight = 0;

	/*
	 * For debayer interpolation a border is kept around the entire image
	 * and the minimum output size is pattern-height x pattern-width.
	 */
	if (inputSize.width < (3 * patternSize.width) ||
	    inputSize.height < (2 * borderHeight + patternSize.height)) {
		LOG(Debayer, Warning)
			<< "Input format size too small: " << inputSize;
		return {};
	}

	return SizeRange(Size(patternSize.width, patternSize.height),
			 Size((inputSize.width - 2 * patternSize.width) & ~(patternSize.width - 1),
			      (inputSize.height - 2 * borderHeight) & ~(patternSize.height - 1)),
			 patternSize.width, patternSize.height);
}

} /* namespace libcamera */
