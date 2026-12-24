/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2025, Bryan O'Donoghue.
 *
 * Authors:
 * Bryan O'Donoghue <bryan.odonoghue@linaro.org>
 *
 */

#pragma once

#include <array>
#include <deque>
#include <memory>
#include <span>
#include <stdint.h>
#include <tuple>
#include <vector>

#define GL_GLEXT_PROTOTYPES
#define EGL_EGLEXT_PROTOTYPES
#include <libcamera/base/object.h>

#include "libcamera/internal/egl.h"
#include "libcamera/internal/mapped_framebuffer.h"
#include "libcamera/internal/software_isp/benchmark.h"
#include "libcamera/internal/software_isp/swstats_cpu.h"

#include <EGL/egl.h>
#include <EGL/eglext.h>
#include <GLES3/gl32.h>

#include "debayer.h"

namespace libcamera {

#define DEBAYER_EGL_MIN_SIMPLE_RGB_GAIN_TEXTURE_UNITS 4
#define DEBAYER_OPENGL_COORDS 4

class CameraManager;

class DebayerEGL : public Debayer
{
public:
	DebayerEGL(std::unique_ptr<SwStatsCpu> stats, const CameraManager &cm,
		   EGLDisplay display, bool quadBayer = false);
	~DebayerEGL();

	int configure(const StreamConfiguration &inputCfg,
		      const std::vector<std::reference_wrapper<const StreamConfiguration>> &outputCfgs,
		      bool ccmEnabled,
		      bool lscEnabled) override;

	Size patternSize(PixelFormat inputFormat) override;

	std::vector<PixelFormat> formats(PixelFormat input) override;
	std::tuple<unsigned int, unsigned int> strideAndFrameSize(const PixelFormat &outputFormat, const Size &size) override;
	uint32_t preferredInputStride(const PixelFormat &inputFormat, const Size &size) override;

	unsigned int maxOutputs() const override { return 2; }
	unsigned int frameSize(unsigned int output) override { return outputs_.at(output).frameSize; }

	void process(uint32_t frame, FrameBuffer *input, const std::vector<FrameBuffer *> &outputs, const DebayerParams &params) override;
	int start() override;
	void stop() override;

	const SharedFD &getStatsFD() override { return stats_->getStatsFD(); }
	const SharedFD &getPdFD() override { return stats_->getPdFD(); }

	SizeRange sizes(PixelFormat inputFormat, const Size &inputSize) override;

private:
	struct Output;
	struct RawPath;

	static int getInputConfig(PixelFormat inputFormat, DebayerInputConfig &config);
	int initBayerShaders(PixelFormat inputFormat, PixelFormat outputFormat);
	int getShaderVariableLocations();
	void setShaderVariableValues(eGLImage &eGLImageIn, const Output &output, const DebayerParams &params);
	void updateLensShading(const DebayerParams &params);
	void updateLook(const DebayerParams &params);
	void updateLtm(const DebayerParams &params);
	int initPassProgram(GLuint &programId, std::span<const unsigned char> fragmentShaderData,
			    const std::vector<std::string> &shaderEnv);
	int initDenoiseShader(const std::vector<std::string> &shaderEnv);
	int initChromaShaders(const std::vector<std::string> &shaderEnv);
	int initTnrShader(const std::vector<std::string> &shaderEnv);
	int initSharpenShader(const std::vector<std::string> &shaderEnv);
	int drawPass(GLuint programId, eGLImage &target);
	void useImage(GLint uniform, eGLImage &image);
	int binGPU(eGLImage &eglImageIn);
	int denoiseGPU(eGLImage &eglImageIn, RawPath &path, const DebayerParams &params);
	int chromaGPU(RawPath &path, const DebayerParams &params);
	int tnrGPU(RawPath &path, const DebayerParams &params);
	int runRawPath(eGLImage &eglImageIn, RawPath &path, const DebayerParams &params);
	RawPath &rawPath(const Output &output);
	int sharpenGPU(eGLImage &source, eGLImage &target, const DebayerParams &params);
	int renderOutput(eGLImage &eglImageIn, Output &output, FrameBuffer *buffer, const DebayerParams &params);
	int debayerGPU(FrameBuffer *input, const std::vector<FrameBuffer *> &outputs, const DebayerParams &params, std::optional<MappedFrameBuffer> *mappedInputBuffer, std::optional<DmaSyncer> *inputBufferDmaSyncer);

	eGLImage *getCachedInputFrameBuffer(FrameBuffer *input, std::optional<MappedFrameBuffer> *inMapped, std::optional<DmaSyncer> *inDmaSyncer);
	eGLImage *getCachedOutputFrameBuffer(Output &output, FrameBuffer *buffer);

	/* Shader program identifiers */
	GLuint vertexShaderId_ = 0;
	GLuint fragmentShaderId_ = 0;
	GLuint programId_ = 0;

	/* Pointer to object representing input texture */
	std::deque<std::pair<SharedFD, std::unique_ptr<eGLImage>>> eglImageInCache_;
	unsigned int inputBufferCount_;

	/* Lens shading correction requested by the IPA (the grid comes in the params) */
	bool lscEnabled_;

	/* Shader parameters */
	float firstRed_x_;
	float firstRed_y_;
	GLint attributeVertex_;
	GLint attributeTexture_;
	GLint textureUniformStep_;
	GLint textureUniformSize_;
	GLint textureUniformStrideFactor_;
	GLint textureUniformBayerFirstRed_;
	GLint textureUniformProjMatrix_;

	GLint textureUniformBayerDataIn_;

	/* Per-frame AWB gains */
	GLint awbUniformDataIn_;

	/* Represent per-frame CCM as a uniform vector of floats 3 x 3 */
	GLint ccmUniformDataIn_;

	/* Black Level compensation */
	GLint blackLevelUniformDataIn_;

	/* Gamma */
	GLint gammaUniformDataIn_;

	/* Contrast */
	GLint contrastExpUniformDataIn_;

	/* Lens shading correction grid, texture unit 2 */
	GLint lscUniformDataIn_;
	GLint lscGridUniform_;
	GLint lscScaleUniform_;
	std::unique_ptr<eGLImage> lscImage_;
	uint32_t lscSequence_ = 0;
	GLfloat lscGrid_[2] = { 1.0f, 1.0f };
	GLfloat lscScale_ = 1.0f;

	/* Tone curve (texture unit 3) and colour lookup table (unit 4) */
	GLint toneUniformDataIn_;
	GLint toneEnableUniform_;
	GLint clutUniformDataIn_;
	GLint clutLsbUniform_;
	GLint clutStrengthUniform_;
	std::unique_ptr<eGLImage> toneImage_;
	std::unique_ptr<eGLImage> clutImage_;
	uint32_t toneCurveSequence_ = 0;
	uint32_t clutSequence_ = 0;

	/* Local tone mapping grid (texture unit 5, float), if supported */
	GLint ltmUniformDataIn_;
	GLint ltmEnableUniform_;
	std::unique_ptr<eGLImage> ltmImage_;
	uint32_t ltmSequence_ = 0;
	bool ltmSupported_ = false;

	/*
	 * Noise reduction pass on packed raw 10-bit before the debayering,
	 * into a 16-bit value per pixel in an RGBA8 texture (texture unit 6).
	 * The second program reads the halved raw data.
	 */
	bool denoise_ = false;
	struct DenoiseProgram {
		GLuint id = 0;
		GLint texSize;
		GLint rawSize;
		GLint firstRed;
		GLint texRaw;
		GLint blackLevel;
		GLint model;
	};
	DenoiseProgram dnPrograms_[2];

	/* Halving of the raw data (texture unit 12) */
	GLuint binProgramId_ = 0;
	GLint binTexSize_;
	GLint binRawSize_;
	GLint binTexRaw_;
	std::unique_ptr<eGLImage> binImage_;

	/*
	 * Chroma noise reduction at half resolution: quads to luminance and
	 * chroma, then a horizontal and a vertical blur, ping-pong between
	 * two half float textures (units 7 and 8), if supported
	 */
	bool chromaSupported_ = false;
	bool chroma_ = false;
	GLuint cqProgramId_ = 0;
	GLuint cbProgramId_ = 0;
	GLint cqTexIn_;
	GLint cqTexSize_;
	GLint cqFirstRed_;
	GLint cqBlackLevel_;
	GLint cbTexIn_;
	GLint cbStep_;
	GLint cbModel_;
	GLint chromaUniformDataIn_;
	GLint chromaStrengthUniform_;
	GLint demosaicHpfUniform_;

	/*
	 * Temporal noise reduction of the raw data, recursive over two RGBA8
	 * textures (units 9 and 10)
	 */
	GLuint tnrProgramId_ = 0;
	GLint tnrTexCur_;
	GLint tnrTexPrev_;
	GLint tnrTexSize_;
	GLint tnrBlackLevel_;
	GLint tnrModel_;
	GLint tnrMotion_;

	/*
	 * The results of the passes on the raw data, once in the full size for
	 * photos and once halved for outputs of at most half the size. Only what
	 * the outputs of a frame need is computed. The images of both use the same
	 * texture units.
	 */
	struct RawPath {
		uint32_t width;
		uint32_t height;
		bool halved;
		float variance;		/* of the noise, relative to the raw data */
		std::unique_ptr<eGLImage> dnImage;
		std::unique_ptr<eGLImage> tnrImage[2];
		std::unique_ptr<eGLImage> chromaA;
		std::unique_ptr<eGLImage> chromaB;
		unsigned int tnrIndex;
		bool tnrValid;
		/* What the chroma and the debayer passes read */
		eGLImage *bayerImage;
	};
	RawPath full_ = {};
	RawPath halved_ = {};

	/*
	 * Sharpening: the debayer pass renders into Output::sharpImage (output
	 * size, texture unit 11), the sharpening pass from there to the output
	 */
	GLuint shProgramId_ = 0;
	GLint shTexIn_;
	GLint shStep_;
	GLint shParams_;

	/*
	 * The streams. The passes on the raw data run once per frame, only the
	 * debayer and the sharpening pass run for each output buffer.
	 */
	struct Output {
		Size size;
		unsigned int stride;
		unsigned int frameSize;
		unsigned int bufferCount;
		/* From the input to the output, the picture is centred */
		GLfloat scale;
		GLfloat translate[2];
		std::array<GLfloat, 8> textureCoordinates;
		std::deque<std::pair<SharedFD, std::unique_ptr<eGLImage>>> images;
		std::unique_ptr<eGLImage> sharpImage;
	};
	std::vector<Output> outputs_;

	std::unique_ptr<SwStatsCpu> stats_;
	eGL egl_;
	uint32_t width_;
	uint32_t height_;
	GLint glFormat_;
	unsigned int bytesPerPixel_;
	uint32_t shaderStridePixels_;
};

} /* namespace libcamera */
