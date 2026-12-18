/* SPDX-License-Identifier: BSD-2-Clause */
/*
 * Based on the code from http://jgt.akpeters.com/papers/McGuire08/
 *
 * Efficient, High-Quality Bayer Demosaic Filtering on GPUs
 *
 * Morgan McGuire
 *
 * This paper appears in issue Volume 13, Number 4.
 * ---------------------------------------------------------
 * Copyright (c) 2008, Morgan McGuire. All rights reserved.
 *
 *
 * Modified by Linaro Ltd for 10/12-bit packed vs 8-bit raw Bayer format,
 * and for simpler demosaic algorithm.
 * Copyright (C) 2020, Linaro
 *
 * bayer_1x_packed.frag - Fragment shader code for raw Bayer 10-bit and 12-bit
 * packed formats
 */

#ifdef GL_ES
precision highp float;
#endif

/*
 * These constants are used to select the bytes containing the HS part of
 * the pixel value:
 * BPP - bytes per pixel,
 * THRESHOLD_L = fract(BPP) * 0.5 + 0.02
 * THRESHOLD_H = 1.0 - fract(BPP) * 1.5 + 0.02
 * Let X is the x coordinate in the texture measured in bytes (so that the
 * range is from 0 to (stride_-1)) aligned on the nearest pixel.
 * E.g. for RAW10P:
 * -------------+-------------------+-------------------+--
 *  pixel No    |  0   1    2   3   |  4   5    6   7   | ...
 * -------------+-------------------+-------------------+--
 *  byte offset | 0   1   2   3   4 | 5   6   7   8   9 | ...
 * -------------+-------------------+-------------------+--
 *      X       | 0.0 1.25 2.5 3.75 | 5.0 6.25 7.5 8.75 | ...
 * -------------+-------------------+-------------------+--
 * If fract(X) < THRESHOLD_L then the previous byte contains the LS
 * bits of the pixel values and needs to be skipped.
 * If fract(X) > THRESHOLD_H then the next byte contains the LS bits
 * of the pixel values and needs to be skipped.
 */
#if defined(RAW10P)
#define BPP		1.25
#define THRESHOLD_L	0.14
#define THRESHOLD_H	0.64
#elif defined(RAW12P)
#define BPP		1.5
#define THRESHOLD_L	0.27
#define THRESHOLD_H	0.27
#else
#error Invalid raw format
#endif


varying vec2 textureOut;

/* the texture size in pixels */
uniform vec2 tex_size;
uniform vec2 tex_step;
uniform vec2 tex_bayer_first_red;

uniform sampler2D tex_y;
uniform vec3 awb;
uniform mat3 ccm;
uniform vec3 blacklevel;
uniform float gamma;
uniform float contrastExp;
uniform sampler2D tex_lsc;
uniform vec2 lsc_grid;
uniform float lsc_scale;
uniform sampler2D tex_tone;
uniform float tone_enable;
uniform sampler2D tex_clut;
uniform float clut_lsb;
uniform float clut_strength;
uniform sampler2D tex_ltm;
uniform float ltm_enable;
#if defined (DENOISED)
uniform sampler2D tex_chroma;
uniform float chroma_strength;
uniform float dm_hpf;
#endif

#if defined (DENOISED)
/*
 * The pixels come from the noise reduction pass as 16-bit values in the red
 * (high byte) and green (low byte) channels of an RGBA8 texture, one texel
 * per pixel.
 */
float dn_value(vec4 texel)
{
	return dot(floor(texel.rg * 255.0 + 0.5), vec2(256.0, 1.0)) / 65535.0;
}
#endif

#if defined (QUAD_BAYER)
vec2 quad_cell(vec2 pixel)
{
	return clamp(floor(pixel / 2.0) * 2.0, vec2(0.0), tex_size - vec2(2.0));
}

float quad_fetch(vec2 pixel)
{
	vec2 cell = quad_cell(pixel);
	vec2 byte_pos = vec2(floor(BPP * cell.x + 0.02), cell.y) * tex_step;
	vec2 byte_pos_x1 = vec2(floor(BPP * (cell.x + 1.0) + 0.02), cell.y) * tex_step;
	vec2 byte_pos_y1 = byte_pos + vec2(0.0, tex_step.y);
	vec2 byte_pos_xy1 = vec2(byte_pos_x1.x, byte_pos_y1.y);
	return (texture2D(tex_y, byte_pos).r +
		texture2D(tex_y, byte_pos_x1).r +
		texture2D(tex_y, byte_pos_y1).r +
		texture2D(tex_y, byte_pos_xy1).r) * 0.25;
}
#endif

float apply_contrast(float value)
{
	// Apply simple S-curve
	if (value < 0.5)
		return 0.5 * pow(value / 0.5, contrastExp);
	else
		return 1.0 - 0.5 * pow((1.0 - value) / 0.5, contrastExp);
}

/*
 * Tone curve, sampled at the square roots of the inputs. Colour lookup
 * table: BT.601 full range chroma corrections on a CLUT_SIZE^3 grid of the
 * tone mapped RGB, the R slices lie side by side in a 2D texture.
 */
#define TONE_SIZE 256.0
#define CLUT_SIZE 17.0

float apply_tone(float value)
{
	float t = sqrt(clamp(value, 0.0, 1.0)) * (TONE_SIZE - 1.0);
	return texture2D(tex_tone, vec2((t + 0.5) / TONE_SIZE, 0.5)).r;
}

vec3 apply_clut(vec3 rgb)
{
	float y = dot(rgb, vec3(0.299, 0.587, 0.114));
	vec2 uv = vec2(dot(rgb, vec3(-0.168736, -0.331264, 0.5)),
	               dot(rgb, vec3(0.5, -0.418688, -0.081312)));
	vec3 p = clamp(rgb, 0.0, 1.0) * (CLUT_SIZE - 1.0);
	float r0 = min(floor(p.r), CLUT_SIZE - 2.0);
	vec2 tc = vec2((r0 * CLUT_SIZE + p.b + 0.5) / (CLUT_SIZE * CLUT_SIZE),
	               (p.g + 0.5) / CLUT_SIZE);
	vec2 d0 = texture2D(tex_clut, tc).rg;
	vec2 d1 = texture2D(tex_clut, tc + vec2(1.0 / CLUT_SIZE, 0.0)).rg;
	uv += (mix(d0, d1, p.r - r0) * 255.0 - 128.0) * clut_lsb * clut_strength;
	return vec3(y + 1.402 * uv.y,
	            y - 0.344136 * uv.x - 0.714136 * uv.y,
	            y + 1.772 * uv.x);
}

/*
 * Local tone mapping: bilateral grid of (A, B) over the frame (LTM_W x LTM_H)
 * and the guide g(Y) = ln(1 + 64 Y) / ln 65 (LTM_D depth bins); the depth
 * slices lie side by side in the texture. Y' = A Y + B scales the colour.
 */
#define LTM_W 16.0
#define LTM_H 12.0
#define LTM_D 8.0

vec3 apply_ltm(vec3 rgb, vec2 pos)
{
	float y = dot(rgb, vec3(0.298828, 0.586914, 0.114258));
	float g = log(1.0 + 64.0 * clamp(y, 0.0, 1.0)) / log(65.0);
	float z = clamp(g * LTM_D - 0.5, 0.0, LTM_D - 1.0);
	float z0 = min(floor(z), LTM_D - 2.0);
	vec2 cell = clamp(pos * vec2(LTM_W, LTM_H) - 0.5, vec2(0.0), vec2(LTM_W - 1.0, LTM_H - 1.0));
	vec2 tc = vec2((z0 * LTM_W + cell.x + 0.5) / (LTM_W * LTM_D), (cell.y + 0.5) / LTM_H);
	vec2 ab0 = texture2D(tex_ltm, tc).rg;
	vec2 ab1 = texture2D(tex_ltm, tc + vec2(1.0 / LTM_D, 0.0)).rg;
	vec2 ab = mix(ab0, ab1, z - z0);
	return rgb * ((ab.x * y + ab.y) / (y + 1e-6));
}

void main(void)
{
	vec3 rgb;

	/*
	 * center_bytes holds the coordinates of the MS byte of the pixel
	 * being sampled on the [0, stride-1/height-1] range.
	 * center_pixel holds the coordinates of the pixel being sampled
	 * on the [0, width/height-1] range.
	 */
	vec2 center_bytes;
	vec2 center_pixel;

	/*
	 * x- and y-positions of the adjacent pixels on the [0, 1] range.
	 */
	vec2 xcoords;
	vec2 ycoords;

	/*
	 * The coordinates passed to the shader in textureOut may point
	 * to a place in between the pixels if the texture format doesn't
	 * match the image format. In particular, MIPI packed raw Bayer
	 * formats don't have a matching texture format.
	 * In this case align the coordinates to the left nearest pixel
	 * by hand.
	 */
	center_pixel = floor(textureOut * tex_size);
#if defined (QUAD_BAYER)
	center_pixel = quad_cell(center_pixel);
#endif
#if defined (DENOISED)
	center_bytes = (center_pixel + 0.5) / tex_size;
	xcoords = center_bytes.x + vec2(-1.0, 1.0) / tex_size.x;
	ycoords = center_bytes.y + vec2(-1.0, 1.0) / tex_size.y;
#else
	center_bytes.y = center_pixel.y;

	/*
	 * Add a small number (a few mantissa's LSBs) to avoid float
	 * representation issues. Maybe paranoic.
	 */
	center_bytes.x = BPP * center_pixel.x + 0.02;

	float fract_x = fract(center_bytes.x);

	/*
	 * The below floor() call ensures that center_bytes.x points
	 * at one of the bytes representing the 8 higher bits of
	 * the pixel value, not at the byte containing the LS bits
	 * of the group of the pixels.
	 */
	center_bytes.x = floor(center_bytes.x);
	center_bytes *= tex_step;

#if defined (QUAD_BAYER)
	xcoords = center_pixel.x + vec2(-2.0, 2.0);
	ycoords = center_pixel.y + vec2(-2.0, 2.0);
#else
	xcoords = center_bytes.x + vec2(-tex_step.x, tex_step.x);
	ycoords = center_bytes.y + vec2(-tex_step.y, tex_step.y);

	/*
	 * If xcoords[0] points at the byte containing the LS bits
	 * of the previous group of the pixels, move xcoords[0] one
	 * byte back.
	 */
	xcoords[0] += (fract_x < THRESHOLD_L) ? -tex_step.x : 0.0;

	/*
	 * If xcoords[1] points at the byte containing the LS bits
	 * of the current group of the pixels, move xcoords[1] one
	 * byte forward.
	 */
	xcoords[1] += (fract_x > THRESHOLD_H) ? tex_step.x : 0.0;
#endif
#endif /* DENOISED */

	vec2 alternate = mod(center_pixel.xy / 2.0 + tex_bayer_first_red, 2.0);
#if !defined (QUAD_BAYER)
	alternate = mod(center_pixel.xy + tex_bayer_first_red, 2.0);
#endif
	bool even_col = alternate.x < 1.0;
	bool even_row = alternate.y < 1.0;

	/*
	 * We need to sample the central pixel and the ones with offset
	 * of -1 to +1 pixel in both X and Y directions. Let's name these
	 * pixels as below, where C is the central pixel:
	 *
	 *   +----+----+----+----+
	 *   | \ x|    |    |    |
	 *   |y \ | -1 |  0 | +1 |
	 *   +----+----+----+----+
	 *   | +1 | D2 | A1 | D3 |
	 *   +----+----+----+----+
	 *   |  0 | B0 |  C | B1 |
	 *   +----+----+----+----+
	 *   | -1 | D0 | A0 | D1 |
	 *   +----+----+----+----+
	 *
	 * In the below equations (0,-1).r means "r component of the texel
	 * shifted by -tex_step.y from the center_bytes one" etc.
	 *
	 * In the even row / even column (EE) case the colour values are:
	 *   R = C = (0,0).r,
	 *   G = (A0 + A1 + B0 + B1) / 4.0 =
	 *       ( (0,-1).r + (0,1).r + (-1,0).r + (1,0).r ) / 4.0,
	 *   B = (D0 + D1 + D2 + D3) / 4.0 =
	 *       ( (-1,-1).r + (1,-1).r + (-1,1).r + (1,1).r ) / 4.0
	 *
	 * For even row / odd column (EO):
	 *   R = (B0 + B1) / 2.0 = ( (-1,0).r + (1,0).r ) / 2.0,
	 *   G = C = (0,0).r,
	 *   B = (A0 + A1) / 2.0 = ( (0,-1).r + (0,1).r ) / 2.0
	 *
	 * For odd row / even column (OE):
	 *   R = (A0 + A1) / 2.0 = ( (0,-1).r + (0,1).r ) / 2.0,
	 *   G = C = (0,0).r,
	 *   B = (B0 + B1) / 2.0 = ( (-1,0).r + (1,0).r ) / 2.0
	 *
	 * For odd row / odd column (OO):
	 *   R = (D0 + D1 + D2 + D3) / 4.0 =
	 *       ( (-1,-1).r + (1,-1).r + (-1,1).r + (1,1).r ) / 4.0,
	 *   G = (A0 + A1 + B0 + B1) / 4.0 =
	 *       ( (0,-1).r + (0,1).r + (-1,0).r + (1,0).r ) / 4.0,
	 *   B = C = (0,0).r
	 */

#if defined (DENOISED)
	/*
	 * Malvar-He-Cutler demosaicing (gradient corrected bilinear, 5x5) on
	 * the 16-bit values of the noise reduction:
	 *   G at R/B:       (4C + 2(H1 + V1) - (H2 + V2)) / 8
	 *   B at R, R at B: (6C + 2D - 3/2 (H2 + V2)) / 8
	 *   at G, colour of the horizontal neighbours: (5C + 4H1 - D - H2 + V2/2) / 8
	 *   at G, colour of the vertical neighbours:   (5C + 4V1 - D - V2 + H2/2) / 8
	 * H1/V1: sums of the horizontal/vertical neighbours at distance 1,
	 * H2/V2 at distance 2, D: sum of the diagonal neighbours.
	 *
	 * The kernels carry the detail of one colour into the others and need
	 * balanced colours: the samples get the black level and the white
	 * balance gains first, as in a hardware ISP (in strongly coloured light
	 * a 2 pixel dot pattern appears otherwise). The result goes back to the
	 * normalised raw colour for the rest of the chain.
	 *
	 * As Android's demosaicing block, only part of the cross colour detail
	 * is added to the bilinear interpolation: dm_hpf (from the tuning, lower
	 * at high gain), less in saturated colours where the colours do not
	 * correlate. Each interpolated value stays within the range of the
	 * neighbours it comes from.
	 */
	vec2 px = vec2(1.0, 0.0) / tex_size;
	vec2 py = vec2(0.0, 1.0) / tex_size;
	#define mhc(o) dn_value(texture2D(tex_y, center_bytes + (o)))
	float C = mhc(vec2(0.0));
	vec2 hn = vec2(mhc(-px), mhc(px));
	vec2 vn = vec2(mhc(-py), mhc(py));
	vec4 dn = vec4(mhc(-px - py), mhc(px - py), mhc(-px + py), mhc(px + py));
	float h2 = mhc(-2.0 * px) + mhc(2.0 * px);
	float v2 = mhc(-2.0 * py) + mhc(2.0 * py);

	/* Gains of the centre (also H2, V2), H1, V1 and D samples */
	vec4 f = even_col == even_row ?
		(even_col ? vec4(awb.r, awb.g, awb.g, awb.b) : vec4(awb.b, awb.g, awb.g, awb.r)) :
		(even_row ? vec4(awb.g, awb.r, awb.b, awb.g) : vec4(awb.g, awb.b, awb.r, awb.g));
	float bl = blacklevel.g;
	float bs = 1.0 / (1.0 - bl);
	C = (C - bl) * bs * f.x;
	h2 = (h2 - 2.0 * bl) * bs * f.x;
	v2 = (v2 - 2.0 * bl) * bs * f.x;
	hn = (hn - bl) * bs * f.y;
	vn = (vn - bl) * bs * f.z;
	dn = (dn - bl) * bs * f.w;
	float h1 = hn.x + hn.y;
	float v1 = vn.x + vn.y;
	float dg = dot(dn, vec4(1.0));

	/* Bilinear values and the saturation of the bilinear colour */
	float gBil = (h1 + v1) * 0.25;
	float oBil = dg * 0.25;
	float hBil = h1 * 0.5;
	float vBil = v1 * 0.5;
	vec3 bil = even_col == even_row ? vec3(C, gBil, oBil) : vec3(C, hBil, vBil);
	float top = max(max(bil.x, bil.y), bil.z);
	float sat = (top - min(min(bil.x, bil.y), bil.z)) / max(top, 1e-4);
	float hpf = dm_hpf * (1.0 - sat);

	float gAtRB = (4.0 * C + 2.0 * (h1 + v1) - (h2 + v2)) * 0.125;
	float opposite = (6.0 * C + 2.0 * dg - 1.5 * (h2 + v2)) * 0.125;
	float horizontal = (5.0 * C + 4.0 * h1 - dg - h2 + 0.5 * v2) * 0.125;
	float vertical = (5.0 * C + 4.0 * v1 - dg - v2 + 0.5 * h2) * 0.125;

	vec2 gRange = vec2(min(min(hn.x, hn.y), min(vn.x, vn.y)), max(max(hn.x, hn.y), max(vn.x, vn.y)));
	vec2 dRange = vec2(min(min(dn.x, dn.y), min(dn.z, dn.w)), max(max(dn.x, dn.y), max(dn.z, dn.w)));
	gAtRB = clamp(mix(gBil, gAtRB, hpf), gRange.x, gRange.y);
	opposite = clamp(mix(oBil, opposite, hpf), dRange.x, dRange.y);
	horizontal = clamp(mix(hBil, horizontal, hpf), min(hn.x, hn.y), max(hn.x, hn.y));
	vertical = clamp(mix(vBil, vertical, hpf), min(vn.x, vn.y), max(vn.x, vn.y));

	rgb = even_col ?
		(even_row ?
			vec3(C, gAtRB, opposite) :
			vec3(vertical, C, horizontal)) :
		(even_row ?
			vec3(horizontal, C, vertical) :
			vec3(opposite, gAtRB, C));
	rgb /= awb;
#else
	/*
	 * Fetch the values and precalculate the terms:
	 *   patterns.x = (A0 + A1) / 2.0
	 *   patterns.y = (B0 + B1) / 2.0
	 *   patterns.z = (A0 + A1 + B0 + B1) / 4.0
	 *   patterns.w = (D0 + D1 + D2 + D3) / 4.0
	 */
#if defined (QUAD_BAYER)
	#define fetch(x, y) quad_fetch(vec2(x, y))
	float C = quad_fetch(center_pixel);
#elif defined (DENOISED)
	#define fetch(x, y) dn_value(texture2D(tex_y, vec2(x, y)))
	float C = fetch(center_bytes.x, center_bytes.y);
#else
	#define fetch(x, y) texture2D(tex_y, vec2(x, y)).r
	float C = texture2D(tex_y, center_bytes).r;
#endif
	vec4 patterns = vec4(
#if defined (QUAD_BAYER)
		fetch(center_pixel.x, ycoords[0]),	/* A0: (0,-1) */
		fetch(xcoords[0], center_pixel.y),	/* B0: (-1,0) */
#else
		fetch(center_bytes.x, ycoords[0]),	/* A0: (0,-1) */
		fetch(xcoords[0], center_bytes.y),	/* B0: (-1,0) */
#endif
		fetch(xcoords[0], ycoords[0]),		/* D0: (-1,-1) */
		fetch(xcoords[1], ycoords[0]));		/* D1: (1,-1) */
	vec4 temp = vec4(
#if defined (QUAD_BAYER)
		fetch(center_pixel.x, ycoords[1]),	/* A1: (0,1) */
		fetch(xcoords[1], center_pixel.y),	/* B1: (1,0) */
#else
		fetch(center_bytes.x, ycoords[1]),	/* A1: (0,1) */
		fetch(xcoords[1], center_bytes.y),	/* B1: (1,0) */
#endif
		fetch(xcoords[1], ycoords[1]),		/* D3: (1,1) */
		fetch(xcoords[0], ycoords[1]));		/* D2: (-1,1) */
	patterns = (patterns + temp) * 0.5;
		/* .x = (A0 + A1) / 2.0, .y = (B0 + B1) / 2.0 */
		/* .z = (D0 + D3) / 2.0, .w = (D1 + D2) / 2.0 */
	patterns.w = (patterns.z + patterns.w) * 0.5;
	patterns.z = (patterns.x + patterns.y) * 0.5;

	rgb = even_col ?
		(even_row ?
			vec3(C, patterns.zw) :
			vec3(patterns.x, C, patterns.y)) :
		(even_row ?
			vec3(patterns.y, C, patterns.x) :
			vec3(patterns.wz, C));
#endif /* DENOISED */

	/*
	 * \todo: Black level normalising, AWB and digital gain could be
	 * reworked into a single multiplication.
	 */
#if !defined (DENOISED)
	rgb = (rgb - blacklevel) / (1.0 - blacklevel);
#endif

#if defined (DENOISED)
	/*
	 * Chroma noise reduction: keep the luminance (R + 2G + B) / 4 of the
	 * pixel, take the chroma differences R - G and B - G from the blurred
	 * half resolution texture.
	 */
	if (chroma_strength > 0.0) {
		vec3 c = texture2D(tex_chroma, (center_pixel + 0.5) / tex_size).rgb;
		float y = (rgb.r + 2.0 * rgb.g + rgb.b) * 0.25;
		float g = y - (c.y + c.z) * 0.25;
		rgb = mix(rgb, vec3(g + c.y, g, g + c.z), chroma_strength);
	}
#endif

	/*
	 * Lens shading correction: the grid nodes lie on the frame edges, the
	 * texture interpolates linearly between them.
	 */
	vec2 lsc_pos = (center_pixel + 0.5) / tex_size;
	rgb *= texture2D(tex_lsc, (lsc_pos * (lsc_grid - 1.0) + 0.5) / lsc_grid).rgb * lsc_scale;

	/* Apply AWB gains, and saturate each channel at sensor range */
	rgb = clamp(rgb * awb, vec3(0.0), vec3(1.0));

	/* Colour Correction Matrix */
	rgb = ccm * rgb;

	/* Local tone mapping in the linear colour after the CCM */
	if (ltm_enable > 0.5)
		rgb = apply_ltm(max(rgb, vec3(0.0)), lsc_pos);

	/*
	 * Contrast
	 * contrastExp 0..2 contrast to 0..infinity; avoid actual infinity at tan(pi/2)
	 */
	rgb = clamp(rgb, 0.0, 1.0);
	rgb.r = apply_contrast(rgb.r);
	rgb.g = apply_contrast(rgb.g);
	rgb.b = apply_contrast(rgb.b);

	/* Apply the tone curve, or the gamma, after colour correction */
	if (tone_enable > 0.5)
		rgb = vec3(apply_tone(rgb.r), apply_tone(rgb.g), apply_tone(rgb.b));
	else
		rgb = pow(rgb, vec3(gamma));

	/* Colour lookup table on the tone mapped RGB */
	if (clut_strength > 0.0)
		rgb = clamp(apply_clut(rgb), 0.0, 1.0);

#if defined (SWAP_BLUE)
	gl_FragColor = vec4(rgb.bgr, 1.0);
#else
	gl_FragColor = vec4(rgb, 1.0);
#endif
}
