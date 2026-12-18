/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * chroma.frag - Chroma noise reduction at half resolution
 *
 * CHROMA_QUAD: one texel per Bayer quad of the noise reduced raw data (16-bit
 * values in red and green of tex_in), after the black level: luminance
 * Y = (R + 2G + B) / 4 and the chroma differences u = R - G, v = B - G.
 *
 * Otherwise: one direction of a separable blur of u and v over the quads,
 * weighted by distance and by how far the neighbour's Y and chroma lie from
 * the centre in units of the expected noise. cn_model holds the noise
 * variance slope and offset per normalised level and 1 / (2 k^2) for the
 * luminance and the chroma threshold. Y passes through unchanged.
 */

#ifdef GL_ES
precision highp float;
#endif

varying vec2 textureOut;

uniform sampler2D tex_in;

#if defined (CHROMA_QUAD)

/* full resolution image size in pixels */
uniform vec2 tex_size;
uniform vec2 tex_bayer_first_red;
uniform float black_level;

float dn_value(vec2 p)
{
	vec4 texel = texture2D(tex_in, (p + 0.5) / tex_size);
	float v = dot(floor(texel.rg * 255.0 + 0.5), vec2(256.0, 1.0)) / 65535.0;
	return (v - black_level) / (1.0 - black_level);
}

void main(void)
{
	vec2 p = floor(textureOut * tex_size * 0.5) * 2.0;
	float s00 = dn_value(p);
	float s10 = dn_value(p + vec2(1.0, 0.0));
	float s01 = dn_value(p + vec2(0.0, 1.0));
	float s11 = dn_value(p + vec2(1.0, 1.0));

	/* Colour of the top left pixel of the quad: 0 red, 1 green, 2 blue */
	vec2 alternate = mod(p + tex_bayer_first_red, 2.0);
	float r, g, b;
	if (alternate.x == alternate.y) {
		bool redFirst = alternate.x < 1.0;
		r = redFirst ? s00 : s11;
		b = redFirst ? s11 : s00;
		g = (s10 + s01) * 0.5;
	} else {
		bool redRight = alternate.y < 1.0;
		r = redRight ? s10 : s01;
		b = redRight ? s01 : s10;
		g = (s00 + s11) * 0.5;
	}

	gl_FragColor = vec4((r + 2.0 * g + b) * 0.25, r - g, b - g, 1.0);
}

#else

#define TAPS 8
#define SIGMA_S 4.0

/* half resolution size in texels, step direction in texture coordinates */
uniform vec2 tex_step;
uniform vec4 cn_model;

void main(void)
{
	vec3 c = texture2D(tex_in, textureOut).rgb;
	float variance = cn_model.x * max(c.x, 0.0) + cn_model.y;
	float invY = cn_model.z / (0.25 * variance);
	float invC = cn_model.w / (1.5 * variance);

	vec2 sum = c.yz;
	float den = 1.0;
	for (int i = 1; i <= TAPS; i++) {
		float ws = exp(-float(i * i) / (2.0 * SIGMA_S * SIGMA_S));
		for (int s = -1; s <= 1; s += 2) {
			vec3 n = texture2D(tex_in, textureOut + float(i * s) * tex_step).rgb;
			float dy = n.x - c.x;
			vec2 dc = n.yz - c.yz;
			float w = ws * exp(-dy * dy * invY - dot(dc, dc) * invC);
			sum += w * n.yz;
			den += w;
		}
	}

	gl_FragColor = vec4(c.x, sum / den, 1.0);
}

#endif
