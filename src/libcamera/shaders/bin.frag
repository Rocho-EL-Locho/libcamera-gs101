/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * bin.frag - Halve packed raw Bayer 10-bit data, for outputs of at most half size
 *
 * Each pixel is the mean of four pixels of the same colour. Weights of 3/4 and
 * 1/4 per direction keep the distances between the colours even, with equal
 * ones red, green and blue would move towards each other. The noise variance
 * drops to (9/16 + 1/16)^2 = 0.39.
 *
 * The result has the same Bayer order and goes to an RGBA8 texture as a 16-bit
 * value in red (high byte) and green (low byte), like that of denoise.frag.
 */

#ifdef GL_ES
precision highp float;
#endif

varying vec2 textureOut;

/* size of the output in pixels, raw texture size in bytes x lines */
uniform vec2 tex_size;
uniform vec2 raw_size;
uniform sampler2D tex_raw;

/* Two 10-bit values of the same colour, two pixels apart from column x on, 0 to 1023 */
vec2 raw10(float x, float y)
{
	float group = floor(x / 4.0);
	float idx = x - group * 4.0;
	float ty = (y + 0.5) / raw_size.y;
	vec2 msb = vec2(texture2D(tex_raw, vec2((group * 5.0 + idx + 0.5) / raw_size.x, ty)).r,
			texture2D(tex_raw, vec2((group * 5.0 + idx + 2.5) / raw_size.x, ty)).r);
	float lsb = floor(texture2D(tex_raw, vec2((group * 5.0 + 4.5) / raw_size.x, ty)).r * 255.0 + 0.5);
	vec2 low = mod(floor(vec2(lsb) / exp2(vec2(2.0 * idx, 2.0 * idx + 4.0))), 4.0);
	return floor(msb * 255.0 + 0.5) * 4.0 + low;
}

void main(void)
{
	vec2 p = floor(textureOut * tex_size);
	vec2 odd = mod(p, 2.0);
	/* First of the four pixels in a block of 4 x 4 */
	vec2 q = (p - odd) * 2.0 + odd;
	vec2 wx = mix(vec2(0.75, 0.25), vec2(0.25, 0.75), odd.x);
	vec2 wy = mix(vec2(0.75, 0.25), vec2(0.25, 0.75), odd.y);

	float value = wy.x * dot(wx, raw10(q.x, q.y)) + wy.y * dot(wx, raw10(q.x, q.y + 2.0));

	float e = floor(value / 1023.0 * 65535.0 + 0.5);
	float hi = floor(e / 256.0);
	gl_FragColor = vec4(hi / 255.0, (e - hi * 256.0) / 255.0, 0.0, 1.0);
}
