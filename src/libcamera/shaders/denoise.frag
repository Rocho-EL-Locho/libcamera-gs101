/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * denoise.frag - Edge preserving noise reduction on packed raw Bayer 10-bit
 *
 * Runs before the debayering on the full 10-bit values. Each pixel is
 * averaged with its neighbours of the same colour (two pixels apart, for
 * green also the diagonal ones), weighted by the distance and by how far the
 * neighbour lies from the centre in units of the expected noise. The noise
 * model gives the variance per normalised level v (after the black level):
 * sigma^2 = dn_model.x * v + dn_model.y, already scaled by the strength.
 * dn_model.z scales the variance of red and blue.
 *
 * Defect pixels (hot or dead), far outside the range of their same colour
 * neighbours, are first clamped into that range.
 *
 * The result goes to an RGBA8 texture as a 16-bit value in red (high byte)
 * and green (low byte), the debayer shader reads it from there. With BINNED
 * the input has that format as well, it comes from bin.frag.
 */

#ifdef GL_ES
precision highp float;
#endif

varying vec2 textureOut;

/* image size in pixels, raw texture size in bytes x lines */
uniform vec2 tex_size;
uniform vec2 raw_size;
uniform vec2 tex_bayer_first_red;
uniform sampler2D tex_raw;
uniform float black_level;
uniform vec3 dn_model;

#if defined (BINNED)
float raw10(vec2 p)
{
	vec4 texel = texture2D(tex_raw, (p + 0.5) / tex_size);
	return dot(floor(texel.rg * 255.0 + 0.5), vec2(256.0, 1.0)) / 65535.0;
}
#else
/* 10-bit value of pixel p (clamped by reflection by the caller) */
float raw10(vec2 p)
{
	float group = floor(p.x / 4.0);
	float idx = p.x - group * 4.0;
	float y = (p.y + 0.5) / raw_size.y;
	float msb = texture2D(tex_raw, vec2((group * 5.0 + idx + 0.5) / raw_size.x, y)).r;
	float lsb = floor(texture2D(tex_raw, vec2((group * 5.0 + 4.5) / raw_size.x, y)).r * 255.0 + 0.5);
	float low = mod(floor(lsb / exp2(2.0 * idx)), 4.0);
	return (floor(msb * 255.0 + 0.5) * 4.0 + low) / 1023.0;
}
#endif

/* Neighbour at offset d, reflected at the image borders */
float neighbour(vec2 p, vec2 d)
{
	vec2 q = p + d;
	q = mix(q, p - d, vec2(lessThan(q, vec2(0.0))));
	q = mix(q, p - d, vec2(greaterThan(q, tex_size - 1.0)));
	return raw10(q);
}

void main(void)
{
	vec2 p = floor(textureOut * tex_size);
	float c = raw10(p);
	float value = c;

	if (dn_model.x > 0.0) {
		vec2 alternate = mod(p + tex_bayer_first_red, 2.0);
		bool green = alternate.x != alternate.y;

		vec4 orth = vec4(neighbour(p, vec2(-2.0, 0.0)), neighbour(p, vec2(2.0, 0.0)),
				 neighbour(p, vec2(0.0, -2.0)), neighbour(p, vec2(0.0, 2.0)));
		vec4 diag = vec4(neighbour(p, vec2(-2.0, -2.0)), neighbour(p, vec2(2.0, -2.0)),
				 neighbour(p, vec2(-2.0, 2.0)), neighbour(p, vec2(2.0, 2.0)));

		float scale = 1.0 - black_level;
		float mean = 0.125 * (dot(orth, vec4(1.0)) + dot(diag, vec4(1.0)));
		float v = max((mean - black_level) / scale, 0.0);
		float variance = (dn_model.x * v + dn_model.y) * scale * scale;
		if (!green)
			variance *= dn_model.z;
		float inv = 0.5 / max(variance, 1e-12);

		/* Defect pixels: more than 3 sigma outside the neighbours' range */
		vec4 lo4 = min(orth, diag);
		vec4 hi4 = max(orth, diag);
		float lo = min(min(lo4.x, lo4.y), min(lo4.z, lo4.w));
		float hi = max(max(hi4.x, hi4.y), max(hi4.z, hi4.w));
		float margin = 3.0 * sqrt(variance);
		if (c > hi + margin || c < lo - margin)
			c = clamp(c, lo, hi);

		/* Less noisy centre estimate for the range weights */
		float guide = 0.5 * c + 0.125 * dot(orth, vec4(1.0));

		/* Spatial weights exp(-d^2 / 8) for d^2 = 4, 8 and 2 */
		vec4 d;
		d = orth - guide;
		vec4 wo = 0.60653 * exp(-d * d * inv);
		d = diag - guide;
		vec4 wd = 0.36788 * exp(-d * d * inv);

		float num = c + dot(wo, orth) + dot(wd, diag);
		float den = 1.0 + dot(wo, vec4(1.0)) + dot(wd, vec4(1.0));

		if (green) {
			vec4 near = vec4(neighbour(p, vec2(-1.0, -1.0)), neighbour(p, vec2(1.0, -1.0)),
					 neighbour(p, vec2(-1.0, 1.0)), neighbour(p, vec2(1.0, 1.0)));
			d = near - guide;
			vec4 wn = 0.77880 * exp(-d * d * inv);
			num += dot(wn, near);
			den += dot(wn, vec4(1.0));
		}

		value = num / den;
	}

	float e = floor(clamp(value, 0.0, 1.0) * 65535.0 + 0.5);
	float hi = floor(e / 256.0);
	gl_FragColor = vec4(hi / 255.0, (e - hi * 256.0) / 255.0, 0.0, 1.0);
}
