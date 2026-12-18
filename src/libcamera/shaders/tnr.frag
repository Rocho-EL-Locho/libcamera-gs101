/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * tnr.frag - Temporal noise reduction on the noise reduced raw Bayer data
 *
 * Recursive filter: the current frame (tex_cur) is blended with the previous
 * result (tex_prev) where nothing moved. Motion shows as a difference of the
 * local means of the same colour (3x3 neighbours two pixels apart) beyond the
 * noise: tnr_model holds the raw noise variance slope and offset per
 * normalised level, the scale of the mean difference noise against the raw
 * noise, and the minimum weight of the current frame. tnr_motion holds the
 * mean difference in sigmas where the blending starts to fade and where it
 * ends. Both textures hold 16-bit values in red and green, as the output.
 */

#ifdef GL_ES
precision highp float;
#endif

varying vec2 textureOut;

uniform sampler2D tex_cur;
uniform sampler2D tex_prev;
uniform vec2 tex_size;
uniform float black_level;
uniform vec4 tnr_model;
uniform vec2 tnr_motion;

float dn_value(sampler2D tex, vec2 p)
{
	vec4 texel = texture2D(tex, (p + 0.5) / tex_size);
	return dot(floor(texel.rg * 255.0 + 0.5), vec2(256.0, 1.0)) / 65535.0;
}

void main(void)
{
	vec2 p = floor(textureOut * tex_size);
	float c = dn_value(tex_cur, p);
	float prev = dn_value(tex_prev, p);

	float sumCur = 0.0;
	float sumDiff = 0.0;
	for (int y = -2; y <= 2; y += 2) {
		for (int x = -2; x <= 2; x += 2) {
			vec2 q = clamp(p + vec2(float(x), float(y)), vec2(0.0), tex_size - 1.0);
			/* Keep the colour at the borders */
			q = mix(q, p, vec2(notEqual(mod(q - p, 2.0), vec2(0.0))));
			float n = dn_value(tex_cur, q);
			sumCur += n;
			sumDiff += n - dn_value(tex_prev, q);
		}
	}

	float scale = 1.0 - black_level;
	float v = max((sumCur / 9.0 - black_level) / scale, 0.0);
	float sigma = sqrt(tnr_model.x * v + tnr_model.y) * scale * tnr_model.z;
	float motion = abs(sumDiff / 9.0) / max(sigma, 1e-6);
	float still = 1.0 - smoothstep(tnr_motion.x, tnr_motion.y, motion);

	float value = mix(c, prev, (1.0 - tnr_model.w) * still);

	float e = floor(clamp(value, 0.0, 1.0) * 65535.0 + 0.5);
	float hi = floor(e / 256.0);
	gl_FragColor = vec4(hi / 255.0, (e - hi * 256.0) / 255.0, 0.0, 1.0);
}
