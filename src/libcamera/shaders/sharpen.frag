/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * sharpen.frag - Luminance sharpening of the debayered output
 *
 * Unsharp mask on the luminance (R + 2G + B) / 4 of the tone mapped output
 * (independent of the red/blue order): the difference to a 3x3 Gaussian blur,
 * less sh_params.y (coring against the remaining noise), times sh_params.x is
 * added to all channels. The result stays within sh_params.z of the local
 * 3x3 luminance range, against halos.
 */

#ifdef GL_ES
precision highp float;
#endif

varying vec2 textureOut;

uniform sampler2D tex_in;
uniform vec2 tex_step;
uniform vec3 sh_params;

float luma(vec3 c)
{
	return dot(c, vec3(0.25, 0.5, 0.25));
}

void main(void)
{
	vec3 c = texture2D(tex_in, textureOut).rgb;
	float y = luma(c);

	float edge = 0.0;
	float corner = 0.0;
	float lo = y;
	float hi = y;
	for (int i = 0; i < 4; i++) {
		vec2 o = i == 0 ? vec2(1.0, 0.0) : i == 1 ? vec2(-1.0, 0.0) :
			 i == 2 ? vec2(0.0, 1.0) : vec2(0.0, -1.0);
		vec2 d = i == 0 ? vec2(1.0, 1.0) : i == 1 ? vec2(-1.0, 1.0) :
			 i == 2 ? vec2(1.0, -1.0) : vec2(-1.0, -1.0);
		float e = luma(texture2D(tex_in, textureOut + o * tex_step).rgb);
		float k = luma(texture2D(tex_in, textureOut + d * tex_step).rgb);
		edge += e;
		corner += k;
		lo = min(lo, min(e, k));
		hi = max(hi, max(e, k));
	}

	float blur = (4.0 * y + 2.0 * edge + corner) / 16.0;
	float detail = y - blur;
	detail = sign(detail) * max(abs(detail) - sh_params.y, 0.0);
	float sharp = clamp(y + sh_params.x * detail, lo - sh_params.z, hi + sh_params.z);

	gl_FragColor = vec4(clamp(c + (sharp - y), 0.0, 1.0), 1.0);
}
