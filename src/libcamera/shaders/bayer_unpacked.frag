/* SPDX-License-Identifier: BSD-2-Clause */
/*
From http://jgt.akpeters.com/papers/McGuire08/

Efficient, High-Quality Bayer Demosaic Filtering on GPUs

Morgan McGuire

This paper appears in issue Volume 13, Number 4.
---------------------------------------------------------
Copyright (c) 2008, Morgan McGuire. All rights reserved.

Modified by Linaro Ltd to integrate it into libcamera.
Copyright (C) 2021, Linaro
*/

//Pixel Shader
#ifdef GL_ES
precision highp float;
#endif

/** Monochrome RGBA or GL_LUMINANCE Bayer encoded texture.*/
uniform sampler2D       tex_y;
varying vec4            center;
varying vec4            yCoord;
varying vec4            xCoord;
uniform vec3            awb;
uniform mat3            ccm;
uniform vec3            blacklevel;
uniform float           gamma;
uniform float           contrastExp;
varying vec2            lscPos;
uniform sampler2D       tex_lsc;
uniform vec2            lsc_grid;
uniform float           lsc_scale;
uniform sampler2D       tex_tone;
uniform float           tone_enable;
uniform sampler2D       tex_clut;
uniform float           clut_lsb;
uniform float           clut_strength;
uniform sampler2D       tex_ltm;
uniform float           ltm_enable;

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

void main(void) {
    vec3 rgb;

    #if defined(RAW10P)
    #define pixel(p) p.r / 4.0 + p.g * 64.0
    #define fetch(x, y) pixel(texture2D(tex_y, vec2(x, y)))
    #elif defined(RAW12P)
    #define pixel(p) p.r / 16.0 + p.g * 16.0
    #define fetch(x, y) pixel(texture2D(tex_y, vec2(x, y)))
    #else
    #define fetch(x, y) texture2D(tex_y, vec2(x, y)).r
    #endif

    float C = fetch(center.x, center.y); // ( 0, 0)
    const vec4 kC = vec4( 4.0,  6.0,  5.0,  5.0) / 8.0;

    // Determine which of four types of pixels we are on.
    vec2 alternate = mod(floor(center.zw), 2.0);

    vec4 Dvec = vec4(
        fetch(xCoord[1], yCoord[1]),  // (-1,-1)
        fetch(xCoord[1], yCoord[2]),  // (-1, 1)
        fetch(xCoord[2], yCoord[1]),  // ( 1,-1)
        fetch(xCoord[2], yCoord[2])); // ( 1, 1)

    vec4 PATTERN = (kC.xyz * C).xyzz;

    // Can also be a dot product with (1,1,1,1) on hardware where that is
    // specially optimized.
    // Equivalent to: D = Dvec[0] + Dvec[1] + Dvec[2] + Dvec[3];
    Dvec.xy += Dvec.zw;
    Dvec.x  += Dvec.y;

    vec4 value = vec4(
        fetch(center.x, yCoord[0]),   // ( 0,-2)
        fetch(center.x, yCoord[1]),   // ( 0,-1)
        fetch(xCoord[0], center.y),   // (-2, 0)
        fetch(xCoord[1], center.y));  // (-1, 0)

    vec4 temp = vec4(
        fetch(center.x, yCoord[3]),   // ( 0, 2)
        fetch(center.x, yCoord[2]),   // ( 0, 1)
        fetch(xCoord[3], center.y),   // ( 2, 0)
        fetch(xCoord[2], center.y));  // ( 1, 0)

    // Even the simplest compilers should be able to constant-fold these to
    // avoid the division.
    // Note that on scalar processors these constants force computation of some
    // identical products twice.
    const vec4 kA = vec4(-1.0, -1.5,  0.5, -1.0) / 8.0;
    const vec4 kB = vec4( 2.0,  0.0,  0.0,  4.0) / 8.0;
    const vec4 kD = vec4( 0.0,  2.0, -1.0, -1.0) / 8.0;

    // Conserve constant registers and take advantage of free swizzle on load
    #define kE (kA.xywz)
    #define kF (kB.xywz)

    value += temp;

    // There are five filter patterns (identity, cross, checker,
    // theta, phi).  Precompute the terms from all of them and then
    // use swizzles to assign to color channels.
    //
    // Channel   Matches
    //   x       cross   (e.g., EE G)
    //   y       checker (e.g., EE B)
    //   z       theta   (e.g., EO R)
    //   w       phi     (e.g., EO R)
    #define A (value[0])
    #define B (value[1])
    #define D (Dvec.x)
    #define E (value[2])
    #define F (value[3])

    // Avoid zero elements. On a scalar processor this saves two MADDs
    // and it has no effect on a vector processor.
    PATTERN.yzw += (kD.yz * D).xyy;

    PATTERN += (kA.xyz * A).xyzx + (kE.xyw * E).xyxz;
    PATTERN.xw  += kB.xw * B;
    PATTERN.xz  += kF.xz * F;

    rgb =  (alternate.y == 0.0) ?
        ((alternate.x == 0.0) ?
            vec3(C, PATTERN.xy) :
            vec3(PATTERN.z, C, PATTERN.w)) :
        ((alternate.x == 0.0) ?
            vec3(PATTERN.w, C, PATTERN.z) :
            vec3(PATTERN.yx, C));

    /*
     * \todo: Black level normalising, AWB and digital gain could be
     * reworked into a single multiplication.
     */
    rgb = (rgb - blacklevel) / (1.0 - blacklevel);

    /*
     * Lens shading correction: the grid nodes lie on the frame edges, the
     * texture interpolates linearly between them.
     */
    rgb *= texture2D(tex_lsc, (lscPos * (lsc_grid - 1.0) + 0.5) / lsc_grid).rgb * lsc_scale;

    /* Apply AWB gains, and saturate each channel at sensor range */
    rgb = clamp(rgb * awb, vec3(0.0), vec3(1.0));

    /* Colour Correction Matrix */
    rgb = ccm * rgb;

    /* Local tone mapping in the linear colour after the CCM */
    if (ltm_enable > 0.5)
        rgb = apply_ltm(max(rgb, vec3(0.0)), lscPos);

    /*
     * Contrast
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
