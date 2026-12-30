/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Protokoll zwischen libcamera (Simple-IPA, Algorithmus GcamAe) und dem
 * gcam-AE-Dienst, der Googles libgcam_ae.so (Pixel-6-Kamera-HAL) ausführt.
 * Lokal für das Pixel 6 (Kamera K.5c), nicht für upstream.
 *
 * Unix-Stream-Socket, je Anfrage eine Antwort, alles in der Bytefolge des
 * Handys (little endian). Auf eine Anfrage folgen direkt die Rasterdaten:
 * h_num · v_num Zonen, je Kanal R, Gr, Gb, B zuerst die nicht gesättigten
 * Summen (uint32), dann deren Pixelzahlen (uint16), dann die gesättigten
 * Summen (uint32) und Pixelzahlen (uint16), jeweils kanalweise als ganze
 * Ebenen: sum[4][zonen], cnt[4][zonen], sat_sum[4][zonen], sat_cnt[4][zonen].
 * Die Werte sind schwarzwertbereinigt und nach LSC, ohne Weißabgleich.
 */

#ifndef GCAM_AE_PROTOKOLL_H
#define GCAM_AE_PROTOKOLL_H

#include <stdint.h>

#define GCAM_AE_MAGIE 0x31454147u	/* "GAE1" */
#define GCAM_AE_MAX_ZONEN (64 * 48)

/* Art der Anfrage */
#define GCAM_AE_VOLL 0		/* ProcessAeStats + Zerlegung der kurzen TET, mit Rasterdaten */
#define GCAM_AE_ZERLEGEN 1	/* nur RunFactorizeTet für zerlege_tet, ohne Rasterdaten */

/*
 * Eine Stelle im Bild, die mehr zählt, z. B. wo der Nutzer getippt hat: links,
 * rechts, oben und unten in 1/255 des Bildes. Ältere Dienste übergehen sie.
 */
#define GCAM_AE_BEREICH(x0, x1, y0, y1) \
	((uint32_t)(x0) | (uint32_t)(x1) << 8 | (uint32_t)(y0) << 16 | (uint32_t)(y1) << 24)

struct gcam_ae_anfrage {			/* 144 Byte, ohne Füllbytes */
	uint32_t magie;
	uint32_t art;			/* GCAM_AE_VOLL oder GCAM_AE_ZERLEGEN */
	uint32_t zonen_h;		/* bg_region_h_num */
	uint32_t zonen_v;		/* bg_region_v_num */
	int32_t white_level;		/* Sättigung der Statistik (ohne Schwarzwert) */
	uint32_t bereich;		/* Messort: GCAM_AE_BEREICH(), mit bereich_gewicht */
	int64_t timestamp_ns;

	/* SensorInfo */
	int32_t sensor_id;
	int32_t ux_mode;		/* HalUxMode, 5 = Dritt-App */
	float max_analog_gain;
	float frame_readout_time_ms;
	float min_iso;
	float f_number;

	/* ProcessAeStats */
	float viewfinder_display_tet;
	float max_underexposure;
	float night_factor;
	float exposure_time_ms;		/* des Statistik-Bildes */
	float gain_applied_so_far;	/* Gesamtverstärkung des Statistik-Bildes, ≥ 1 */
	float wb_rggb[4];
	float rgb2rgb[9];

	/* RunFactorizeTet */
	float min_exposure_time_ms;
	float max_exposure_time_ms;
	float zerlege_tet;		/* nur bei GCAM_AE_ZERLEGEN: zu zerlegende TET */
	float bereich_gewicht;		/* 0 = kein Messort, ganzes Bild (alle älteren Clients) */
};

struct gcam_ae_antwort {			/* 60 Byte */
	uint32_t magie;
	int32_t rc_process;		/* 0 = ok */
	float final_short_tet;
	float final_long_tet;
	float final_portrait_tet;
	float ideal_short_tet;
	float ideal_long_tet;
	float ideal_portrait_tet;
	float predicted_image_brightness;
	float log_scene_brightness;
	float safe_underexposure;
	int32_t rc_factorize;		/* 0 = ok */
	float exposure_time_ms;		/* Zerlegung der kurzen TET */
	float overall_gain;
	float dauer_ms;			/* Rechenzeit im Dienst */
};

#ifdef __cplusplus
static_assert(sizeof(struct gcam_ae_anfrage) == 144, "Layout der Anfrage");
static_assert(sizeof(struct gcam_ae_antwort) == 60, "Layout der Antwort");
#else
_Static_assert(sizeof(struct gcam_ae_anfrage) == 144, "Layout der Anfrage");
_Static_assert(sizeof(struct gcam_ae_antwort) == 60, "Layout der Antwort");
#endif

#endif
