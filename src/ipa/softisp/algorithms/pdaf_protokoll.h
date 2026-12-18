/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Protokoll zwischen libcamera (Simple-IPA, Algorithmus Af) und dem
 * PDAF-Dienst, der Googles libgoog_pdaf2_core.so (Pixel-6-Kamera-HAL) für die
 * Hauptkamera GN1 ausführt. Lokal für das Pixel 6 (Kamera K.6e), nicht für
 * upstream.
 *
 * Unix-Stream-Socket, je Anfrage eine Antwort, Bytefolge des Handys.
 *  - PDAF_START: Anfrage, danach dcc_breite · dcc_hoehe float Steigung und
 *    ebenso viele float Versatz (Versatz entfällt bei dcc_versatz = 0). Der
 *    Dienst legt für die Verbindung eine Instanz an (PdafInitialize).
 *  - PDAF_BILD: Anfrage, danach die PD-Zeilen dicht gepackt (RAW10, links und
 *    rechts pixelweise abwechselnd): pd_hoehe · 2 · pd_breite · 5 / 4 Byte.
 * Antwort: Kopf, bei PDAF_BILD danach kacheln · {Disparität, Konfidenz,
 * Defokus} float (Defokus in Aktor-DAC-Schritten, Ziel = aktuell − Defokus).
 */

#ifndef PDAF_PROTOKOLL_H
#define PDAF_PROTOKOLL_H

#include <stdint.h>

#define PDAF_MAGIE 0x31464450u		/* "PDF1" */
#define PDAF_START 0
#define PDAF_BILD 1
#define PDAF_MAX_DCC 256		/* Felder je Karte */
#define PDAF_MAX_KACHELN 64		/* n · n */
#define PDAF_MAX_PD (4064 * 768 * 5 / 4)

struct pdaf_anfrage {				/* 88 Byte */
	uint32_t magie;
	uint32_t art;

	/* PDAF_START */
	uint32_t pd_breite;		/* Paare je Zeile (pd_frame_width) */
	uint32_t pd_hoehe;
	uint32_t pd_sensor_breite;	/* Voll-PD in Paaren, pd_sensor_width */
	uint32_t pd_sensor_hoehe;
	uint32_t downsample;		/* sensor_downsample_factor */
	int32_t unendlich_dac;		/* infinity/macro_lens_position_physical */
	int32_t makro_dac;
	uint32_t dcc_breite;
	uint32_t dcc_hoehe;
	uint32_t dcc_versatz;		/* 1: Versatzkarte folgt */

	/* PDAF_BILD */
	uint32_t kacheln;		/* n, Gitter n x n */
	float links, oben, rechts, unten;	/* ROI, normiert */
	int32_t fps;
	int32_t linse_logisch;
	float verstaerkung;
	float belichtung_ns;
	float helligkeit_bv;
};

struct pdaf_antwort {				/* 16 Byte */
	uint32_t magie;
	int32_t rc;			/* 0 = ok */
	uint32_t kacheln;		/* Anzahl Werte-Tripel, die folgen */
	float dauer_ms;
};

#ifdef __cplusplus
static_assert(sizeof(struct pdaf_anfrage) == 88, "Layout der Anfrage");
static_assert(sizeof(struct pdaf_antwort) == 16, "Layout der Antwort");
#else
_Static_assert(sizeof(struct pdaf_anfrage) == 88, "Layout der Anfrage");
_Static_assert(sizeof(struct pdaf_antwort) == 16, "Layout der Antwort");
#endif

#endif /* PDAF_PROTOKOLL_H */
