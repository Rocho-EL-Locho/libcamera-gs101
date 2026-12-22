/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Temporal smoothing of the exposures for the tone mapping (Pixel 6 port, local)
 */

#pragma once

namespace libcamera {

namespace ipa::softisp::algorithms {

/* No dependency on the IPA context, so that it can be tested. */
class TetFilter
{
public:
	/* Weight of the previous value for one frame, 0 = no smoothing */
	void setStrength(double strength) { strength_ = strength; }
	bool enabled() const { return strength_ > 0.0; }

	void reset();
	double hdrRatio(double shortTet, double longTet, double frameTet, unsigned int frames);

private:
	double strength_ = 0.0;
	bool valid_ = false;
	double short_ = 0.0;	/* log2 */
	double long_ = 0.0;
};

} /* namespace ipa::softisp::algorithms */

} /* namespace libcamera */
