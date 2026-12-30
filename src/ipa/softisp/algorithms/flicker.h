/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Exposures that do not show the flicker of lamps as bands (Pixel 6 port, local)
 */

#pragma once

#include <array>
#include <complex>
#include <deque>
#include <optional>
#include <string>

namespace libcamera {

namespace ipa::softisp::algorithms {

/* Frequency of the mains (50 or 60 Hz) in a time zone like "Europe/Berlin" */
unsigned int mainsFrequency(const std::string &timeZone);

/* Exposure time in whole periods of the light, as in Android's gABC */
class FlickerExposure
{
public:
	struct Limits {
		double maxExposureMs;
		double minGain;
		double maxGain;
	};

	/* Splits exposureMs x gain anew; returns false if both stay as they are */
	bool adjust(double periodMs, const Limits &limits, double &exposureMs, double &gain);
	void reset() { multiple_ = 0; }

private:
	int multiple_ = 0;
};

/* Finds lamps that flicker with a known frequency in the rows of the image */
class FlickerDetector
{
public:
	static constexpr unsigned int kRows = 48;

	enum class State {
		Unknown,	/* nothing seen, e.g. as the exposures hide it */
		Steady,
		Flickering,
	};

	struct Frame {
		/* Logarithm of the mean of each row zone, from top to bottom */
		std::array<double, kRows> rows;
		double timeMs;		/* readout of the first row */
		double readoutMs;	/* from the first to the last row */
		double exposureMs;
	};

	void setFrequency(double hz);
	void reset();
	State add(const Frame &frame);

	State state() const { return state_; }
	/* Depth of the flicker: 0.1 = the light changes by +-10 % */
	double modulation() const { return modulation_; }

private:
	struct Sample {
		std::complex<double> wave;	/* in the rows of the image */
		double timeMs;
		double exposureMs;
	};

	struct Fit {
		double modulation;
		double visible;		/* depth of the bands in the image */
		double residual;
		double observable;	/* share of the modulation that reaches the image */
	};

	std::complex<double> wave(const Frame &frame) const;
	std::optional<Fit> fit(int direction) const;

	double frequency_ = 100.0;
	std::deque<Sample> samples_;
	State state_ = State::Unknown;
	double modulation_ = 0.0;
	unsigned int hits_ = 0;
	unsigned int misses_ = 0;
};

/*
 * Lowest total exposure time (ms x gain) with which the bands of a flickering
 * light disappear, 0 if the light does not have to be taken into account
 */
double flickerShortTet(double shortTet, double longTet, double periodMs, double modulation);

} /* namespace ipa::softisp::algorithms */

} /* namespace libcamera */
