/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Exposures that do not show the flicker of lamps as bands (Pixel 6 port, local)
 *
 * Lamps on the mains flicker with twice its frequency. A rolling shutter shows
 * this as bands unless each row is exposed for a whole number of periods.
 *
 * Android (gABC in libg3a) rounds the exposure time to periods and keeps the
 * short exposure of the HDR viewfinder from going below one. It knows the
 * frequency from a sensor next to the rear cameras, or from the time zone if
 * this sensor is not in use. We have the time zone only, and look for the bands
 * in the image to know whether a light flickers at all.
 */

#include "flicker.h"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <vector>

namespace libcamera {

namespace ipa::softisp::algorithms {

namespace {

/* Statistics frames for one decision, about half a second */
constexpr unsigned int kHistory = 8;
/* Bands: depth in the image, and how far they stand out of everything else */
constexpr double kMinVisible = 0.006;
constexpr double kMinRatio = 3.0;
constexpr unsigned int kHits = 3;
/* No bands: only counts if this share of the flicker would reach the image */
constexpr double kMinObservable = 0.2;
constexpr double kMaxResidual = 0.01;
constexpr unsigned int kMisses = 15;
/* A gap in the statistics this long starts over */
constexpr double kMaxGapMs = 1000.0;

/* Depth of the flicker from which on it counts, and from which on fully */
constexpr double kModulationMin = 0.02;
constexpr double kModulationFull = 0.08;

/* A little darker is better than bands if there is not enough gain */
constexpr double kGainTolerance = 0.85;

double sinc(double x)
{
	return std::abs(x) < 1e-9 ? 1.0 : std::sin(M_PI * x) / (M_PI * x);
}

bool startsWith(const std::string &s, const char *prefix)
{
	return s.rfind(prefix, 0) == 0;
}

} /* namespace */

unsigned int mainsFrequency(const std::string &timeZone)
{
	/* The Americas and the islands around them: 60 Hz, with these exceptions */
	static constexpr const char *america50[] = {
		"America/Argentina/", "America/Buenos_Aires", "America/Asuncion",
		"America/La_Paz", "America/Santiago", "America/Punta_Arenas",
		"America/Coyhaique", "America/Montevideo", "America/Cayenne",
		"America/Martinique", "America/Guadeloupe", "America/Marigot",
		"America/St_Barthelemy", "America/Jamaica", "America/Barbados",
		"America/Grenada", "America/Dominica", "America/St_Lucia",
		"America/St_Vincent", "America/Curacao", "America/Nuuk",
		"America/Godthab", "America/Danmarkshavn", "America/Scoresbysund",
		"America/Thule",
	};
	static constexpr const char *others60[] = {
		"US/", "Canada/", "Brazil/", "Mexico/", "Cuba", "Navajo", "EST", "MST",
		"CST", "PST", "HST", "Atlantic/Bermuda", "Asia/Seoul", "ROK",
		"Asia/Taipei", "ROC", "Asia/Manila", "Asia/Riyadh", "Africa/Monrovia",
		"Pacific/Honolulu", "Pacific/Johnston", "Pacific/Guam",
		"Pacific/Saipan", "Pacific/Pago_Pago", "Pacific/Samoa",
		"Pacific/Midway", "Pacific/Palau", "Pacific/Majuro",
		"Pacific/Kwajalein", "Pacific/Chuuk", "Pacific/Truk",
		"Pacific/Pohnpei", "Pacific/Ponape", "Pacific/Kosrae", "Pacific/Wake",
	};
	auto in = [&](const char *prefix) { return startsWith(timeZone, prefix); };

	if (startsWith(timeZone, "America/"))
		return std::any_of(std::begin(america50), std::end(america50), in) ? 50 : 60;
	return std::any_of(std::begin(others60), std::end(others60), in) ? 60 : 50;
}

/* AdjustExposureInternal() of libg3a for one frequency */
bool FlickerExposure::adjust(double periodMs, const Limits &limits, double &exposureMs,
			     double &gain)
{
	const double total = exposureMs * gain;

	if (periodMs <= 0.0 || exposureMs <= 0.0 || limits.maxExposureMs < periodMs) {
		reset();
		return false;
	}

	/*
	 * Round to the nearest number of periods, but stay with the last one
	 * for as long as it would be the number of whole periods.
	 */
	const double periods = exposureMs / periodMs;
	int multiple = std::max(static_cast<int>(periods + 0.5), 1);
	if (multiple_ > 0 && static_cast<int>(std::max(periods, 1.0)) == multiple_)
		multiple = multiple_;

	/* One less if that is too long for the frame, or too bright without gain */
	while (multiple > 0 && (multiple * periodMs > limits.maxExposureMs * (1 + 1e-6) ||
				total / (multiple * periodMs) < limits.minGain * (1 - 1e-6)))
		multiple--;
	if (!multiple) {
		/* Too bright for a single period: only a short exposure is left */
		reset();
		return false;
	}

	const double exposure = multiple * periodMs;
	double newGain = total / exposure;
	if (newGain > limits.maxGain) {
		if (limits.maxGain / newGain < kGainTolerance) {
			reset();
			return false;
		}
		newGain = limits.maxGain;
	}

	multiple_ = multiple;
	exposureMs = exposure;
	gain = newGain;
	return true;
}

void FlickerDetector::setFrequency(double hz)
{
	frequency_ = hz;
	reset();
}

void FlickerDetector::reset()
{
	samples_.clear();
	state_ = State::Unknown;
	modulation_ = 0.0;
	hits_ = misses_ = 0;
}

/*
 * Share of a wave with the frequency of the light in the rows, next to a
 * constant and a gradient (least squares).
 */
std::complex<double> FlickerDetector::wave(const Frame &frame) const
{
	constexpr unsigned int n = 4;
	double a[n][n + 1] = {};
	const double w = 2.0 * M_PI * frequency_ * frame.readoutMs / 1000.0;

	for (unsigned int i = 0; i < kRows; i++) {
		const double y = (i + 0.5) / kRows;
		const double base[n] = { 1.0, y - 0.5, std::cos(w * y), std::sin(w * y) };
		for (unsigned int r = 0; r < n; r++) {
			for (unsigned int c = 0; c < n; c++)
				a[r][c] += base[r] * base[c];
			a[r][n] += base[r] * frame.rows[i];
		}
	}

	for (unsigned int c = 0; c < n; c++) {
		unsigned int pivot = c;
		for (unsigned int r = c + 1; r < n; r++)
			if (std::abs(a[r][c]) > std::abs(a[pivot][c]))
				pivot = r;
		if (std::abs(a[pivot][c]) < 1e-9)
			return 0.0;
		std::swap(a[c], a[pivot]);
		for (unsigned int r = 0; r < n; r++) {
			if (r == c)
				continue;
			const double f = a[r][c] / a[c][c];
			for (unsigned int k = c; k <= n; k++)
				a[r][k] -= f * a[c][k];
		}
	}

	return { a[2][n] / a[2][2], -a[3][n] / a[3][3] };
}

/*
 * The scene gives the same wave in each frame, the light one whose phase goes on
 * with the known frequency and whose size depends on the exposure time. The
 * phase runs the other way if the sensor is read out from bottom to top.
 */
std::optional<FlickerDetector::Fit> FlickerDetector::fit(int direction) const
{
	const double n = samples_.size();
	std::complex<double> sumL = 0.0, sumC = 0.0, sumLC = 0.0;
	double sumLL = 0.0;
	std::vector<std::complex<double>> light;

	for (const Sample &s : samples_) {
		/* The middle of the exposure counts, it ends with the readout */
		const double t = (s.timeMs - samples_.front().timeMs - s.exposureMs / 2.0) / 1000.0;
		const std::complex<double> l =
			sinc(frequency_ * s.exposureMs / 1000.0) *
			std::polar(1.0, direction * 2.0 * M_PI * std::fmod(frequency_ * t, 1.0));
		light.push_back(l);
		sumL += l;
		sumLL += std::norm(l);
		sumC += s.wave;
		sumLC += std::conj(l) * s.wave;
	}

	const double observable = std::sqrt(sumLL / n);
	/* Light that stands still in the image looks like a part of the scene */
	const double determinant = n * sumLL - std::norm(sumL);
	if (determinant < 0.05 * n * n * kMinObservable * kMinObservable ||
	    determinant < 0.05 * n * sumLL)
		return std::nullopt;

	const std::complex<double> f = (n * sumLC - std::conj(sumL) * sumC) / determinant;
	const std::complex<double> c = (sumC - f * sumL) / n;

	double error = 0.0;
	for (unsigned int i = 0; i < samples_.size(); i++)
		error += std::norm(samples_[i].wave - c - f * light[i]);

	return Fit{ std::abs(f), std::abs(f) * observable, std::sqrt(error / (n - 2)),
		    observable };
}

FlickerDetector::State FlickerDetector::add(const Frame &frame)
{
	if (!samples_.empty() && (frame.timeMs <= samples_.back().timeMs ||
				  frame.timeMs - samples_.back().timeMs > kMaxGapMs))
		samples_.clear();

	samples_.push_back({ wave(frame), frame.timeMs, frame.exposureMs });
	if (samples_.size() > kHistory)
		samples_.pop_front();
	if (samples_.size() < kHistory)
		return state_;

	std::optional<Fit> best = fit(1);
	const std::optional<Fit> other = fit(-1);
	if (best && other && other->residual < best->residual)
		best = other;
	if (!best)
		return state_;	/* the exposures hide it, or it stands still */

	if (best->visible > kMinVisible && best->visible > kMinRatio * best->residual) {
		misses_ = 0;
		if (++hits_ >= kHits) {
			state_ = State::Flickering;
			modulation_ = best->modulation;
		}
	} else {
		hits_ = 0;
		if (best->observable >= kMinObservable && best->visible < kMinVisible / 2 &&
		    best->residual < kMaxResidual) {
			if (++misses_ >= kMisses) {
				state_ = State::Steady;
				modulation_ = 0.0;
			}
		} else {
			misses_ = 0;
		}
	}

	return state_;
}

/*
 * ComputeUnderExposureCap() of libg3a: the short exposure must not go below one
 * period, the more so the deeper the flicker is.
 */
double flickerShortTet(double shortTet, double longTet, double periodMs, double modulation)
{
	const double weight = std::clamp((modulation - kModulationMin) /
						 (kModulationFull - kModulationMin),
					 0.0, 1.0);
	const double needed = std::min(longTet, periodMs);
	if (weight <= 0.0 || shortTet <= 0.0 || shortTet >= needed)
		return shortTet;

	/* Blend the ratios of long to short like Android */
	return longTet / (weight * longTet / needed + (1.0 - weight) * longTet / shortTet);
}

} /* namespace ipa::softisp::algorithms */

} /* namespace libcamera */
