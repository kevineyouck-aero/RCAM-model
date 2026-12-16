#include <iostream>
#include <numbers>
#include "../includes/GeodeticCoordinates.h"


GeodeticCoordinates::GeodeticCoordinates(double lat0_rad, double lon0_rad, double h0_m):
    lat0_(lat0_rad),
	lon0_(lon0_rad),
	h0_(h0_m),
	phi_(lat0_rad),
	lambda_(lon0_rad)
{
}

double GeodeticCoordinates::calculateMeridianRadius(double latitude) const
{
    double e2 = e * e;
    double sinlat2 = std::sin(latitude) * std::sin(latitude);
    double w = (1.0 - e2 * sinlat2);
    return a * (1.0 - e2) / std::sqrt(w*w*w);
}

double GeodeticCoordinates::calculatePrimeVerticalRadius(double latitude) const
{
    double e2 = e * e;
    double sinlat2 = std::sin(latitude) * std::sin(latitude);
    double w = (1.0 - e2 * sinlat2);
    return a / std::sqrt(w);
}

void GeodeticCoordinates::update(double pn, double pe, double pd)
{
    const double phiPrev = getLatitude();
	double dpn = pn - pnPrev_;
	double dpe = pe - pePrev_;
    double h = h0_ - pd;

    double M = calculateMeridianRadius(phiPrev);
    double N = calculatePrimeVerticalRadius(phiPrev);

	phi_ += dpn / (M + h);
	lambda_ += dpe / ((N + h) * std::cos(phiPrev));

	pnPrev_ = pn;
	pePrev_ = pe;
}

