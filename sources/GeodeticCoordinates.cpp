#include <iostream>
#include <numbers>
#include "../includes/GeodeticCoordinates.h"


GeodeticCoordinates::GeodeticCoordinates(double lat0_rad, double lon0_rad, double h0_m):
    phi_(lat0_rad),
    lambda_(lon0_rad),
    lat0_(lat0_rad),
	lon0_(lon0_rad),
	h0_(h0_m),
    h_(h0_m)
	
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
	const double dpn = pn - pnPrev_;
	const double dpe = pe - pePrev_;
    h_ = h0_ - pd;

    double M = calculateMeridianRadius(phi_);
    double N = calculatePrimeVerticalRadius(phi_);

	double dphi = dpn / (M + h_);
    const double phiMid = phi_ + dphi * 0.5;
	dphi = dpn / (calculateMeridianRadius(phiMid) + h_);

    const double cosPhi = std::cos(phiMid);
    if (cosPhi < 1e-9)
        throw std::runtime_error("GeodeticCoordinates::update: singularity to latitude = +/- 90 deg");

    const double dlambda = dpe / ((calculatePrimeVerticalRadius(phiMid) + h_) * cosPhi);

    phi_ += dphi;
    lambda_ += dlambda;

	lambda_ = std::remainder(lambda_, 2.0 * std::numbers::pi); // Wrap longitude to [-pi, pi]

	pnPrev_ = pn;
	pePrev_ = pe;
}

