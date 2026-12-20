#pragma once


class GeodeticCoordinates
{
public:
	GeodeticCoordinates(double lat0_rad, double lon0_rad, double h0_m);
	double calculateMeridianRadius(double latitude) const;
	double calculatePrimeVerticalRadius(double latitude) const;
	void update(double pn, double pe, double h);
	double getLatitude() const { return phi_; }
	double getLongitude() const { return lambda_; }
	double getAltitude() const { return h_; }


private:
	static constexpr double a = 6378137.0; // semi-major axis WGS84
	static constexpr double e = 0.081819190842622; // eccentricity
	double phi_, lambda_;
	double lat0_, lon0_, h0_, h_;
	double pnPrev_ = 0.0, pePrev_ = 0.0;

};