#include "../includes/CSVLogger.h"
#include <iomanip>
#include <numbers>
CSVLogger::CSVLogger(const std::string& filename):
	file_(filename, std::ios::out | std::ios::trunc)
{
	if (!file_ || !file_.is_open()) {
		throw std::runtime_error(
			"Unable to open CSV file"
		);
	}
	file_ << std::fixed << std::setprecision(12);
}

void CSVLogger::writeHeader()
{
	file_ << "time,u,v,w,p,q,r,phi,theta,psi,pn,pe,pd,lat_deg,lon_deg,alt_m\n";
}

void CSVLogger::write(const StateVector& vector, const GeodeticCoordinates& geo, double time)
{
	constexpr double rad2deg = 180 / std::numbers::pi;
	file_ << time;
	for (Eigen::Index i = 0; i < vector.size(); i++)
		file_ << "," << vector(i);	
	file_ << "," << geo.getLatitude() * rad2deg;
	file_ << "," << geo.getLongitude() * rad2deg;
	file_ << "," << geo.getAltitude() << "\n";
}
