#include <cassert>
#include <cmath>
#include <iostream>
#include <numbers>
#include "../includes/GeodeticCoordinates.h"



int main() {
	const double lat0 = 45 * std::numbers::pi / 180;

	GeodeticCoordinates geo1(lat0, 0.0, 0.0);
	geo1.update(1000, 0.0, 0.0);
	assert(std::abs((geo1.getLatitude() - lat0) - 1.5705e-4) < 1e-7);

	GeodeticCoordinates geo2(lat0, 0.0, 0.0);
	geo2.update(0.0, 1000.0, 0.0);
	assert(std::abs(geo2.getLongitude() - 2.2136e-4) < 1e-7);

	GeodeticCoordinates geo3(lat0, 0.0, 0.0);
	geo3.update(1000, 0.0, 0.0);
	geo3.update(0.0, 0.0, 0.0);
	assert(std::abs(geo3.getLatitude() - lat0) < 1e-12);


	GeodeticCoordinates geo4(0.0, std::numbers::pi - 1e-5, 0.0);
	geo4.update(0.0, 1000.0, 0.0);
	assert(geo4.getLongitude() < 0.0 && geo4.getLongitude() > -std::numbers::pi);

	GeodeticCoordinates geo5(lat0, 0.0, 0.0);
	geo5.update(0.0, 0.0, -5000.0);
	assert(std::abs(geo5.getAltitude() - 5000.0) < 1e-9);

	std::cout << "GeodeticCoordinates tests passed!\n";

	return 0;
}