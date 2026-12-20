#pragma once
#include "GeodeticCoordinates.h"
#include "FlightDynamics.h"
#include <fstream>


class CSVLogger
{
public:
	CSVLogger(const std::string& filename);
	void writeHeader();
	void write(const StateVector& vector, const GeodeticCoordinates& geo, double time);

private:
	std::ofstream file_;
};

