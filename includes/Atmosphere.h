#pragma once

struct TempData
{
	double Tf;
	double Th;
};

/**
	\class Atmosphere
	Atmosphere is a class that defines the atmospheric conditions
	occuring on the aircraft.
**/
class Atmosphere
{

public:

	Atmosphere() = default;

	/**
		\fn getRho()
		\brief gets the atmosphere the air density (kg/m^3)
	**/

	double getRho() const;

	/**
		\fn getGravity()
		\brief gets the Earth gravitational acceleration
	**/
	double getGravity() const;

	TempData getTemperature(double h_m) const;

private:
	static constexpr double rho_ = 1.225;
	static constexpr double g_ = 9.80665; // m/s^2 at SL
	static constexpr double gamma = 1.4; // for air
	static constexpr double R = 287.05; // m2/s2/K
	static constexpr double T0 = 288.15; // K
	static constexpr double P0 = 101325.0; // Pa
	
};

