#include "../includes/Atmosphere.h"
#include <stdexcept>

double Atmosphere::getRho() const
{
    return rho_;
}

double Atmosphere::getGravity() const
{
    return g_;
}

TempData Atmosphere::getTemperature(double h_m) const
{
    if (h_m < 11000.0) return { T0 - 0.0065 * h_m, -0.0065 };
    if (h_m < 20000.0) return { 216.65, 0.0 };  
	throw std::out_of_range("Atmosphere::getTemperature: altitude out of range (0-20 km)");
}
