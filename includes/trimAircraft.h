#pragma once
#include "FlightDynamics.h"


class trimAircraft
{
public:
	trimAircraft(const FlightDynamics& flightDynamics);
	~trimAircraft() = default;

	Eigen::VectorXd residuals(const AircraftState& s,
				const ControlInputs& in, 
				double Va_target, 
				double gamma_target) const;
	static std::pair<AircraftState, ControlInputs> unpack(const Eigen::VectorXd& Z, const Eigen::Vector3d& ned);
	Eigen::VectorXd evalZ(const Eigen::VectorXd& Z, const Eigen::Vector3d& ned, double Va, double gam) const;
	Eigen::MatrixXd jacobian(const Eigen::VectorXd& Z, const Eigen::Vector3d& ned, double Va, double gam) const;
	Eigen::VectorXd solve(Eigen::VectorXd& Z, const Eigen::Vector3d& ned, double Va, double gam) const;
private:
	const FlightDynamics& flightDynamics_;
};