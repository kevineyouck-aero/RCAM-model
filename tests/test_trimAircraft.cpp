#include <iostream>
#include <iomanip>
#include "../includes/trimAircraft.h"
#include "../includes/RK4Integrator.h"


int main() {
	const Atmosphere atmosphere;
	const AircraftGeometry geometry;
	const Aerodynamics aero(atmosphere, geometry);

	const AircraftState initState = { 85,0,0,0,0,0,0,0.1,0,0,0,-500 };
	const ControlInputs initInput = { 0,-0.1,0,0.08,0.08 };

	const RCAM_model rcam(initState, initInput);
	const Gravity gravity(atmosphere, rcam);
	const Propulsion prop(atmosphere, rcam, geometry);

	const FlightDynamics dynamics(aero, atmosphere, gravity, prop, rcam);
	const trimAircraft trimmer(dynamics);
	const RK4Integrator rk4;

	Eigen::VectorXd Z0(14);
	Z0.head(9) = rk4.toStateVector(initState).head(9);
	Z0.tail(5) << initInput.aileron,
		initInput.elevator,
		initInput.rudder,
		initInput.throttle1,
		initInput.throttle2;
	const Eigen::Vector3d ned0(initState.pn, initState.pe, initState.pd);
	std::cout << std::setprecision(8);
	Eigen::VectorXd Z_trim = trimmer.solve(Z0, ned0, 85.0, 0.0);
	Eigen::VectorXd Qfinal = trimmer.evalZ(Z0, ned0, 85.0, 0.0);

	std::cout << "Trimmed state and control inputs:\n" << Z_trim << std::endl;
	std::cout << "\nFinal Residuals: \n" << Qfinal << '\n';
	std::cout << "\nFinal Residuals Norm: " << Qfinal.norm() << std::endl;
	return 0;
}