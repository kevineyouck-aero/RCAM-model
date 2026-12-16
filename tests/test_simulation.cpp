#include <iostream>
#include <filesystem>
#include "../includes/Aerodynamics.h"
#include "../includes/AircraftGeometry.h"
#include "../includes/Atmosphere.h"
#include "../includes/CSVLogger.h"
#include "../includes/FlightDynamics.h"
#include "../includes/Gravity.h"
#include "../includes/Propulsion.h"
#include "../includes/RCAM_model.h"
#include "../includes/RK4Integrator.h"
#include "../includes/Simulation.h"

bool nearMatrix(const Eigen::Matrix3d& a, const Eigen::Matrix3d& b, double tol = 1e-6) {
	
	return (a - b).cwiseAbs().maxCoeff() < tol;
}

int main() {
	const Atmosphere atmosphere;
	const AircraftGeometry geometry;
	const Aerodynamics aero(atmosphere, geometry);
	bool useTrim = false;
	std::cout << "Would you like to use trim conditions? (true/false): ";
	std::cin >> std::boolalpha >> useTrim;
	
	const AircraftState initState = { 85,0,0,0,0,0,0,0.1,0,0,0,-500 };
	const ControlInputs initInput = { 0,-0.1,0,0.08,0.08 };
	const AircraftState trimState = { 84.9905,0,1.2713,0,0,0,0,0.0149,0,0,0,-500 };
	const ControlInputs trimInput = { 0,-0.1780,0,0.0821,0.0821 };

	const AircraftState& state0 = useTrim ? trimState : initState;
	const ControlInputs& input0 = useTrim ? trimInput : initInput;
	const std::string filename = useTrim ? "AircraftStateTrimResults.csv" : "AircraftStateResults.csv";
	
	const RCAM_model rcam(state0, input0);
	const Gravity gravity(atmosphere, rcam);
	const Propulsion prop(atmosphere, rcam, geometry);
	const RK4Integrator rk4;
	CSVLogger aircraftFile(filename);

	const FlightDynamics dynamics(aero, atmosphere, gravity, prop, rcam);

	Simulation sim(dynamics, rk4.toStateVector(state0), rk4);

	const Eigen::Matrix3d P = rcam.getBodyInertiaTensorMatrix() * rcam.getInvBodyInertiaTensorMatrix();
	if (!nearMatrix(P, Eigen::Matrix3d::Identity(), 1e-09)) { std::cerr << "Fail J*Jinv != I" << P << std::endl; return 1; };
	std::cout << "Passed J*Jinv == I" << std::endl;
	std::cout << P << std::endl;
	std::cout << P.determinant() << std::endl;

	sim.run(aircraftFile, input0, 250, 0.1);
	std::cout << "Test passed!";
	std::cout << "Simulation completed successfully. Results saved to " << std::filesystem::current_path() / filename << std::endl;
	return 0;
}