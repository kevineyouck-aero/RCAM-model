#include <iostream>
#include <iomanip>
#include <filesystem>
#include <numbers>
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
#include "../includes/trimAircraft.h"
#include "../includes/GeodeticCoordinates.h"

bool nearMatrix(const Eigen::Matrix3d& a, const Eigen::Matrix3d& b, double tol = 1e-6) {	
	return (a - b).cwiseAbs().maxCoeff() < tol;
}

int main() {
	const Atmosphere atmosphere;
	const AircraftGeometry geometry;
	const Aerodynamics aero(atmosphere, geometry);
	const RK4Integrator rk4;

	const AircraftState initState = { 85,0,0,0,0,0,0,0.1,0,0,0,-5000 };
	const ControlInputs initInput = { 0,-0.1,0,0.08,0.08 };
	
	const double lat0 = 45.4706 * std::numbers::pi / 180;
	const double lon0 = -73.7408 * std::numbers::pi / 180;
	GeodeticCoordinates geo(lat0, lon0, 0.0);
	
	const RCAM_model rcam(initState, initInput);
	const Gravity gravity(atmosphere, rcam);
	const Propulsion prop(atmosphere, rcam, geometry);
	const FlightDynamics dynamics(aero, atmosphere, gravity, prop, rcam);	
	const trimAircraft trimmer(dynamics);
	Eigen::VectorXd Z0(14);
	const Eigen::Vector3d ned0(initState.pn, initState.pe, initState.pd);

	Z0.head(9) = rk4.toStateVector(initState).head(9);
	Z0.tail(5) << initInput.aileron,
				  initInput.elevator,
				  initInput.rudder,
				  initInput.throttle1,
				  initInput.throttle2;
	
	Eigen::VectorXd Z_start = Z0;
	Simulation sim(dynamics, rk4.toStateVector(initState), rk4, geo);	

	bool useTrim = false;
	std::cout << "Would you like to trim your RCAM model? Type true if yes, false otherwise (true/false): ";
	std::cin >> std::boolalpha >> useTrim;
	std::cout << "Typed Input: " << std::boolalpha << useTrim << std::endl;
	
	const std::string filename = useTrim ? "AircraftStateTrimResultswithSolver.csv" : "AircraftStateResults.csv";
	CSVLogger aircraftFile(filename);
	
	if (!useTrim) {	
		sim.run(aircraftFile, initInput, 250, 0.1);
	} 
	else { 

		
		
		Eigen::VectorXd Z_trim = trimmer.solve(Z0, ned0, 85.0, 0.0);
		const auto [s, in] = trimAircraft::unpack(Z_trim, ned0);
		Eigen::VectorXd Q_final = trimmer.residuals(s, in, 85.0, 0.0);
		Simulation simAndTrim(dynamics, rk4.toStateVector(s), rk4, geo);

		std::cout << std::setprecision(12);
		std::cout << "================================================================================" << std::endl;
		std::cout << "Initial State:\n" << Z_start.head(9) << std::endl;
		std::cout << "================================================================================" << std::endl;
		std::cout << "Initial Inputs:\n" << Z_start.tail(5) << std::endl;
		std::cout << "================================================================================" << std::endl;
		
		std::cout << "Trimmed State:\n" << Z_trim.head(9) << std::endl;
		std::cout << "================================================================================" << std::endl;
		std::cout << "Trimmed Inputs:\n" << Z_trim.tail(5) << std::endl;
		std::cout << "================================================================================" << std::endl;
		double state_err_rel = 100 * (Z_trim.head(9) - Z_start.head(9)).norm() / Z_start.head(9).norm();
		std::cout << "State Error (%): " << state_err_rel << "%" << std::endl;
		std::cout << "Final Residuals: " << Q_final.norm() << std::endl;

		simAndTrim.run(aircraftFile, in, 250, 0.1);
	}

	const Eigen::Matrix3d P = rcam.getBodyInertiaTensorMatrix() * rcam.getInvBodyInertiaTensorMatrix();
	if (!nearMatrix(P, Eigen::Matrix3d::Identity(), 1e-09)) { std::cerr << "Fail J*Jinv != I" << P << std::endl; return 1; };
	
	std::cout << std::setprecision(6);
	std::cout << "================================================================================" << std::endl;
	std::cout << "Passed J*Jinv == I" << std::endl;
	std::cout << P << std::endl;
	std::cout << "Identity Matrix Determinant: " << P.determinant() << std::endl;
	std::cout << "================================================================================" << std::endl;
	std::cout << "Simulation completed successfully. Results saved to " << std::filesystem::current_path() / filename << std::endl;
	std::cout << "================================================================================" << std::endl;
	return 0;
}