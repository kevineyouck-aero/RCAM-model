#include <iostream>
#include "../includes/trimAircraft.h"

trimAircraft::trimAircraft(const FlightDynamics& flightDynamics) : 
    flightDynamics_(flightDynamics) 
{
}

Eigen::VectorXd trimAircraft::residuals(const AircraftState& s,
										const ControlInputs& in,
										double Va_target, 
										double gamma_target) const
{
	const StateVector x_dot = flightDynamics_.computeStateDerivatives(s, in);
	const Eigen::Vector3d ned = flightDynamics_.nedAircraftVelocity(s);

	Eigen::VectorXd Q(14);
	Q.head(9) = x_dot.head(9);
	Q(9) = ned.norm() - Va_target;
	Q(10) = flightDynamics_.calculateClimbAngle(ned) - gamma_target;
	Q(11) = s.v;
	Q(12) = s.phi;
	Q(13) = s.psi;

	return Q;
}

std::pair<AircraftState, ControlInputs> trimAircraft::unpack(const Eigen::VectorXd& Z, const Eigen::Vector3d& ned)
{
	AircraftState s{};
	ControlInputs in{};
	s.u = Z(0), s.v = Z(1), s.w = Z(2);
	s.p = Z(3), s.q = Z(4), s.r = Z(5);
	s.phi = Z(6), s.theta = Z(7), s.psi = Z(8),
	s.pn = ned(0), s.pe = ned(1), s.pd = ned(2);

	in.aileron = Z(9), in.elevator = Z(10), in.rudder = Z(11), 
	in.throttle1 = Z(12), in.throttle2 = Z(13);
	return {s, in};
}

Eigen::VectorXd trimAircraft::evalZ(const Eigen::VectorXd& Z, const Eigen::Vector3d& ned, double Va, double gam) const
{
	const auto [s, in] = unpack(Z, ned);
	return residuals(s, in, Va, gam);
}

Eigen::MatrixXd trimAircraft::jacobian(const Eigen::VectorXd& Z, const Eigen::Vector3d& ned, double Va, double gam) const
{
	const Eigen::VectorXd Q0 = evalZ(Z, ned, Va, gam);
	Eigen::MatrixXd J(Q0.size(), Z.size());
	for(int j =0; j < Z.size(); ++j) {
		Eigen::VectorXd Zp = Z;
		const double h = 1e-6 * (1.0 + std::abs(Z(j)));
		Zp(j) += h;
		J.col(j) = (evalZ(Zp, ned, Va, gam) - Q0) / h;
	}
	return J;
}

Eigen::VectorXd trimAircraft::solve(Eigen::VectorXd& Z, const Eigen::Vector3d& ned, double Va, double gam) const
{
	double lambda = 1e-3;
	Eigen::VectorXd Q = evalZ(Z, ned, Va, gam);
	double f = Q.squaredNorm();

	for (int iter = 0; iter < 200 && f > 1e-20; ++iter) {
		Eigen::MatrixXd J = jacobian(Z, ned, Va, gam);
		Eigen::MatrixXd A = J.transpose() * J + lambda * Eigen::MatrixXd::Identity(Z.size(), Z.size());

		Eigen::VectorXd delta = A.ldlt().solve(-J.transpose() * Q);

		Eigen::VectorXd Zn = Z + delta;
		Eigen::VectorXd Qn = evalZ(Zn, ned, Va, gam);
		double fn = Qn.squaredNorm();

		if (fn < f) {
			Z = Zn;
			Q = Qn;
			f = fn;
			lambda = std::max(lambda / 10.0, 1e-12);
		}
		else {
			lambda *= 10.0;
		}
		std::cout << "iteration " << iter << " cost function: " << f << " lambda: " << lambda << "\n";
		if (delta.norm() < 1e-12 || lambda > 1e10) break;
	}
	return Z;
}