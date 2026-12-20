#include "../includes/Simulation.h"
#include "../includes/CSVLogger.h"


Simulation::Simulation(const FlightDynamics& dynamics, StateVector state, const RK4Integrator& rk4, GeodeticCoordinates geo):
	dynamics_(dynamics),
	state_(state),
	rk4_(rk4),
	geo_(geo)
{
	geo_.update(state_(9), state_(10), state_(11));
}

void Simulation::run(CSVLogger& logger,
				     const ControlInputs& input, 
					 double simTime, 
					 double dt,
					 double loggingPeriod)
{
	const int numberOfSteps = static_cast<int>(simTime / dt);
	const int loggingInterval = static_cast<int>(loggingPeriod / dt);
	logger.writeHeader();
	logger.write(state_, geo_, 0.0);
	for (int i = 0; i < numberOfSteps; i++) {
		state_ = rk4_.step(dynamics_,
						   state_,
						   input,
						   dt);
		geo_.update(state_(9), state_(10), state_(11));
		if ((i + 1) % loggingInterval == 0)
			logger.write(state_, geo_, (i + 1) * dt);
		
		if (state_(11) >= 0.0)
			break;
		
	}
		
}