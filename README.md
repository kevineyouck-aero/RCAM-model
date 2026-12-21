# RCAM 6-DOF Flight Dynamics Simulator 

![Language](https://img.shields.io/badge/C%2B%2B-20-blue)

![Status](https://img.shields.io/badge/status-under%20development-orange)

![Linear Algebra](https://img.shields.io/badge/Eigen-3-success)

## Overview
The main objective of this project is to implement a nonlinear 6-DOF Research Civil Aircraft Model (RCAM) 
within a C++ framework to reproduce the aircraft dynamics as faithfully as possible while providing a 
modular framework for flight control laws, trimming, linearization, and autopilot implementation. 
This project is intended to strengthen practical experience in aircraft flight dynamics, stability 
and control and aerospace software development.

## Mathematical Model
The simulator implements a nonlinear 6-DOF equations of motion using the Newton-Euler formulation.
### State vector
```text
x = [u v w p q r φ θ ψ pN pE pD]ᵀ
```
### Control Inputs
```text
u = [δa δe δr δT1 δT2]ᵀ
```
The simulator numerically evaluates 
```text
ẋ = f(x,u)
```
at every simulation step


## Features
### Implemented
- [x] International standard atmosphere
- [x] Aircraft geometry model
- [x] Nonlinear aerodynamic model
- [x] Propulsion model
- [x] Gravity model
- [x] 6-DOF Newton-Euler equations
- [x] Flight condition computation
- [x] Modular object-oriented architecture
- [x] Eigen-based linear algebra
- [x] RK4 integrator
- [x] Complete simulation loop
- [x] Trimming algorithm by Levenberg-Marquardt 
- [x] Geodetic Coordinates (latitude, longitude, altitude)


### Planned
- [ ] Linearization
- [ ] Flight control laws 
- [ ] Autopilot
	
## Software Architecture

```text
                test_simulation (main)
        ┌───────────────┼────────────────┐
        ▼               ▼                ▼
  trimAircraft      Simulation     GeodeticCoordinates
        │               │
        │         RK4Integrator
        └───────┬───────┘
                ▼
         FlightDynamics
      ┌─────────┼─────────┐
      ▼         ▼         ▼
 Aerodynamics Propulsion Gravity
      │
 Atmosphere · AircraftGeometry · RCAM_model

```



##  Project Structure
```text
|-- RCAM-model
|-- |-- includes/
|-- |   |-- Aerodynamics.h
|-- |   |-- AircraftGeometry.h
|-- |   |-- Atmosphere.h
|-- |   |-- CSVLogger.h
|-- |   |-- FlightDynamics.h
|-- |   |-- ForceModel.h  --> Not yet Implemented
|-- |   |-- GeodeticCoordinates.h
|-- |   |-- Gravity.h
|-- |   |-- Propulsion.h
|-- |   |-- RCAM_model.h
|-- |   |-- RK4Integrator.h
|-- |   |-- Simulation.h
|-- |   |-- trimAircraft.h
|-- |-- sources/
|-- |   |-- Aerodynamics.cpp
|-- |   |-- AircraftGeometry.cpp
|-- |   |-- Atmosphere.cpp
|-- |   |-- CSVLogger.cpp
|-- |   |-- FlightDynamics.cpp
|-- |   |-- ForceModel.cpp  --> Not yet Implemented
|-- |   |-- GeodeticCoordinates.cpp
|-- |   |-- Gravity.cpp
|-- |   |-- Propulsion.cpp
|-- |   |-- RCAM_model.cpp
|-- |   |-- RK4Integrator.cpp
|-- |   |-- Simulation.cpp
|-- |   |-- trimAircraft.cpp
|-- |-- tests/
|-- |   |-- test_Aerodynamics.cpp
|-- |   |-- test_flight_dynamics.cpp
|-- |   |-- test_geodeticCoordinates.cpp
|-- |   |-- test_gravity.cpp
|-- |   |-- test_propulsion.cpp
|-- |   |-- test_RK4Integrator.cpp
|-- |   |-- test_simulation.cpp
|-- |   |-- test_trimAircraft.cpp
|-- AircraftStateResults.csv
|-- AircraftStateTrimResultswithSolver.csv
|-- README.md
```

## Validation
The current implementation has been validated by reproducing the trim condition and comparing the computed flight
conditions and state derivatives with the original MATLAB implementation of the RCAM model. Validation covers the 
trim condition, the response to a perturbation (damped phugoid) and the geodetic navigation.

Steady-state straight and level flight (SSSLF) Va = 85 m/s, γ = 0,
results from Levenberg-Marquardt Solver:

| Variable | Value |
|---|---|
| u | 84.9906 m/s |
| w | 1.266 m/s |
| θ | 0.01489 rad |
| Elevator | −0.17795 rad |
| Throttles | 0.08209 |
| Norm of residue | 5.4 × 10⁻¹² |

Over a 250 s simulation from the trimmed state, the altitude change is 2 × 10⁻¹⁰ m.
Without trim (δe = −0.1), the response is a damped phugoid.

## Build 
### Requirements
- Microsoft Visual Studio 
- Eigen 3
- C++20

Simulation results can be exported in a CSV file format for post-processing and visualization using
MATLAB, Python or spreadsheet

## Roadmap
- [x] Atmosphere
- [x] Aircraft Geometry
- [x] Aerodynamics
- [x] Propulsion
- [x] Gravity
- [x] Flight Dynamics
- [x] RK4 Integrator
- [x] CSV Data Export 
- [x] Simulation Loop


### Next step
- [ ] Linearization
- [ ] Flight Control Laws
- [ ] Altitude-dependent air density
- [ ] FlightGear interface (UDP)

### Known limitations
1. Constant air density
2. ISA model limited to 20 km 
3. Local NED Frame

## References:	
1. [Research Civil Aircraft Model (RCAM)](https://garteur.org/wp-content/reports/FM/FM_AG-08_TP-088-3.pdf)
2. [Flight Dynamics and Control - Dr Christopher Lum (University of Washington)](https://www.youtube.com/playlist?list=PLxdnSsBqCrrFlrvFM7YV7PTb7TUEYf3_0)
3. Stevens, B. L. Lewis, F. L. Johnson, E. N., *Aircraft Control and Simulation: Dynamics, Controls Design, and Autonomous Systems*, 3rd ed., John Wiley & Sons