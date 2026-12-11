// Cessna-172-class constants and linear stability derivatives.
// Approximate values (Roskam/Nelson-style), signs adapted to the control convention in actuators.hpp.
// This is not a validated C172 model.
#pragma once

namespace aero {

inline constexpr double kG = 9.80665;  // m/s^2
inline constexpr double kPi = 3.14159265358979323846;

struct AeroCoeffs {
  // Lift
  double CL0 = 0.31, CLa = 4.41, CLq = 3.9, CLde = 0.43;
  // Drag
  double CD0 = 0.031, K = 0.054;
  // Side force
  double CYb = -0.31, CYp = -0.037, CYr = 0.21, CY_dr = -0.187;
  // Roll
  double Clb = -0.089, Clp = -0.47, Clr = 0.096, Cl_da = 0.178, Cl_dr = -0.0147;
  // Pitch
  double Cm0 = 0.04, Cma = -0.89, Cmq = -12.4, Cmde = -1.28;
  // Yaw
  double Cnb = 0.065, Cnp = -0.03, Cnr = -0.099, Cn_da = -0.053, Cn_dr = 0.0657;
  // Stall model (deliberately crude)
  double alpha_s = 0.28;    // rad
  double k_post = 2.0;      // per rad, post-stall lift slope magnitude
  double CL_floor = 0.2;    // |CL| floor after stall
  double CD_stall_k = 1.2;  // post-stall drag factor
};

struct AircraftParams {
  double mass = 1043.0;                        // kg
  double Ixx = 1285.0, Iyy = 1825.0, Izz = 2667.0;  // kg m^2 (Ixz = 0)
  double S = 16.2;                             // wing area, m^2
  double b = 11.0;                             // span, m
  double cbar = 1.49;                          // mean chord, m
  double Pmax = 119000.0;                      // W
  double eta = 0.80;                           // prop efficiency
  double T0 = 2400.0;                          // static thrust cap, N
  double Va_thrust_floor = 12.0;               // m/s, speed floor in T = eta*P/V
  double Va_floor = 1.0;                       // m/s, floor for Va in aero terms
  AeroCoeffs aero{};
};

}  // namespace aero
