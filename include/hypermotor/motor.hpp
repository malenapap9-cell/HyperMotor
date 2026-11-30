#pragma once

#include "hypermotor/grain.hpp"
#include "hypermotor/nozzle.hpp"
#include "hypermotor/propellant.hpp"
#include "hypermotor/types.hpp"
#include <functional>
#include <string>
#include <vector>

namespace hypermotor {

struct SimConfig {
    // Safety / Design Limits
    double maxPressure = 10342135.9;       // Pa (1500 psi)
    double maxMassFlux = 1406.0;           // kg/(m^2 * s)
    double maxMachNumber = 0.70;
    double minPortThroat = 2.0;
    double flowSeparationWarnPercent = 0.05;
    double sepPressureRatio = 0.40;        // Summerfield criteria

    // Solver parameters
    double burnoutWebThres = 2.54e-5;      // m (0.001 in)
    double burnoutThrustThres = 0.1;       // N
    double timestep = 0.01;                // s
    double ambPressure = 101325.0;         // Pa
    double grainTempK = 293.15;            // K (20 C)
    int mapDim = 512;

    // Advanced physics options (beyond OpenMotor)
    bool enableTransientSolver = false;    // 0D unsteady chamber mass conservation dP/dt
    bool enableErosiveBurning = false;     // Lenoir-Robillard erosive augmentation
    double erosiveAlpha = 0.0;             // auto-computed if 0
    double erosiveBeta = 53.0;             // Lenoir-Robillard exponent constant

    // Casing structural check
    double casingWallThicknessM = 0.003;   // m
    double casingYieldStrengthPa = 276e6;  // Pa (6061-T6 aluminum = 276 MPa)

    // Optional 1-DOF Rocket Flight Telemetry
    bool enableFlightSim = true;
    double rocketDryMassKg = 12.0;         // vehicle dry mass (excluding propellant)
    double rocketDiameterM = 0.110;        // airframe diameter
    double rocketCd = 0.48;                // drag coefficient
    double railLengthM = 2.5;              // launch rail length
};

struct SimResult {
    bool success = false;
    std::vector<SimAlert> alerts;

    // Time-series channels
    std::vector<double> time;
    std::vector<double> kn;
    std::vector<double> pressure;
    std::vector<double> exitPressure;
    std::vector<double> force;
    std::vector<double> totalMassPropellant;
    std::vector<double> totalMassFlow;
    std::vector<double> peakMassFlux;
    std::vector<double> peakMach;
    std::vector<double> volumeLoading;
    std::vector<double> dThroat;

    // Per-grain channels [step][grainIdx]
    std::vector<std::vector<double>> grainMass;
    std::vector<std::vector<double>> grainMassFlow;
    std::vector<std::vector<double>> grainMassFlux;
    std::vector<std::vector<double>> grainRegression;
    std::vector<std::vector<double>> grainWeb;
    std::vector<std::vector<double>> grainMach;

    // 1-DOF Flight channels
    std::vector<double> flightTime;
    std::vector<double> flightAltitudeM;
    std::vector<double> flightVelocityMS;
    std::vector<double> flightAccelG;

    // Summary metrics
    double totalImpulse = 0.0;            // N*s
    double avgThrust = 0.0;               // N
    double maxThrust = 0.0;               // N
    double burnTime = 0.0;                // s
    double maxPressure = 0.0;             // Pa
    double avgPressure = 0.0;             // Pa
    double initialKn = 0.0;
    double peakKn = 0.0;
    double specificImpulse = 0.0;         // s
    double cStar = 0.0;                   // m/s
    double avgCf = 0.0;
    double propellantMass = 0.0;          // kg
    double initialVolumeLoading = 0.0;    // %
    double portToThroatRatio = 0.0;
    double peakMassFluxOverall = 0.0;
    double peakMachOverall = 0.0;
    double hoopSafetyFactor = 0.0;
    double thrustNeutralityScore = 0.0;   // 1.0 = perfectly flat, <1.0 = progressive/regressive
    double progressivityIndex = 0.0;      // (F_late - F_early) / F_avg
    double flowSeparationFraction = 0.0;  // 0..1
    std::string impulseClass;             // e.g. "M1850 (72% M)"

    // Geometry summary
    double propellantLength = 0.0;        // m
    double maxPropellantDiameter = 0.0;   // m
    double totalMotorLength = 0.0;        // m (propellant + nozzle)

    // Flight summary
    double apogeeAltitudeM = 0.0;
    double maxVelocityMS = 0.0;
    double maxAccelG = 0.0;
    double railExitVelocityMS = 0.0;
};

struct QuickStats {
    double volumeLoading = 0.0;
    double initialKn = 0.0;
    double propellantMass = 0.0;
    double portRatio = 0.0;
    double length = 0.0;
    double diameter = 0.0;
};

class Motor {
public:
    std::string name = "HyperMotor Design";
    std::vector<Grain> grains;
    Propellant propellant;
    Nozzle nozzle;
    SimConfig config;

    Motor();

    double calcBurningSurfaceArea(const std::vector<double>& regDepth) const;
    double calcKN(const std::vector<double>& regDepth, double dThroat) const;
    double calcIdealPressure(const std::vector<double>& regDepth, double dThroat, double kn = -1.0) const;
    double calcForce(double chamberPres, double dThroat, double exitPres = -1.0) const;
    double calcFreeVolume(const std::vector<double>& regDepth) const;
    double calcTotalVolume() const;
    double calcMachNumber(double chamberPres, double massFlux) const;

    QuickStats getQuickResults() const;

    // Runs internal ballistics + optional transient/erosive + optional 1-DOF flight sim
    SimResult runSimulation(const std::function<bool(float)>& progressCb = nullptr) const;
};

} // namespace hypermotor
