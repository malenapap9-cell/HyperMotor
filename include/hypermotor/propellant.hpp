#pragma once

#include "hypermotor/types.hpp"
#include <string>
#include <vector>

namespace hypermotor {

struct PropellantTab {
    double minPressure = 0.0;        // Pa
    double maxPressure = 10342500.0; // Pa
    double a = 3.5e-5;               // m / (s * Pa^n)
    double n = 0.35;                 // dimensionless burn exponent
    double k = 1.22;                 // specific heat ratio gamma
    double t = 2600.0;               // combustion temperature (K)
    double m = 25.0;                 // exhaust molar mass (g/mol, used with R_UNIV/m)
};

struct CombustionProps {
    double a = 0.0;
    double n = 0.0;
    double k = 1.22;
    double t = 2500.0;
    double m = 25.0;
};

class Propellant {
public:
    std::string name = "Custom Propellant";
    double density = 1750.0;               // kg / m^3
    double tempSensitivitySigmaP = 0.002;  // 1 / K (burn rate sensitivity to grain temp)
    double refTempK = 293.15;              // K (20 C reference)
    std::vector<PropellantTab> tabs;

    Propellant() = default;
    Propellant(std::string name, double density, std::vector<PropellantTab> tabs);

    CombustionProps getCombustionProperties(double pressurePa) const;
    double getBurnRate(double pressurePa, double grainTempK = 293.15) const;
    double getCStar(double pressurePa) const;
    double getPressureFromKn(double kn, double grainTempK = 293.15) const;

    double getMinimumValidPressure() const;
    double getMaximumValidPressure() const;

    std::vector<SimAlert> validate() const;
    std::vector<SimAlert> getPressureAlerts(double pressurePa) const;
};

// All 20 OpenMotor preset propellants
const std::vector<Propellant>& getDefaultPropellants();
const Propellant* findDefaultPropellant(const std::string& name);

} // namespace hypermotor
