#pragma once

#include "hypermotor/types.hpp"
#include <string>

namespace hypermotor {

struct ImpulseClassInfo {
    char letter = 'A';
    double classPercent = 0.0;
    std::string designation; // e.g., "M1850"
};

// Length conversions
double mToMm(double m);
double mmToM(double mm);
double mToIn(double m);
double inToM(double in);

// Pressure conversions
double paToMPa(double pa);
double mpaToPa(double mpa);
double paToPsi(double pa);
double psiToPa(double psi);
double paToBar(double pa);
double barToPa(double bar);

// Force conversions
double nToLbf(double n);
double lbfToN(double lbf);

// Mass & density conversions
double kgToLb(double kg);
double lbToKg(double lb);
double kgm3ToLbIn3(double d);
double lbIn3ToKgm3(double d);

// Display helpers depending on UnitSystem
double lengthToDisplay(double m, UnitSystem sys);      // mm (SI) or in (Imperial)
double lengthFromDisplay(double v, UnitSystem sys);
std::string lengthUnitLabel(UnitSystem sys);

double pressureToDisplay(double pa, UnitSystem sys);   // MPa (SI) or psi (Imperial)
double pressureFromDisplay(double v, UnitSystem sys);
std::string pressureUnitLabel(UnitSystem sys);

double forceToDisplay(double n, UnitSystem sys);       // N (SI) or lbf (Imperial)
double forceFromDisplay(double v, UnitSystem sys);
std::string forceUnitLabel(UnitSystem sys);

double massToDisplay(double kg, UnitSystem sys);       // kg (SI) or lb (Imperial)
double massFromDisplay(double v, UnitSystem sys);
std::string massUnitLabel(UnitSystem sys);

double velocityToDisplay(double ms, UnitSystem sys);   // m/s (SI) or ft/s (Imperial)
std::string velocityUnitLabel(UnitSystem sys);

// NAR / Tripoli Impulse classification (A = 1.26..2.5 Ns, ..., O = 20480..40960 Ns)
ImpulseClassInfo getImpulseClass(double totalImpulseNs, double avgThrustN);

} // namespace hypermotor
