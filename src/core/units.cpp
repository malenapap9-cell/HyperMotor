#include "hypermotor/units.hpp"

#include <algorithm>
#include <cmath>
#include <string>

namespace hypermotor {

namespace {
constexpr double MM_PER_M = 1000.0;
constexpr double M_PER_IN = 0.0254;
constexpr double M_PER_FT = 0.3048;
constexpr double PA_PER_MPA = 1.0e6;
constexpr double PA_PER_PSI = 6894.757293168361;
constexpr double PA_PER_BAR = 1.0e5;
constexpr double N_PER_LBF = 4.4482216152605;
constexpr double KG_PER_LB = 0.45359237;
constexpr double KGM3_PER_LBIN3 = KG_PER_LB / (M_PER_IN * M_PER_IN * M_PER_IN);
} // namespace

double mToMm(double m) { return m * MM_PER_M; }
double mmToM(double mm) { return mm / MM_PER_M; }
double mToIn(double m) { return m / M_PER_IN; }
double inToM(double in) { return in * M_PER_IN; }

double paToMPa(double pa) { return pa / PA_PER_MPA; }
double mpaToPa(double mpa) { return mpa * PA_PER_MPA; }
double paToPsi(double pa) { return pa / PA_PER_PSI; }
double psiToPa(double psi) { return psi * PA_PER_PSI; }
double paToBar(double pa) { return pa / PA_PER_BAR; }
double barToPa(double bar) { return bar * PA_PER_BAR; }

double nToLbf(double n) { return n / N_PER_LBF; }
double lbfToN(double lbf) { return lbf * N_PER_LBF; }

double kgToLb(double kg) { return kg / KG_PER_LB; }
double lbToKg(double lb) { return lb * KG_PER_LB; }
double kgm3ToLbIn3(double d) { return d / KGM3_PER_LBIN3; }
double lbIn3ToKgm3(double d) { return d * KGM3_PER_LBIN3; }

double lengthToDisplay(double m, UnitSystem sys) {
    return (sys == UnitSystem::Imperial) ? mToIn(m) : mToMm(m);
}

double lengthFromDisplay(double v, UnitSystem sys) {
    return (sys == UnitSystem::Imperial) ? inToM(v) : mmToM(v);
}

std::string lengthUnitLabel(UnitSystem sys) {
    return (sys == UnitSystem::Imperial) ? "in" : "mm";
}

double pressureToDisplay(double pa, UnitSystem sys) {
    return (sys == UnitSystem::Imperial) ? paToPsi(pa) : paToMPa(pa);
}

double pressureFromDisplay(double v, UnitSystem sys) {
    return (sys == UnitSystem::Imperial) ? psiToPa(v) : mpaToPa(v);
}

std::string pressureUnitLabel(UnitSystem sys) {
    return (sys == UnitSystem::Imperial) ? "psi" : "MPa";
}

double forceToDisplay(double n, UnitSystem sys) {
    return (sys == UnitSystem::Imperial) ? nToLbf(n) : n;
}

double forceFromDisplay(double v, UnitSystem sys) {
    return (sys == UnitSystem::Imperial) ? lbfToN(v) : v;
}

std::string forceUnitLabel(UnitSystem sys) {
    return (sys == UnitSystem::Imperial) ? "lbf" : "N";
}

double massToDisplay(double kg, UnitSystem sys) {
    return (sys == UnitSystem::Imperial) ? kgToLb(kg) : kg;
}

double massFromDisplay(double v, UnitSystem sys) {
    return (sys == UnitSystem::Imperial) ? lbToKg(v) : v;
}

std::string massUnitLabel(UnitSystem sys) {
    return (sys == UnitSystem::Imperial) ? "lb" : "kg";
}

double velocityToDisplay(double ms, UnitSystem sys) {
    return (sys == UnitSystem::Imperial) ? (ms / M_PER_FT) : ms;
}

std::string velocityUnitLabel(UnitSystem sys) {
    return (sys == UnitSystem::Imperial) ? "ft/s" : "m/s";
}

ImpulseClassInfo getImpulseClass(double totalImpulseNs, double avgThrustN) {
    ImpulseClassInfo info;
    long long roundedThrust = std::llround(std::max(0.0, avgThrustN));

    if (totalImpulseNs <= 0.0) {
        info.letter = 'A';
        info.classPercent = 0.0;
        info.designation = "A" + std::to_string(roundedThrust);
        return info;
    }

    double upper = 2.5;
    double lower = 1.25;
    char letter = 'A';

    for (int i = 0; i < 25; ++i) {
        if (totalImpulseNs <= upper || i == 24) {
            double span = upper - lower;
            double pct = (span > 0.0) ? ((totalImpulseNs - lower) / span * 100.0) : 0.0;
            info.letter = letter;
            info.classPercent = std::clamp(pct, 0.0, 100.0);
            info.designation = std::string(1, letter) + std::to_string(roundedThrust);
            return info;
        }
        lower = upper;
        upper *= 2.0;
        ++letter;
    }

    info.letter = 'Z';
    info.classPercent = 100.0;
    info.designation = "Z" + std::to_string(roundedThrust);
    return info;
}

} // namespace hypermotor
