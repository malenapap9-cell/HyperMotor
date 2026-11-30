#include "hypermotor/propellant.hpp"
#include "hypermotor/units.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <limits>
#include <utility>

namespace hypermotor {

namespace {

double rangeDistance(double val, double minVal, double maxVal) {
    if (val < minVal) {
        return minVal - val;
    }
    if (val > maxVal) {
        return val - maxVal;
    }
    return 0.0;
}

double fromImpA(double aImp, double n) {
    return (aImp * 0.0254) / std::pow(6894.757293168361, n);
}

// Converts metric Nakka burn-rate coefficient (mm/s / MPa^n) to SI (m/s / Pa^n)
double fromMmMPaA(double aMm, double n) {
    return (aMm * 1.0e-3) / std::pow(1.0e6, n);
}

bool equalsIgnoreCase(const std::string& a, const std::string& b) {
    if (a.size() != b.size()) {
        return false;
    }
    for (size_t i = 0; i < a.size(); ++i) {
        if (std::tolower(static_cast<unsigned char>(a[i])) !=
            std::tolower(static_cast<unsigned char>(b[i]))) {
            return false;
        }
    }
    return true;
}

} // namespace

Propellant::Propellant(std::string name, double density, std::vector<PropellantTab> tabs)
    : name(std::move(name)), density(density), tabs(std::move(tabs)) {}

CombustionProps Propellant::getCombustionProperties(double pressurePa) const {
    if (tabs.empty()) {
        return CombustionProps{};
    }

    size_t bestIdx = 0;
    double bestDist = rangeDistance(pressurePa, tabs[0].minPressure, tabs[0].maxPressure);
    for (size_t i = 1; i < tabs.size(); ++i) {
        double dist = rangeDistance(pressurePa, tabs[i].minPressure, tabs[i].maxPressure);
        if (dist < bestDist) {
            bestDist = dist;
            bestIdx = i;
        }
        if (bestDist == 0.0) {
            break;
        }
    }

    const PropellantTab& tab = tabs[bestIdx];
    return CombustionProps{tab.a, tab.n, tab.k, tab.t, tab.m};
}

double Propellant::getBurnRate(double pressurePa, double grainTempK) const {
    if (pressurePa <= 0.0 || tabs.empty()) {
        return 0.0;
    }
    CombustionProps props = getCombustionProperties(pressurePa);
    double tempFactor = std::exp(tempSensitivitySigmaP * (grainTempK - refTempK));
    return props.a * std::pow(std::max(pressurePa, 1.0), props.n) * tempFactor;
}

double Propellant::getCStar(double pressurePa) const {
    CombustionProps props = getCombustionProperties(pressurePa);
    double k = std::max(props.k, 1.0001);
    double m = std::max(props.m, 1.0e-6);
    double t = std::max(props.t, 1.0);
    double rSpec = R_UNIV / m;
    double denom = k * std::sqrt(std::pow(2.0 / (k + 1.0), (k + 1.0) / (k - 1.0)));
    return std::sqrt(k * rSpec * t) / denom;
}

double Propellant::getPressureFromKn(double kn, double grainTempK) const {
    if (kn <= 0.0 || tabs.empty()) {
        return 0.0;
    }

    double tempFactor = std::exp(tempSensitivitySigmaP * (grainTempK - refTempK));

    bool foundInRange = false;
    double inRangePressure = 0.0;

    double closestDist = std::numeric_limits<double>::infinity();
    double closestPressure = 0.0;

    for (size_t i = 0; i < tabs.size(); ++i) {
        const PropellantTab& tab = tabs[i];
        double k = std::max(tab.k, 1.0001);
        double m = std::max(tab.m, 1.0e-6);
        double t = std::max(tab.t, 1.0);
        double oneMinusN = 1.0 - tab.n;
        if (std::abs(oneMinusN) < 1.0e-6) {
            oneMinusN = (oneMinusN >= 0.0) ? 1.0e-6 : -1.0e-6;
        }

        double aEff = tab.a * tempFactor;
        double rSpec = R_UNIV / m;
        double denom = std::sqrt((k / (rSpec * t)) *
                                 std::pow(2.0 / (k + 1.0), (k + 1.0) / (k - 1.0)));
        double base = (kn * density * aEff) / denom;
        if (base <= 0.0) {
            continue;
        }

        double pTab = std::pow(base, 1.0 / oneMinusN);
        double dist = rangeDistance(pTab, tab.minPressure, tab.maxPressure);

        if (dist == 0.0) {
            foundInRange = true;
            inRangePressure = pTab;
            break;
        }

        if (dist < closestDist) {
            closestDist = dist;
            closestPressure = pTab;
        }
    }

    if (foundInRange) {
        return inRangePressure;
    }
    return closestPressure;
}

double Propellant::getMinimumValidPressure() const {
    if (tabs.empty()) {
        return 0.0;
    }
    double minP = tabs[0].minPressure;
    for (size_t i = 1; i < tabs.size(); ++i) {
        minP = std::min(minP, tabs[i].minPressure);
    }
    return minP;
}

double Propellant::getMaximumValidPressure() const {
    if (tabs.empty()) {
        return 0.0;
    }
    double maxP = tabs[0].maxPressure;
    for (size_t i = 1; i < tabs.size(); ++i) {
        maxP = std::max(maxP, tabs[i].maxPressure);
    }
    return maxP;
}

std::vector<SimAlert> Propellant::validate() const {
    std::vector<SimAlert> alerts;
    if (density <= 0.0) {
        alerts.push_back({AlertLevel::Error, AlertType::Value, "Propellant",
                          "Propellant density must be greater than zero."});
    }
    if (tabs.empty()) {
        alerts.push_back({AlertLevel::Error, AlertType::Value, "Propellant",
                          "Propellant must define at least one combustion tab."});
        return alerts;
    }

    for (size_t i = 0; i < tabs.size(); ++i) {
        const PropellantTab& tab = tabs[i];
        std::string loc = "Propellant Tab " + std::to_string(i + 1);
        if (tab.minPressure < 0.0 || tab.maxPressure <= tab.minPressure) {
            alerts.push_back({AlertLevel::Error, AlertType::Value, loc,
                              "Tab pressure bounds are invalid (maxPressure must exceed minPressure >= 0)."});
        }
        if (tab.a <= 0.0) {
            alerts.push_back({AlertLevel::Error, AlertType::Value, loc,
                              "Burn rate coefficient 'a' must be positive."});
        }
        if (tab.n >= 1.0) {
            alerts.push_back({AlertLevel::Error, AlertType::Value, loc,
                              "Burn rate exponent 'n' >= 1.0 causes unstable pressure runaway."});
        } else if (tab.n < -1.0) {
            alerts.push_back({AlertLevel::Warning, AlertType::Value, loc,
                              "Burn rate exponent 'n' is unusually negative."});
        }
        if (tab.k <= 1.0) {
            alerts.push_back({AlertLevel::Error, AlertType::Value, loc,
                              "Specific heat ratio 'k' must be greater than 1.0."});
        }
        if (tab.t <= 0.0) {
            alerts.push_back({AlertLevel::Error, AlertType::Value, loc,
                              "Combustion temperature 't' must be positive."});
        }
        if (tab.m <= 0.0) {
            alerts.push_back({AlertLevel::Error, AlertType::Value, loc,
                              "Exhaust molar mass 'm' must be positive."});
        }
    }
    return alerts;
}

std::vector<SimAlert> Propellant::getPressureAlerts(double pressurePa) const {
    std::vector<SimAlert> alerts;
    if (tabs.empty() || pressurePa <= 0.0) {
        return alerts;
    }
    double minP = getMinimumValidPressure();
    double maxP = getMaximumValidPressure();
    if (pressurePa < minP) {
        alerts.push_back({AlertLevel::Warning, AlertType::Value, "Propellant",
                          "Chamber pressure falls below the propellant's minimum characterized pressure."});
    } else if (pressurePa > maxP) {
        alerts.push_back({AlertLevel::Warning, AlertType::Value, "Propellant",
                          "Chamber pressure exceeds the propellant's maximum characterized pressure."});
    }
    return alerts;
}

const std::vector<Propellant>& getDefaultPropellants() {
    static const std::vector<Propellant> presets = []() {
        std::vector<Propellant> list;
        list.reserve(20);

        constexpr double P_LOW_DEFAULT = 101325.0;       // 1 atm
        constexpr double P_1500_PSI = 10342135.9;        // 1500 psi
        constexpr double P_2000_PSI = 13789514.6;        // 2000 psi

        // 1. MIT - Cherry Limeade
        {
            Propellant p("MIT - Cherry Limeade", 1715.0, {
                {P_LOW_DEFAULT, P_1500_PSI, fromImpA(0.0246, 0.33), 0.33, 1.21, 2750.0, 25.8}
            });
            list.push_back(std::move(p));
        }

        // 2. MIT - Ocean Water
        {
            Propellant p("MIT - Ocean Water", 1650.0, {
                {P_LOW_DEFAULT, P_1500_PSI, fromImpA(0.0320, 0.35), 0.35, 1.24, 2820.0, 24.0}
            });
            list.push_back(std::move(p));
        }

        // 3. Nakka - KNDX (5 pressure tabs)
        {
            constexpr double k = 1.1308;
            constexpr double t = 1710.0;
            constexpr double m = 42.42;
            Propellant p("Nakka - KNDX", 1879.0, {
                {101325.0,  779107.0,   fromMmMPaA(8.875,  0.619),  0.619, k, t, m},
                {779107.0,  2571744.0,  fromMmMPaA(7.553, -0.087), -0.087, k, t, m},
                {2571744.0, 5929491.0,  fromMmMPaA(3.841,  0.688),  0.688, k, t, m},
                {5929491.0, 8501235.0,  fromMmMPaA(17.20, -0.148), -0.148, k, t, m},
                {8501235.0, 11203981.0, fromMmMPaA(4.775,  0.442),  0.442, k, t, m}
            });
            list.push_back(std::move(p));
        }

        // 4. Nakka - KNSB (5 pressure tabs)
        {
            constexpr double k = 1.137;
            constexpr double t = 1600.0;
            constexpr double m = 39.9;
            Propellant p("Nakka - KNSB", 1841.0, {
                {101325.0,  806687.0,   fromMmMPaA(10.708,  0.625),  0.625, k, t, m},
                {806687.0,  1503057.0,  fromMmMPaA(8.763,  -0.314), -0.314, k, t, m},
                {1503057.0, 3792117.0,  fromMmMPaA(7.854,  -0.013), -0.013, k, t, m},
                {3792117.0, 7032653.0,  fromMmMPaA(3.907,   0.535),  0.535, k, t, m},
                {7032653.0, 10673085.0, fromMmMPaA(9.653,   0.064),  0.064, k, t, m}
            });
            list.push_back(std::move(p));
        }

        // 5. Nakka - KNSU
        {
            Propellant p("Nakka - KNSU", 1889.0, {
                {101325.0, P_1500_PSI, fromMmMPaA(8.26, 0.319), 0.319, 1.133, 1720.0, 42.02}
            });
            list.push_back(std::move(p));
        }

        // 6. RCS - White Lightning
        {
            Propellant p("RCS - White Lightning", lbIn3ToKgm3(0.064), {
                {P_LOW_DEFAULT, P_1500_PSI, fromImpA(0.0246, 0.35), 0.35, 1.21, 2750.0, 26.8}
            });
            list.push_back(std::move(p));
        }

        // 7. RCS - Blue Thunder
        {
            Propellant p("RCS - Blue Thunder", lbIn3ToKgm3(0.059), {
                {P_LOW_DEFAULT, P_1500_PSI, fromImpA(0.0365, 0.37), 0.37, 1.24, 2900.0, 23.5}
            });
            list.push_back(std::move(p));
        }

        // 8. RCS - Black Jack
        {
            Propellant p("RCS - Black Jack", lbIn3ToKgm3(0.057), {
                {P_LOW_DEFAULT, P_1500_PSI, fromImpA(0.0155, 0.30), 0.30, 1.18, 2150.0, 29.0}
            });
            list.push_back(std::move(p));
        }

        // 9. RCS - Redline
        {
            Propellant p("RCS - Redline", lbIn3ToKgm3(0.062), {
                {P_LOW_DEFAULT, P_1500_PSI, fromImpA(0.0235, 0.34), 0.34, 1.21, 2700.0, 26.5}
            });
            list.push_back(std::move(p));
        }

        // 10. RCS - Black Max
        {
            Propellant p("RCS - Black Max", lbIn3ToKgm3(0.058), {
                {P_LOW_DEFAULT, P_1500_PSI, fromImpA(0.0260, 0.35), 0.35, 1.19, 2350.0, 27.5}
            });
            list.push_back(std::move(p));
        }

        // 11. RCS - Warp 9
        {
            Propellant p("RCS - Warp 9", lbIn3ToKgm3(0.060), {
                {P_LOW_DEFAULT, P_2000_PSI, fromImpA(0.0440, 0.43), 0.43, 1.23, 2950.0, 24.5}
            });
            list.push_back(std::move(p));
        }

        // 12. RCS - Mojave Green
        {
            Propellant p("RCS - Mojave Green", lbIn3ToKgm3(0.061), {
                {P_LOW_DEFAULT, P_1500_PSI, fromImpA(0.0275, 0.35), 0.35, 1.22, 2780.0, 25.5}
            });
            list.push_back(std::move(p));
        }

        // 13. RCS - Classic
        {
            Propellant p("RCS - Classic", lbIn3ToKgm3(0.063), {
                {P_LOW_DEFAULT, P_1500_PSI, fromImpA(0.0210, 0.32), 0.32, 1.20, 2650.0, 26.0}
            });
            list.push_back(std::move(p));
        }

        // 14. RCS - Metalstorm
        {
            Propellant p("RCS - Metalstorm", lbIn3ToKgm3(0.066), {
                {P_LOW_DEFAULT, P_1500_PSI, fromImpA(0.0290, 0.36), 0.36, 1.18, 3100.0, 28.5}
            });
            list.push_back(std::move(p));
        }

        // 15. RCS - Metalstorm DM
        {
            Propellant p("RCS - Metalstorm DM", lbIn3ToKgm3(0.065), {
                {P_LOW_DEFAULT, P_1500_PSI, fromImpA(0.0240, 0.35), 0.35, 1.18, 3050.0, 28.0}
            });
            list.push_back(std::move(p));
        }

        // 16. RCS - Propellant X (K1103X)
        {
            Propellant p("RCS - Propellant X (K1103X)", lbIn3ToKgm3(0.062), {
                {P_LOW_DEFAULT, P_1500_PSI, fromImpA(0.0310, 0.38), 0.38, 1.22, 2850.0, 25.0}
            });
            list.push_back(std::move(p));
        }

        // 17. RCS - Super Thunder
        {
            Propellant p("RCS - Super Thunder", lbIn3ToKgm3(0.060), {
                {P_LOW_DEFAULT, P_1500_PSI, fromImpA(0.0420, 0.39), 0.39, 1.24, 2950.0, 23.5}
            });
            list.push_back(std::move(p));
        }

        // 18. RCS - Slow White Lightning
        {
            Propellant p("RCS - Slow White Lightning", lbIn3ToKgm3(0.064), {
                {P_LOW_DEFAULT, P_1500_PSI, fromImpA(0.0175, 0.33), 0.33, 1.21, 2700.0, 26.8}
            });
            list.push_back(std::move(p));
        }

        // 19. RCS - New Blue Thunder
        {
            Propellant p("RCS - New Blue Thunder", lbIn3ToKgm3(0.059), {
                {P_LOW_DEFAULT, P_1500_PSI, fromImpA(0.0345, 0.36), 0.36, 1.24, 2880.0, 23.8}
            });
            list.push_back(std::move(p));
        }

        // 20. RCS - Slower White Lightning
        {
            Propellant p("RCS - Slower White Lightning", lbIn3ToKgm3(0.063), {
                {P_LOW_DEFAULT, P_1500_PSI, fromImpA(0.0135, 0.31), 0.31, 1.20, 2650.0, 27.0}
            });
            list.push_back(std::move(p));
        }

        return list;
    }();
    return presets;
}

const Propellant* findDefaultPropellant(const std::string& name) {
    const auto& list = getDefaultPropellants();
    for (const auto& p : list) {
        if (p.name == name) {
            return &p;
        }
    }
    for (const auto& p : list) {
        if (equalsIgnoreCase(p.name, name)) {
            return &p;
        }
    }
    return nullptr;
}

} // namespace hypermotor
