#include "hypermotor/motor.hpp"
#include "hypermotor/units.hpp"

#include <algorithm>
#include <cmath>
#include <numeric>
#include <sstream>
#include <vector>

namespace hypermotor {

namespace {

double airDensityUSStd(double altM) {
    double h = std::max(0.0, altM);
    constexpr double R_AIR = 287.058;
    if (h <= 11000.0) {
        double T = 288.15 - 0.0065 * h;
        double P = 101325.0 * std::pow(T / 288.15, 5.255876);
        return P / (R_AIR * T);
    }
    if (h <= 20000.0) {
        constexpr double T11 = 216.65;
        constexpr double P11 = 22632.06;
        double P = P11 * std::exp(-G0 * (h - 11000.0) / (R_AIR * T11));
        return P / (R_AIR * T11);
    }
    if (h <= 32000.0) {
        double T = 216.65 + 0.001 * (h - 20000.0);
        constexpr double P20 = 5474.889;
        double P = P20 * std::pow(216.65 / T, G0 / (R_AIR * 0.001));
        return P / (R_AIR * T);
    }
    double P32 = 868.019 * std::exp(-G0 * (h - 32000.0) / (R_AIR * 228.65));
    return std::max(0.0, P32 / (R_AIR * 228.65));
}

double interpSeries(const std::vector<double>& xs, const std::vector<double>& ys, double x) {
    if (xs.empty() || ys.empty()) {
        return 0.0;
    }
    if (x <= xs.front()) {
        return ys.front();
    }
    if (x >= xs.back()) {
        return ys.back();
    }
    auto it = std::upper_bound(xs.begin(), xs.end(), x);
    size_t i1 = static_cast<size_t>(std::distance(xs.begin(), it));
    size_t i0 = i1 - 1;
    double span = xs[i1] - xs[i0];
    double t = (span > 1.0e-15) ? ((x - xs[i0]) / span) : 0.0;
    return ys[i0] + t * (ys[i1] - ys[i0]);
}

double computeAutoErosiveAlpha(const Propellant& prop, const CombustionProps& props, double grainTempK) {
    constexpr double cp = 1500.0;
    constexpr double mu = 8.0e-5;
    constexpr double pr = 0.70;
    constexpr double cs = 1250.0;
    constexpr double ts = 950.0;
    double tempRatio = std::max(0.5, (props.t - ts) / std::max(50.0, ts - grainTempK));
    double rho = std::max(prop.density, 100.0);
    return (0.0288 * cp * std::pow(mu, 0.2) * std::pow(pr, -2.0 / 3.0) / (rho * cs)) * tempRatio;
}

double lenoirRobillardAugment(double r0, double massFlux, double portArea,
                              double density, double alpha, double beta) {
    if (massFlux <= 1.0 || portArea <= 1.0e-9 || r0 <= 0.0) {
        return 0.0;
    }
    double dh = std::sqrt(4.0 * portArea / PI);
    if (dh <= 1.0e-5) {
        return 0.0;
    }
    double exponent = -beta * density * r0 / massFlux;
    if (exponent < -60.0) {
        return 0.0;
    }
    return alpha * std::pow(massFlux, 0.8) * std::pow(dh, -0.2) * std::exp(exponent);
}

} // namespace

Motor::Motor() {
    if (const Propellant* wl = findDefaultPropellant("RCS - White Lightning")) {
        propellant = *wl;
    } else if (!getDefaultPropellants().empty()) {
        propellant = getDefaultPropellants().front();
    }

    GrainParams gp;
    gp.type = GrainType::BATES;
    gp.diameter = 0.098;
    gp.length = 0.150;
    gp.coreDiameter = 0.032;
    gp.inhibitedEnds = InhibitedEnds::Neither;
    grains.assign(4, Grain(gp));
}

double Motor::calcBurningSurfaceArea(const std::vector<double>& regDepth) const {
    double total = 0.0;
    size_t count = std::min(grains.size(), regDepth.size());
    for (size_t i = 0; i < count; ++i) {
        if (grains[i].isWebLeft(regDepth[i], 0.0)) {
            total += grains[i].getSurfaceAreaAtRegression(regDepth[i]);
        }
    }
    return total;
}

double Motor::calcKN(const std::vector<double>& regDepth, double dThroat) const {
    double at = nozzle.throatArea(dThroat);
    if (at <= 0.0) {
        return 0.0;
    }
    return calcBurningSurfaceArea(regDepth) / at;
}

double Motor::calcIdealPressure(const std::vector<double>& regDepth, double dThroat, double kn) const {
    double knVal = (kn >= 0.0) ? kn : calcKN(regDepth, dThroat);
    if (knVal <= 0.0) {
        return 0.0;
    }
    return propellant.getPressureFromKn(knVal, config.grainTempK);
}

double Motor::calcForce(double chamberPres, double dThroat, double exitPres) const {
    if (chamberPres <= 0.0) {
        return 0.0;
    }
    double gamma = propellant.getCombustionProperties(chamberPres).k;
    double cf = nozzle.getAdjustedThrustCoeff(chamberPres, config.ambPressure, gamma, dThroat, exitPres);
    return chamberPres * nozzle.throatArea(dThroat) * cf;
}

double Motor::calcFreeVolume(const std::vector<double>& regDepth) const {
    double total = 0.0;
    size_t count = std::min(grains.size(), regDepth.size());
    for (size_t i = 0; i < count; ++i) {
        total += grains[i].getFreeVolume(regDepth[i]);
    }
    return total;
}

double Motor::calcTotalVolume() const {
    double total = 0.0;
    for (const auto& g : grains) {
        total += g.getBoundingVolume();
    }
    return total;
}

double Motor::calcMachNumber(double chamberPres, double massFlux) const {
    if (chamberPres <= 0.0 || massFlux <= 0.0) {
        return 0.0;
    }

    CombustionProps props = propellant.getCombustionProperties(chamberPres);
    double k = std::max(props.k, 1.0001);
    double rSpec = R_UNIV / std::max(props.m, 1.0e-6);
    double t0 = std::max(props.t, 1.0);

    double cFactor = chamberPres * std::sqrt(k / (rSpec * t0));
    if (cFactor <= 0.0) {
        return 0.0;
    }

    double target = massFlux / cFactor;
    double expPow = -(k + 1.0) / (2.0 * (k - 1.0));

    auto fMach = [&](double m) -> double {
        double term = 1.0 + 0.5 * (k - 1.0) * m * m;
        return m * std::pow(term, expPow);
    };

    double fSonic = fMach(1.0);
    if (target >= fSonic) {
        return 1.0;
    }

    double lo = 0.0;
    double hi = 1.0;
    double m = std::clamp(target / fSonic, 1.0e-4, 0.99);

    for (int iter = 0; iter < 60; ++iter) {
        double term = 1.0 + 0.5 * (k - 1.0) * m * m;
        double fVal = m * std::pow(term, expPow) - target;
        if (std::abs(fVal) < 1.0e-12 || (hi - lo) < 1.0e-12) {
            break;
        }
        if (fVal < 0.0) {
            lo = m;
        } else {
            hi = m;
        }

        double df = std::pow(term, expPow - 1.0) * (1.0 - m * m);
        double nextM = (df > 1.0e-14) ? (m - fVal / df) : (0.5 * (lo + hi));
        if (!(nextM > lo && nextM < hi)) {
            nextM = 0.5 * (lo + hi);
        }
        m = nextM;
    }

    return m;
}

QuickStats Motor::getQuickResults() const {
    QuickStats stats;
    if (grains.empty()) {
        return stats;
    }

    int setupDim = std::clamp(config.mapDim, 64, 192);
    double propVol = 0.0;
    double totalVol = 0.0;
    double totalLen = 0.0;
    double maxDia = 0.0;
    double aftPort = -1.0;

    for (const auto& g : grains) {
        g.simulationSetup(setupDim);
        propVol += g.getVolumeAtRegression(0.0);
        totalVol += g.getBoundingVolume();
        totalLen += g.params.length;
        maxDia = std::max(maxDia, g.params.diameter);
        double p = g.getPortArea(0.0);
        if (p >= 0.0) {
            aftPort = p;
        }
    }

    std::vector<double> zeros(grains.size(), 0.0);
    stats.volumeLoading = (totalVol > 0.0) ? (100.0 * propVol / totalVol) : 0.0;
    stats.initialKn = calcKN(zeros, 0.0);
    stats.propellantMass = propVol * propellant.density;
    double at = nozzle.throatArea(0.0);
    stats.portRatio = (aftPort > 0.0 && at > 0.0) ? (aftPort / at) : 0.0;
    stats.length = totalLen;
    stats.diameter = maxDia;
    return stats;
}

SimResult Motor::runSimulation(const std::function<bool(float)>& progressCb) const {
    SimResult res;

    if (grains.empty()) {
        res.alerts.push_back({AlertLevel::Error, AlertType::Geometry, "Motor",
                              "Motor has no propellant grains."});
        return res;
    }

    // Validate propellant & nozzle
    {
        auto pAlerts = propellant.validate();
        res.alerts.insert(res.alerts.end(), pAlerts.begin(), pAlerts.end());
        auto nAlerts = nozzle.validate();
        res.alerts.insert(res.alerts.end(), nAlerts.begin(), nAlerts.end());
    }

    if (config.timestep <= 0.0) {
        res.alerts.push_back({AlertLevel::Error, AlertType::Value, "Simulation",
                              "Simulation timestep must be positive."});
    }

    // Setup and validate grains
    const size_t numGrains = grains.size();
    for (size_t i = 0; i < numGrains; ++i) {
        if (grains[i].params.type == GrainType::EndBurner && i != 0) {
            res.alerts.push_back({AlertLevel::Error, AlertType::Geometry,
                                  "Grain " + std::to_string(i + 1),
                                  "EndBurner grain must be the forward-most grain (index 0)."});
        }
        grains[i].simulationSetup(config.mapDim);
        auto gAlerts = grains[i].validate();
        for (auto& a : gAlerts) {
            a.location = "Grain " + std::to_string(i + 1) + " (" + grainTypeToString(grains[i].params.type) + ")";
            res.alerts.push_back(std::move(a));
        }
    }

    for (const auto& a : res.alerts) {
        if (a.level == AlertLevel::Error) {
            res.success = false;
            return res;
        }
    }

    // Geometry summary
    double propVol0 = 0.0;
    double totalVol = calcTotalVolume();
    double maxInitWeb = 0.0;
    double aftPort0 = -1.0;

    for (size_t i = 0; i < numGrains; ++i) {
        res.propellantLength += grains[i].params.length;
        res.maxPropellantDiameter = std::max(res.maxPropellantDiameter, grains[i].params.diameter);
        propVol0 += grains[i].getVolumeAtRegression(0.0);
        maxInitWeb = std::max(maxInitWeb, grains[i].getWebLeft(0.0));
        double p0 = grains[i].getPortArea(0.0);
        if (p0 >= 0.0) {
            aftPort0 = p0;
        }
    }
    res.totalMotorLength = res.propellantLength + nozzle.getTotalLength(res.maxPropellantDiameter);
    res.propellantMass = propVol0 * propellant.density;
    res.initialVolumeLoading = (totalVol > 0.0) ? (100.0 * propVol0 / totalVol) : 0.0;
    res.initialKn = calcKN(std::vector<double>(numGrains, 0.0), 0.0);

    double at0 = nozzle.throatArea(0.0);
    res.portToThroatRatio = (aftPort0 > 0.0 && at0 > 0.0) ? (aftPort0 / at0) : 0.0;
    if (aftPort0 > 0.0 && res.portToThroatRatio < config.minPortThroat) {
        res.alerts.push_back({AlertLevel::Warning, AlertType::Constraint, "Motor",
                              "Initial port-to-throat ratio is below minimum limit."});
    }

    std::vector<double> regDepth(numGrains, 0.0);
    double dThroat = 0.0;
    double t = 0.0;
    const double dt = config.timestep;
    double chamberP = config.enableTransientSolver ? config.ambPressure : 0.0;

    constexpr int MAX_STEPS = 120000;
    bool inTailoff = false;
    double tailoffElapsed = 0.0;

    for (int step = 0; step < MAX_STEPS; ++step) {
        if (progressCb && (step % 10 == 0)) {
            double maxRem = 0.0;
            for (size_t i = 0; i < numGrains; ++i) {
                maxRem = std::max(maxRem, grains[i].getWebLeft(regDepth[i]));
            }
            float prog = (maxInitWeb > 0.0)
                             ? static_cast<float>(std::clamp(1.0 - maxRem / maxInitWeb, 0.0, 0.99))
                             : 0.5f;
            if (!progressCb(prog)) {
                res.success = false;
                return res;
            }
        }

        std::vector<uint8_t> active(numGrains, 0);
        bool anyBurning = false;
        for (size_t i = 0; i < numGrains; ++i) {
            if (grains[i].isWebLeft(regDepth[i], config.burnoutWebThres)) {
                active[i] = 1;
                anyBurning = true;
            }
        }

        if (!anyBurning) {
            if (!config.enableTransientSolver) {
                // Append clean zero-thrust burnout endpoint
                res.time.push_back(t);
                res.kn.push_back(0.0);
                res.pressure.push_back(config.ambPressure);
                res.exitPressure.push_back(config.ambPressure);
                res.force.push_back(0.0);
                res.totalMassPropellant.push_back(0.0);
                res.totalMassFlow.push_back(0.0);
                res.peakMassFlux.push_back(0.0);
                res.peakMach.push_back(0.0);
                res.volumeLoading.push_back(0.0);
                res.dThroat.push_back(dThroat);

                res.grainMass.emplace_back(numGrains, 0.0);
                res.grainMassFlow.emplace_back(numGrains, 0.0);
                res.grainMassFlux.emplace_back(numGrains, 0.0);
                res.grainRegression.push_back(regDepth);
                res.grainWeb.emplace_back(numGrains, 0.0);
                res.grainMach.emplace_back(numGrains, 0.0);
                break;
            }
            inTailoff = true;
        }

        double kn = calcKN(regDepth, dThroat);
        double at = nozzle.throatArea(dThroat);

        std::vector<double> surfAreas(numGrains, 0.0);
        std::vector<double> portAreas(numGrains, -1.0);
        std::vector<double> gMass(numGrains, 0.0);
        std::vector<double> gWeb(numGrains, 0.0);
        double totalRemMass = 0.0;
        double totalPropVol = 0.0;

        for (size_t i = 0; i < numGrains; ++i) {
            double v = grains[i].getVolumeAtRegression(regDepth[i]);
            totalPropVol += v;
            gMass[i] = v * propellant.density;
            totalRemMass += gMass[i];
            gWeb[i] = grains[i].getWebLeft(regDepth[i]);
            if (active[i]) {
                surfAreas[i] = grains[i].getSurfaceAreaAtRegression(regDepth[i]);
            }
            portAreas[i] = grains[i].getPortArea(regDepth[i]);
        }

        std::vector<double> burnRates(numGrains, 0.0);

        auto computeGrainBurnRates = [&](double pVal) {
            double r0 = propellant.getBurnRate(pVal, config.grainTempK);
            CombustionProps props = propellant.getCombustionProperties(pVal);
            double alpha = (config.erosiveAlpha > 0.0)
                               ? config.erosiveAlpha
                               : computeAutoErosiveAlpha(propellant, props, config.grainTempK);

            double mInRate = 0.0;
            for (size_t i = 0; i < numGrains; ++i) {
                if (!active[i]) {
                    burnRates[i] = 0.0;
                    continue;
                }
                double rTotal = r0;
                if (config.enableErosiveBurning && portAreas[i] > 1.0e-9) {
                    double mGenEst = surfAreas[i] * r0 * propellant.density;
                    double gAvg = (mInRate + 0.5 * mGenEst) / portAreas[i];
                    rTotal = r0 + lenoirRobillardAugment(r0, gAvg, portAreas[i],
                                                          propellant.density, alpha, config.erosiveBeta);
                }
                burnRates[i] = rTotal;
                mInRate += surfAreas[i] * rTotal * propellant.density;
            }
        };

        double pUsed = chamberP;
        double pNext = chamberP;

        if (!config.enableTransientSolver) {
            pUsed = calcIdealPressure(regDepth, dThroat, kn);
            if (config.enableErosiveBurning && pUsed > 0.0) {
                for (int fp = 0; fp < 6; ++fp) {
                    computeGrainBurnRates(pUsed);
                    double r0 = std::max(propellant.getBurnRate(pUsed, config.grainTempK), 1.0e-12);
                    double effSurf = 0.0;
                    for (size_t i = 0; i < numGrains; ++i) {
                        effSurf += surfAreas[i] * (burnRates[i] / r0);
                    }
                    double effKn = (at > 0.0) ? (effSurf / at) : 0.0;
                    double pTarget = propellant.getPressureFromKn(effKn, config.grainTempK);
                    if (std::abs(pTarget - pUsed) <= 1.0e-4 * std::max(pUsed, 1.0)) {
                        pUsed = pTarget;
                        break;
                    }
                    pUsed = 0.5 * pUsed + 0.5 * pTarget;
                }
            }
            computeGrainBurnRates(pUsed);
            pNext = pUsed;
        } else {
            double vFree = std::max(calcFreeVolume(regDepth), 1.0e-7);

            auto odeRhs = [&](double pVal) -> double {
                double pSafe = std::max(pVal, config.ambPressure);
                CombustionProps props = propellant.getCombustionProperties(pSafe);
                double k = std::max(props.k, 1.0001);
                double rSpec = R_UNIV / std::max(props.m, 1.0e-6);
                double t0 = std::max(props.t, 1.0);
                double cStar = propellant.getCStar(pSafe);

                double mGen = 0.0;
                double dVdt = 0.0;
                if (!inTailoff) {
                    computeGrainBurnRates(pSafe);
                    for (size_t i = 0; i < numGrains; ++i) {
                        if (active[i]) {
                            double vRate = surfAreas[i] * burnRates[i];
                            dVdt += vRate;
                            mGen += vRate * propellant.density;
                        }
                    }
                }

                double mNoz = 0.0;
                if (pSafe > config.ambPressure && cStar > 0.0) {
                    double pSonic = std::pow(2.0 / (k + 1.0), k / (k - 1.0));
                    if (pSafe * pSonic >= config.ambPressure) {
                        mNoz = (pSafe * at) / cStar;
                    } else {
                        double pr = config.ambPressure / pSafe;
                        double term = std::max(0.0, std::pow(pr, 2.0 / k) - std::pow(pr, (k + 1.0) / k));
                        mNoz = (pSafe * at / std::sqrt(rSpec * t0)) *
                               std::sqrt((2.0 * k / (k - 1.0)) * term);
                    }
                }

                return (rSpec * t0 / vFree) * (mGen - mNoz - (pSafe / (rSpec * t0)) * dVdt);
            };

            int nSub = std::max(20, static_cast<int>(std::ceil(dt / 0.0005)));
            double h = dt / static_cast<double>(nSub);
            double pCur = chamberP;
            double pAccum = 0.0;
            for (int sub = 0; sub < nSub; ++sub) {
                double k1 = odeRhs(pCur);
                double k2 = odeRhs(std::max(config.ambPressure, pCur + 0.5 * h * k1));
                double k3 = odeRhs(std::max(config.ambPressure, pCur + 0.5 * h * k2));
                double k4 = odeRhs(std::max(config.ambPressure, pCur + h * k3));
                pCur = std::max(config.ambPressure, pCur + (h / 6.0) * (k1 + 2.0 * k2 + 2.0 * k3 + k4));
                pAccum += pCur;
            }
            pNext = pCur;
            pUsed = chamberP;
            double pStepAvg = pAccum / static_cast<double>(nSub);
            if (!inTailoff) {
                computeGrainBurnRates(pStepAvg);
            } else {
                std::fill(burnRates.begin(), burnRates.end(), 0.0);
            }
        }

        // Compute per-grain mass flows, mass fluxes, and Mach numbers
        std::vector<double> dReg(numGrains, 0.0);
        std::vector<double> gMassFlow(numGrains, 0.0);
        std::vector<double> gMassFlux(numGrains, 0.0);
        std::vector<double> gMach(numGrains, 0.0);

        double upstreamMass = 0.0;
        double stepPeakFlux = 0.0;
        double stepPeakMach = 0.0;

        for (size_t i = 0; i < numGrains; ++i) {
            if (active[i]) {
                dReg[i] = burnRates[i] * dt;
                double dVol = grains[i].getVolumeSlice(regDepth[i], dReg[i]);
                double dMass = dVol * propellant.density;
                gMassFlow[i] = dMass / dt;
                gMassFlux[i] = grains[i].getPeakMassFlux(upstreamMass, dt, regDepth[i], dReg[i], propellant.density);
                gMach[i] = calcMachNumber(pUsed, gMassFlux[i]);
                upstreamMass += dMass;
                stepPeakFlux = std::max(stepPeakFlux, gMassFlux[i]);
                stepPeakMach = std::max(stepPeakMach, gMach[i]);
            }
        }

        CombustionProps props = propellant.getCombustionProperties(pUsed);
        double exitP = nozzle.solveExitPressure(props.k, pUsed, dThroat);
        double thrust = calcForce(pUsed, dThroat, exitP);

        double totalMFlow = 0.0;
        if (config.enableTransientSolver) {
            double cStar = propellant.getCStar(std::max(pUsed, config.ambPressure));
            double k = std::max(props.k, 1.0001);
            double rSpec = R_UNIV / std::max(props.m, 1.0e-6);
            double t0 = std::max(props.t, 1.0);
            double pSonic = std::pow(2.0 / (k + 1.0), k / (k - 1.0));
            if (pUsed > config.ambPressure && cStar > 0.0) {
                if (pUsed * pSonic >= config.ambPressure) {
                    totalMFlow = (pUsed * at) / cStar;
                } else {
                    double pr = config.ambPressure / pUsed;
                    double term = std::max(0.0, std::pow(pr, 2.0 / k) - std::pow(pr, (k + 1.0) / k));
                    totalMFlow = (pUsed * at / std::sqrt(rSpec * t0)) *
                                 std::sqrt((2.0 * k / (k - 1.0)) * term);
                }
            }
        } else {
            totalMFlow = upstreamMass / dt;
        }

        double volLoad = (totalVol > 0.0) ? (100.0 * totalPropVol / totalVol) : 0.0;

        // Record step
        res.time.push_back(t);
        res.kn.push_back(kn);
        res.pressure.push_back(pUsed);
        res.exitPressure.push_back(exitP);
        res.force.push_back(thrust);
        res.totalMassPropellant.push_back(totalRemMass);
        res.totalMassFlow.push_back(totalMFlow);
        res.peakMassFlux.push_back(stepPeakFlux);
        res.peakMach.push_back(stepPeakMach);
        res.volumeLoading.push_back(volLoad);
        res.dThroat.push_back(dThroat);

        res.grainMass.push_back(std::move(gMass));
        res.grainMassFlow.push_back(std::move(gMassFlow));
        res.grainMassFlux.push_back(std::move(gMassFlux));
        res.grainRegression.push_back(regDepth);
        res.grainWeb.push_back(std::move(gWeb));
        res.grainMach.push_back(std::move(gMach));

        if (inTailoff) {
            tailoffElapsed += dt;
            if ((pUsed <= config.ambPressure * 1.015 && thrust <= config.burnoutThrustThres) ||
                tailoffElapsed > 5.0) {
                break;
            }
        }

        // Advance state
        for (size_t i = 0; i < numGrains; ++i) {
            regDepth[i] += dReg[i];
        }

        double dThroatRate = nozzle.erosionCoeff * pUsed;
        if (pUsed > 1000.0) {
            dThroatRate -= nozzle.slagCoeff / pUsed;
        }
        dThroat = std::max(-0.9 * nozzle.throat, dThroat + dThroatRate * dt);

        chamberP = pNext;
        t += dt;
    }

    if (res.time.empty()) {
        res.alerts.push_back({AlertLevel::Error, AlertType::Value, "Simulation",
                              "Simulation produced zero timesteps."});
        return res;
    }

    // Compute summary metrics
    const size_t nSteps = res.time.size();
    double impulse = 0.0;
    double presIntegral = 0.0;
    double cfWeightedSum = 0.0;
    double cfTimeSum = 0.0;

    for (size_t i = 0; i < nSteps; ++i) {
        res.maxThrust = std::max(res.maxThrust, res.force[i]);
        res.maxPressure = std::max(res.maxPressure, res.pressure[i]);
        res.peakKn = std::max(res.peakKn, res.kn[i]);
        res.peakMassFluxOverall = std::max(res.peakMassFluxOverall, res.peakMassFlux[i]);
        res.peakMachOverall = std::max(res.peakMachOverall, res.peakMach[i]);
    }

    for (size_t i = 0; i + 1 < nSteps; ++i) {
        double segDt = res.time[i + 1] - res.time[i];
        impulse += 0.5 * (res.force[i] + res.force[i + 1]) * segDt;
        presIntegral += 0.5 * (res.pressure[i] + res.pressure[i + 1]) * segDt;

        double pMid = 0.5 * (res.pressure[i] + res.pressure[i + 1]);
        double fMid = 0.5 * (res.force[i] + res.force[i + 1]);
        double atMid = nozzle.throatArea(0.5 * (res.dThroat[i] + res.dThroat[i + 1]));
        if (pMid > config.ambPressure && atMid > 0.0 && fMid > config.burnoutThrustThres) {
            cfWeightedSum += (fMid / (pMid * atMid)) * segDt;
            cfTimeSum += segDt;
        }
    }

    // Active burn window (above burnoutThrustThres)
    size_t firstActive = 0;
    size_t lastActive = nSteps - 1;
    bool foundActive = false;
    for (size_t i = 0; i < nSteps; ++i) {
        if (res.force[i] > config.burnoutThrustThres) {
            if (!foundActive) {
                firstActive = i;
                foundActive = true;
            }
            lastActive = i;
        }
    }

    double burnWindow = res.time.back() - res.time.front();
    if (config.enableTransientSolver && foundActive && lastActive > firstActive) {
        burnWindow = res.time[lastActive] - res.time[firstActive];
        double activePresInt = 0.0;
        for (size_t i = firstActive; i < lastActive; ++i) {
            double segDt = res.time[i + 1] - res.time[i];
            activePresInt += 0.5 * (res.pressure[i] + res.pressure[i + 1]) * segDt;
        }
        presIntegral = activePresInt;
    }
    if (burnWindow <= 0.0) {
        burnWindow = res.time.back() - res.time.front();
    }

    res.totalImpulse = impulse;
    res.burnTime = burnWindow;
    res.avgThrust = (res.burnTime > 0.0) ? (res.totalImpulse / res.burnTime) : 0.0;
    res.avgPressure = (res.burnTime > 0.0) ? (presIntegral / res.burnTime) : 0.0;
    res.specificImpulse = (res.propellantMass > 0.0) ? (res.totalImpulse / (res.propellantMass * G0)) : 0.0;
    res.cStar = propellant.getCStar((res.avgPressure > 0.0) ? res.avgPressure : res.maxPressure);
    res.avgCf = (cfTimeSum > 0.0) ? (cfWeightedSum / cfTimeSum) : 0.0;

    // Hoop stress safety factor (thin-wall Barlow formula)
    if (res.maxPressure > 0.0 && config.casingWallThicknessM > 0.0 && res.maxPropellantDiameter > 0.0) {
        double rInner = 0.5 * res.maxPropellantDiameter;
        double hoopStress = res.maxPressure * rInner / config.casingWallThicknessM;
        res.hoopSafetyFactor = (hoopStress > 0.0) ? (config.casingYieldStrengthPa / hoopStress) : 0.0;
    }

    // Thrust neutrality & progressivity index over active burn
    if (foundActive && res.avgThrust > 0.0 && lastActive > firstActive) {
        double tStart = res.time[firstActive];
        double tMid = tStart + 0.5 * burnWindow;
        double earlyInt = 0.0, earlyTime = 0.0;
        double lateInt = 0.0, lateTime = 0.0;
        double sqErrInt = 0.0, activeTime = 0.0;
        int activeCount = 0;
        int sepCount = 0;

        for (size_t i = firstActive; i <= lastActive; ++i) {
            ++activeCount;
            if (res.exitPressure[i] < config.sepPressureRatio * config.ambPressure) {
                ++sepCount;
            }
            if (i < lastActive) {
                double segDt = res.time[i + 1] - res.time[i];
                double fMid = 0.5 * (res.force[i] + res.force[i + 1]);
                double tm = 0.5 * (res.time[i] + res.time[i + 1]);
                if (tm <= tMid) {
                    earlyInt += fMid * segDt;
                    earlyTime += segDt;
                } else {
                    lateInt += fMid * segDt;
                    lateTime += segDt;
                }
                double diff = fMid - res.avgThrust;
                sqErrInt += diff * diff * segDt;
                activeTime += segDt;
            }
        }

        double fEarly = (earlyTime > 0.0) ? (earlyInt / earlyTime) : res.avgThrust;
        double fLate = (lateTime > 0.0) ? (lateInt / lateTime) : res.avgThrust;
        res.progressivityIndex = (fLate - fEarly) / res.avgThrust;

        double rmsDev = (activeTime > 0.0) ? (std::sqrt(sqErrInt / activeTime) / res.avgThrust) : 0.0;
        res.thrustNeutralityScore = std::clamp(1.0 - rmsDev, 0.0, 1.0);
        res.flowSeparationFraction = (activeCount > 0)
                                         ? (static_cast<double>(sepCount) / static_cast<double>(activeCount))
                                         : 0.0;
    }

    ImpulseClassInfo ic = getImpulseClass(res.totalImpulse, res.avgThrust);
    res.impulseClass = ic.designation + " (" +
                       std::to_string(static_cast<long long>(std::llround(ic.classPercent))) +
                       "% " + std::string(1, ic.letter) + ")";

    // Post-simulation threshold & pressure alerts
    if (res.maxPressure > config.maxPressure) {
        res.alerts.push_back({AlertLevel::Warning, AlertType::Constraint, "Motor",
                              "Peak chamber pressure exceeds maxPressure limit."});
    }
    if (res.peakMassFluxOverall > config.maxMassFlux) {
        res.alerts.push_back({AlertLevel::Warning, AlertType::Constraint, "Motor",
                              "Peak mass flux exceeds maxMassFlux limit."});
    }
    if (res.peakMachOverall > config.maxMachNumber) {
        res.alerts.push_back({AlertLevel::Warning, AlertType::Constraint, "Motor",
                              "Peak core Mach number exceeds maxMachNumber limit."});
    }
    if (res.hoopSafetyFactor > 0.0 && res.hoopSafetyFactor < 1.5) {
        res.alerts.push_back({AlertLevel::Warning, AlertType::Constraint, "Casing",
                              "Hoop stress safety factor is below 1.5."});
    }
    if (res.flowSeparationFraction > config.flowSeparationWarnPercent) {
        res.alerts.push_back({AlertLevel::Warning, AlertType::Constraint, "Nozzle",
                              "Summerfield flow separation occurs for more than the allowed fraction of the burn."});
    }

    {
        auto maxPAlerts = propellant.getPressureAlerts(res.maxPressure);
        res.alerts.insert(res.alerts.end(), maxPAlerts.begin(), maxPAlerts.end());
    }

    // Optional 1-DOF vertical rocket flight simulation
    if (config.enableFlightSim) {
        const double aRef = 0.25 * PI * config.rocketDiameterM * config.rocketDiameterM;
        const double dtFlight = 0.02;
        const double tBurnEnd = res.time.back();

        double ft = 0.0;
        double h = 0.0;
        double v = 0.0;
        bool railExited = false;

        auto flightAccel = [&](double timeS, double altM, double velMS) -> double {
            double thrust = (timeS <= tBurnEnd) ? interpSeries(res.time, res.force, timeS) : 0.0;
            double mProp = (timeS <= tBurnEnd) ? interpSeries(res.time, res.totalMassPropellant, timeS) : 0.0;
            double mass = std::max(0.1, config.rocketDryMassKg + mProp);
            double rho = airDensityUSStd(altM);
            double drag = 0.5 * rho * velMS * std::abs(velMS) * config.rocketCd * aRef;
            double a = (thrust - drag) / mass - G0;
            if (altM <= 0.0 && velMS <= 0.0 && a < 0.0) {
                return 0.0;
            }
            return a;
        };

        constexpr int MAX_FLIGHT_STEPS = 30000; // up to 600 s
        for (int fStep = 0; fStep < MAX_FLIGHT_STEPS; ++fStep) {
            double aCur = flightAccel(ft, h, v);
            res.flightTime.push_back(ft);
            res.flightAltitudeM.push_back(h);
            res.flightVelocityMS.push_back(v);
            res.flightAccelG.push_back(aCur / G0);

            res.apogeeAltitudeM = std::max(res.apogeeAltitudeM, h);
            res.maxVelocityMS = std::max(res.maxVelocityMS, v);
            res.maxAccelG = std::max(res.maxAccelG, aCur / G0);

            if (ft > tBurnEnd && v <= 0.0 && (h > 0.0 || ft > tBurnEnd + 0.5)) {
                break;
            }

            // RK2 midpoint step
            double hMid = std::max(0.0, h + 0.5 * dtFlight * v);
            double vMid = v + 0.5 * dtFlight * aCur;
            if (h <= 0.0 && vMid < 0.0) {
                vMid = 0.0;
            }
            double aMid = flightAccel(ft + 0.5 * dtFlight, hMid, vMid);

            double hNext = h + dtFlight * vMid;
            double vNext = v + dtFlight * aMid;
            if (hNext <= 0.0) {
                hNext = 0.0;
                if (vNext < 0.0) {
                    vNext = 0.0;
                }
            }

            if (!railExited && config.railLengthM > 0.0 && hNext >= config.railLengthM && h < config.railLengthM) {
                double frac = (config.railLengthM - h) / std::max(hNext - h, 1.0e-9);
                res.railExitVelocityMS = v + frac * (vNext - v);
                railExited = true;
            }

            h = hNext;
            v = vNext;
            ft += dtFlight;
        }
    }

    if (progressCb) {
        progressCb(1.0f);
    }

    res.success = true;
    return res;
}

} // namespace hypermotor
