#include "hypermotor/optimizer.hpp"
#include "hypermotor/units.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <iomanip>
#include <limits>
#include <mutex>
#include <numeric>
#include <random>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

namespace hypermotor {

namespace {

template <typename Fn>
void parallelFor(size_t count, Fn&& fn) {
    if (count == 0) {
        return;
    }
    const unsigned int hw = std::thread::hardware_concurrency();
    const int poolCap = std::max(2, static_cast<int>(hw > 0 ? hw : 4));
    const int numThreads = std::min<int>(poolCap, static_cast<int>(count));
    if (numThreads <= 1) {
        for (size_t i = 0; i < count; ++i) {
            fn(i);
        }
        return;
    }

    std::atomic<size_t> nextIdx{0};
    std::vector<std::thread> workers;
    workers.reserve(static_cast<size_t>(numThreads));
    for (int t = 0; t < numThreads; ++t) {
        workers.emplace_back([&]() {
            for (;;) {
                const size_t i = nextIdx.fetch_add(1, std::memory_order_relaxed);
                if (i >= count) {
                    break;
                }
                fn(i);
            }
        });
    }
    for (auto& w : workers) {
        w.join();
    }
}

Motor cloneMotorFresh(const Motor& src) {
    Motor copy;
    copy.name = src.name;
    copy.propellant = src.propellant;
    copy.nozzle = src.nozzle;
    copy.config = src.config;
    copy.grains.clear();
    copy.grains.reserve(src.grains.size());
    for (const auto& g : src.grains) {
        copy.grains.emplace_back(g.params);
    }
    return copy;
}

double clamp01(double v) {
    if (!std::isfinite(v)) {
        return 0.5;
    }
    return std::clamp(v, 0.0, 1.0);
}

int discreteIndexFromUnit(double u, size_t count) {
    if (count <= 1) {
        return 0;
    }
    const double c = clamp01(u);
    const int idx = static_cast<int>(std::floor(c * static_cast<double>(count)));
    return std::clamp(idx, 0, static_cast<int>(count) - 1);
}

struct SearchSchema {
    // Indices into u[0..D-1], or -1 if fixed/not searched
    int diameterIdx = -1;
    int grainLengthIdx = -1;
    int grainCountIdx = -1;
    int coreDiameterIdx = -1;
    int finCountIdx = -1;
    int finLengthIdx = -1;
    int finWidthIdx = -1;
    int starPointsIdx = -1;
    int pointLengthIdx = -1;
    int pointWidthIdx = -1;
    int coreOffsetIdx = -1;
    int throatDiameterIdx = -1;
    int expansionRatioIdx = -1;
    int divAngleIdx = -1;

    int continuousDim = 0;

    int propSlotIdx = -1;
    int grainTypeSlotIdx = -1;
    int inhibitedEndsSlotIdx = -1;

    int totalDim = 0;
};

SearchSchema buildSearchSchema(const OptimizerSettings& settings) {
    SearchSchema s;
    auto reg = [&](const ParamBound& b) -> int {
        if (b.enabled && b.maxVal > b.minVal) {
            return s.totalDim++;
        }
        return -1;
    };

    s.diameterIdx = reg(settings.diameter);
    s.grainLengthIdx = reg(settings.grainLength);
    s.grainCountIdx = reg(settings.grainCount);
    s.coreDiameterIdx = reg(settings.coreDiameter);
    s.finCountIdx = reg(settings.finCount);
    s.finLengthIdx = reg(settings.finLength);
    s.finWidthIdx = reg(settings.finWidth);
    s.starPointsIdx = reg(settings.starPoints);
    s.pointLengthIdx = reg(settings.pointLength);
    s.pointWidthIdx = reg(settings.pointWidth);
    s.coreOffsetIdx = reg(settings.coreOffset);
    s.throatDiameterIdx = reg(settings.throatDiameter);
    s.expansionRatioIdx = reg(settings.expansionRatio);
    s.divAngleIdx = reg(settings.divAngle);

    s.continuousDim = s.totalDim;

    if (settings.candidatePropellantIndices.size() > 1) {
        s.propSlotIdx = s.totalDim++;
    }
    if (settings.candidateGrainTypes.size() > 1) {
        s.grainTypeSlotIdx = s.totalDim++;
    }
    if (settings.candidateInhibitedEnds.size() > 1) {
        s.inhibitedEndsSlotIdx = s.totalDim++;
    }
    return s;
}

double resolveBound(const ParamBound& b, int idx, const std::vector<double>& u) {
    if (idx >= 0 && static_cast<size_t>(idx) < u.size()) {
        const double t = clamp01(u[static_cast<size_t>(idx)]);
        return b.minVal + t * (b.maxVal - b.minVal);
    }
    return b.fixedVal;
}

Motor decodeVectorToMotor(const Motor& baseMotor,
                          const OptimizerSettings& settings,
                          const SearchSchema& schema,
                          const std::vector<double>& u,
                          int mapDim) {
    Motor m;
    m.name = baseMotor.name;
    m.propellant = baseMotor.propellant;
    m.nozzle = baseMotor.nozzle;
    m.config = baseMotor.config;
    m.config.mapDim = std::max(32, mapDim);
    if (settings.targets.useTargetApogee) {
        m.config.enableFlightSim = true;
    }

    // Propellant selection
    const auto& defaultProps = getDefaultPropellants();
    if (!settings.candidatePropellantIndices.empty() && !defaultProps.empty()) {
        int sel = 0;
        if (schema.propSlotIdx >= 0 && static_cast<size_t>(schema.propSlotIdx) < u.size()) {
            sel = discreteIndexFromUnit(u[static_cast<size_t>(schema.propSlotIdx)],
                                        settings.candidatePropellantIndices.size());
        }
        const int propIdx = settings.candidatePropellantIndices[static_cast<size_t>(sel)];
        if (propIdx >= 0 && static_cast<size_t>(propIdx) < defaultProps.size()) {
            m.propellant = defaultProps[static_cast<size_t>(propIdx)];
        }
    }

    // Template grain params
    GrainParams gp;
    if (!baseMotor.grains.empty()) {
        gp = baseMotor.grains[0].params;
    }

    // Grain type selection
    if (!settings.candidateGrainTypes.empty()) {
        int sel = 0;
        if (schema.grainTypeSlotIdx >= 0 && static_cast<size_t>(schema.grainTypeSlotIdx) < u.size()) {
            sel = discreteIndexFromUnit(u[static_cast<size_t>(schema.grainTypeSlotIdx)],
                                        settings.candidateGrainTypes.size());
        }
        gp.type = settings.candidateGrainTypes[static_cast<size_t>(sel)];
    }

    // Inhibited ends selection
    if (!settings.candidateInhibitedEnds.empty()) {
        int sel = 0;
        if (schema.inhibitedEndsSlotIdx >= 0 && static_cast<size_t>(schema.inhibitedEndsSlotIdx) < u.size()) {
            sel = discreteIndexFromUnit(u[static_cast<size_t>(schema.inhibitedEndsSlotIdx)],
                                        settings.candidateInhibitedEnds.size());
        }
        gp.inhibitedEnds = settings.candidateInhibitedEnds[static_cast<size_t>(sel)];
    }

    // Continuous geometry parameters
    const double rawDia = resolveBound(settings.diameter, schema.diameterIdx, u);
    const double rawLen = resolveBound(settings.grainLength, schema.grainLengthIdx, u);
    const double rawCount = resolveBound(settings.grainCount, schema.grainCountIdx, u);
    const double rawCore = resolveBound(settings.coreDiameter, schema.coreDiameterIdx, u);
    const double rawFinCount = resolveBound(settings.finCount, schema.finCountIdx, u);
    const double rawFinLen = resolveBound(settings.finLength, schema.finLengthIdx, u);
    const double rawFinWidth = resolveBound(settings.finWidth, schema.finWidthIdx, u);
    const double rawStarPts = resolveBound(settings.starPoints, schema.starPointsIdx, u);
    const double rawPtLen = resolveBound(settings.pointLength, schema.pointLengthIdx, u);
    const double rawPtWidth = resolveBound(settings.pointWidth, schema.pointWidthIdx, u);
    const double rawCoreOffset = resolveBound(settings.coreOffset, schema.coreOffsetIdx, u);
    const double rawThroat = resolveBound(settings.throatDiameter, schema.throatDiameterIdx, u);
    const double rawExpRatio = resolveBound(settings.expansionRatio, schema.expansionRatioIdx, u);
    const double rawDivAngle = resolveBound(settings.divAngle, schema.divAngleIdx, u);

    const double diameter = std::max(0.012, rawDia);
    const double radius = 0.5 * diameter;
    const double grainLen = std::max(0.010, rawLen);
    const int grainCount = std::max(1, static_cast<int>(std::llround(rawCount)));
    const double coreDia = std::clamp(rawCore, std::min(0.004, diameter * 0.15), diameter * 0.85);

    gp.diameter = diameter;
    gp.length = grainLen;
    gp.coreDiameter = coreDia;

    gp.numFins = std::max(2, static_cast<int>(std::llround(rawFinCount)));
    const double maxFinReach = std::max(0.002, radius * 0.92 - 0.5 * coreDia);
    gp.finLength = std::clamp(rawFinLen, 0.001, maxFinReach);
    gp.finWidth = std::clamp(rawFinWidth, 0.002, std::max(0.003, 0.55 * coreDia));

    gp.numPoints = std::max(3, static_cast<int>(std::llround(rawStarPts)));
    const double minStarPt = std::min(radius * 0.80, 0.5 * coreDia + 0.002);
    gp.pointLength = std::clamp(rawPtLen, minStarPt, radius * 0.92);
    gp.pointWidth = std::clamp(rawPtWidth, 0.002, radius * 0.60);

    const double maxOffset = std::max(0.001, radius * 0.92 - 0.5 * coreDia);
    gp.coreOffset = std::clamp(rawCoreOffset, 0.0, maxOffset);

    // Keep specialized grain dimensions safely bounded when diameter/core changes
    gp.rodDiameter = std::clamp(gp.rodDiameter, 0.003, std::max(0.004, coreDia * 0.80));
    gp.forwardCoreDiameter = std::clamp(coreDia, std::min(0.004, diameter * 0.15), diameter * 0.85);
    gp.aftCoreDiameter = std::clamp(std::max(gp.aftCoreDiameter, gp.forwardCoreDiameter * 1.15),
                                    gp.forwardCoreDiameter, diameter * 0.90);
    gp.slotWidth = std::clamp(gp.slotWidth, 0.002, radius * 0.60);
    gp.slotLength = std::clamp(gp.slotLength, 0.004, radius * 0.90);
    gp.spokeLength2 = std::clamp(gp.spokeLength2, 0.002, maxFinReach);
    gp.spokeWidth2 = std::clamp(gp.spokeWidth2, 0.002, std::max(0.003, 0.45 * coreDia));

    m.grains.clear();
    m.grains.reserve(static_cast<size_t>(grainCount));
    for (int i = 0; i < grainCount; ++i) {
        m.grains.emplace_back(gp);
    }

    // Nozzle parameters
    const double throat = std::max(0.003, rawThroat);
    const double expRatio = std::max(1.2, rawExpRatio);
    m.nozzle.throat = throat;
    m.nozzle.exit = throat * std::sqrt(expRatio);
    m.nozzle.divAngle = std::clamp(rawDivAngle, 5.0, 35.0);
    m.nozzle.throatLength = 0.35 * throat;

    return m;
}

void scoreCandidate(CandidateSolution& cand, const OptimizationTargets& targets) {
    const SimResult& res = cand.result;
    const Motor& m = cand.motor;

    if (!res.success || res.burnTime <= 1e-6 || res.totalImpulse <= 1e-6 ||
        !std::isfinite(res.totalImpulse) || !std::isfinite(res.maxPressure)) {
        cand.objectiveCost = 1e6;
        cand.constraintPenalty = 1e6;
        cand.totalScore = 2e6;
        cand.feasible = false;
        return;
    }

    double cost = 0.0;

    if (targets.useTargetImpulse) {
        const double denom = std::max(1.0, targets.targetImpulseNs);
        const double rel = (res.totalImpulse - targets.targetImpulseNs) / denom;
        cost += targets.weightImpulse * (rel * rel * 100.0);
    }

    if (targets.useTargetBurnTime) {
        const double denom = std::max(0.05, targets.targetBurnTimeS);
        const double rel = (res.burnTime - targets.targetBurnTimeS) / denom;
        cost += targets.weightBurnTime * (rel * rel * 100.0);
    }

    if (targets.useTargetAvgThrust) {
        const double denom = std::max(1.0, targets.targetAvgThrustN);
        const double rel = (res.avgThrust - targets.targetAvgThrustN) / denom;
        cost += targets.weightAvgThrust * (rel * rel * 100.0);
    }

    if (targets.useTargetPeakThrust) {
        const double denom = std::max(1.0, targets.targetPeakThrustN);
        const double rel = (res.maxThrust - targets.targetPeakThrustN) / denom;
        cost += targets.weightPeakThrust * (rel * rel * 100.0);
    }

    if (targets.useTargetApogee) {
        const double denom = std::max(1.0, targets.targetApogeeM);
        const double rel = (res.apogeeAltitudeM - targets.targetApogeeM) / denom;
        cost += targets.weightApogee * (rel * rel * 100.0);
    }

    switch (targets.profileGoal) {
        case ThrustProfileGoal::Any:
            break;
        case ThrustProfileGoal::NeutralFlat: {
            const double neutErr = std::max(0.0, 1.0 - res.thrustNeutralityScore);
            cost += targets.weightProfile *
                    (neutErr * neutErr * 100.0 + std::abs(res.progressivityIndex) * 4.0);
            break;
        }
        case ThrustProfileGoal::Progressive: {
            if (res.progressivityIndex < 0.25) {
                const double d = 0.25 - res.progressivityIndex;
                cost += targets.weightProfile * (d * d * 40.0);
            }
            break;
        }
        case ThrustProfileGoal::Regressive: {
            if (res.progressivityIndex > -0.25) {
                const double d = res.progressivityIndex + 0.25;
                cost += targets.weightProfile * (d * d * 40.0);
            }
            break;
        }
        case ThrustProfileGoal::MaximizeIsp: {
            const double ispGap = std::max(0.0, (280.0 - res.specificImpulse) / 280.0);
            cost += targets.weightProfile * (ispGap * ispGap * 25.0);
            break;
        }
    }

    double penalty = 0.0;
    auto addViolation = [&](double excessRatio) {
        if (excessRatio > 0.0) {
            penalty += 10.0 + 1000.0 * (excessRatio + excessRatio * excessRatio);
        }
    };

    if (targets.maxPressurePa > 0.0 && res.maxPressure > targets.maxPressurePa) {
        addViolation((res.maxPressure - targets.maxPressurePa) / targets.maxPressurePa);
    }

    const double motorLen = (res.totalMotorLength > 0.0)
                                ? res.totalMotorLength
                                : (res.propellantLength +
                                   m.nozzle.getTotalLength(res.maxPropellantDiameter));
    if (targets.maxLengthM > 0.0 && motorLen > targets.maxLengthM) {
        addViolation((motorLen - targets.maxLengthM) / targets.maxLengthM);
    }

    const double motorDia =
        (res.maxPropellantDiameter > 0.0)
            ? res.maxPropellantDiameter
            : (m.grains.empty() ? 0.0 : m.grains[0].params.diameter);
    if (targets.maxDiameterM > 0.0 && motorDia > targets.maxDiameterM) {
        addViolation((motorDia - targets.maxDiameterM) / targets.maxDiameterM);
    }

    if (targets.maxPropellantMassKg > 0.0 && res.propellantMass > targets.maxPropellantMassKg) {
        addViolation((res.propellantMass - targets.maxPropellantMassKg) / targets.maxPropellantMassKg);
    }

    if (targets.maxMach > 0.0 && res.peakMachOverall > targets.maxMach) {
        addViolation((res.peakMachOverall - targets.maxMach) / targets.maxMach);
    }

    if (targets.minPortThroat > 0.0 && res.portToThroatRatio >= 0.0 &&
        res.portToThroatRatio < targets.minPortThroat) {
        addViolation((targets.minPortThroat - res.portToThroatRatio) / targets.minPortThroat);
    }

    if (targets.minHoopSafetyFactor > 0.0 && res.hoopSafetyFactor < targets.minHoopSafetyFactor) {
        addViolation((targets.minHoopSafetyFactor - res.hoopSafetyFactor) / targets.minHoopSafetyFactor);
    }

    if (targets.requireNoFlowSeparation && res.flowSeparationFraction > 1e-4) {
        addViolation(res.flowSeparationFraction);
    }

    cand.objectiveCost = cost;
    cand.constraintPenalty = penalty;
    cand.totalScore = cost + penalty;
    cand.feasible = (penalty == 0.0);
}

std::string buildRationale(const CandidateSolution& cand, const OptimizationTargets& targets) {
    const Motor& m = cand.motor;
    const SimResult& r = cand.result;

    std::string propName = m.propellant.name;
    if (propName.size() > 24) {
        propName = propName.substr(0, 21) + "...";
    }
    const int nSeg = static_cast<int>(m.grains.size());
    const std::string gType =
        m.grains.empty() ? "None" : grainTypeToString(m.grains[0].params.type);

    std::ostringstream oss;
    oss << propName << " " << nSeg << "-seg " << gType;

    if (!r.success || r.burnTime <= 1e-6) {
        oss << " | Simulation failed";
        return oss.str();
    }

    oss << std::fixed;
    oss << " | Imp: " << static_cast<int>(std::llround(r.totalImpulse)) << " Ns";
    if (targets.useTargetImpulse && targets.targetImpulseNs > 0.0) {
        const double pct =
            100.0 * (r.totalImpulse - targets.targetImpulseNs) / targets.targetImpulseNs;
        oss << " (" << std::showpos << std::setprecision(1) << pct << "%" << std::noshowpos << ")";
    }

    if (targets.useTargetBurnTime) {
        oss << " | Burn: " << std::setprecision(2) << r.burnTime << "s";
    }
    if (targets.useTargetApogee) {
        oss << " | Apogee: " << static_cast<int>(std::llround(r.apogeeAltitudeM)) << " m";
    }

    oss << " | Peak P: " << std::setprecision(1) << paToMPa(r.maxPressure) << " MPa";

    if (targets.profileGoal == ThrustProfileGoal::MaximizeIsp) {
        oss << " | Isp: " << std::setprecision(1) << r.specificImpulse << "s";
    } else if (targets.profileGoal == ThrustProfileGoal::Progressive ||
               targets.profileGoal == ThrustProfileGoal::Regressive) {
        oss << " | Prog: " << std::showpos << static_cast<int>(std::llround(r.progressivityIndex * 100.0))
            << "%" << std::noshowpos;
    } else {
        const int neutPct = std::clamp(static_cast<int>(std::llround(r.thrustNeutralityScore * 100.0)), 0, 100);
        oss << " | Neutrality: " << neutPct << "%";
    }

    oss << " | SF: " << std::setprecision(1) << r.hoopSafetyFactor << "x";

    if (!cand.feasible) {
        const double motorLen =
            (r.totalMotorLength > 0.0)
                ? r.totalMotorLength
                : (r.propellantLength + m.nozzle.getTotalLength(r.maxPropellantDiameter));
        const double motorDia =
            (r.maxPropellantDiameter > 0.0)
                ? r.maxPropellantDiameter
                : (m.grains.empty() ? 0.0 : m.grains[0].params.diameter);
        std::vector<std::string> viol;
        if (targets.maxPressurePa > 0.0 && r.maxPressure > targets.maxPressurePa) {
            viol.emplace_back("Overpressure");
        }
        if (targets.maxLengthM > 0.0 && motorLen > targets.maxLengthM) {
            viol.emplace_back("Length");
        }
        if (targets.maxDiameterM > 0.0 && motorDia > targets.maxDiameterM) {
            viol.emplace_back("Diameter");
        }
        if (targets.maxPropellantMassKg > 0.0 && r.propellantMass > targets.maxPropellantMassKg) {
            viol.emplace_back("PropMass");
        }
        if (targets.maxMach > 0.0 && r.peakMachOverall > targets.maxMach) {
            viol.emplace_back("Mach");
        }
        if (targets.minPortThroat > 0.0 && r.portToThroatRatio >= 0.0 &&
            r.portToThroatRatio < targets.minPortThroat) {
            viol.emplace_back("Port/Throat");
        }
        if (targets.minHoopSafetyFactor > 0.0 && r.hoopSafetyFactor < targets.minHoopSafetyFactor) {
            viol.emplace_back("LowSF");
        }
        if (targets.requireNoFlowSeparation && r.flowSeparationFraction > 1e-4) {
            viol.emplace_back("FlowSep");
        }
        if (!viol.empty()) {
            oss << " | Limit: ";
            for (size_t i = 0; i < viol.size(); ++i) {
                if (i > 0) oss << ",";
                oss << viol[i];
            }
        }
    }

    return oss.str();
}

struct EvaluatedIndiv {
    std::vector<double> u;
    CandidateSolution sol;
};

bool isBetterCandidate(const CandidateSolution& a, const CandidateSolution& b) {
    if (a.feasible != b.feasible) {
        return a.feasible;
    }
    return a.totalScore < b.totalScore;
}

bool isNearDuplicate(const Motor& a, const Motor& b) {
    if (a.propellant.name != b.propellant.name) {
        return false;
    }
    if (a.grains.size() != b.grains.size()) {
        return false;
    }
    if (!a.grains.empty() && !b.grains.empty()) {
        const auto& ga = a.grains[0].params;
        const auto& gb = b.grains[0].params;
        if (ga.type != gb.type || ga.inhibitedEnds != gb.inhibitedEnds) {
            return false;
        }
        if (std::abs(ga.diameter - gb.diameter) > 0.003) {
            return false;
        }
        if (std::abs(ga.length - gb.length) > 0.004) {
            return false;
        }
        if (std::abs(ga.coreDiameter - gb.coreDiameter) > 0.002) {
            return false;
        }
        if ((ga.type == GrainType::Finocyl || ga.type == GrainType::WagonWheel) &&
            (ga.numFins != gb.numFins || std::abs(ga.finLength - gb.finLength) > 0.0015)) {
            return false;
        }
        if (ga.type == GrainType::Star &&
            (ga.numPoints != gb.numPoints || std::abs(ga.pointLength - gb.pointLength) > 0.0015)) {
            return false;
        }
        if (ga.type == GrainType::MoonBurner &&
            std::abs(ga.coreOffset - gb.coreOffset) > 0.0015) {
            return false;
        }
    }
    if (std::abs(a.nozzle.throat - b.nozzle.throat) > 0.001) {
        return false;
    }
    const double epsA = a.nozzle.expansionRatio();
    const double epsB = b.nozzle.expansionRatio();
    if (std::abs(epsA - epsB) > 0.4) {
        return false;
    }
    return true;
}

EvaluatedIndiv evaluateVector(const Motor& baseMotor,
                              const OptimizerSettings& settings,
                              const SearchSchema& schema,
                              const std::vector<double>& u,
                              int mapDim,
                              std::atomic<int>& simCounter) {
    EvaluatedIndiv ev;
    ev.u = u;
    ev.sol.motor = decodeVectorToMotor(baseMotor, settings, schema, u, mapDim);
    ev.sol.result = ev.sol.motor.runSimulation();
    simCounter.fetch_add(1, std::memory_order_relaxed);
    scoreCandidate(ev.sol, settings.targets);
    return ev;
}

void applySweepParamToMotor(Motor& m, SweepParameter p, double val) {
    switch (p) {
        case SweepParameter::GrainCount: {
            const int targetCount = std::max(1, static_cast<int>(std::llround(val)));
            GrainParams tmpl;
            if (!m.grains.empty()) {
                tmpl = m.grains[0].params;
            }
            m.grains.clear();
            m.grains.reserve(static_cast<size_t>(targetCount));
            for (int i = 0; i < targetCount; ++i) {
                m.grains.emplace_back(tmpl);
            }
            break;
        }
        case SweepParameter::GrainDiameter: {
            const double d = std::max(0.010, val);
            for (auto& g : m.grains) {
                g.params.diameter = d;
                g.params.coreDiameter = std::min(g.params.coreDiameter, d * 0.90);
            }
            break;
        }
        case SweepParameter::GrainLength: {
            const double len = std::max(0.005, val);
            for (auto& g : m.grains) {
                g.params.length = len;
            }
            break;
        }
        case SweepParameter::CoreDiameter: {
            for (auto& g : m.grains) {
                const double c = std::clamp(val, 0.002, g.params.diameter * 0.92);
                g.params.coreDiameter = c;
                if (g.params.type == GrainType::Conical) {
                    g.params.forwardCoreDiameter = c;
                }
            }
            break;
        }
        case SweepParameter::FinLength: {
            for (auto& g : m.grains) {
                const double maxLen = std::max(0.002, 0.5 * g.params.diameter * 0.94 - 0.5 * g.params.coreDiameter);
                g.params.finLength = std::clamp(val, 0.001, maxLen);
            }
            break;
        }
        case SweepParameter::ThroatDiameter: {
            m.nozzle.throat = std::max(0.002, val);
            m.nozzle.exit = std::max(m.nozzle.exit, m.nozzle.throat * 1.05);
            break;
        }
        case SweepParameter::ExpansionRatio: {
            const double eps = std::max(1.05, val);
            m.nozzle.exit = m.nozzle.throat * std::sqrt(eps);
            break;
        }
    }
}

double quantileSorted(const std::vector<double>& sorted, double q) {
    if (sorted.empty()) {
        return 0.0;
    }
    if (sorted.size() == 1) {
        return sorted[0];
    }
    const double pos = std::clamp(q, 0.0, 1.0) * static_cast<double>(sorted.size() - 1);
    const size_t lo = static_cast<size_t>(std::floor(pos));
    const size_t hi = std::min(sorted.size() - 1, lo + 1);
    const double frac = pos - static_cast<double>(lo);
    return sorted[lo] * (1.0 - frac) + sorted[hi] * frac;
}

void computeMeanStd(const std::vector<double>& vals, double& meanOut, double& stdOut) {
    if (vals.empty()) {
        meanOut = 0.0;
        stdOut = 0.0;
        return;
    }
    const double sum = std::accumulate(vals.begin(), vals.end(), 0.0);
    meanOut = sum / static_cast<double>(vals.size());
    if (vals.size() < 2) {
        stdOut = 0.0;
        return;
    }
    double sq = 0.0;
    for (double v : vals) {
        const double d = v - meanOut;
        sq += d * d;
    }
    stdOut = std::sqrt(sq / static_cast<double>(vals.size() - 1));
}

double interpolateSeriesAtTime(const std::vector<double>& times,
                               const std::vector<double>& values,
                               double t,
                               double postBurnValue) {
    if (times.empty() || values.empty()) {
        return postBurnValue;
    }
    if (t <= times.front()) {
        return values.front();
    }
    if (t >= times.back()) {
        return postBurnValue;
    }
    auto it = std::lower_bound(times.begin(), times.end(), t);
    const size_t idxHi = static_cast<size_t>(std::distance(times.begin(), it));
    if (idxHi == 0) {
        return values.front();
    }
    const size_t idxLo = idxHi - 1;
    const double t0 = times[idxLo];
    const double t1 = times[idxHi];
    const double dt = t1 - t0;
    if (dt <= 1e-12) {
        return values[idxLo];
    }
    const double alpha = (t - t0) / dt;
    return values[idxLo] * (1.0 - alpha) + values[idxHi] * alpha;
}

} // namespace

std::string sweepParameterName(SweepParameter p) {
    switch (p) {
        case SweepParameter::ThroatDiameter: return "Throat Diameter";
        case SweepParameter::CoreDiameter:   return "Core Diameter";
        case SweepParameter::GrainLength:    return "Grain Length";
        case SweepParameter::GrainCount:     return "Grain Count";
        case SweepParameter::ExpansionRatio: return "Expansion Ratio";
        case SweepParameter::FinLength:      return "Fin Length";
        case SweepParameter::GrainDiameter:  return "Grain Diameter";
    }
    return "Parameter";
}

OptimizationReport runMultiObjectiveOptimization(
    const Motor& baseMotor,
    const OptimizerSettings& settings,
    const ProgressCallback& progressCb) {

    const auto tStart = std::chrono::steady_clock::now();
    OptimizationReport report;

    const SearchSchema schema = buildSearchSchema(settings);
    const int D = schema.totalDim;
    const int popSize = std::max(4, settings.populationSize);
    const int generations = std::max(0, settings.generations);
    const int screenDim = std::max(48, settings.screenMapDim);
    const int finalDim = std::max(screenDim, settings.finalMapDim);

    std::atomic<int> totalSims{0};
    bool cancelled = false;

    auto reportProgress = [&](float p, const std::string& msg) -> bool {
        if (!progressCb) {
            return true;
        }
        return progressCb(std::clamp(p, 0.0f, 1.0f), msg);
    };

    // Degenerate 0-D case: evaluate single fixed configuration at finalMapDim
    if (D == 0) {
        std::vector<double> emptyU;
        EvaluatedIndiv single = evaluateVector(baseMotor, settings, schema, emptyU, finalDim, totalSims);
        single.sol.rationale = buildRationale(single.sol, settings.targets);
        report.topCandidates.push_back(std::move(single.sol));
        report.convergenceBestCost.push_back(report.topCandidates[0].totalScore);
        report.totalSimulations = totalSims.load();
        const auto tEnd = std::chrono::steady_clock::now();
        report.elapsedMs = std::chrono::duration<double, std::milli>(tEnd - tStart).count();
        report.simsPerSecond = (report.elapsedMs > 0.0)
                                   ? (static_cast<double>(report.totalSimulations) * 1000.0 / report.elapsedMs)
                                   : 0.0;
        reportProgress(1.0f, "Optimization complete");
        return report;
    }

    std::mt19937_64 rng(settings.seed);
    std::uniform_real_distribution<double> uni01(0.0, 1.0);

    // Phase 1: Stratified Latin Hypercube Sampling (LHS)
    if (!reportProgress(0.02f, "Phase 1/4: Stratified LHS initialization...")) {
        cancelled = true;
    }

    std::vector<std::vector<double>> lhsVectors(
        static_cast<size_t>(popSize), std::vector<double>(static_cast<size_t>(D), 0.5));

    if (!cancelled) {
        std::vector<int> perm(static_cast<size_t>(popSize));
        std::iota(perm.begin(), perm.end(), 0);
        for (int d = 0; d < D; ++d) {
            std::shuffle(perm.begin(), perm.end(), rng);
            for (int i = 0; i < popSize; ++i) {
                const double stratum = static_cast<double>(perm[static_cast<size_t>(i)]);
                lhsVectors[static_cast<size_t>(i)][static_cast<size_t>(d)] =
                    (stratum + uni01(rng)) / static_cast<double>(popSize);
            }
        }
    }

    std::vector<EvaluatedIndiv> population(static_cast<size_t>(popSize));
    if (!cancelled) {
        parallelFor(static_cast<size_t>(popSize), [&](size_t i) {
            population[i] = evaluateVector(baseMotor, settings, schema, lhsVectors[i], screenDim, totalSims);
        });
    }

    std::vector<EvaluatedIndiv> archive;
    archive.reserve(static_cast<size_t>(popSize * (generations + 2)));
    for (const auto& ind : population) {
        if (!ind.u.empty()) {
            archive.push_back(ind);
        }
    }

    auto findBestIndex = [&](const std::vector<EvaluatedIndiv>& pop) -> size_t {
        size_t bestIdx = 0;
        for (size_t i = 1; i < pop.size(); ++i) {
            if (isBetterCandidate(pop[i].sol, pop[bestIdx].sol)) {
                bestIdx = i;
            }
        }
        return bestIdx;
    };

    if (!cancelled && !population.empty()) {
        const size_t bestIdx = findBestIndex(population);
        report.convergenceBestCost.push_back(population[bestIdx].sol.totalScore);
        if (!reportProgress(0.15f, "Phase 1/4 complete. Starting Differential Evolution...")) {
            cancelled = true;
        }
    }

    // Phase 2: Differential Evolution (DE/current-to-best/1/bin)
    constexpr double kCR = 0.85;
    for (int gen = 0; gen < generations && !cancelled; ++gen) {
        const size_t bestIdx = findBestIndex(population);
        const std::vector<double>& bestU = population[bestIdx].u;

        // Adaptive F in [0.45, 0.85] annealing from exploration to exploitation
        const double progressFrac =
            (generations > 1) ? static_cast<double>(gen) / static_cast<double>(generations - 1) : 1.0;
        const double baseF = 0.85 - 0.40 * progressFrac;

        std::vector<std::vector<double>> trials(static_cast<size_t>(popSize));
        for (int i = 0; i < popSize; ++i) {
            int r1 = i;
            int r2 = i;
            if (popSize >= 3) {
                std::uniform_int_distribution<int> pick(0, popSize - 1);
                do { r1 = pick(rng); } while (r1 == i);
                do { r2 = pick(rng); } while (r2 == i || r2 == r1);
            } else {
                r1 = (i + 1) % popSize;
                r2 = (i + 2) % popSize;
            }

            std::uniform_int_distribution<int> pickDim(0, D - 1);
            const int jRand = pickDim(rng);
            const double jitterF = std::clamp(baseF + (uni01(rng) - 0.5) * 0.10, 0.45, 0.85);

            std::vector<double> trial(static_cast<size_t>(D));
            for (int j = 0; j < D; ++j) {
                const size_t idx = static_cast<size_t>(j);
                const double x_i = population[static_cast<size_t>(i)].u[idx];
                if (uni01(rng) < kCR || j == jRand) {
                    const double x_best = bestU[idx];
                    const double x_r1 = population[static_cast<size_t>(r1)].u[idx];
                    const double x_r2 = population[static_cast<size_t>(r2)].u[idx];
                    double v = x_i + jitterF * (x_best - x_i) + jitterF * (x_r1 - x_r2);
                    // Midpoint boundary repair keeps diversity near bounds
                    if (v < 0.0) {
                        v = 0.5 * x_i;
                    } else if (v > 1.0) {
                        v = 0.5 * (1.0 + x_i);
                    }
                    trial[idx] = clamp01(v);
                } else {
                    trial[idx] = x_i;
                }
            }
            trials[static_cast<size_t>(i)] = std::move(trial);
        }

        std::vector<EvaluatedIndiv> trialEval(static_cast<size_t>(popSize));
        parallelFor(static_cast<size_t>(popSize), [&](size_t i) {
            trialEval[i] = evaluateVector(baseMotor, settings, schema, trials[i], screenDim, totalSims);
        });

        for (int i = 0; i < popSize; ++i) {
            const size_t idx = static_cast<size_t>(i);
            archive.push_back(trialEval[idx]);
            if (isBetterCandidate(trialEval[idx].sol, population[idx].sol)) {
                population[idx] = std::move(trialEval[idx]);
            }
        }

        const size_t newBestIdx = findBestIndex(population);
        report.convergenceBestCost.push_back(population[newBestIdx].sol.totalScore);

        const float frac = 0.15f + 0.60f * static_cast<float>(gen + 1) / static_cast<float>(generations);
        std::ostringstream status;
        status << "Phase 2/4: DE gen " << (gen + 1) << "/" << generations
               << " (best score " << std::fixed << std::setprecision(2)
               << population[newBestIdx].sol.totalScore << ")";
        if (!reportProgress(frac, status.str())) {
            cancelled = true;
            break;
        }
    }

    // Phase 3: Coordinate Pattern / Hooke-Jeeves Local Polish around top 3 distinct candidates
    if (!cancelled && schema.continuousDim > 0 && !archive.empty()) {
        if (!reportProgress(0.76f, "Phase 3/4: Local polish around top 3 candidates...")) {
            cancelled = true;
        }

        std::vector<size_t> order(archive.size());
        std::iota(order.begin(), order.end(), 0);
        std::sort(order.begin(), order.end(), [&](size_t a, size_t b) {
            return isBetterCandidate(archive[a].sol, archive[b].sol);
        });

        std::vector<EvaluatedIndiv> seeds;
        for (size_t idx : order) {
            bool dup = false;
            for (const auto& s : seeds) {
                if (isNearDuplicate(archive[idx].sol.motor, s.sol.motor)) {
                    dup = true;
                    break;
                }
            }
            if (!dup) {
                seeds.push_back(archive[idx]);
                if (seeds.size() >= 3) {
                    break;
                }
            }
        }

        const int Dc = schema.continuousDim;
        for (size_t sIdx = 0; sIdx < seeds.size() && !cancelled; ++sIdx) {
            EvaluatedIndiv current = seeds[sIdx];
            double step = 0.06;

            for (int iter = 0; iter < 5 && step >= 0.005 && !cancelled; ++iter) {
                std::vector<std::vector<double>> probes;
                probes.reserve(static_cast<size_t>(2 * Dc));
                for (int d = 0; d < Dc; ++d) {
                    for (int dir : {-1, 1}) {
                        std::vector<double> p = current.u;
                        const double candVal = p[static_cast<size_t>(d)] + static_cast<double>(dir) * step;
                        if (candVal >= 0.0 && candVal <= 1.0) {
                            p[static_cast<size_t>(d)] = candVal;
                            probes.push_back(std::move(p));
                        } else {
                            const double clamped = clamp01(candVal);
                            if (std::abs(clamped - p[static_cast<size_t>(d)]) > 1e-6) {
                                p[static_cast<size_t>(d)] = clamped;
                                probes.push_back(std::move(p));
                            }
                        }
                    }
                }

                if (probes.empty()) {
                    break;
                }

                std::vector<EvaluatedIndiv> probeEval(probes.size());
                parallelFor(probes.size(), [&](size_t i) {
                    probeEval[i] = evaluateVector(baseMotor, settings, schema, probes[i], screenDim, totalSims);
                });

                size_t bestProbeIdx = 0;
                for (size_t i = 0; i < probeEval.size(); ++i) {
                    archive.push_back(probeEval[i]);
                    if (isBetterCandidate(probeEval[i].sol, probeEval[bestProbeIdx].sol)) {
                        bestProbeIdx = i;
                    }
                }

                if (isBetterCandidate(probeEval[bestProbeIdx].sol, current.sol)) {
                    // Exploratory pattern step along improving direction
                    std::vector<double> jumpU = current.u;
                    for (int d = 0; d < Dc; ++d) {
                        const size_t idx = static_cast<size_t>(d);
                        jumpU[idx] = clamp01(2.0 * probeEval[bestProbeIdx].u[idx] - current.u[idx]);
                    }
                    EvaluatedIndiv jumpEval =
                        evaluateVector(baseMotor, settings, schema, jumpU, screenDim, totalSims);
                    archive.push_back(jumpEval);
                    if (isBetterCandidate(jumpEval.sol, probeEval[bestProbeIdx].sol)) {
                        current = std::move(jumpEval);
                    } else {
                        current = std::move(probeEval[bestProbeIdx]);
                    }
                } else {
                    step *= 0.5;
                }
            }

            const float frac = 0.76f + 0.12f * static_cast<float>(sIdx + 1) /
                                           static_cast<float>(std::max<size_t>(1, seeds.size()));
            if (!reportProgress(frac, "Phase 3/4: Local polish complete for candidate " +
                                          std::to_string(sIdx + 1) + "...")) {
                cancelled = true;
            }
        }
    }

    // Phase 4: Deduplicate & re-evaluate top distinct candidates at full finalMapDim
    if (!archive.empty()) {
        reportProgress(0.90f, "Phase 4/4: High-resolution verification of top candidates...");

        std::vector<size_t> order(archive.size());
        std::iota(order.begin(), order.end(), 0);
        std::sort(order.begin(), order.end(), [&](size_t a, size_t b) {
            return isBetterCandidate(archive[a].sol, archive[b].sol);
        });

        const size_t wantK = static_cast<size_t>(std::max(1, settings.topK));
        std::vector<EvaluatedIndiv> shortlisted;
        shortlisted.reserve(wantK);

        for (size_t idx : order) {
            bool dup = false;
            for (const auto& s : shortlisted) {
                if (isNearDuplicate(archive[idx].sol.motor, s.sol.motor)) {
                    dup = true;
                    break;
                }
            }
            if (!dup) {
                shortlisted.push_back(archive[idx]);
                if (shortlisted.size() >= wantK) {
                    break;
                }
            }
        }

        std::vector<CandidateSolution> finalCandidates(shortlisted.size());
        parallelFor(shortlisted.size(), [&](size_t i) {
            EvaluatedIndiv hiRes = evaluateVector(
                baseMotor, settings, schema, shortlisted[i].u, finalDim, totalSims);
            hiRes.sol.rationale = buildRationale(hiRes.sol, settings.targets);
            finalCandidates[i] = std::move(hiRes.sol);
        });

        std::sort(finalCandidates.begin(), finalCandidates.end(),
                  [](const CandidateSolution& a, const CandidateSolution& b) {
                      return isBetterCandidate(a, b);
                  });

        if (!finalCandidates.empty()) {
            report.convergenceBestCost.push_back(finalCandidates[0].totalScore);
        }
        report.topCandidates = std::move(finalCandidates);
    }

    report.totalSimulations = totalSims.load();
    const auto tEnd = std::chrono::steady_clock::now();
    report.elapsedMs = std::chrono::duration<double, std::milli>(tEnd - tStart).count();
    report.simsPerSecond = (report.elapsedMs > 0.0)
                               ? (static_cast<double>(report.totalSimulations) * 1000.0 / report.elapsedMs)
                               : 0.0;
    reportProgress(1.0f, cancelled ? "Optimization stopped by user" : "Optimization complete");
    return report;
}

SweepResult2D runParametricSweep2D(
    const Motor& baseMotor,
    const SweepAxis& axisX,
    const SweepAxis& axisY,
    const ProgressCallback& progressCb) {

    const auto tStart = std::chrono::steady_clock::now();

    SweepResult2D out;
    out.axisX = axisX;
    out.axisY = axisY;
    const int nx = std::max(1, axisX.steps);
    const int ny = std::max(1, axisY.steps);
    out.axisX.steps = nx;
    out.axisY.steps = ny;

    out.xValues.resize(static_cast<size_t>(nx));
    out.yValues.resize(static_cast<size_t>(ny));
    for (int i = 0; i < nx; ++i) {
        const double t = (nx > 1) ? static_cast<double>(i) / static_cast<double>(nx - 1) : 0.0;
        out.xValues[static_cast<size_t>(i)] = axisX.minVal + t * (axisX.maxVal - axisX.minVal);
    }
    for (int j = 0; j < ny; ++j) {
        const double t = (ny > 1) ? static_cast<double>(j) / static_cast<double>(ny - 1) : 0.0;
        out.yValues[static_cast<size_t>(j)] = axisY.minVal + t * (axisY.maxVal - axisY.minVal);
    }

    const size_t total = static_cast<size_t>(nx) * static_cast<size_t>(ny);
    out.totalImpulse.assign(total, 0.0);
    out.maxPressureMPa.assign(total, 0.0);
    out.burnTime.assign(total, 0.0);
    out.specificImpulse.assign(total, 0.0);
    out.portToThroat.assign(total, 0.0);
    out.feasibleMask.assign(total, 0);

    std::atomic<size_t> completed{0};
    std::atomic<bool> cancelled{false};
    std::mutex cbMutex;

    parallelFor(total, [&](size_t idx) {
        if (cancelled.load(std::memory_order_relaxed)) {
            return;
        }

        const size_t ix = idx % static_cast<size_t>(nx);
        const size_t iy = idx / static_cast<size_t>(nx);
        const double vx = out.xValues[ix];
        const double vy = out.yValues[iy];

        Motor m = cloneMotorFresh(baseMotor);

        // Apply GrainCount first so resized grains receive subsequent geometry edits,
        // and apply ExpansionRatio after ThroatDiameter so exit = throat * sqrt(eps) holds regardless of axis order.
        if (axisX.param == SweepParameter::GrainCount) {
            applySweepParamToMotor(m, axisX.param, vx);
            applySweepParamToMotor(m, axisY.param, vy);
        } else if (axisY.param == SweepParameter::GrainCount) {
            applySweepParamToMotor(m, axisY.param, vy);
            applySweepParamToMotor(m, axisX.param, vx);
        } else if (axisX.param == SweepParameter::ExpansionRatio) {
            applySweepParamToMotor(m, axisY.param, vy);
            applySweepParamToMotor(m, axisX.param, vx);
        } else {
            applySweepParamToMotor(m, axisX.param, vx);
            applySweepParamToMotor(m, axisY.param, vy);
        }

        const SimResult res = m.runSimulation();
        if (res.success && std::isfinite(res.totalImpulse)) {
            out.totalImpulse[idx] = res.totalImpulse;
            out.maxPressureMPa[idx] = paToMPa(res.maxPressure);
            out.burnTime[idx] = res.burnTime;
            out.specificImpulse[idx] = res.specificImpulse;
            out.portToThroat[idx] = res.portToThroatRatio;

            const bool okPressure = res.maxPressure <= m.config.maxPressure;
            const bool okMach = res.peakMachOverall <= m.config.maxMachNumber;
            const bool okPort = (res.portToThroatRatio < 0.0) ||
                                (res.portToThroatRatio >= m.config.minPortThroat);
            out.feasibleMask[idx] = (okPressure && okMach && okPort) ? 1 : 0;
        }

        const size_t done = completed.fetch_add(1, std::memory_order_relaxed) + 1;
        if (progressCb && (done == total || (done % std::max<size_t>(1, total / 40) == 0))) {
            std::lock_guard<std::mutex> lock(cbMutex);
            const float prog = static_cast<float>(done) / static_cast<float>(total);
            if (!progressCb(prog, "2D Sweep: " + std::to_string(done) + "/" + std::to_string(total))) {
                cancelled.store(true, std::memory_order_relaxed);
            }
        }
    });

    const auto tEnd = std::chrono::steady_clock::now();
    out.elapsedMs = std::chrono::duration<double, std::milli>(tEnd - tStart).count();
    return out;
}

MonteCarloReport runMonteCarloAnalysis(
    const Motor& nominalMotor,
    const ToleranceSpec& tolerances,
    int numTrials,
    const ProgressCallback& progressCb) {

    const auto tStart = std::chrono::steady_clock::now();
    MonteCarloReport report;

    if (numTrials <= 0) {
        return report;
    }

    report.numTrials = numTrials;
    report.impulses.assign(static_cast<size_t>(numTrials), 0.0);
    report.maxPressuresMPa.assign(static_cast<size_t>(numTrials), 0.0);
    report.burnTimes.assign(static_cast<size_t>(numTrials), 0.0);
    report.apogeesM.assign(static_cast<size_t>(numTrials), 0.0);

    std::vector<SimResult> trialResults(static_cast<size_t>(numTrials));
    std::vector<uint8_t> validTrial(static_cast<size_t>(numTrials), 0);
    std::atomic<int> overpressureCnt{0};
    std::atomic<int> machExceedCnt{0};
    std::atomic<int> completed{0};
    std::atomic<bool> cancelled{false};
    std::mutex cbMutex;

    parallelFor(static_cast<size_t>(numTrials), [&](size_t tIdx) {
        if (cancelled.load(std::memory_order_relaxed)) {
            return;
        }

        std::mt19937_64 rng(static_cast<uint64_t>(tolerances.seed) + static_cast<uint64_t>(tIdx));
        std::normal_distribution<double> norm(0.0, 1.0);

        Motor m = cloneMotorFresh(nominalMotor);

        // Propellant burn-rate coefficient 'a'
        const double factorA = std::max(0.2, 1.0 + tolerances.burnRateCoeffRelStd * norm(rng));
        for (auto& tab : m.propellant.tabs) {
            tab.a *= factorA;
        }

        // Propellant density
        const double factorRho = std::max(0.5, 1.0 + tolerances.densityRelStd * norm(rng));
        m.propellant.density *= factorRho;

        // Nozzle throat diameter
        m.nozzle.throat = std::max(0.002, m.nozzle.throat + tolerances.throatDiaStdM * norm(rng));
        m.nozzle.exit = std::max(m.nozzle.exit, m.nozzle.throat * 1.05);

        // Grain core / fin geometry tolerances
        for (auto& g : m.grains) {
            const double dMax = g.params.diameter * 0.94;
            g.params.coreDiameter =
                std::clamp(g.params.coreDiameter + tolerances.coreDiaStdM * norm(rng), 0.002, dMax);
            g.params.forwardCoreDiameter =
                std::clamp(g.params.forwardCoreDiameter + tolerances.coreDiaStdM * norm(rng), 0.002, dMax);
            g.params.aftCoreDiameter =
                std::clamp(g.params.aftCoreDiameter + tolerances.coreDiaStdM * norm(rng), 0.002, dMax);
            g.params.finWidth =
                std::clamp(g.params.finWidth + tolerances.coreDiaStdM * norm(rng), 0.001, g.params.diameter * 0.5);
        }

        // Grain temperature and nozzle efficiency
        m.config.grainTempK = std::max(180.0, m.config.grainTempK + tolerances.grainTempStdK * norm(rng));
        m.nozzle.efficiency = std::clamp(m.nozzle.efficiency + tolerances.nozzleEffStd * norm(rng), 0.4, 1.25);

        SimResult res = m.runSimulation();
        if (res.success && std::isfinite(res.totalImpulse) && std::isfinite(res.maxPressure)) {
            validTrial[tIdx] = 1;
            report.impulses[tIdx] = res.totalImpulse;
            report.maxPressuresMPa[tIdx] = paToMPa(res.maxPressure);
            report.burnTimes[tIdx] = res.burnTime;
            report.apogeesM[tIdx] = res.apogeeAltitudeM;

            if (res.maxPressure > nominalMotor.config.maxPressure) {
                overpressureCnt.fetch_add(1, std::memory_order_relaxed);
            }
            if (res.peakMachOverall > nominalMotor.config.maxMachNumber) {
                machExceedCnt.fetch_add(1, std::memory_order_relaxed);
            }
            trialResults[tIdx] = std::move(res);
        }

        const int done = completed.fetch_add(1, std::memory_order_relaxed) + 1;
        if (progressCb && (done == numTrials || (done % std::max(1, numTrials / 40) == 0))) {
            std::lock_guard<std::mutex> lock(cbMutex);
            const float prog = static_cast<float>(done) / static_cast<float>(numTrials);
            if (!progressCb(prog, "Monte Carlo: " + std::to_string(done) + "/" + std::to_string(numTrials))) {
                cancelled.store(true, std::memory_order_relaxed);
            }
        }
    });

    // Collect valid trials in case of cancellation or failed edge trials
    std::vector<double> validImpulses;
    std::vector<double> validMaxP;
    std::vector<double> validBurn;
    std::vector<double> validApogee;
    std::vector<const SimResult*> validSims;
    validImpulses.reserve(static_cast<size_t>(numTrials));
    validMaxP.reserve(static_cast<size_t>(numTrials));
    validBurn.reserve(static_cast<size_t>(numTrials));
    validApogee.reserve(static_cast<size_t>(numTrials));
    validSims.reserve(static_cast<size_t>(numTrials));

    double maxEndTime = 0.0;
    for (int i = 0; i < numTrials; ++i) {
        const size_t idx = static_cast<size_t>(i);
        if (validTrial[idx]) {
            validImpulses.push_back(report.impulses[idx]);
            validMaxP.push_back(report.maxPressuresMPa[idx]);
            validBurn.push_back(report.burnTimes[idx]);
            validApogee.push_back(report.apogeesM[idx]);
            validSims.push_back(&trialResults[idx]);
            if (!trialResults[idx].time.empty()) {
                maxEndTime = std::max(maxEndTime, trialResults[idx].time.back());
            }
        }
    }

    const int nValid = static_cast<int>(validSims.size());
    report.numTrials = nValid;
    report.impulses = validImpulses;
    report.maxPressuresMPa = validMaxP;
    report.burnTimes = validBurn;
    report.apogeesM = validApogee;

    if (nValid > 0) {
        report.overpressureCount = overpressureCnt.load();
        report.overpressureProb = static_cast<double>(report.overpressureCount) / static_cast<double>(nValid);
        report.machExceedProb = static_cast<double>(machExceedCnt.load()) / static_cast<double>(nValid);

        computeMeanStd(validImpulses, report.impulseMean, report.impulseStd);
        computeMeanStd(validMaxP, report.maxPMeanMPa, report.maxPStdMPa);
        computeMeanStd(validBurn, report.burnTimeMean, report.burnTimeStd);
        computeMeanStd(validApogee, report.apogeeMeanM, report.apogeeStdM);

        auto impSorted = validImpulses;
        std::sort(impSorted.begin(), impSorted.end());
        report.impulseP5 = quantileSorted(impSorted, 0.05);
        report.impulseP95 = quantileSorted(impSorted, 0.95);

        auto pSorted = validMaxP;
        std::sort(pSorted.begin(), pSorted.end());
        report.maxPP5MPa = quantileSorted(pSorted, 0.05);
        report.maxPP95MPa = quantileSorted(pSorted, 0.95);
        report.maxPP99MPa = quantileSorted(pSorted, 0.99);

        auto apoSorted = validApogee;
        std::sort(apoSorted.begin(), apoSorted.end());
        report.apogeeP5M = quantileSorted(apoSorted, 0.05);
        report.apogeeP95M = quantileSorted(apoSorted, 0.95);

        // Time-series P5 / P50 / P95 envelopes on uniform time grid
        if (maxEndTime > 0.0) {
            constexpr int kEnvPoints = 120;
            report.envTime.resize(kEnvPoints);
            report.pressureP5.resize(kEnvPoints);
            report.pressureP50.resize(kEnvPoints);
            report.pressureP95.resize(kEnvPoints);
            report.thrustP5.resize(kEnvPoints);
            report.thrustP50.resize(kEnvPoints);
            report.thrustP95.resize(kEnvPoints);

            std::vector<double> pSlice(static_cast<size_t>(nValid));
            std::vector<double> fSlice(static_cast<size_t>(nValid));

            for (int k = 0; k < kEnvPoints; ++k) {
                const double t = maxEndTime * static_cast<double>(k) / static_cast<double>(kEnvPoints - 1);
                report.envTime[static_cast<size_t>(k)] = t;

                for (int s = 0; s < nValid; ++s) {
                    const SimResult& sim = *validSims[static_cast<size_t>(s)];
                    const double postP = sim.pressure.empty()
                                             ? nominalMotor.config.ambPressure
                                             : std::min(sim.pressure.back(), nominalMotor.config.ambPressure);
                    pSlice[static_cast<size_t>(s)] =
                        interpolateSeriesAtTime(sim.time, sim.pressure, t, postP);
                    fSlice[static_cast<size_t>(s)] =
                        interpolateSeriesAtTime(sim.time, sim.force, t, 0.0);
                }

                std::sort(pSlice.begin(), pSlice.end());
                std::sort(fSlice.begin(), fSlice.end());

                report.pressureP5[static_cast<size_t>(k)] = quantileSorted(pSlice, 0.05);
                report.pressureP50[static_cast<size_t>(k)] = quantileSorted(pSlice, 0.50);
                report.pressureP95[static_cast<size_t>(k)] = quantileSorted(pSlice, 0.95);
                report.thrustP5[static_cast<size_t>(k)] = quantileSorted(fSlice, 0.05);
                report.thrustP50[static_cast<size_t>(k)] = quantileSorted(fSlice, 0.50);
                report.thrustP95[static_cast<size_t>(k)] = quantileSorted(fSlice, 0.95);
            }
        }
    }

    const auto tEnd = std::chrono::steady_clock::now();
    report.elapsedMs = std::chrono::duration<double, std::milli>(tEnd - tStart).count();
    return report;
}

} // namespace hypermotor
