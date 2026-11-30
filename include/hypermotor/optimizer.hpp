#pragma once

#include "hypermotor/motor.hpp"
#include <functional>
#include <string>
#include <vector>

namespace hypermotor {

enum class ThrustProfileGoal {
    Any = 0,
    NeutralFlat = 1,
    Progressive = 2,
    Regressive = 3,
    MaximizeIsp = 4
};

struct ParamBound {
    std::string name;
    bool enabled = false;
    double minVal = 0.0;
    double maxVal = 0.0;
    double fixedVal = 0.0;
};

struct OptimizationTargets {
    bool useTargetImpulse = true;
    double targetImpulseNs = 4000.0;
    double weightImpulse = 3.0;

    bool useTargetBurnTime = true;
    double targetBurnTimeS = 2.5;
    double weightBurnTime = 1.5;

    bool useTargetAvgThrust = false;
    double targetAvgThrustN = 1600.0;
    double weightAvgThrust = 2.0;

    bool useTargetPeakThrust = false;
    double targetPeakThrustN = 2000.0;
    double weightPeakThrust = 1.0;

    bool useTargetApogee = false;
    double targetApogeeM = 3000.0;
    double weightApogee = 2.0;

    ThrustProfileGoal profileGoal = ThrustProfileGoal::NeutralFlat;
    double weightProfile = 1.2;

    // Hard design constraints
    double maxPressurePa = 6.895e6;      // 1000 psi default
    double maxLengthM = 1.20;
    double maxDiameterM = 0.15;
    double maxPropellantMassKg = 10.0;
    double maxMach = 0.70;
    double minPortThroat = 2.0;
    double minHoopSafetyFactor = 1.5;
    bool requireNoFlowSeparation = false;
};

struct OptimizerSettings {
    // Continuous search parameters
    ParamBound diameter      {"diameter",       false, 0.050, 0.130, 0.098};
    ParamBound grainLength   {"grainLength",    true,  0.080, 0.250, 0.150};
    ParamBound grainCount    {"grainCount",     true,  2.0,   6.0,   4.0};
    ParamBound coreDiameter  {"coreDiameter",   true,  0.015, 0.055, 0.032};
    ParamBound finCount      {"finCount",       false, 4.0,   8.0,   6.0};
    ParamBound finLength     {"finLength",      false, 0.005, 0.025, 0.015};
    ParamBound finWidth      {"finWidth",       false, 0.004, 0.014, 0.008};
    ParamBound starPoints    {"starPoints",     false, 5.0,   8.0,   6.0};
    ParamBound pointLength   {"pointLength",    false, 0.020, 0.045, 0.034};
    ParamBound pointWidth    {"pointWidth",     false, 0.006, 0.018, 0.012};
    ParamBound coreOffset    {"coreOffset",     false, 0.005, 0.025, 0.015};
    ParamBound throatDiameter{"throatDiameter", true,  0.012, 0.045, 0.025};
    ParamBound expansionRatio{"expansionRatio", true,  4.0,   14.0,  8.0};
    ParamBound divAngle      {"divAngle",       false, 12.0,  18.0,  15.0};

    // Discrete search sets (if empty, keeps baseMotor's value)
    std::vector<int> candidatePropellantIndices;
    std::vector<GrainType> candidateGrainTypes;
    std::vector<InhibitedEnds> candidateInhibitedEnds;

    OptimizationTargets targets;

    int populationSize = 36;
    int generations = 18;
    int screenMapDim = 192;
    int finalMapDim = 512;
    int topK = 15;
    uint32_t seed = 42;
};

struct CandidateSolution {
    Motor motor;
    SimResult result;
    double objectiveCost = 0.0;
    double constraintPenalty = 0.0;
    double totalScore = 0.0;
    bool feasible = false;
    std::string rationale;
};

struct OptimizationReport {
    std::vector<CandidateSolution> topCandidates;
    std::vector<double> convergenceBestCost;
    int totalSimulations = 0;
    double elapsedMs = 0.0;
    double simsPerSecond = 0.0;
};

// 2D Parametric Sweep
enum class SweepParameter {
    ThroatDiameter = 0,
    CoreDiameter = 1,
    GrainLength = 2,
    GrainCount = 3,
    ExpansionRatio = 4,
    FinLength = 5,
    GrainDiameter = 6
};

struct SweepAxis {
    SweepParameter param = SweepParameter::ThroatDiameter;
    double minVal = 0.015;
    double maxVal = 0.035;
    int steps = 16;
};

struct SweepResult2D {
    SweepAxis axisX;
    SweepAxis axisY;
    std::vector<double> xValues;
    std::vector<double> yValues;
    // Row-major [y * stepsX + x]
    std::vector<double> totalImpulse;
    std::vector<double> maxPressureMPa;
    std::vector<double> burnTime;
    std::vector<double> specificImpulse;
    std::vector<double> portToThroat;
    std::vector<uint8_t> feasibleMask;
    double elapsedMs = 0.0;
};

// Monte Carlo Tolerance & Reliability Analysis
struct ToleranceSpec {
    double burnRateCoeffRelStd = 0.03;   // 3% 1-sigma on propellant 'a'
    double densityRelStd = 0.01;         // 1% 1-sigma on density
    double throatDiaStdM = 0.0002;       // 0.2 mm machining tolerance
    double coreDiaStdM = 0.0003;         // 0.3 mm casting tolerance
    double grainTempStdK = 5.0;          // 5 K ambient temp scatter
    double nozzleEffStd = 0.015;         // 1.5% nozzle efficiency scatter
    uint32_t seed = 1337;
};

struct MonteCarloReport {
    int numTrials = 0;
    int overpressureCount = 0;
    double overpressureProb = 0.0;
    double machExceedProb = 0.0;

    // Metric distributions
    std::vector<double> impulses;
    std::vector<double> maxPressuresMPa;
    std::vector<double> burnTimes;
    std::vector<double> apogeesM;

    double impulseMean = 0.0, impulseStd = 0.0, impulseP5 = 0.0, impulseP95 = 0.0;
    double maxPMeanMPa = 0.0, maxPStdMPa = 0.0, maxPP5MPa = 0.0, maxPP95MPa = 0.0, maxPP99MPa = 0.0;
    double burnTimeMean = 0.0, burnTimeStd = 0.0;
    double apogeeMeanM = 0.0, apogeeStdM = 0.0, apogeeP5M = 0.0, apogeeP95M = 0.0;

    // Time-envelope bands
    std::vector<double> envTime;
    std::vector<double> pressureP5, pressureP50, pressureP95;
    std::vector<double> thrustP5, thrustP50, thrustP95;
    double elapsedMs = 0.0;
};

using ProgressCallback = std::function<bool(float progress01, const std::string& status)>;

OptimizationReport runMultiObjectiveOptimization(
    const Motor& baseMotor,
    const OptimizerSettings& settings,
    const ProgressCallback& progressCb = nullptr);

SweepResult2D runParametricSweep2D(
    const Motor& baseMotor,
    const SweepAxis& axisX,
    const SweepAxis& axisY,
    const ProgressCallback& progressCb = nullptr);

MonteCarloReport runMonteCarloAnalysis(
    const Motor& nominalMotor,
    const ToleranceSpec& tolerances,
    int numTrials = 200,
    const ProgressCallback& progressCb = nullptr);

std::string sweepParameterName(SweepParameter p);

} // namespace hypermotor
