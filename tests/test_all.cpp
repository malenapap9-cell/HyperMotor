#include <cstdint>

#include "hypermotor/diagrams.hpp"
#include "hypermotor/grain.hpp"
#include "hypermotor/io.hpp"
#include "hypermotor/motor.hpp"
#include "hypermotor/nozzle.hpp"
#include "hypermotor/optimizer.hpp"
#include "hypermotor/propellant.hpp"
#include "hypermotor/units.hpp"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

namespace {

using namespace hypermotor;

int g_passCount = 0;
int g_failCount = 0;

struct TestFailure {
    std::string msg;
};

#define ASSERT_TRUE(cond)                                                              \
    do {                                                                               \
        if (!(cond)) {                                                                 \
            std::ostringstream oss;                                                    \
            oss << "ASSERT_TRUE failed (" << #cond << ") at line " << __LINE__;        \
            throw TestFailure{oss.str()};                                              \
        }                                                                              \
    } while (false)

#define ASSERT_NEAR(actual, expected, tol)                                             \
    do {                                                                               \
        double _a = static_cast<double>(actual);                                       \
        double _e = static_cast<double>(expected);                                     \
        double _t = static_cast<double>(tol);                                          \
        if (std::isnan(_a) || std::abs(_a - _e) > _t) {                                \
            std::ostringstream oss;                                                    \
            oss << "ASSERT_NEAR failed (" << #actual << "=" << _a << " vs " << _e      \
                << ", tol=" << _t << ") at line " << __LINE__;                         \
            throw TestFailure{oss.str()};                                              \
        }                                                                              \
    } while (false)

template <typename Fn>
void runTest(const char* name, Fn&& fn) {
    try {
        fn();
        std::cout << "[PASS] " << name << "\n";
        ++g_passCount;
    } catch (const TestFailure& tf) {
        std::cout << "[FAIL] " << name << ": " << tf.msg << "\n";
        ++g_failCount;
    } catch (const std::exception& ex) {
        std::cout << "[FAIL] " << name << ": std::exception: " << ex.what() << "\n";
        ++g_failCount;
    } catch (...) {
        std::cout << "[FAIL] " << name << ": unknown exception\n";
        ++g_failCount;
    }
}

Propellant getKndxOrFallback() {
    if (const Propellant* p = findDefaultPropellant("Nakka - KNDX")) {
        return *p;
    }
    for (const auto& p : getDefaultPropellants()) {
        if (p.name.find("KNDX") != std::string::npos || p.name.find("KNSU") != std::string::npos) {
            return p;
        }
    }
    const auto& all = getDefaultPropellants();
    return all.empty() ? Propellant() : all.front();
}

GrainParams makeValidGrainParams(GrainType type) {
    GrainParams gp;
    gp.type = type;
    gp.diameter = 0.098;
    gp.length = 0.150;
    gp.inhibitedEnds = InhibitedEnds::Neither;
    gp.coreDiameter = 0.032;
    gp.coreOffset = 0.014;
    gp.numFins = 6;
    gp.finWidth = 0.008;
    gp.finLength = 0.016;
    gp.invertedFins = false;
    gp.numPoints = 6;
    gp.pointLength = 0.030;
    gp.pointWidth = 0.012;
    gp.slotWidth = 0.012;
    gp.slotLength = 0.032;
    gp.slotOffset = 0.008;
    gp.rodDiameter = 0.014;
    gp.supportDiameter = 0.004;
    gp.forwardCoreDiameter = 0.024;
    gp.aftCoreDiameter = 0.044;
    gp.spokeLength2 = 0.010;
    gp.spokeWidth2 = 0.005;
    return gp;
}

Motor makeBaselineMotor(int mapDim = 192) {
    Motor m;
    m.name = "Test Baseline M-Class";
    m.propellant = getKndxOrFallback();
    GrainParams gp = makeValidGrainParams(GrainType::BATES);
    m.grains = {Grain(gp), Grain(gp), Grain(gp), Grain(gp)};
    m.nozzle.throat = 0.024;
    m.nozzle.exit = 0.068;
    m.nozzle.contourType = NozzleContourType::BellRao;
    m.config.mapDim = mapDim;
    m.config.timestep = 0.01;
    m.config.enableFlightSim = true;
    return m;
}

bool checkPngMagicAndNonEmpty(const std::filesystem::path& p) {
    if (!std::filesystem::exists(p) || std::filesystem::file_size(p) < 64) {
        return false;
    }
    std::ifstream ifs(p, std::ios::binary);
    uint8_t magic[8] = {};
    ifs.read(reinterpret_cast<char*>(magic), 8);
    return ifs.gcount() == 8 &&
           magic[0] == 0x89 && magic[1] == 0x50 && magic[2] == 0x4E && magic[3] == 0x47;
}

bool checkFileNonEmpty(const std::filesystem::path& p) {
    return std::filesystem::exists(p) && std::filesystem::file_size(p) > 0;
}

// 1. Unit conversions & NAR/Tripoli impulse class calculation
void testUnitsAndImpulseClass() {
    ASSERT_NEAR(mmToM(mToMm(0.125)), 0.125, 1e-12);
    ASSERT_NEAR(inToM(mToIn(0.254)), 0.254, 1e-12);
    ASSERT_NEAR(mToIn(0.0254), 1.0, 1e-6);

    ASSERT_NEAR(mpaToPa(paToMPa(6.89476e6)), 6.89476e6, 1e-3);
    ASSERT_NEAR(psiToPa(paToPsi(101325.0)), 101325.0, 1e-3);
    ASSERT_NEAR(barToPa(paToBar(2.5e6)), 2.5e6, 1e-3);

    ASSERT_NEAR(lbfToN(nToLbf(1500.0)), 1500.0, 1e-6);
    ASSERT_NEAR(lbToKg(kgToLb(12.5)), 12.5, 1e-9);
    ASSERT_NEAR(lbIn3ToKgm3(kgm3ToLbIn3(1750.0)), 1750.0, 1e-6);

    ImpulseClassInfo m1850 = getImpulseClass(8192.0, 1850.0);
    ASSERT_TRUE(m1850.letter == 'M');
    ASSERT_TRUE(m1850.designation == "M1850");
    ASSERT_TRUE(m1850.classPercent > 0.0 && m1850.classPercent <= 100.0);

    ImpulseClassInfo a2 = getImpulseClass(2.0, 4.0);
    ASSERT_TRUE(a2.letter == 'A');
    ImpulseClassInfo h200 = getImpulseClass(240.0, 200.0);
    ASSERT_TRUE(h200.letter == 'H');
    ImpulseClassInfo o25k = getImpulseClass(28000.0, 5000.0);
    ASSERT_TRUE(o25k.letter == 'O');
}

// 2. Propellant physics
void testPropellantPhysics() {
    const auto& presets = getDefaultPropellants();
    ASSERT_TRUE(presets.size() == 20);
    for (const auto& prop : presets) {
        ASSERT_TRUE(!prop.name.empty());
        ASSERT_TRUE(prop.density > 500.0 && prop.density < 3000.0);
        ASSERT_TRUE(!prop.tabs.empty());
        auto alerts = prop.validate();
        for (const auto& a : alerts) {
            ASSERT_TRUE(a.level != AlertLevel::Error);
        }
        double pMid = 0.5 * (prop.getMinimumValidPressure() + prop.getMaximumValidPressure());
        ASSERT_TRUE(prop.getBurnRate(pMid) > 0.0);
        ASSERT_TRUE(prop.getCStar(pMid) > 500.0);
    }

    Propellant kndx = getKndxOrFallback();
    double rLow = kndx.getBurnRate(0.5e6, 293.15);
    double rMid = kndx.getBurnRate(4.0e6, 293.15);
    double rHigh = kndx.getBurnRate(9.5e6, 293.15);
    ASSERT_TRUE(rLow > 0.0 && rMid > rLow && rHigh > rMid);
    // KNDX has 5 pressure tabs with distinct slopes (including plateau/mesa regions)
    ASSERT_TRUE(kndx.tabs.size() >= 5);
    ASSERT_TRUE(kndx.getCombustionProperties(1.5e6).n != kndx.getCombustionProperties(4.0e6).n);

    // Monotone power-law propellant (KNSU) check
    const Propellant* knsuPtr = findDefaultPropellant("Nakka - KNSU");
    const Propellant& knsu = knsuPtr ? *knsuPtr : presets.front();
    double r1 = knsu.getBurnRate(1.0e6, 293.15);
    double r3 = knsu.getBurnRate(3.0e6, 293.15);
    double r6 = knsu.getBurnRate(6.0e6, 293.15);
    double r9 = knsu.getBurnRate(9.0e6, 293.15);
    ASSERT_TRUE(r1 > 0.0 && r3 > r1 && r6 > r3 && r9 > r6);

    double cstar = kndx.getCStar(4.0e6);
    ASSERT_TRUE(cstar > 700.0 && cstar < 2200.0);

    double pKn150 = knsu.getPressureFromKn(150.0, 293.15);
    double pKn300 = knsu.getPressureFromKn(300.0, 293.15);
    double pKn450 = knsu.getPressureFromKn(450.0, 293.15);
    ASSERT_TRUE(pKn150 > P_ATM && pKn300 > pKn150 && pKn450 > pKn300);

    double rCold = knsu.getBurnRate(4.0e6, 275.0);
    double rHot = knsu.getBurnRate(4.0e6, 315.0);
    ASSERT_TRUE(rHot >= rCold);
}

// 3. Nozzle physics
void testNozzlePhysics() {
    Nozzle noz;
    noz.throat = 0.025;
    noz.exit = 0.075;
    noz.contourType = NozzleContourType::BellRao;
    noz.bellLengthPercent = 80.0;

    auto alerts = noz.validate();
    for (const auto& a : alerts) {
        ASSERT_TRUE(a.level != AlertLevel::Error);
    }

    double eps = noz.expansionRatio();
    ASSERT_NEAR(eps, 9.0, 1e-9);

    const double k = 1.22;
    const double P0 = 5.0e6;
    double Pe = noz.solveExitPressure(k, P0);
    ASSERT_TRUE(Pe > 0.0 && Pe < P0);

    double ar = Nozzle::areaRatioFromPressureRatio(k, Pe / P0);
    // Supports either convention: A*/A == 1/eps OR A/A* == eps
    double errInv = std::abs(ar - 1.0 / eps);
    double errDir = std::abs(ar - eps);
    ASSERT_TRUE(std::min(errInv, errDir) < 1e-5);

    double cf = noz.getAdjustedThrustCoeff(P0, P_ATM, k, 0.0, Pe);
    ASSERT_TRUE(cf >= 1.1 && cf <= 1.8);

    auto stations = noz.generateAxisymmetricProfile(40, 0.098, k, P0);
    ASSERT_TRUE(stations.size() >= 10);
    double minR = 1e9;
    double maxMach = 0.0;
    for (const auto& st : stations) {
        minR = std::min(minR, st.radius);
        maxMach = std::max(maxMach, st.mach);
    }
    ASSERT_NEAR(minR, 0.5 * noz.throat, 1e-3);
    ASSERT_NEAR(stations.back().radius, 0.5 * noz.exit, 1e-3);
    ASSERT_TRUE(maxMach > 2.0);
}

// 4. 2D EDT accuracy vs analytical BATES
void testEdtBatesAccuracy() {
    GrainParams gp = makeValidGrainParams(GrainType::BATES);
    gp.diameter = 0.100;
    gp.length = 0.160;
    gp.coreDiameter = 0.030;
    gp.inhibitedEnds = InhibitedEnds::Neither;

    Grain g(gp);
    g.simulationSetup(320);

    double web = 0.5 * (gp.diameter - gp.coreDiameter);
    for (double frac : {0.0, 0.25, 0.50, 0.75}) {
        double reg = frac * web;
        double dCore = gp.coreDiameter + 2.0 * reg;
        double len = gp.length - 2.0 * reg;
        double analyticalCoreArea = PI * dCore * len;
        double analyticalTwoFaces = 2.0 * 0.25 * PI * (gp.diameter * gp.diameter - dCore * dCore);
        double analyticalArea = analyticalCoreArea + analyticalTwoFaces;

        double edtArea = g.getSurfaceAreaAtRegression(reg);
        double relErr = std::abs(edtArea - analyticalArea) / analyticalArea;
        ASSERT_TRUE(relErr < 0.015);
    }
}

// 5. All 11 grain types
void testAllElevenGrainTypes() {
    const auto& types = allGrainTypes();
    ASSERT_TRUE(types.size() == 11);

    for (GrainType gt : types) {
        GrainParams gp = makeValidGrainParams(gt);
        Grain g(gp);
        auto alerts = g.validate();
        for (const auto& a : alerts) {
            ASSERT_TRUE(a.level != AlertLevel::Error);
        }

        g.simulationSetup(192);
        double v0 = g.getVolumeAtRegression(0.0);
        double a0 = g.getSurfaceAreaAtRegression(0.0);
        double web0 = g.getWebLeft(0.0);
        ASSERT_TRUE(v0 > 0.0);
        ASSERT_TRUE(a0 > 0.0);
        ASSERT_TRUE(web0 > 0.0);

        double prevV = v0;
        for (double frac : {0.20, 0.45, 0.70}) {
            double reg = frac * web0;
            double v = g.getVolumeAtRegression(reg);
            ASSERT_TRUE(v < prevV);
            ASSERT_TRUE(v >= 0.0);
            prevV = v;
        }
    }
}

// 6. Full Motor simulation: steady vs transient, erosive burning, 1-DOF flight, hoop SF
void testFullMotorSimulation() {
    Motor steady = makeBaselineMotor(192);
    steady.config.enableTransientSolver = false;
    steady.config.enableErosiveBurning = false;
    SimResult rSteady = steady.runSimulation();
    ASSERT_TRUE(rSteady.success);
    ASSERT_TRUE(rSteady.totalImpulse > 1000.0);
    ASSERT_TRUE(rSteady.burnTime > 0.2);
    ASSERT_TRUE(rSteady.hoopSafetyFactor > 0.0);
    ASSERT_TRUE(rSteady.apogeeAltitudeM > 10.0);
    ASSERT_TRUE(rSteady.railExitVelocityMS > 5.0);

    Motor trans = steady;
    trans.config.enableTransientSolver = true;
    SimResult rTrans = trans.runSimulation();
    ASSERT_TRUE(rTrans.success);
    double relImpDiff = std::abs(rTrans.totalImpulse - rSteady.totalImpulse) / rSteady.totalImpulse;
    ASSERT_TRUE(relImpDiff < 0.08);

    // High-L/D tight-port motor to verify Lenoir-Robillard erosive burning increases initial peak
    Motor noEros = makeBaselineMotor(192);
    if (const Propellant* wl = findDefaultPropellant("RCS - White Lightning")) {
        noEros.propellant = *wl;
    }
    for (auto& g : noEros.grains) {
        g.params.length = 0.220;
        g.params.coreDiameter = 0.022;
    }
    noEros.nozzle.throat = 0.020;
    noEros.config.enableErosiveBurning = false;
    SimResult rNoEros = noEros.runSimulation();
    ASSERT_TRUE(rNoEros.success);

    Motor withEros = noEros;
    withEros.config.enableErosiveBurning = true;
    SimResult rWithEros = withEros.runSimulation();
    ASSERT_TRUE(rWithEros.success);
    ASSERT_TRUE(rWithEros.maxPressure > rNoEros.maxPressure || rWithEros.pressure.front() > rNoEros.pressure.front());
}

// 7. Multi-threaded Optimizer, 2D Sweep, and Monte Carlo
void testOptimizerSweepMonteCarlo() {
    // Start from a mismatched small motor and target 2500 Ns
    Motor mismatched = makeBaselineMotor(128);
    if (const Propellant* wl = findDefaultPropellant("RCS - White Lightning")) {
        mismatched.propellant = *wl;
    }
    mismatched.grains.resize(2);
    mismatched.grains[0].params.length = 0.080;
    mismatched.grains[1].params.length = 0.080;
    mismatched.nozzle.throat = 0.018;

    OptimizerSettings os;
    os.targets.useTargetImpulse = true;
    os.targets.targetImpulseNs = 2500.0;
    os.targets.useTargetBurnTime = false;
    os.targets.maxPressurePa = 10.0e6;
    os.targets.maxLengthM = 1.5;
    os.targets.minPortThroat = 1.5;
    os.targets.minHoopSafetyFactor = 1.0;
    os.diameter = {"diameter", true, 0.060, 0.105, 0.080};
    os.grainLength = {"grainLength", true, 0.060, 0.200, 0.120};
    os.grainCount = {"grainCount", true, 2.0, 4.0, 3.0};
    os.coreDiameter = {"coreDiameter", true, 0.020, 0.045, 0.030};
    os.throatDiameter = {"throatDiameter", true, 0.015, 0.032, 0.022};
    os.expansionRatio = {"expansionRatio", true, 5.0, 12.0, 8.0};
    os.populationSize = 28;
    os.generations = 12;
    os.screenMapDim = 128;
    os.finalMapDim = 192;
    os.topK = 8;

    OptimizationReport optRep = runMultiObjectiveOptimization(mismatched, os);
    ASSERT_TRUE(optRep.simsPerSecond > 0.0);
    ASSERT_TRUE(!optRep.topCandidates.empty());
    const auto& best = optRep.topCandidates.front();
    ASSERT_TRUE(best.feasible);
    ASSERT_NEAR(best.result.totalImpulse, 2500.0, 250.0);

    // 2D Parametric Sweep (4x4)
    Motor sweepBase = makeBaselineMotor(128);
    SweepAxis ax{SweepParameter::ThroatDiameter, 0.020, 0.028, 4};
    SweepAxis ay{SweepParameter::CoreDiameter, 0.026, 0.038, 4};
    SweepResult2D sweep = runParametricSweep2D(sweepBase, ax, ay);
    ASSERT_TRUE(sweep.xValues.size() == 4);
    ASSERT_TRUE(sweep.yValues.size() == 4);
    ASSERT_TRUE(sweep.totalImpulse.size() == 16);
    ASSERT_TRUE(sweep.maxPressureMPa.size() == 16);
    ASSERT_TRUE(sweep.feasibleMask.size() == 16);

    // Monte Carlo (30 trials)
    ToleranceSpec tol;
    MonteCarloReport mc = runMonteCarloAnalysis(sweepBase, tol, 30);
    ASSERT_TRUE(mc.numTrials == 30);
    ASSERT_TRUE(mc.impulseP5 <= mc.impulseP95);
    ASSERT_TRUE(!mc.envTime.empty());
    ASSERT_TRUE(mc.pressureP5.size() == mc.envTime.size());
    for (size_t i = 0; i < mc.envTime.size(); ++i) {
        ASSERT_TRUE(mc.pressureP5[i] <= mc.pressureP50[i] + 1e-6);
        ASSERT_TRUE(mc.pressureP50[i] <= mc.pressureP95[i] + 1e-6);
        ASSERT_TRUE(mc.thrustP5[i] <= mc.thrustP50[i] + 1e-6);
        ASSERT_TRUE(mc.thrustP50[i] <= mc.thrustP95[i] + 1e-6);
    }
}

// 8. I/O & Visualization round-trip and exports
void testIoAndVisualization() {
    namespace fs = std::filesystem;
    fs::path tmpDir = fs::temp_directory_path() / "hypermotor_test_suite_tmp";
    std::error_code ec;
    fs::remove_all(tmpDir, ec);
    fs::create_directories(tmpDir);

    Motor orig = makeBaselineMotor(192);
    orig.grains[1].params.type = GrainType::Finocyl;
    orig.grains[1].params.numFins = 6;

    // JSON round-trip
    fs::path jsonPath = tmpDir / "test_motor.json";
    ASSERT_TRUE(saveMotorJSON(orig, jsonPath.string()));
    Motor fromJson;
    std::string err;
    ASSERT_TRUE(loadMotorJSON(fromJson, jsonPath.string(), &err));
    ASSERT_TRUE(fromJson.name == orig.name);
    ASSERT_TRUE(fromJson.grains.size() == orig.grains.size());
    ASSERT_TRUE(fromJson.grains[0].params.type == orig.grains[0].params.type);
    ASSERT_TRUE(fromJson.grains[1].params.type == GrainType::Finocyl);
    ASSERT_NEAR(fromJson.grains[0].params.diameter, orig.grains[0].params.diameter, 1e-6);
    ASSERT_NEAR(fromJson.nozzle.throat, orig.nozzle.throat, 1e-6);
    ASSERT_NEAR(fromJson.propellant.density, orig.propellant.density, 1e-3);

    // OpenMotor .ric round-trip
    fs::path ricPath = tmpDir / "test_motor.ric";
    ASSERT_TRUE(saveOpenMotorRIC(orig, ricPath.string()));
    Motor fromRic;
    ASSERT_TRUE(loadOpenMotorRIC(fromRic, ricPath.string(), &err));
    ASSERT_TRUE(fromRic.grains.size() == orig.grains.size());
    ASSERT_NEAR(fromRic.grains[0].params.diameter, orig.grains[0].params.diameter, 1e-5);
    ASSERT_NEAR(fromRic.nozzle.throat, orig.nozzle.throat, 1e-5);

    // Simulation + all exports
    SimResult sim = orig.runSimulation();
    ASSERT_TRUE(sim.success);

    fs::path pkgDir = tmpDir / "pkg";
    fs::create_directories(pkgDir);
    ASSERT_TRUE(exportDesignPackageAll(orig, sim, pkgDir.string(), nullptr, UnitSystem::SI));

    // Also test explicit individual SVG, PNG, ENG, CSV, HTML calls
    fs::path svgAsm = tmpDir / "asm.svg";
    fs::path svgNoz = tmpDir / "noz.svg";
    fs::path svgGrn = tmpDir / "grn.svg";
    ASSERT_TRUE(exportMotorAssemblyBlueprintSVG(orig, sim, svgAsm.string()));
    ASSERT_TRUE(exportNozzleBlueprintSVG(orig, sim, svgNoz.string()));
    ASSERT_TRUE(exportGrainCrossSectionsSVG(orig, svgGrn.string()));
    ASSERT_TRUE(checkFileNonEmpty(svgAsm));
    ASSERT_TRUE(checkFileNonEmpty(svgNoz));
    ASSERT_TRUE(checkFileNonEmpty(svgGrn));

    fs::path pngGrn = tmpDir / "grn.png";
    fs::path pngNoz = tmpDir / "noz.png";
    fs::path pngCut = tmpDir / "cut.png";
    fs::path pngDash = tmpDir / "dash.png";
    ASSERT_TRUE(exportGrainRegressionPNG(orig.grains[0], pngGrn.string(), 400));
    ASSERT_TRUE(exportNozzleMachFieldPNG(orig, sim, pngNoz.string()));
    ASSERT_TRUE(exportMotorCutawayPNG(orig, sim, pngCut.string()));
    ASSERT_TRUE(exportPerformanceDashboardPNG(orig, sim, pngDash.string()));
    ASSERT_TRUE(checkPngMagicAndNonEmpty(pngGrn));
    ASSERT_TRUE(checkPngMagicAndNonEmpty(pngNoz));
    ASSERT_TRUE(checkPngMagicAndNonEmpty(pngCut));
    ASSERT_TRUE(checkPngMagicAndNonEmpty(pngDash));

    fs::path engPath = tmpDir / "motor.eng";
    fs::path csvPath = tmpDir / "sim.csv";
    fs::path htmlPath = tmpDir / "report.html";
    ASSERT_TRUE(exportRaspENG(orig, sim, engPath.string()));
    ASSERT_TRUE(exportSimCSV(orig, sim, csvPath.string()));
    ASSERT_TRUE(exportEngineeringReportHTML(orig, sim, htmlPath.string()));
    ASSERT_TRUE(checkFileNonEmpty(engPath));
    ASSERT_TRUE(checkFileNonEmpty(csvPath));
    ASSERT_TRUE(checkFileNonEmpty(htmlPath));

    fs::remove_all(tmpDir, ec);
}

} // namespace

int main() {
    std::cout << std::unitbuf;
    std::cout << "Running HyperMotor Automated Test Suite...\n";
    runTest("1. Unit conversions & NAR/Tripoli impulse class", testUnitsAndImpulseClass);
    runTest("2. Propellant physics & 20 OpenMotor presets", testPropellantPhysics);
    runTest("3. Nozzle physics & Rao bell contour", testNozzlePhysics);
    runTest("4. 2D EDT accuracy vs analytical BATES", testEdtBatesAccuracy);
    runTest("5. All 11 grain types setup & regression", testAllElevenGrainTypes);
    runTest("6. Full motor steady/transient/erosive/flight sim", testFullMotorSimulation);
    runTest("7. Multi-threaded optimizer, 2D sweep & Monte Carlo", testOptimizerSweepMonteCarlo);
    runTest("8. I/O round-trip & SVG/PNG/ENG/CSV/HTML exports", testIoAndVisualization);

    std::cout << "\nSummary: " << g_passCount << " passed, " << g_failCount << " failed.\n";
    return (g_failCount == 0) ? 0 : 1;
}
