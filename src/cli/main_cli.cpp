#include <cstdint>

#include "hypermotor/diagrams.hpp"
#include "hypermotor/io.hpp"
#include "hypermotor/motor.hpp"
#include "hypermotor/optimizer.hpp"
#include "hypermotor/propellant.hpp"
#include "hypermotor/units.hpp"

#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <string>
#include <thread>
#include <vector>

namespace {

using namespace hypermotor;

void printHelp(const char* exe) {
    std::cout
        << "HyperMotor CLI — Solid Rocket Motor Simulator, Optimizer & CAD Exporter\n\n"
        << "Usage:\n"
        << "  " << exe << " --help\n"
        << "  " << exe << " --sim <motor.json|.ric>\n"
        << "  " << exe << " --optimize <base_motor.json|.ric> [options]\n"
        << "      --target-impulse <Ns>     Target total impulse (N*s)\n"
        << "      --target-time <s>         Target burn time (s)\n"
        << "      --max-pressure <MPa>      Hard max chamber pressure limit (MPa)\n"
        << "      --profile <flat|prog|reg|isp>  Thrust curve goal\n"
        << "      --out <best_motor.json>   Save winning motor design\n"
        << "      --report <dir>            Export full engineering package + opt report\n"
        << "  " << exe << " --sweep <motor.json|.ric> --out <dir>\n"
        << "  " << exe << " --montecarlo <motor.json|.ric> [--trials 200]\n"
        << "  " << exe << " --export-all <motor.json|.ric> --out <dir>\n"
        << "  " << exe << " --benchmark\n";
}

void printScorecard(const Motor& motor, const SimResult& sim) {
    std::cout << std::fixed << std::setprecision(2);
    std::cout << "============================================================\n";
    std::cout << "  Motor        : " << motor.name << "\n";
    std::cout << "  Propellant   : " << motor.propellant.name << "\n";
    std::cout << "  Grains       : " << motor.grains.size();
    if (!motor.grains.empty()) {
        std::cout << " x " << grainTypeToString(motor.grains[0].params.type);
    }
    std::cout << "\n";
    std::cout << "  Status       : " << (sim.success ? "SUCCESS" : "FAILED") << "\n";
    std::cout << "  Class        : " << sim.impulseClass << "\n";
    std::cout << "------------------------------------------------------------\n";
    std::cout << "  Total Impulse: " << sim.totalImpulse << " N*s\n";
    std::cout << "  Burn Time    : " << sim.burnTime << " s\n";
    std::cout << "  Avg Thrust   : " << sim.avgThrust << " N  (Peak: " << sim.maxThrust << " N)\n";
    std::cout << "  Peak Pressure: " << paToMPa(sim.maxPressure) << " MPa ("
              << paToPsi(sim.maxPressure) << " psi)\n";
    std::cout << "  Avg Pressure : " << paToMPa(sim.avgPressure) << " MPa\n";
    std::cout << "  Specific Imp : " << sim.specificImpulse << " s  (C*: " << sim.cStar
              << " m/s, Avg Cf: " << sim.avgCf << ")\n";
    std::cout << "  Prop Mass    : " << sim.propellantMass << " kg  (Vol Load: "
              << sim.initialVolumeLoading << "%)\n";
    std::cout << "  Init / Peak Kn: " << sim.initialKn << " / " << sim.peakKn << "\n";
    std::cout << "  Port/Throat  : " << sim.portToThroatRatio
              << "  | Peak Mach: " << sim.peakMachOverall << "\n";
    std::cout << "  Hoop SF      : " << sim.hoopSafetyFactor
              << "  | Flow Sep Frac: " << (sim.flowSeparationFraction * 100.0) << "%\n";
    if (motor.config.enableFlightSim) {
        std::cout << "  Flight Apogee: " << sim.apogeeAltitudeM << " m  | Max Vel: "
                  << sim.maxVelocityMS << " m/s  | Max Accel: " << sim.maxAccelG
                  << " G  | Rail Exit: " << sim.railExitVelocityMS << " m/s\n";
    }
    std::cout << "============================================================\n";

    if (!sim.alerts.empty()) {
        std::cout << "Alerts (" << sim.alerts.size() << "):\n";
        for (const auto& a : sim.alerts) {
            const char* lvl = (a.level == AlertLevel::Error) ? "ERROR"
                            : (a.level == AlertLevel::Warning) ? "WARN" : "INFO";
            std::cout << "  [" << lvl << "] (" << a.location << ") " << a.message << "\n";
        }
    }
}

int cmdSim(const std::string& path) {
    Motor motor;
    std::string err;
    if (!loadMotorFile(motor, path, &err)) {
        std::cerr << "Error loading motor '" << path << "': " << err << "\n";
        return 1;
    }
    SimResult sim = motor.runSimulation();
    printScorecard(motor, sim);
    return sim.success ? 0 : 2;
}

int cmdOptimize(const std::string& basePath, int argc, char** argv) {
    Motor base;
    std::string err;
    if (!loadMotorFile(base, basePath, &err)) {
        std::cerr << "Error loading base motor '" << basePath << "': " << err << "\n";
        return 1;
    }

    OptimizerSettings settings;
    settings.targets.useTargetImpulse = false;
    settings.targets.useTargetBurnTime = false;
    settings.targets.maxPressurePa = base.config.maxPressure;
    std::string outPath;
    std::string reportDir;

    for (int i = 1; i < argc; ++i) {
        std::string arg = argv[i];
        auto nextVal = [&](const char* flag) -> std::string {
            if (i + 1 >= argc) {
                std::cerr << "Missing value after " << flag << "\n";
                std::exit(1);
            }
            return argv[++i];
        };

        if (arg == "--target-impulse") {
            settings.targets.useTargetImpulse = true;
            settings.targets.targetImpulseNs = std::stod(nextVal("--target-impulse"));
        } else if (arg == "--target-time") {
            settings.targets.useTargetBurnTime = true;
            settings.targets.targetBurnTimeS = std::stod(nextVal("--target-time"));
        } else if (arg == "--max-pressure") {
            settings.targets.maxPressurePa = mpaToPa(std::stod(nextVal("--max-pressure")));
        } else if (arg == "--profile") {
            std::string p = nextVal("--profile");
            if (p == "flat") settings.targets.profileGoal = ThrustProfileGoal::NeutralFlat;
            else if (p == "prog") settings.targets.profileGoal = ThrustProfileGoal::Progressive;
            else if (p == "reg") settings.targets.profileGoal = ThrustProfileGoal::Regressive;
            else if (p == "isp") settings.targets.profileGoal = ThrustProfileGoal::MaximizeIsp;
            else {
                std::cerr << "Unknown --profile value: " << p << "\n";
                return 1;
            }
        } else if (arg == "--out") {
            outPath = nextVal("--out");
        } else if (arg == "--report") {
            reportDir = nextVal("--report");
        }
    }

    if (!settings.targets.useTargetImpulse && !settings.targets.useTargetBurnTime) {
        settings.targets.useTargetImpulse = true;
        settings.targets.targetImpulseNs = 4000.0;
    }

    // Center bounds cleanly around base motor if needed
    if (!base.grains.empty()) {
        double d = base.grains[0].params.diameter;
        settings.diameter.fixedVal = d;
        settings.grainLength.minVal = std::max(0.05, base.grains[0].params.length * 0.5);
        settings.grainLength.maxVal = std::min(0.45, base.grains[0].params.length * 2.0);
        settings.coreDiameter.minVal = std::max(0.010, d * 0.15);
        settings.coreDiameter.maxVal = std::min(d * 0.65, d - 0.010);
    }
    settings.throatDiameter.minVal = std::max(0.008, base.nozzle.throat * 0.5);
    settings.throatDiameter.maxVal = std::min(0.080, base.nozzle.throat * 1.8);

    std::cout << "Running multi-objective optimization...\n";
    OptimizationReport rep = runMultiObjectiveOptimization(
        base, settings, [](float p, const std::string& st) -> bool {
            static int lastPct = -1;
            int pct = static_cast<int>(p * 100.0f);
            if (pct / 10 != lastPct / 10) {
                lastPct = pct;
                std::cout << "  [" << pct << "%] " << st << "\n";
            }
            return true;
        });

    std::cout << std::fixed << std::setprecision(2);
    std::cout << "\nCompleted " << rep.totalSimulations << " sims in "
              << rep.elapsedMs << " ms (" << rep.simsPerSecond << " sims/s)\n";
    std::cout << "Top Candidates (" << rep.topCandidates.size() << "):\n";
    for (size_t i = 0; i < rep.topCandidates.size(); ++i) {
        const auto& c = rep.topCandidates[i];
        std::string gt = c.motor.grains.empty() ? "-" : grainTypeToString(c.motor.grains[0].params.type);
        std::cout << "  #" << (i + 1) << " [" << (c.feasible ? "FEASIBLE" : "PENALTY") << "] "
                  << c.motor.propellant.name << " | " << c.motor.grains.size() << "x " << gt
                  << " | " << c.result.impulseClass
                  << " | I=" << c.result.totalImpulse << " Ns"
                  << " | tb=" << c.result.burnTime << " s"
                  << " | Pmax=" << paToMPa(c.result.maxPressure) << " MPa"
                  << " | Isp=" << c.result.specificImpulse << " s\n";
    }

    if (!rep.topCandidates.empty()) {
        const auto& best = rep.topCandidates.front();
        if (!outPath.empty()) {
            std::filesystem::path p(outPath);
            if (p.has_parent_path()) std::filesystem::create_directories(p.parent_path());
            bool ok = (p.extension() == ".ric") ? saveOpenMotorRIC(best.motor, outPath)
                                                : saveMotorJSON(best.motor, outPath);
            std::cout << (ok ? "Saved best motor to: " : "Failed saving motor to: ") << outPath << "\n";
        }
        if (!reportDir.empty()) {
            std::filesystem::create_directories(reportDir);
            bool ok = exportDesignPackageAll(best.motor, best.result, reportDir, &rep, UnitSystem::SI);
            std::cout << (ok ? "Exported optimization package to: " : "Failed exporting package to: ")
                      << reportDir << "\n";
        }
    }
    return rep.topCandidates.empty() ? 2 : 0;
}

int cmdSweep(const std::string& motorPath, const std::string& outDir) {
    Motor motor;
    std::string err;
    if (!loadMotorFile(motor, motorPath, &err)) {
        std::cerr << "Error loading motor '" << motorPath << "': " << err << "\n";
        return 1;
    }
    if (outDir.empty()) {
        std::cerr << "--sweep requires --out <dir>\n";
        return 1;
    }

    double baseThroat = motor.nozzle.throat;
    double baseCore = motor.grains.empty() ? 0.032 : motor.grains[0].params.coreDiameter;
    double maxCore = motor.grains.empty() ? 0.060 : motor.grains[0].params.diameter * 0.70;

    SweepAxis ax{SweepParameter::ThroatDiameter, std::max(0.006, baseThroat * 0.7), baseThroat * 1.4, 12};
    SweepAxis ay{SweepParameter::CoreDiameter, std::max(0.008, baseCore * 0.65), std::min(maxCore, baseCore * 1.5), 12};

    SweepResult2D sweep = runParametricSweep2D(motor, ax, ay);
    std::filesystem::create_directories(outDir);
    std::filesystem::path d(outDir);

    // Export CSV grid
    {
        std::ofstream ofs(d / "sweep_2d.csv");
        ofs << "x_throat_m,y_core_m,impulse_Ns,max_pressure_MPa,burn_time_s,isp_s,port_throat,feasible\n";
        int cols = static_cast<int>(sweep.xValues.size());
        int rows = static_cast<int>(sweep.yValues.size());
        for (int y = 0; y < rows; ++y) {
            for (int x = 0; x < cols; ++x) {
                int idx = y * cols + x;
                ofs << sweep.xValues[x] << "," << sweep.yValues[y] << ","
                    << sweep.totalImpulse[idx] << "," << sweep.maxPressureMPa[idx] << ","
                    << sweep.burnTime[idx] << "," << sweep.specificImpulse[idx] << ","
                    << sweep.portToThroat[idx] << "," << static_cast<int>(sweep.feasibleMask[idx]) << "\n";
            }
        }
    }

    exportSweepHeatmapPNG(sweep, (d / "sweep_impulse.png").string(), 0);
    exportSweepHeatmapPNG(sweep, (d / "sweep_pressure.png").string(), 1);
    exportSweepHeatmapPNG(sweep, (d / "sweep_burntime.png").string(), 2);

    std::cout << "2D Parametric Sweep (" << sweep.xValues.size() << "x" << sweep.yValues.size()
              << ") completed in " << sweep.elapsedMs << " ms -> " << outDir << "\n";
    return 0;
}

int cmdMonteCarlo(const std::string& motorPath, int trials) {
    Motor motor;
    std::string err;
    if (!loadMotorFile(motor, motorPath, &err)) {
        std::cerr << "Error loading motor '" << motorPath << "': " << err << "\n";
        return 1;
    }

    ToleranceSpec tol;
    MonteCarloReport rep = runMonteCarloAnalysis(motor, tol, trials);

    std::cout << std::fixed << std::setprecision(2);
    std::cout << "============================================================\n";
    std::cout << "  Monte Carlo Reliability Report (" << rep.numTrials << " trials, "
              << rep.elapsedMs << " ms)\n";
    std::cout << "------------------------------------------------------------\n";
    std::cout << "  Overpressure Prob : " << (rep.overpressureProb * 100.0) << "% ("
              << rep.overpressureCount << "/" << rep.numTrials << ")\n";
    std::cout << "  Mach Exceed Prob  : " << (rep.machExceedProb * 100.0) << "%\n";
    std::cout << "  Total Impulse     : " << rep.impulseMean << " +/- " << rep.impulseStd
              << " Ns  [P5=" << rep.impulseP5 << ", P95=" << rep.impulseP95 << "]\n";
    std::cout << "  Peak Pressure     : " << rep.maxPMeanMPa << " +/- " << rep.maxPStdMPa
              << " MPa [P5=" << rep.maxPP5MPa << ", P95=" << rep.maxPP95MPa
              << ", P99=" << rep.maxPP99MPa << "]\n";
    std::cout << "  Burn Time         : " << rep.burnTimeMean << " +/- " << rep.burnTimeStd << " s\n";
    if (motor.config.enableFlightSim) {
        std::cout << "  Apogee            : " << rep.apogeeMeanM << " +/- " << rep.apogeeStdM
                  << " m   [P5=" << rep.apogeeP5M << ", P95=" << rep.apogeeP95M << "]\n";
    }
    std::cout << "============================================================\n";
    return 0;
}

int cmdExportAll(const std::string& motorPath, const std::string& outDir) {
    if (outDir.empty()) {
        std::cerr << "--export-all requires --out <dir>\n";
        return 1;
    }
    Motor motor;
    std::string err;
    if (!loadMotorFile(motor, motorPath, &err)) {
        std::cerr << "Error loading motor '" << motorPath << "': " << err << "\n";
        return 1;
    }
    SimResult sim = motor.runSimulation();
    if (!sim.success) {
        std::cerr << "Simulation failed for '" << motorPath << "'\n";
        printScorecard(motor, sim);
        return 2;
    }
    std::filesystem::create_directories(outDir);
    bool ok = exportDesignPackageAll(motor, sim, outDir, nullptr, UnitSystem::SI);
    printScorecard(motor, sim);
    std::cout << (ok ? "Exported full engineering package to: " : "Export encountered errors in: ")
              << outDir << "\n";
    return ok ? 0 : 3;
}

int cmdBenchmark() {
    const auto& props = getDefaultPropellants();
    const Propellant baseProp = props.empty() ? Propellant() : props.front();

    const std::vector<GrainType> benchGrains = {
        GrainType::BATES,
        GrainType::Finocyl,
        GrainType::Star,
        GrainType::WagonWheel
    };
    const std::vector<int> mapDims = {128, 192, 320, 512};
    unsigned int threads = std::max(1u, std::thread::hardware_concurrency());

    std::cout << "HyperMotor Multi-Threaded Simulation Benchmark (" << threads << " hardware threads)\n";
    std::cout << "--------------------------------------------------------------------\n";
    std::cout << std::fixed << std::setprecision(1);

    for (int dim : mapDims) {
        const int totalJobs = (dim >= 512) ? 16 : 32;
        auto t0 = std::chrono::steady_clock::now();

        std::vector<std::thread> pool;
        pool.reserve(threads);
        for (unsigned int tid = 0; tid < threads; ++tid) {
            pool.emplace_back([&, tid]() {
                for (int job = static_cast<int>(tid); job < totalJobs; job += static_cast<int>(threads)) {
                    Motor m;
                    m.propellant = baseProp;
                    GrainParams gp;
                    gp.type = benchGrains[job % benchGrains.size()];
                    gp.diameter = 0.098;
                    gp.length = 0.150;
                    gp.coreDiameter = 0.032;
                    gp.numFins = 6;
                    gp.finLength = 0.016;
                    gp.finWidth = 0.008;
                    gp.numPoints = 6;
                    gp.pointLength = 0.030;
                    gp.pointWidth = 0.012;
                    gp.spokeLength2 = 0.010;
                    gp.spokeWidth2 = 0.005;
                    m.grains = {Grain(gp), Grain(gp), Grain(gp)};
                    m.nozzle.throat = 0.024;
                    m.nozzle.exit = 0.068;
                    m.config.mapDim = dim;
                    m.config.enableFlightSim = true;
                    volatile bool ok = m.runSimulation().success;
                    (void)ok;
                }
            });
        }
        for (auto& th : pool) th.join();

        auto t1 = std::chrono::steady_clock::now();
        double ms = std::chrono::duration<double, std::milli>(t1 - t0).count();
        double sps = (ms > 0.0) ? (totalJobs * 1000.0 / ms) : 0.0;
        std::cout << "  mapDim=" << std::setw(3) << dim
                  << " | jobs=" << std::setw(2) << totalJobs
                  << " | elapsed=" << std::setw(8) << ms << " ms"
                  << " | throughput=" << std::setw(7) << sps << " sims/s\n";
    }
    return 0;
}

} // namespace

int main(int argc, char** argv) {
    if (argc < 2) {
        printHelp(argv[0]);
        return 0;
    }

    std::string mode = argv[1];
    if (mode == "--help" || mode == "-h") {
        printHelp(argv[0]);
        return 0;
    }

    if (mode == "--benchmark") {
        return cmdBenchmark();
    }

    if (mode == "--sim" && argc >= 3) {
        return cmdSim(argv[2]);
    }

    if (mode == "--optimize" && argc >= 3) {
        return cmdOptimize(argv[2], argc - 2, argv + 2);
    }

    if (mode == "--sweep" && argc >= 3) {
        std::string outDir;
        for (int i = 3; i + 1 < argc; ++i) {
            if (std::string(argv[i]) == "--out") outDir = argv[i + 1];
        }
        return cmdSweep(argv[2], outDir);
    }

    if (mode == "--montecarlo" && argc >= 3) {
        int trials = 200;
        for (int i = 3; i + 1 < argc; ++i) {
            if (std::string(argv[i]) == "--trials") trials = std::max(10, std::stoi(argv[i + 1]));
        }
        return cmdMonteCarlo(argv[2], trials);
    }

    if (mode == "--export-all" && argc >= 3) {
        std::string outDir;
        for (int i = 3; i + 1 < argc; ++i) {
            if (std::string(argv[i]) == "--out") outDir = argv[i + 1];
        }
        return cmdExportAll(argv[2], outDir);
    }

    std::cerr << "Invalid arguments.\n\n";
    printHelp(argv[0]);
    return 1;
}
