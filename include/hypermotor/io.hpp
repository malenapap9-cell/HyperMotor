#pragma once

#include "hypermotor/motor.hpp"
#include "hypermotor/optimizer.hpp"
#include <string>

namespace hypermotor {

// Native HyperMotor JSON format
bool saveMotorJSON(const Motor& motor, const std::string& path);
bool loadMotorJSON(Motor& motor, const std::string& path, std::string* errOut = nullptr);

// OpenMotor .ric YAML-compatible format
bool saveOpenMotorRIC(const Motor& motor, const std::string& path);
bool loadOpenMotorRIC(Motor& motor, const std::string& path, std::string* errOut = nullptr);

// Auto-detect by extension (.ric vs .json)
bool loadMotorFile(Motor& motor, const std::string& path, std::string* errOut = nullptr);

// RASP .eng thrust curve for OpenRocket / RockSim
bool exportRaspENG(const Motor& motor, const SimResult& sim, const std::string& path,
                   const std::string& manufacturer = "HyperMotor");

// Full time-series CSV export
bool exportSimCSV(const Motor& motor, const SimResult& sim, const std::string& path);

// Export full engineering design package into directory (JSON, RIC, ENG, CSV, SVGs, PNGs, HTML)
bool exportDesignPackageAll(const Motor& motor, const SimResult& sim,
                            const std::string& outputDir,
                            const OptimizationReport* optReport = nullptr,
                            UnitSystem units = UnitSystem::SI);

} // namespace hypermotor
