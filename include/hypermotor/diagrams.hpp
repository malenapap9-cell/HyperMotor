#pragma once

#include "hypermotor/motor.hpp"
#include "hypermotor/optimizer.hpp"
#include <cstdint>
#include <string>
#include <vector>

namespace hypermotor {

struct RgbaImage {
    int width = 0;
    int height = 0;
    std::vector<uint8_t> pixels; // RGBA, 4 bytes per pixel
};

// SVG Blueprint Exporters (ISO/ASME style CAD drawings with dimensions & title block)
bool exportMotorAssemblyBlueprintSVG(const Motor& motor, const SimResult& sim,
                                     const std::string& path, UnitSystem units = UnitSystem::SI);
bool exportNozzleBlueprintSVG(const Motor& motor, const SimResult& sim,
                              const std::string& path, UnitSystem units = UnitSystem::SI);
bool exportGrainCrossSectionsSVG(const Motor& motor, const std::string& path,
                                 int mapDim = 256, int numContours = 12,
                                 UnitSystem units = UnitSystem::SI);

// In-memory RGBA Renderers (for DX11 Live Viewer + PNG export)
RgbaImage renderGrainRegressionImage(const Grain& grain, int width = 640, int height = 640,
                                     double highlightRegM = -1.0, int mapDim = 320);
RgbaImage renderNozzleMachFieldImage(const Motor& motor, const SimResult& sim,
                                     int width = 1000, int height = 520);
RgbaImage renderMotorCutawayImage(const Motor& motor, const SimResult& sim,
                                  int width = 1400, int height = 520);
RgbaImage renderPerformanceDashboardImage(const Motor& motor, const SimResult& sim,
                                          int width = 1400, int height = 960,
                                          UnitSystem units = UnitSystem::SI);
RgbaImage renderSweepHeatmapImage(const SweepResult2D& sweep, int metricIndex = 0,
                                    int width = 960, int height = 720);

// PNG Exporters (using stb_image_write)
bool writePngRGBA(const std::string& path, const RgbaImage& img);
bool exportGrainRegressionPNG(const Grain& grain, const std::string& path, int size = 720);
bool exportNozzleMachFieldPNG(const Motor& motor, const SimResult& sim, const std::string& path);
bool exportMotorCutawayPNG(const Motor& motor, const SimResult& sim, const std::string& path);
bool exportPerformanceDashboardPNG(const Motor& motor, const SimResult& sim, const std::string& path,
                                   UnitSystem units = UnitSystem::SI);
bool exportSweepHeatmapPNG(const SweepResult2D& sweep, const std::string& path, int metricIndex = 0);

// Self-contained Interactive Engineering HTML Report
bool exportEngineeringReportHTML(const Motor& motor, const SimResult& sim,
                                 const std::string& path,
                                 const OptimizationReport* optReport = nullptr,
                                 UnitSystem units = UnitSystem::SI);

} // namespace hypermotor
