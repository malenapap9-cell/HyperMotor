#pragma once

#include "hypermotor/edt.hpp"
#include "hypermotor/types.hpp"
#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace hypermotor {

enum class GrainType {
    BATES = 0,
    Finocyl = 1,
    Star = 2,
    MoonBurner = 3,
    CGrain = 4,
    DGrain = 5,
    XCore = 6,
    RodTube = 7,
    Conical = 8,
    EndBurner = 9,
    WagonWheel = 10
};

std::string grainTypeToString(GrainType type);
GrainType grainTypeFromString(const std::string& name);
const std::vector<GrainType>& allGrainTypes();

struct GrainParams {
    GrainType type = GrainType::BATES;
    double diameter = 0.098;            // m
    double length = 0.150;              // m
    InhibitedEnds inhibitedEnds = InhibitedEnds::Neither;

    // BATES / Finocyl / MoonBurner / RodTube / WagonWheel
    double coreDiameter = 0.032;        // m
    // MoonBurner
    double coreOffset = 0.015;          // m
    // Finocyl / WagonWheel
    int numFins = 6;
    double finWidth = 0.008;            // m
    double finLength = 0.018;           // m
    bool invertedFins = false;
    // Star
    int numPoints = 6;
    double pointLength = 0.036;         // m (radius from center to star tip)
    double pointWidth = 0.014;          // m
    // CGrain / DGrain / XCore
    double slotWidth = 0.012;           // m
    double slotLength = 0.030;          // m
    double slotOffset = 0.0;            // m
    // RodTube
    double rodDiameter = 0.014;         // m
    double supportDiameter = 0.0;       // m
    // Conical
    double forwardCoreDiameter = 0.025; // m
    double aftCoreDiameter = 0.045;     // m
    // WagonWheel secondary spokes
    double spokeLength2 = 0.010;        // m
    double spokeWidth2 = 0.005;         // m
};

struct GrainCrossSectionData {
    int dim = 256;
    std::vector<uint8_t> coreMap;             // 1 = propellant, 0 = port
    std::vector<uint8_t> mask;                // 1 = outside casing
    std::vector<float> regressionMap;         // normalized regression depth
    double maxNormDist = 0.0;
    std::vector<std::vector<Polyline2D>> contours;
};

class Grain {
public:
    GrainParams params;

    Grain() = default;
    explicit Grain(const GrainParams& p) : params(p) {}

    void simulationSetup(int mapDim) const;

    double getSurfaceAreaAtRegression(double regDist) const;
    double getVolumeAtRegression(double regDist) const;
    double getVolumeSlice(double regDist, double dRegDist) const;
    double getWebLeft(double regDist) const;
    bool isWebLeft(double regDist, double burnoutThres = 2.54e-5) const;

    std::pair<double, double> getEndPositions(double regDist) const;
    double getRegressedLength(double regDist) const;
    double getPortArea(double regDist) const; // returns -1.0 if N/A (EndBurner)
    double getBoundingVolume() const;
    double getFreeVolume(double regDist) const;

    double getPeakMassFlux(double massIn, double dTime, double regDist,
                           double dRegDist, double density) const;
    double getMassFlux(double massIn, double dTime, double regDist,
                       double dRegDist, double position, double density) const;

    std::string getDetailsString(UnitSystem sys = UnitSystem::SI) const;
    std::vector<SimAlert> validate() const;

    GrainCrossSectionData generateCrossSectionData(int mapDim = 320, int numContours = 15) const;

private:
    mutable bool setupDone_ = false;
    mutable int setupMapDim_ = 0;
    mutable GrainParams cachedParams_{};
    mutable double wallWeb_ = 0.0;
    mutable double tubeWeb_ = 0.0;
    mutable double rodWeb_ = 0.0;
    mutable std::shared_ptr<EdtField> edt_;

    void populateFmmCoreMap(EdtField& field) const;
    double getFaceArea(double regDist) const;
    double getCorePerimeter(double regDist) const;
};

} // namespace hypermotor
