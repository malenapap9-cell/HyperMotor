#pragma once

#include <cstdint>
#include <utility>
#include <vector>

namespace hypermotor {

struct Point2D {
    double x = 0.0; // normalized [-1, 1] or meters depending on context
    double y = 0.0;
};

using Polyline2D = std::vector<Point2D>;

// Fast O(dim^2) exact 2D Euclidean Distance Transform + Marching Squares geometry engine
class EdtField {
public:
    int dim = 256;
    std::vector<uint8_t> coreMap;      // 1 = propellant, 0 = empty core/port
    std::vector<uint8_t> mask;         // 1 = outside casing cylinder (x^2 + y^2 > 1)
    std::vector<float> regressionMap;  // normalized distance (in units of grain diameter, i.e., 2*R = 1)
    double maxNormDist = 0.0;          // max value inside valid propellant region
    double diameterM = 0.1;

    std::vector<double> sampleRegM;
    std::vector<double> faceAreaM2;
    std::vector<double> perimeterM;

    void init(int gridDim, double grainDiameterM);

    // Coordinate helpers: grid index i in [0, dim-1] maps to [-1, 1]
    double coordAt(int idx) const;
    double normalize(double meters) const;
    double unNormalize(double normVal) const;

    // Runs Felzenszwalb-Huttenlocher 2D EDT and precomputes smoothed faceArea & Marching Squares perimeter tables
    void computeRegressionTables();

    double lookupFaceArea(double regM) const;
    double lookupPerimeter(double regM) const;
    double getWallWebM() const { return unNormalize(maxNormDist); }

    // Extracts sub-pixel isochrone contours in normalized [-1, 1] coordinates
    std::vector<std::vector<Polyline2D>> extractContours(int numContours = 15) const;
};

} // namespace hypermotor
