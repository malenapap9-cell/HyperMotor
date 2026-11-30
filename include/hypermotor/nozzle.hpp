#pragma once

#include "hypermotor/types.hpp"
#include <vector>

namespace hypermotor {

enum class NozzleContourType {
    Conical = 0,
    BellRao = 1
};

struct NozzleStation {
    double x = 0.0;              // axial position from convergent inlet (m)
    double radius = 0.0;         // internal wall radius (m)
    double areaRatio = 1.0;      // A / A_throat
    double mach = 1.0;           // local 1D isentropic Mach number
    double pressureRatio = 1.0;  // P / P_chamber
    double tempRatio = 1.0;      // T / T_chamber
};

class Nozzle {
public:
    double throat = 0.025;              // throat diameter (m)
    double exit = 0.075;                // exit diameter (m)
    double efficiency = 1.0;            // nozzle quality factor (0..2)
    double divAngle = 15.0;             // divergence half angle (deg)
    double convAngle = 45.0;            // convergence half angle (deg)
    double throatLength = 0.008;        // cylindrical throat land length (m)
    double convEntranceRatio = 3.0;     // inlet dia / throat dia for profile geometry
    double slagCoeff = 0.0;             // (m * Pa) / s
    double erosionCoeff = 0.0;          // m / (s * Pa)
    NozzleContourType contourType = NozzleContourType::Conical;
    double bellLengthPercent = 80.0;    // Rao bell length % vs 15-deg cone (60..100%)

    double expansionRatio(double dThroat = 0.0) const;
    double throatArea(double dThroat = 0.0) const;
    double exitArea() const;

    // Area ratio as function of pressure ratio (p/p0)
    static double areaRatioFromPressureRatio(double k, double pRatio);

    // Solves supersonic exit pressure Pe given chamber pressure P0 and gamma
    double solveExitPressure(double gamma, double chamberPres, double dThroat = 0.0) const;

    // Loss factors matching OpenMotor + Bell contour adjustment
    double getDivergenceLosses() const;
    double getThroatLosses(double dThroat = 0.0) const;
    double getSkinLosses() const;

    double getIdealThrustCoeff(double chamberPres, double ambPres, double gamma,
                               double dThroat = 0.0, double exitPres = -1.0) const;
    double getAdjustedThrustCoeff(double chamberPres, double ambPres, double gamma,
                                  double dThroat = 0.0, double exitPres = -1.0) const;

    // Generates full axisymmetric convergent-throat-divergent contour & 1D gas dynamics
    std::vector<NozzleStation> generateAxisymmetricProfile(
        int numSamples,
        double chamberDia,
        double gamma,
        double chamberPres,
        double dThroat = 0.0) const;

    double getTotalLength(double chamberDia) const;
    std::vector<SimAlert> validate() const;
};

} // namespace hypermotor
