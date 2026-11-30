#include "hypermotor/nozzle.hpp"

#include <algorithm>
#include <cmath>

namespace hypermotor {

namespace {

double areaMachRelation(double k, double mach) {
    double m = std::max(mach, 1.0e-6);
    double term = (2.0 / (k + 1.0)) * (1.0 + 0.5 * (k - 1.0) * m * m);
    double exp = (k + 1.0) / (2.0 * (k - 1.0));
    return (1.0 / m) * std::pow(term, exp);
}

double solveMachFromAreaRatio(double k, double areaRatio, bool supersonic) {
    if (areaRatio <= 1.0 + 1.0e-9) {
        return 1.0;
    }

    double lo = supersonic ? 1.0 : 1.0e-4;
    double hi = supersonic ? 25.0 : 1.0;

    // Expand upper bound if extremely large expansion ratio
    if (supersonic) {
        while (areaMachRelation(k, hi) < areaRatio && hi < 200.0) {
            hi *= 2.0;
        }
    }

    for (int iter = 0; iter < 64; ++iter) {
        double mid = 0.5 * (lo + hi);
        double fMid = areaMachRelation(k, mid);
        if (supersonic) {
            // f(M) strictly increases for M > 1
            if (fMid < areaRatio) {
                lo = mid;
            } else {
                hi = mid;
            }
        } else {
            // f(M) strictly decreases on (0, 1)
            if (fMid > areaRatio) {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        if (hi - lo < 1.0e-11) {
            break;
        }
    }
    return 0.5 * (lo + hi);
}

} // namespace

double Nozzle::expansionRatio(double dThroat) const {
    double at = throatArea(dThroat);
    if (at <= 0.0) {
        return 1.0;
    }
    return exitArea() / at;
}

double Nozzle::throatArea(double dThroat) const {
    double effThroat = std::max(1.0e-6, throat + dThroat);
    return 0.25 * PI * effThroat * effThroat;
}

double Nozzle::exitArea() const {
    double effExit = std::max(1.0e-6, exit);
    return 0.25 * PI * effExit * effExit;
}

double Nozzle::areaRatioFromPressureRatio(double k, double pRatio) {
    if (pRatio <= 0.0 || pRatio >= 1.0 || k <= 1.0) {
        return 0.0;
    }
    double k1 = k + 1.0;
    double km1 = k - 1.0;
    double coeff = std::pow(0.5 * k1, 1.0 / km1);
    double term1 = std::pow(pRatio, 1.0 / k);
    double inner = (k1 / km1) * (1.0 - std::pow(pRatio, km1 / k));
    if (inner <= 0.0) {
        return 0.0;
    }
    return coeff * term1 * std::sqrt(inner);
}

double Nozzle::solveExitPressure(double gamma, double chamberPres, double dThroat) const {
    if (chamberPres <= 0.0) {
        return 0.0;
    }
    double k = std::max(gamma, 1.0001);
    double pSonic = std::pow(2.0 / (k + 1.0), k / (k - 1.0));
    double eps = expansionRatio(dThroat);
    if (eps <= 1.0 + 1.0e-9) {
        return chamberPres * pSonic;
    }

    double target = 1.0 / eps;
    double lo = 1.0e-10;
    double hi = pSonic;

    double fLo = areaRatioFromPressureRatio(k, lo) - target;
    if (fLo >= 0.0) {
        return chamberPres * lo;
    }

    double r = 0.5 * (lo + hi);
    for (int iter = 0; iter < 80; ++iter) {
        double f = areaRatioFromPressureRatio(k, r) - target;
        if (std::abs(f) < 1.0e-12 || (hi - lo) < 1.0e-12) {
            break;
        }
        if (f < 0.0) {
            lo = r;
        } else {
            hi = r;
        }

        // Safeguarded Newton-Raphson using central difference on (lo, hi)
        double dr = std::min(1.0e-7, 0.25 * (hi - lo));
        double df = 0.0;
        if (dr > 1.0e-15 && r - dr > 0.0 && r + dr < 1.0) {
            double fPlus = areaRatioFromPressureRatio(k, r + dr);
            double fMinus = areaRatioFromPressureRatio(k, r - dr);
            df = (fPlus - fMinus) / (2.0 * dr);
        }

        double nextR = (df > 1.0e-14) ? (r - f / df) : (0.5 * (lo + hi));
        if (!(nextR > lo && nextR < hi)) {
            nextR = 0.5 * (lo + hi);
        }
        r = nextR;
    }

    return chamberPres * r;
}

double Nozzle::getDivergenceLosses() const {
    double halfRad = std::clamp(divAngle, 0.0, 89.0) * PI / 180.0;
    if (contourType == NozzleContourType::BellRao) {
        return 0.5 * (1.0 + std::cos(0.65 * halfRad));
    }
    return 0.5 * (1.0 + std::cos(halfRad));
}

double Nozzle::getThroatLosses(double dThroat) const {
    double effThroat = std::max(1.0e-6, throat + dThroat);
    double aspect = std::max(0.0, throatLength) / effThroat;
    if (aspect > 0.45) {
        return 0.95;
    }
    return 0.99 - 0.0333 * aspect;
}

double Nozzle::getSkinLosses() const {
    return 0.99;
}

double Nozzle::getIdealThrustCoeff(double chamberPres, double ambPres, double gamma,
                                   double dThroat, double exitPres) const {
    if (chamberPres <= 0.0) {
        return 0.0;
    }
    double k = std::max(gamma, 1.0001);
    double pe = (exitPres >= 0.0) ? exitPres : solveExitPressure(k, chamberPres, dThroat);
    double pr = std::clamp(pe / chamberPres, 0.0, 1.0);
    double eps = expansionRatio(dThroat);

    double term = (2.0 * k * k / (k - 1.0)) *
                  std::pow(2.0 / (k + 1.0), (k + 1.0) / (k - 1.0)) *
                  (1.0 - std::pow(pr, (k - 1.0) / k));
    double momentum = (term > 0.0) ? std::sqrt(term) : 0.0;
    double pressureTerm = eps * (pe - ambPres) / chamberPres;
    return std::max(0.0, momentum + pressureTerm);
}

double Nozzle::getAdjustedThrustCoeff(double chamberPres, double ambPres, double gamma,
                                      double dThroat, double exitPres) const {
    if (chamberPres <= 0.0) {
        return 0.0;
    }
    double k = std::max(gamma, 1.0001);
    double pe = (exitPres >= 0.0) ? exitPres : solveExitPressure(k, chamberPres, dThroat);
    double pr = std::clamp(pe / chamberPres, 0.0, 1.0);
    double eps = expansionRatio(dThroat);

    double term = (2.0 * k * k / (k - 1.0)) *
                  std::pow(2.0 / (k + 1.0), (k + 1.0) / (k - 1.0)) *
                  (1.0 - std::pow(pr, (k - 1.0) / k));
    double momentum = (term > 0.0) ? std::sqrt(term) : 0.0;
    double pressureTerm = eps * (pe - ambPres) / chamberPres;

    double adjMomentum = getDivergenceLosses() * getThroatLosses(dThroat) * getSkinLosses() * momentum;
    return std::max(0.0, efficiency * (adjMomentum + pressureTerm));
}

double Nozzle::getTotalLength(double chamberDia) const {
    double effThroat = std::max(1.0e-6, throat);
    double rThroat = 0.5 * effThroat;
    double rExit = std::max(rThroat, 0.5 * exit);
    double rInlet = 0.5 * convEntranceRatio * effThroat;
    if (chamberDia > 0.0) {
        rInlet = std::min(rInlet, 0.5 * chamberDia);
    }
    rInlet = std::max(rInlet, rThroat);

    double tanConv = std::tan(std::clamp(convAngle, 5.0, 85.0) * PI / 180.0);
    double lConv = (rInlet - rThroat) / tanConv;
    double lThroat = std::max(0.0, throatLength);

    double lDiv = 0.0;
    if (contourType == NozzleContourType::BellRao) {
        double tan15 = std::tan(15.0 * PI / 180.0);
        double pct = std::clamp(bellLengthPercent, 40.0, 120.0) / 100.0;
        lDiv = pct * (rExit - rThroat) / tan15;
    } else {
        double tanDiv = std::tan(std::clamp(divAngle, 1.0, 60.0) * PI / 180.0);
        lDiv = (rExit - rThroat) / tanDiv;
    }

    return lConv + lThroat + lDiv;
}

std::vector<NozzleStation> Nozzle::generateAxisymmetricProfile(
    int numSamples,
    double chamberDia,
    double gamma,
    double chamberPres,
    double dThroat) const {
    (void)chamberPres;
    int n = std::max(10, numSamples);
    double k = std::max(gamma, 1.0001);

    double effThroat = std::max(1.0e-6, throat + dThroat);
    double rThroat = 0.5 * effThroat;
    double rExit = std::max(rThroat, 0.5 * exit);
    double rInlet = 0.5 * convEntranceRatio * effThroat;
    if (chamberDia > 0.0) {
        rInlet = std::min(rInlet, 0.5 * chamberDia);
    }
    rInlet = std::max(rInlet, rThroat);

    double tanConv = std::tan(std::clamp(convAngle, 5.0, 85.0) * PI / 180.0);
    double lConv = (rInlet - rThroat) / tanConv;
    double lThroat = std::max(0.0, throatLength);

    double lDiv = 0.0;
    if (contourType == NozzleContourType::BellRao) {
        double tan15 = std::tan(15.0 * PI / 180.0);
        double pct = std::clamp(bellLengthPercent, 40.0, 120.0) / 100.0;
        lDiv = pct * (rExit - rThroat) / tan15;
    } else {
        double tanDiv = std::tan(std::clamp(divAngle, 1.0, 60.0) * PI / 180.0);
        lDiv = (rExit - rThroat) / tanDiv;
    }

    double lTotal = std::max(1.0e-6, lConv + lThroat + lDiv);

    // Quadratic Bezier control point for Rao bell contour (P0=(0, rThroat), P1=(x1, r1), P2=(lDiv, rExit))
    double tanN = std::tan(28.0 * PI / 180.0);
    double tanE = std::tan(9.0 * PI / 180.0);
    double x1 = 0.25 * lDiv;
    double r1 = rThroat + 0.35 * (rExit - rThroat);
    if (lDiv > 1.0e-9 && rExit > rThroat) {
        double xInt = ((rExit - rThroat) - lDiv * tanE) / (tanN + tanE);
        x1 = std::clamp(xInt, 0.10 * lDiv, 0.50 * lDiv);
        r1 = std::clamp(rThroat + x1 * tanN, rThroat, rExit);
    }

    std::vector<NozzleStation> stations;
    stations.reserve(static_cast<size_t>(n));

    for (int i = 0; i < n; ++i) {
        double x = lTotal * static_cast<double>(i) / static_cast<double>(n - 1);
        double r = rThroat;
        bool isSupersonic = false;
        bool isThroat = false;

        if (x <= lConv && lConv > 1.0e-9) {
            double u = x / lConv;
            r = rInlet + u * (rThroat - rInlet);
            isSupersonic = false;
        } else if (x <= lConv + lThroat) {
            r = rThroat;
            isThroat = true;
        } else if (lDiv > 1.0e-9) {
            double xRel = std::clamp(x - lConv - lThroat, 0.0, lDiv);
            isSupersonic = true;
            if (contourType == NozzleContourType::BellRao) {
                // Solve x_bez(t) = (1-t)^2*0 + 2(1-t)t*x1 + t^2*lDiv = xRel
                double a = lDiv - 2.0 * x1;
                double b = 2.0 * x1;
                double c = -xRel;
                double tBez = 0.0;
                if (std::abs(a) < 1.0e-12) {
                    tBez = std::clamp(xRel / lDiv, 0.0, 1.0);
                } else {
                    double disc = std::max(0.0, b * b - 4.0 * a * c);
                    tBez = std::clamp((-b + std::sqrt(disc)) / (2.0 * a), 0.0, 1.0);
                }
                double omt = 1.0 - tBez;
                r = omt * omt * rThroat + 2.0 * omt * tBez * r1 + tBez * tBez * rExit;
            } else {
                double u = xRel / lDiv;
                r = rThroat + u * (rExit - rThroat);
            }
        }

        double ar = (r / rThroat) * (r / rThroat);
        double mach = 1.0;
        if (!isThroat && ar > 1.0 + 1.0e-7) {
            mach = solveMachFromAreaRatio(k, ar, isSupersonic);
        }
        double tRatio = 1.0 / (1.0 + 0.5 * (k - 1.0) * mach * mach);
        double pRatio = std::pow(tRatio, k / (k - 1.0));

        stations.push_back(NozzleStation{x, r, ar, mach, pRatio, tRatio});
    }

    return stations;
}

std::vector<SimAlert> Nozzle::validate() const {
    std::vector<SimAlert> alerts;
    if (throat <= 0.0) {
        alerts.push_back({AlertLevel::Error, AlertType::Geometry, "Nozzle",
                          "Nozzle throat diameter must be positive."});
    }
    if (exit < throat) {
        alerts.push_back({AlertLevel::Error, AlertType::Geometry, "Nozzle",
                          "Nozzle exit diameter cannot be smaller than throat diameter."});
    }
    if (efficiency <= 0.0 || efficiency > 2.0) {
        alerts.push_back({AlertLevel::Error, AlertType::Value, "Nozzle",
                          "Nozzle efficiency must be within (0, 2]."});
    }
    if (divAngle <= 0.0 || divAngle >= 90.0) {
        alerts.push_back({AlertLevel::Error, AlertType::Geometry, "Nozzle",
                          "Divergence half-angle must be between 0 and 90 degrees."});
    }
    if (convAngle <= 0.0 || convAngle >= 90.0) {
        alerts.push_back({AlertLevel::Error, AlertType::Geometry, "Nozzle",
                          "Convergence half-angle must be between 0 and 90 degrees."});
    }
    if (throatLength < 0.0) {
        alerts.push_back({AlertLevel::Error, AlertType::Geometry, "Nozzle",
                          "Throat length cannot be negative."});
    }
    if (throat > 0.0 && exit >= throat && expansionRatio() > 50.0) {
        alerts.push_back({AlertLevel::Warning, AlertType::Geometry, "Nozzle",
                          "Nozzle expansion ratio exceeds 50:1; severe overexpansion may occur at sea level."});
    }
    return alerts;
}

} // namespace hypermotor
