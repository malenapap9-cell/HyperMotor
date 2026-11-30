#include <cstdint>
#include "hypermotor/grain.hpp"
#include "hypermotor/units.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <iomanip>
#include <limits>
#include <memory>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

namespace hypermotor {

namespace {

std::string normalizeName(const std::string& s) {
    std::string out;
    out.reserve(s.size());
    for (unsigned char ch : s) {
        if (std::isalnum(ch)) {
            out.push_back(static_cast<char>(std::tolower(ch)));
        }
    }
    return out;
}

bool paramsEqual(const GrainParams& a, const GrainParams& b) {
    return a.type == b.type &&
           a.diameter == b.diameter &&
           a.length == b.length &&
           a.inhibitedEnds == b.inhibitedEnds &&
           a.coreDiameter == b.coreDiameter &&
           a.coreOffset == b.coreOffset &&
           a.numFins == b.numFins &&
           a.finWidth == b.finWidth &&
           a.finLength == b.finLength &&
           a.invertedFins == b.invertedFins &&
           a.numPoints == b.numPoints &&
           a.pointLength == b.pointLength &&
           a.pointWidth == b.pointWidth &&
           a.slotWidth == b.slotWidth &&
           a.slotLength == b.slotLength &&
           a.slotOffset == b.slotOffset &&
           a.rodDiameter == b.rodDiameter &&
           a.supportDiameter == b.supportDiameter &&
           a.forwardCoreDiameter == b.forwardCoreDiameter &&
           a.aftCoreDiameter == b.aftCoreDiameter &&
           a.spokeLength2 == b.spokeLength2 &&
           a.spokeWidth2 == b.spokeWidth2;
}

int numBurningEnds(InhibitedEnds ends) {
    switch (ends) {
        case InhibitedEnds::Neither: return 2;
        case InhibitedEnds::Top:     return 1;
        case InhibitedEnds::Bottom:  return 1;
        case InhibitedEnds::Both:    return 0;
    }
    return 2;
}

double axialWebLeft(double regLen, InhibitedEnds ends) {
    switch (ends) {
        case InhibitedEnds::Neither: return 0.5 * regLen;
        case InhibitedEnds::Top:
        case InhibitedEnds::Bottom:  return regLen;
        case InhibitedEnds::Both:    return std::numeric_limits<double>::infinity();
    }
    return 0.5 * regLen;
}

bool isAnalyticalGrain(GrainType type) {
    return type == GrainType::BATES ||
           type == GrainType::RodTube ||
           type == GrainType::Conical ||
           type == GrainType::EndBurner;
}

} // namespace

std::string grainTypeToString(GrainType type) {
    switch (type) {
        case GrainType::BATES:      return "BATES";
        case GrainType::Finocyl:    return "Finocyl";
        case GrainType::Star:       return "Star";
        case GrainType::MoonBurner: return "MoonBurner";
        case GrainType::CGrain:     return "CGrain";
        case GrainType::DGrain:     return "DGrain";
        case GrainType::XCore:      return "XCore";
        case GrainType::RodTube:    return "RodTube";
        case GrainType::Conical:    return "Conical";
        case GrainType::EndBurner:  return "EndBurner";
        case GrainType::WagonWheel: return "WagonWheel";
    }
    return "BATES";
}

GrainType grainTypeFromString(const std::string& name) {
    std::string n = normalizeName(name);
    if (n == "bates") return GrainType::BATES;
    if (n == "finocyl") return GrainType::Finocyl;
    if (n == "star") return GrainType::Star;
    if (n == "moonburner") return GrainType::MoonBurner;
    if (n == "cgrain") return GrainType::CGrain;
    if (n == "dgrain") return GrainType::DGrain;
    if (n == "xcore") return GrainType::XCore;
    if (n == "rodtube" || n == "rodandtube") return GrainType::RodTube;
    if (n == "conical") return GrainType::Conical;
    if (n == "endburner") return GrainType::EndBurner;
    if (n == "wagonwheel") return GrainType::WagonWheel;
    return GrainType::BATES;
}

const std::vector<GrainType>& allGrainTypes() {
    static const std::vector<GrainType> types = {
        GrainType::BATES,
        GrainType::Finocyl,
        GrainType::Star,
        GrainType::MoonBurner,
        GrainType::CGrain,
        GrainType::DGrain,
        GrainType::XCore,
        GrainType::RodTube,
        GrainType::Conical,
        GrainType::EndBurner,
        GrainType::WagonWheel
    };
    return types;
}

void Grain::simulationSetup(int mapDim) const {
    if (setupDone_ && setupMapDim_ == mapDim && paramsEqual(cachedParams_, params)) {
        return;
    }

    cachedParams_ = params;
    setupMapDim_ = mapDim;
    wallWeb_ = 0.0;
    tubeWeb_ = 0.0;
    rodWeb_ = 0.0;

    if (params.type == GrainType::BATES) {
        wallWeb_ = std::max(0.0, 0.5 * (params.diameter - params.coreDiameter));
        edt_.reset();
    } else if (params.type == GrainType::RodTube) {
        tubeWeb_ = std::max(0.0, 0.5 * (params.diameter - params.coreDiameter));
        rodWeb_ = std::max(0.0, 0.5 * (params.rodDiameter - params.supportDiameter));
        wallWeb_ = std::max(tubeWeb_, rodWeb_);
        edt_.reset();
    } else if (params.type == GrainType::Conical) {
        double dMin = std::min(params.forwardCoreDiameter, params.aftCoreDiameter);
        double slope = (params.length > 0.0)
                           ? ((params.aftCoreDiameter - params.forwardCoreDiameter) / (2.0 * params.length))
                           : 0.0;
        double cosTheta = 1.0 / std::sqrt(1.0 + slope * slope);
        wallWeb_ = std::max(0.0, 0.5 * (params.diameter - dMin) * cosTheta);
        edt_.reset();
    } else if (params.type == GrainType::EndBurner) {
        wallWeb_ = axialWebLeft(params.length, params.inhibitedEnds);
        if (!std::isfinite(wallWeb_)) {
            wallWeb_ = 0.0;
        }
        edt_.reset();
    } else {
        auto field = std::make_shared<EdtField>();
        field->init(mapDim, params.diameter);
        populateFmmCoreMap(*field);
        field->computeRegressionTables();
        wallWeb_ = field->getWallWebM();
        edt_ = std::move(field);
    }

    setupDone_ = true;
}

void Grain::populateFmmCoreMap(EdtField& field) const {
    const int dim = field.dim;
    const double dia = std::max(params.diameter, 1.0e-9);

    auto clearPixel = [&](int x, int y) {
        field.coreMap[static_cast<size_t>(y) * dim + x] = 0;
    };

    switch (params.type) {
        case GrainType::BATES: {
            double rCore = params.coreDiameter / dia;
            double rCore2 = rCore * rCore;
            for (int y = 0; y < dim; ++y) {
                double py = field.coordAt(y);
                for (int x = 0; x < dim; ++x) {
                    double px = field.coordAt(x);
                    if (px * px + py * py <= rCore2) {
                        clearPixel(x, y);
                    }
                }
            }
            break;
        }

        case GrainType::RodTube: {
            double rCore = params.coreDiameter / dia;
            double rRod = params.rodDiameter / dia;
            double rSup = params.supportDiameter / dia;
            double rCore2 = rCore * rCore;
            double rRod2 = rRod * rRod;
            double rSup2 = rSup * rSup;
            for (int y = 0; y < dim; ++y) {
                double py = field.coordAt(y);
                for (int x = 0; x < dim; ++x) {
                    double px = field.coordAt(x);
                    double r2 = px * px + py * py;
                    if (r2 <= rSup2 && params.supportDiameter > 0.0) {
                        field.mask[static_cast<size_t>(y) * dim + x] = 1;
                    } else if (r2 > rRod2 && r2 <= rCore2) {
                        clearPixel(x, y);
                    }
                }
            }
            break;
        }

        case GrainType::Conical: {
            double avgCore = 0.5 * (params.forwardCoreDiameter + params.aftCoreDiameter);
            double rCore = avgCore / dia;
            double rCore2 = rCore * rCore;
            for (int y = 0; y < dim; ++y) {
                double py = field.coordAt(y);
                for (int x = 0; x < dim; ++x) {
                    double px = field.coordAt(x);
                    if (px * px + py * py <= rCore2) {
                        clearPixel(x, y);
                    }
                }
            }
            break;
        }

        case GrainType::EndBurner: {
            // Solid cross-section: all pixels inside casing are propellant (coreMap = 1)
            break;
        }

        case GrainType::Finocyl: {
            double rCore = params.coreDiameter / dia;
            double rCore2 = rCore * rCore;
            double hw = params.finWidth / dia;
            double fl = (2.0 * params.finLength) / dia;
            int nFins = std::max(1, params.numFins);

            std::vector<double> cosA(static_cast<size_t>(nFins));
            std::vector<double> sinA(static_cast<size_t>(nFins));
            for (int i = 0; i < nFins; ++i) {
                double ang = (2.0 * PI * static_cast<double>(i)) / static_cast<double>(nFins);
                cosA[static_cast<size_t>(i)] = std::cos(ang);
                sinA[static_cast<size_t>(i)] = std::sin(ang);
            }

            double rOuter = rCore + fl;
            double rOuter2 = rOuter * rOuter;

            for (int y = 0; y < dim; ++y) {
                double py = field.coordAt(y);
                for (int x = 0; x < dim; ++x) {
                    double px = field.coordAt(x);
                    double r2 = px * px + py * py;

                    if (!params.invertedFins) {
                        if (r2 <= rCore2) {
                            clearPixel(x, y);
                            continue;
                        }
                        for (int i = 0; i < nFins; ++i) {
                            double u = px * cosA[static_cast<size_t>(i)] + py * sinA[static_cast<size_t>(i)];
                            double v = -px * sinA[static_cast<size_t>(i)] + py * cosA[static_cast<size_t>(i)];
                            if (u >= 0.0 && u <= rOuter && std::abs(v) <= hw) {
                                clearPixel(x, y);
                                break;
                            }
                        }
                    } else {
                        if (r2 <= rCore2) {
                            clearPixel(x, y);
                            continue;
                        }
                        if (r2 <= rOuter2) {
                            bool insidePropFin = false;
                            for (int i = 0; i < nFins; ++i) {
                                double u = px * cosA[static_cast<size_t>(i)] + py * sinA[static_cast<size_t>(i)];
                                double v = -px * sinA[static_cast<size_t>(i)] + py * cosA[static_cast<size_t>(i)];
                                if (u >= rCore && std::abs(v) <= hw) {
                                    insidePropFin = true;
                                    break;
                                }
                            }
                            if (!insidePropFin) {
                                clearPixel(x, y);
                            }
                        }
                    }
                }
            }
            break;
        }

        case GrainType::Star: {
            int nPts = std::max(2, params.numPoints);
            double rTip = std::max(1.0e-6, (2.0 * params.pointLength) / dia);
            double hw = std::max(1.0e-6, params.pointWidth / dia);

            std::vector<double> cosA(static_cast<size_t>(nPts));
            std::vector<double> sinA(static_cast<size_t>(nPts));
            for (int i = 0; i < nPts; ++i) {
                double ang = (2.0 * PI * static_cast<double>(i)) / static_cast<double>(nPts);
                cosA[static_cast<size_t>(i)] = std::cos(ang);
                sinA[static_cast<size_t>(i)] = std::sin(ang);
            }

            for (int y = 0; y < dim; ++y) {
                double py = field.coordAt(y);
                for (int x = 0; x < dim; ++x) {
                    double px = field.coordAt(x);
                    if (nPts < 3 && (px * px + py * py <= hw * hw)) {
                        clearPixel(x, y);
                        continue;
                    }
                    for (int i = 0; i < nPts; ++i) {
                        double u = px * cosA[static_cast<size_t>(i)] + py * sinA[static_cast<size_t>(i)];
                        double v = -px * sinA[static_cast<size_t>(i)] + py * cosA[static_cast<size_t>(i)];
                        if (u >= 0.0 && u <= rTip && std::abs(v) <= hw * (1.0 - u / rTip)) {
                            clearPixel(x, y);
                            break;
                        }
                    }
                }
            }
            break;
        }

        case GrainType::MoonBurner: {
            double rCore = params.coreDiameter / dia;
            double rCore2 = rCore * rCore;
            double off = (2.0 * params.coreOffset) / dia;
            for (int y = 0; y < dim; ++y) {
                double py = field.coordAt(y);
                for (int x = 0; x < dim; ++x) {
                    double px = field.coordAt(x);
                    double dx = px - off;
                    if (dx * dx + py * py <= rCore2) {
                        clearPixel(x, y);
                    }
                }
            }
            break;
        }

        case GrainType::CGrain: {
            double hw = params.slotWidth / dia;
            double hw2 = hw * hw;
            double off = (2.0 * params.slotOffset) / dia;
            for (int y = 0; y < dim; ++y) {
                double py = field.coordAt(y);
                for (int x = 0; x < dim; ++x) {
                    double px = field.coordAt(x);
                    bool inSlot = (px >= off && std::abs(py) <= hw);
                    double dx = px - off;
                    bool inCap = (dx * dx + py * py <= hw2);
                    if (inSlot || inCap) {
                        clearPixel(x, y);
                    }
                }
            }
            break;
        }

        case GrainType::DGrain: {
            double off = (2.0 * params.slotOffset) / dia;
            for (int y = 0; y < dim; ++y) {
                for (int x = 0; x < dim; ++x) {
                    double px = field.coordAt(x);
                    if (px >= off) {
                        clearPixel(x, y);
                    }
                }
            }
            break;
        }

        case GrainType::XCore: {
            double hw = params.slotWidth / dia;
            double hl = (2.0 * params.slotLength) / dia;
            for (int y = 0; y < dim; ++y) {
                double py = field.coordAt(y);
                for (int x = 0; x < dim; ++x) {
                    double px = field.coordAt(x);
                    bool inArmX = (std::abs(px) <= hl && std::abs(py) <= hw);
                    bool inArmY = (std::abs(py) <= hl && std::abs(px) <= hw);
                    if (inArmX || inArmY) {
                        clearPixel(x, y);
                    }
                }
            }
            break;
        }

        case GrainType::WagonWheel: {
            double rCore = params.coreDiameter / dia;
            double rCore2 = rCore * rCore;
            int nFins = std::max(1, params.numFins);
            double hw1 = params.finWidth / dia;
            double r1 = rCore + (2.0 * params.finLength) / dia;
            double hw2 = params.spokeWidth2 / dia;
            double r2 = rCore + (2.0 * params.spokeLength2) / dia;

            std::vector<double> cos1(static_cast<size_t>(nFins)), sin1(static_cast<size_t>(nFins));
            std::vector<double> cos2(static_cast<size_t>(nFins)), sin2(static_cast<size_t>(nFins));
            for (int i = 0; i < nFins; ++i) {
                double a1 = (2.0 * PI * static_cast<double>(i)) / static_cast<double>(nFins);
                double a2 = a1 + PI / static_cast<double>(nFins);
                cos1[static_cast<size_t>(i)] = std::cos(a1);
                sin1[static_cast<size_t>(i)] = std::sin(a1);
                cos2[static_cast<size_t>(i)] = std::cos(a2);
                sin2[static_cast<size_t>(i)] = std::sin(a2);
            }

            for (int y = 0; y < dim; ++y) {
                double py = field.coordAt(y);
                for (int x = 0; x < dim; ++x) {
                    double px = field.coordAt(x);
                    if (px * px + py * py <= rCore2) {
                        clearPixel(x, y);
                        continue;
                    }
                    bool cleared = false;
                    for (int i = 0; i < nFins; ++i) {
                        double u1 = px * cos1[static_cast<size_t>(i)] + py * sin1[static_cast<size_t>(i)];
                        double v1 = -px * sin1[static_cast<size_t>(i)] + py * cos1[static_cast<size_t>(i)];
                        if (u1 >= 0.0 && u1 <= r1 && std::abs(v1) <= hw1) {
                            cleared = true;
                            break;
                        }
                        if (params.spokeLength2 > 0.0 && params.spokeWidth2 > 0.0) {
                            double u2 = px * cos2[static_cast<size_t>(i)] + py * sin2[static_cast<size_t>(i)];
                            double v2 = -px * sin2[static_cast<size_t>(i)] + py * cos2[static_cast<size_t>(i)];
                            if (u2 >= 0.0 && u2 <= r2 && std::abs(v2) <= hw2) {
                                cleared = true;
                                break;
                            }
                        }
                    }
                    if (cleared) {
                        clearPixel(x, y);
                    }
                }
            }
            break;
        }
    }
}

std::pair<double, double> Grain::getEndPositions(double regDist) const {
    double r = std::max(0.0, regDist);
    double start = 0.0;
    double end = params.length;

    switch (params.inhibitedEnds) {
        case InhibitedEnds::Neither:
            start = r;
            end = params.length - r;
            break;
        case InhibitedEnds::Top:
            start = 0.0;
            end = params.length - r;
            break;
        case InhibitedEnds::Bottom:
            start = r;
            end = params.length;
            break;
        case InhibitedEnds::Both:
            start = 0.0;
            end = params.length;
            break;
    }
    return {start, end};
}

double Grain::getRegressedLength(double regDist) const {
    auto [start, end] = getEndPositions(regDist);
    return std::max(0.0, end - start);
}

double Grain::getFaceArea(double regDist) const {
    double r = std::max(0.0, regDist);
    if (params.type == GrainType::BATES) {
        double curCore = params.coreDiameter + 2.0 * r;
        if (curCore >= params.diameter) {
            return 0.0;
        }
        return 0.25 * PI * (params.diameter * params.diameter - curCore * curCore);
    }
    if (params.type == GrainType::EndBurner) {
        return 0.25 * PI * params.diameter * params.diameter;
    }
    if (params.type == GrainType::RodTube) {
        double tubeID = params.coreDiameter + 2.0 * r;
        double rodOD = params.rodDiameter - 2.0 * r;
        double area = 0.0;
        if (tubeID < params.diameter) {
            area += 0.25 * PI * (params.diameter * params.diameter - tubeID * tubeID);
        }
        if (rodOD > params.supportDiameter) {
            area += 0.25 * PI * (rodOD * rodOD - params.supportDiameter * params.supportDiameter);
        }
        return area;
    }
    if (!setupDone_ || !paramsEqual(cachedParams_, params)) {
        simulationSetup(256);
    }
    return edt_ ? edt_->lookupFaceArea(r) : 0.0;
}

double Grain::getCorePerimeter(double regDist) const {
    double r = std::max(0.0, regDist);
    if (params.type == GrainType::BATES) {
        double curCore = params.coreDiameter + 2.0 * r;
        if (curCore >= params.diameter) {
            return 0.0;
        }
        return PI * curCore;
    }
    if (params.type == GrainType::EndBurner) {
        return 0.0;
    }
    if (params.type == GrainType::RodTube) {
        double tubeID = params.coreDiameter + 2.0 * r;
        double rodOD = params.rodDiameter - 2.0 * r;
        double perim = 0.0;
        if (tubeID < params.diameter) {
            perim += PI * tubeID;
        }
        if (rodOD > params.supportDiameter) {
            perim += PI * rodOD;
        }
        return perim;
    }
    if (!setupDone_ || !paramsEqual(cachedParams_, params)) {
        simulationSetup(256);
    }
    return edt_ ? edt_->lookupPerimeter(r) : 0.0;
}

double Grain::getSurfaceAreaAtRegression(double regDist) const {
    double r = std::max(0.0, regDist);
    double regLen = getRegressedLength(r);
    if (regLen <= 0.0) {
        return 0.0;
    }

    if (params.type == GrainType::EndBurner) {
        int nEnds = numBurningEnds(params.inhibitedEnds);
        return static_cast<double>(nEnds) * 0.25 * PI * params.diameter * params.diameter;
    }

    if (params.type == GrainType::Conical) {
        auto [xStart, xEnd] = getEndPositions(r);
        double slope = (params.length > 0.0)
                           ? ((params.aftCoreDiameter - params.forwardCoreDiameter) / (2.0 * params.length))
                           : 0.0;
        double cosTheta = 1.0 / std::sqrt(1.0 + slope * slope);
        double m = (params.length > 0.0)
                       ? ((params.aftCoreDiameter - params.forwardCoreDiameter) / params.length)
                       : 0.0;
        double d0 = params.forwardCoreDiameter + (2.0 * r / cosTheta);

        auto diaAt = [&](double x) { return d0 + m * x; };
        double dStart = diaAt(xStart);
        double dEnd = diaAt(xEnd);

        if (dStart >= params.diameter && dEnd >= params.diameter) {
            return 0.0;
        }

        double a = xStart;
        double b = xEnd;
        if (m > 1.0e-12 && dEnd > params.diameter) {
            b = std::clamp((params.diameter - d0) / m, xStart, xEnd);
        } else if (m < -1.0e-12 && dStart > params.diameter) {
            a = std::clamp((params.diameter - d0) / m, xStart, xEnd);
        }

        double h = std::max(0.0, b - a);
        double da = std::clamp(diaAt(a), 0.0, params.diameter);
        double db = std::clamp(diaAt(b), 0.0, params.diameter);
        double dr = 0.5 * (db - da);
        double coreArea = PI * 0.5 * (da + db) * std::sqrt(h * h + dr * dr);

        double endArea = 0.0;
        if (params.inhibitedEnds == InhibitedEnds::Neither || params.inhibitedEnds == InhibitedEnds::Bottom) {
            if (dStart < params.diameter) {
                endArea += 0.25 * PI * (params.diameter * params.diameter - dStart * dStart);
            }
        }
        if (params.inhibitedEnds == InhibitedEnds::Neither || params.inhibitedEnds == InhibitedEnds::Top) {
            if (dEnd < params.diameter) {
                endArea += 0.25 * PI * (params.diameter * params.diameter - dEnd * dEnd);
            }
        }
        return coreArea + endArea;
    }

    if (params.type == GrainType::BATES || params.type == GrainType::RodTube) {
        double face = getFaceArea(r);
        double perim = getCorePerimeter(r);
        if (face <= 0.0 && perim <= 0.0) {
            return 0.0;
        }
        return perim * regLen + static_cast<double>(numBurningEnds(params.inhibitedEnds)) * face;
    }

    // EDT-backed perforated grains
    if (!setupDone_ || !paramsEqual(cachedParams_, params)) {
        simulationSetup(256);
    }
    if (r >= wallWeb_) {
        return 0.0;
    }
    double face = getFaceArea(r);
    double perim = getCorePerimeter(r);
    return perim * regLen + static_cast<double>(numBurningEnds(params.inhibitedEnds)) * face;
}

double Grain::getVolumeAtRegression(double regDist) const {
    double r = std::max(0.0, regDist);
    double regLen = getRegressedLength(r);
    if (regLen <= 0.0) {
        return 0.0;
    }

    if (params.type == GrainType::Conical) {
        auto [xStart, xEnd] = getEndPositions(r);
        double slope = (params.length > 0.0)
                           ? ((params.aftCoreDiameter - params.forwardCoreDiameter) / (2.0 * params.length))
                           : 0.0;
        double cosTheta = 1.0 / std::sqrt(1.0 + slope * slope);
        double m = (params.length > 0.0)
                       ? ((params.aftCoreDiameter - params.forwardCoreDiameter) / params.length)
                       : 0.0;
        double d0 = params.forwardCoreDiameter + (2.0 * r / cosTheta);
        auto diaAt = [&](double x) { return d0 + m * x; };

        double dStart = diaAt(xStart);
        double dEnd = diaAt(xEnd);
        if (dStart >= params.diameter && dEnd >= params.diameter) {
            return 0.0;
        }

        double a = xStart;
        double b = xEnd;
        if (m > 1.0e-12 && dEnd > params.diameter) {
            b = std::clamp((params.diameter - d0) / m, xStart, xEnd);
        } else if (m < -1.0e-12 && dStart > params.diameter) {
            a = std::clamp((params.diameter - d0) / m, xStart, xEnd);
        }

        double h = std::max(0.0, b - a);
        double da = std::clamp(diaAt(a), 0.0, params.diameter);
        double db = std::clamp(diaAt(b), 0.0, params.diameter);
        double outerVol = 0.25 * PI * params.diameter * params.diameter * h;
        double coreVol = (PI * h / 12.0) * (da * da + da * db + db * db);
        return std::max(0.0, outerVol - coreVol);
    }

    return getFaceArea(r) * regLen;
}

double Grain::getVolumeSlice(double regDist, double dRegDist) const {
    if (dRegDist <= 0.0) {
        return 0.0;
    }
    return std::max(0.0, getVolumeAtRegression(regDist) - getVolumeAtRegression(regDist + dRegDist));
}

double Grain::getWebLeft(double regDist) const {
    double r = std::max(0.0, regDist);
    double regLen = getRegressedLength(r);
    double axLeft = axialWebLeft(regLen, params.inhibitedEnds);

    if (params.type == GrainType::EndBurner) {
        return std::isfinite(axLeft) ? std::max(0.0, axLeft) : 0.0;
    }

    if (params.type == GrainType::BATES) {
        double radLeft = 0.5 * (params.diameter - (params.coreDiameter + 2.0 * r));
        return std::max(0.0, std::min(radLeft, axLeft));
    }

    if (params.type == GrainType::RodTube) {
        double tubeLeft = 0.5 * (params.diameter - (params.coreDiameter + 2.0 * r));
        double rodLeft = 0.5 * ((params.rodDiameter - 2.0 * r) - params.supportDiameter);
        double radLeft = std::max(tubeLeft, rodLeft);
        return std::max(0.0, std::min(radLeft, axLeft));
    }

    if (params.type == GrainType::Conical) {
        auto [xStart, xEnd] = getEndPositions(r);
        if (xEnd <= xStart) {
            return 0.0;
        }
        double slope = (params.length > 0.0)
                           ? ((params.aftCoreDiameter - params.forwardCoreDiameter) / (2.0 * params.length))
                           : 0.0;
        double cosTheta = 1.0 / std::sqrt(1.0 + slope * slope);
        double m = (params.length > 0.0)
                       ? ((params.aftCoreDiameter - params.forwardCoreDiameter) / params.length)
                       : 0.0;
        double d0 = params.forwardCoreDiameter + (2.0 * r / cosTheta);
        double dMin = std::min(d0 + m * xStart, d0 + m * xEnd);
        double radLeft = 0.5 * (params.diameter - dMin) * cosTheta;
        return std::max(0.0, std::min(radLeft, axLeft));
    }

    if (!setupDone_ || !paramsEqual(cachedParams_, params)) {
        simulationSetup(256);
    }
    double radLeft = wallWeb_ - r;
    return std::max(0.0, std::min(radLeft, axLeft));
}

bool Grain::isWebLeft(double regDist, double burnoutThres) const {
    return getWebLeft(regDist) > burnoutThres;
}

double Grain::getPortArea(double regDist) const {
    if (params.type == GrainType::EndBurner) {
        return -1.0;
    }

    double r = std::max(0.0, regDist);
    double diskArea = 0.25 * PI * params.diameter * params.diameter;

    if (params.type == GrainType::BATES) {
        double d = std::min(params.diameter, params.coreDiameter + 2.0 * r);
        return 0.25 * PI * d * d;
    }

    if (params.type == GrainType::RodTube) {
        double tubeID = std::min(params.diameter, params.coreDiameter + 2.0 * r);
        double rodOD = std::max(params.supportDiameter, params.rodDiameter - 2.0 * r);
        double area = 0.25 * PI * (tubeID * tubeID - rodOD * rodOD);
        return std::max(0.0, area);
    }

    if (params.type == GrainType::Conical) {
        auto [xStart, xEnd] = getEndPositions(r);
        if (xEnd <= xStart) {
            return diskArea;
        }
        double slope = (params.length > 0.0)
                           ? ((params.aftCoreDiameter - params.forwardCoreDiameter) / (2.0 * params.length))
                           : 0.0;
        double cosTheta = 1.0 / std::sqrt(1.0 + slope * slope);
        double m = (params.length > 0.0)
                       ? ((params.aftCoreDiameter - params.forwardCoreDiameter) / params.length)
                       : 0.0;
        double d0 = params.forwardCoreDiameter + (2.0 * r / cosTheta);
        double dMin = std::clamp(std::min(d0 + m * xStart, d0 + m * xEnd), 0.0, params.diameter);
        return 0.25 * PI * dMin * dMin;
    }

    return std::max(0.0, diskArea - getFaceArea(r));
}

double Grain::getBoundingVolume() const {
    return 0.25 * PI * params.diameter * params.diameter * params.length;
}

double Grain::getFreeVolume(double regDist) const {
    return std::max(0.0, getBoundingVolume() - getVolumeAtRegression(regDist));
}

double Grain::getMassFlux(double massIn, double dTime, double regDist,
                          double dRegDist, double position, double density) const {
    if (params.type == GrainType::EndBurner || dTime <= 0.0) {
        return 0.0;
    }

    double pos = std::clamp(position, 0.0, 1.0);
    double dVol = getVolumeSlice(regDist, dRegDist);
    double massFlowRate = (massIn + pos * dVol * density) / dTime;

    double portArea = 0.0;
    if (params.type == GrainType::Conical) {
        auto [xStart, xEnd] = getEndPositions(regDist);
        if (xEnd <= xStart) {
            portArea = 0.25 * PI * params.diameter * params.diameter;
        } else {
            double slope = (params.length > 0.0)
                               ? ((params.aftCoreDiameter - params.forwardCoreDiameter) / (2.0 * params.length))
                               : 0.0;
            double cosTheta = 1.0 / std::sqrt(1.0 + slope * slope);
            double m = (params.length > 0.0)
                           ? ((params.aftCoreDiameter - params.forwardCoreDiameter) / params.length)
                           : 0.0;
            double x = xStart + pos * (xEnd - xStart);
            double d = std::clamp(params.forwardCoreDiameter + m * x + (2.0 * regDist / cosTheta),
                                  0.0, params.diameter);
            portArea = 0.25 * PI * d * d;
        }
    } else {
        portArea = getPortArea(regDist);
    }

    if (portArea <= 1.0e-12) {
        return 0.0;
    }
    return massFlowRate / portArea;
}

double Grain::getPeakMassFlux(double massIn, double dTime, double regDist,
                              double dRegDist, double density) const {
    if (params.type == GrainType::EndBurner || dTime <= 0.0) {
        return 0.0;
    }
    if (params.type != GrainType::Conical) {
        return getMassFlux(massIn, dTime, regDist, dRegDist, 1.0, density);
    }

    double peak = 0.0;
    constexpr int kSamples = 16;
    for (int i = 0; i <= kSamples; ++i) {
        double pos = static_cast<double>(i) / static_cast<double>(kSamples);
        peak = std::max(peak, getMassFlux(massIn, dTime, regDist, dRegDist, pos, density));
    }
    return peak;
}

std::string Grain::getDetailsString(UnitSystem sys) const {
    std::ostringstream oss;
    std::string u = lengthUnitLabel(sys);
    oss << std::fixed << std::setprecision(1)
        << grainTypeToString(params.type)
        << " | D=" << lengthToDisplay(params.diameter, sys) << u
        << ", L=" << lengthToDisplay(params.length, sys) << u;

    switch (params.type) {
        case GrainType::BATES:
            oss << ", Core=" << lengthToDisplay(params.coreDiameter, sys) << u;
            break;
        case GrainType::Finocyl:
            oss << ", Core=" << lengthToDisplay(params.coreDiameter, sys) << u
                << ", Fins=" << params.numFins
                << " (" << lengthToDisplay(params.finLength, sys) << "x"
                << lengthToDisplay(params.finWidth, sys) << u << ")"
                << (params.invertedFins ? " [Inverted]" : "");
            break;
        case GrainType::Star:
            oss << ", Pts=" << params.numPoints
                << ", TipR=" << lengthToDisplay(params.pointLength, sys) << u
                << ", W=" << lengthToDisplay(params.pointWidth, sys) << u;
            break;
        case GrainType::MoonBurner:
            oss << ", Core=" << lengthToDisplay(params.coreDiameter, sys) << u
                << ", Off=" << lengthToDisplay(params.coreOffset, sys) << u;
            break;
        case GrainType::CGrain:
            oss << ", SlotW=" << lengthToDisplay(params.slotWidth, sys) << u
                << ", Off=" << lengthToDisplay(params.slotOffset, sys) << u;
            break;
        case GrainType::DGrain:
            oss << ", Off=" << lengthToDisplay(params.slotOffset, sys) << u;
            break;
        case GrainType::XCore:
            oss << ", Slot=" << lengthToDisplay(params.slotLength, sys) << "x"
                << lengthToDisplay(params.slotWidth, sys) << u;
            break;
        case GrainType::RodTube:
            oss << ", TubeID=" << lengthToDisplay(params.coreDiameter, sys) << u
                << ", RodOD=" << lengthToDisplay(params.rodDiameter, sys) << u;
            break;
        case GrainType::Conical:
            oss << ", FwdCore=" << lengthToDisplay(params.forwardCoreDiameter, sys) << u
                << ", AftCore=" << lengthToDisplay(params.aftCoreDiameter, sys) << u;
            break;
        case GrainType::EndBurner:
            oss << ", Solid End-Burner";
            break;
        case GrainType::WagonWheel:
            oss << ", Core=" << lengthToDisplay(params.coreDiameter, sys) << u
                << ", Spokes=" << params.numFins << "+" << params.numFins;
            break;
    }

    oss << ", Inhibited=" << inhibitedEndsToString(params.inhibitedEnds);
    return oss.str();
}

std::vector<SimAlert> Grain::validate() const {
    std::vector<SimAlert> alerts;
    std::string loc = grainTypeToString(params.type) + " Grain";

    if (params.diameter <= 0.0) {
        alerts.push_back({AlertLevel::Error, AlertType::Geometry, loc,
                          "Grain diameter must be positive."});
        return alerts;
    }
    if (params.length <= 0.0) {
        alerts.push_back({AlertLevel::Error, AlertType::Geometry, loc,
                          "Grain length must be positive."});
        return alerts;
    }

    switch (params.type) {
        case GrainType::BATES:
            if (params.coreDiameter <= 0.0 || params.coreDiameter >= params.diameter) {
                alerts.push_back({AlertLevel::Error, AlertType::Geometry, loc,
                                  "Core diameter must be strictly between 0 and grain diameter."});
            }
            break;

        case GrainType::Finocyl:
            if (params.coreDiameter <= 0.0 || params.coreDiameter >= params.diameter) {
                alerts.push_back({AlertLevel::Error, AlertType::Geometry, loc,
                                  "Core diameter must be strictly between 0 and grain diameter."});
            }
            if (params.numFins < 1) {
                alerts.push_back({AlertLevel::Error, AlertType::Geometry, loc,
                                  "Finocyl must have at least 1 fin."});
            }
            if (params.finWidth <= 0.0 || params.finLength < 0.0) {
                alerts.push_back({AlertLevel::Error, AlertType::Geometry, loc,
                                  "Fin width must be positive and fin length non-negative."});
            }
            if (params.coreDiameter + 2.0 * params.finLength >= params.diameter) {
                alerts.push_back({params.invertedFins ? AlertLevel::Error : AlertLevel::Warning,
                                  AlertType::Geometry, loc,
                                  "Fin tips reach or exceed outer grain diameter."});
            }
            break;

        case GrainType::Star:
            if (params.numPoints < 2) {
                alerts.push_back({AlertLevel::Error, AlertType::Geometry, loc,
                                  "Star grain must have at least 2 points."});
            }
            if (params.pointLength <= 0.0 || params.pointWidth <= 0.0) {
                alerts.push_back({AlertLevel::Error, AlertType::Geometry, loc,
                                  "Star point length and width must be positive."});
            }
            if (2.0 * params.pointLength >= params.diameter) {
                alerts.push_back({AlertLevel::Warning, AlertType::Geometry, loc,
                                  "Star points reach or exceed outer grain diameter."});
            }
            break;

        case GrainType::MoonBurner:
            if (params.coreDiameter <= 0.0 || params.coreDiameter >= params.diameter) {
                alerts.push_back({AlertLevel::Error, AlertType::Geometry, loc,
                                  "Core diameter must be strictly between 0 and grain diameter."});
            }
            if (params.coreOffset < 0.0) {
                alerts.push_back({AlertLevel::Error, AlertType::Geometry, loc,
                                  "Core offset cannot be negative."});
            }
            if (params.coreOffset + 0.5 * params.coreDiameter >= 0.5 * params.diameter) {
                alerts.push_back({AlertLevel::Warning, AlertType::Geometry, loc,
                                  "Offset core intersects the outer grain wall."});
            }
            break;

        case GrainType::CGrain:
            if (params.slotWidth <= 0.0 || params.slotWidth >= params.diameter) {
                alerts.push_back({AlertLevel::Error, AlertType::Geometry, loc,
                                  "Slot width must be strictly between 0 and grain diameter."});
            }
            if (std::abs(params.slotOffset) >= 0.5 * params.diameter) {
                alerts.push_back({AlertLevel::Error, AlertType::Geometry, loc,
                                  "Slot offset exceeds grain radius."});
            }
            break;

        case GrainType::DGrain:
            if (std::abs(params.slotOffset) >= 0.5 * params.diameter) {
                alerts.push_back({AlertLevel::Error, AlertType::Geometry, loc,
                                  "Chord offset exceeds grain radius."});
            }
            break;

        case GrainType::XCore:
            if (params.slotWidth <= 0.0 || params.slotLength <= 0.0) {
                alerts.push_back({AlertLevel::Error, AlertType::Geometry, loc,
                                  "X-Core slot width and length must be positive."});
            }
            if (2.0 * params.slotLength >= params.diameter) {
                alerts.push_back({AlertLevel::Warning, AlertType::Geometry, loc,
                                  "X-Core slots reach or exceed outer grain diameter."});
            }
            break;

        case GrainType::RodTube:
            if (params.coreDiameter <= 0.0 || params.coreDiameter >= params.diameter) {
                alerts.push_back({AlertLevel::Error, AlertType::Geometry, loc,
                                  "Tube inner diameter must be between 0 and grain diameter."});
            }
            if (params.rodDiameter <= 0.0 || params.rodDiameter >= params.coreDiameter) {
                alerts.push_back({AlertLevel::Error, AlertType::Geometry, loc,
                                  "Rod outer diameter must be between 0 and tube inner diameter."});
            }
            if (params.supportDiameter < 0.0 || params.supportDiameter >= params.rodDiameter) {
                alerts.push_back({AlertLevel::Error, AlertType::Geometry, loc,
                                  "Support diameter must be non-negative and smaller than rod diameter."});
            }
            break;

        case GrainType::Conical:
            if (params.forwardCoreDiameter <= 0.0 || params.forwardCoreDiameter >= params.diameter ||
                params.aftCoreDiameter <= 0.0 || params.aftCoreDiameter >= params.diameter) {
                alerts.push_back({AlertLevel::Error, AlertType::Geometry, loc,
                                  "Forward and aft core diameters must be between 0 and grain diameter."});
            }
            break;

        case GrainType::EndBurner:
            if (params.inhibitedEnds == InhibitedEnds::Both) {
                alerts.push_back({AlertLevel::Error, AlertType::Geometry, loc,
                                  "EndBurner grain cannot have both ends inhibited."});
            }
            break;

        case GrainType::WagonWheel:
            if (params.coreDiameter <= 0.0 || params.coreDiameter >= params.diameter) {
                alerts.push_back({AlertLevel::Error, AlertType::Geometry, loc,
                                  "Core diameter must be strictly between 0 and grain diameter."});
            }
            if (params.numFins < 1) {
                alerts.push_back({AlertLevel::Error, AlertType::Geometry, loc,
                                  "WagonWheel must have at least 1 primary spoke."});
            }
            if (params.finWidth <= 0.0 || params.finLength < 0.0 ||
                params.spokeWidth2 < 0.0 || params.spokeLength2 < 0.0) {
                alerts.push_back({AlertLevel::Error, AlertType::Geometry, loc,
                                  "Spoke dimensions must be valid and non-negative."});
            }
            if (params.coreDiameter + 2.0 * std::max(params.finLength, params.spokeLength2) >= params.diameter) {
                alerts.push_back({AlertLevel::Warning, AlertType::Geometry, loc,
                                  "WagonWheel spokes reach or exceed outer grain diameter."});
            }
            break;
    }

    if (!isAnalyticalGrain(params.type)) {
        simulationSetup(256);
        if (wallWeb_ <= 0.0) {
            alerts.push_back({AlertLevel::Error, AlertType::Geometry, loc,
                              "Grain geometry has zero remaining propellant web."});
        }
    }

    return alerts;
}

GrainCrossSectionData Grain::generateCrossSectionData(int mapDim, int numContours) const {
    GrainCrossSectionData data;
    int dim = std::max(32, mapDim);
    data.dim = dim;

    if (!isAnalyticalGrain(params.type)) {
        simulationSetup(dim);
        if (edt_) {
            data.coreMap = edt_->coreMap;
            data.mask = edt_->mask;
            data.regressionMap = edt_->regressionMap;
            data.maxNormDist = edt_->maxNormDist;
            data.contours = edt_->extractContours(numContours);
        }
        return data;
    }

    // Build EDT cross-section for analytical grains so renderers can visualize any grain type
    EdtField tempField;
    tempField.init(dim, std::max(params.diameter, 1.0e-4));
    populateFmmCoreMap(tempField);
    tempField.computeRegressionTables();

    data.contours = tempField.extractContours(numContours);
    data.maxNormDist = tempField.maxNormDist;
    data.coreMap = std::move(tempField.coreMap);
    data.mask = std::move(tempField.mask);
    data.regressionMap = std::move(tempField.regressionMap);
    return data;
}

} // namespace hypermotor
