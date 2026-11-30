#include "hypermotor/diagrams.hpp"
#include "hypermotor/units.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <string>
#include <vector>

namespace hypermotor {

namespace {

std::string escapeXml(const std::string& s) {
    std::string out;
    out.reserve(s.size() + 8);
    for (char c : s) {
        switch (c) {
            case '&':  out += "&amp;"; break;
            case '<':  out += "&lt;"; break;
            case '>':  out += "&gt;"; break;
            case '"':  out += "&quot;"; break;
            case '\'': out += "&apos;"; break;
            default:   out += c; break;
        }
    }
    return out;
}

std::string fmt(double val, int prec = 2) {
    if (!std::isfinite(val)) return "0";
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(prec) << val;
    return oss.str();
}

std::string fmtLen(double meters, UnitSystem units, bool dual = false) {
    double primary = lengthToDisplay(meters, units);
    int prec = (units == UnitSystem::SI) ? 1 : 3;
    std::string s = fmt(primary, prec) + " " + lengthUnitLabel(units);
    if (dual) {
        UnitSystem other = (units == UnitSystem::SI) ? UnitSystem::Imperial : UnitSystem::SI;
        int prec2 = (other == UnitSystem::SI) ? 1 : 3;
        s += " (" + fmt(lengthToDisplay(meters, other), prec2) + " " + lengthUnitLabel(other) + ")";
    }
    return s;
}

std::string fmtPres(double pa, UnitSystem units) {
    double val = pressureToDisplay(pa, units);
    int prec = (units == UnitSystem::SI) ? 2 : 0;
    return fmt(val, prec) + " " + pressureUnitLabel(units);
}

[[maybe_unused]] std::string fmtForce(double n, UnitSystem units) {
    double val = forceToDisplay(n, units);
    return fmt(val, 1) + " " + forceUnitLabel(units);
}

std::string fmtMass(double kg, UnitSystem units) {
    double val = massToDisplay(kg, units);
    return fmt(val, 3) + " " + massUnitLabel(units);
}

void writeSvgGridAndBorder(std::ostringstream& os, int W, int H, const std::string& drawingTitle,
                           const std::string& drawingId) {
    os << "<defs>\n"
       << "  <pattern id=\"gridSmall\" width=\"20\" height=\"20\" patternUnits=\"userSpaceOnUse\">\n"
       << "    <path d=\"M 20 0 L 0 0 0 20\" fill=\"none\" stroke=\"#12243A\" stroke-width=\"0.7\"/>\n"
       << "  </pattern>\n"
       << "  <pattern id=\"gridMajor\" width=\"100\" height=\"100\" patternUnits=\"userSpaceOnUse\">\n"
       << "    <rect width=\"100\" height=\"100\" fill=\"url(#gridSmall)\"/>\n"
       << "    <path d=\"M 100 0 L 0 0 0 100\" fill=\"none\" stroke=\"#1A3554\" stroke-width=\"1.2\"/>\n"
       << "  </pattern>\n"
       << "  <pattern id=\"casingHatch\" width=\"8\" height=\"8\" patternTransform=\"rotate(45)\" patternUnits=\"userSpaceOnUse\">\n"
       << "    <line x1=\"0\" y1=\"0\" x2=\"0\" y2=\"8\" stroke=\"#5E88B0\" stroke-width=\"1.4\"/>\n"
       << "  </pattern>\n"
       << "  <pattern id=\"propHatch\" width=\"10\" height=\"10\" patternTransform=\"rotate(-45)\" patternUnits=\"userSpaceOnUse\">\n"
       << "    <rect width=\"10\" height=\"10\" fill=\"#2A1D12\"/>\n"
       << "    <line x1=\"0\" y1=\"0\" x2=\"0\" y2=\"10\" stroke=\"#D97724\" stroke-width=\"1.5\" stroke-opacity=\"0.65\"/>\n"
       << "  </pattern>\n"
       << "  <pattern id=\"nozzleHatch\" width=\"7\" height=\"7\" patternTransform=\"rotate(30)\" patternUnits=\"userSpaceOnUse\">\n"
       << "    <rect width=\"7\" height=\"7\" fill=\"#1B2836\"/>\n"
       << "    <line x1=\"0\" y1=\"0\" x2=\"0\" y2=\"7\" stroke=\"#64B5F6\" stroke-width=\"1.3\" stroke-opacity=\"0.55\"/>\n"
       << "  </pattern>\n"
       << "  <marker id=\"arrowEnd\" viewBox=\"0 0 10 10\" refX=\"9\" refY=\"5\" markerWidth=\"7\" markerHeight=\"7\" orient=\"auto-start-reverse\">\n"
       << "    <path d=\"M 0 1.5 L 10 5 L 0 8.5 z\" fill=\"#FFD54F\"/>\n"
       << "  </marker>\n"
       << "  <marker id=\"arrowCyan\" viewBox=\"0 0 10 10\" refX=\"9\" refY=\"5\" markerWidth=\"6\" markerHeight=\"6\" orient=\"auto-start-reverse\">\n"
       << "    <path d=\"M 0 1.5 L 10 5 L 0 8.5 z\" fill=\"#4FC3F7\"/>\n"
       << "  </marker>\n"
       << "</defs>\n";

    // Blueprint background
    os << "<rect width=\"" << W << "\" height=\"" << H << "\" fill=\"#0A1523\"/>\n";
    os << "<rect x=\"20\" y=\"20\" width=\"" << (W - 40) << "\" height=\"" << (H - 40)
       << "\" fill=\"url(#gridMajor)\" stroke=\"#4FC3F7\" stroke-width=\"2\"/>\n";
    os << "<rect x=\"28\" y=\"28\" width=\"" << (W - 56) << "\" height=\"" << (H - 56)
       << "\" fill=\"none\" stroke=\"#2C587C\" stroke-width=\"1\"/>\n";

    // Sheet border zone markers (1..6 top/bottom, A..D left/right)
    const int cols = 6;
    const int rows = 4;
    for (int i = 0; i < cols; ++i) {
        double x = 28.0 + (i + 0.5) * (W - 56) / cols;
        os << "<text x=\"" << x << "\" y=\"15\" fill=\"#6FA8DC\" font-family=\"Consolas,monospace\" font-size=\"11\" text-anchor=\"middle\">"
           << (i + 1) << "</text>\n";
        os << "<text x=\"" << x << "\" y=\"" << (H - 6) << "\" fill=\"#6FA8DC\" font-family=\"Consolas,monospace\" font-size=\"11\" text-anchor=\"middle\">"
           << (i + 1) << "</text>\n";
    }
    for (int j = 0; j < rows; ++j) {
        double y = 28.0 + (j + 0.5) * (H - 56) / rows + 4.0;
        char ch = static_cast<char>('A' + j);
        os << "<text x=\"11\" y=\"" << y << "\" fill=\"#6FA8DC\" font-family=\"Consolas,monospace\" font-size=\"11\" text-anchor=\"middle\">"
           << ch << "</text>\n";
        os << "<text x=\"" << (W - 11) << "\" y=\"" << y << "\" fill=\"#6FA8DC\" font-family=\"Consolas,monospace\" font-size=\"11\" text-anchor=\"middle\">"
           << ch << "</text>\n";
    }

    // Header banner inside top-left
    os << "<rect x=\"36\" y=\"36\" width=\"540\" height=\"34\" fill=\"#0E2034\" stroke=\"#3874A8\" stroke-width=\"1\"/>\n"
       << "<text x=\"48\" y=\"58\" fill=\"#E0F2FE\" font-family=\"Consolas,monospace\" font-size=\"15\" font-weight=\"bold\">"
       << escapeXml(drawingTitle) << "</text>\n"
       << "<text x=\"564\" y=\"58\" fill=\"#81D4FA\" font-family=\"Consolas,monospace\" font-size=\"11\" text-anchor=\"end\">"
       << escapeXml(drawingId) << "</text>\n";
}

void drawDimensionH(std::ostringstream& os, double x1, double x2, double y, double extFromY,
                    const std::string& label, bool labelBelow = true) {
    if (std::abs(x2 - x1) < 2.0) return;
    double xa = std::min(x1, x2);
    double xb = std::max(x1, x2);
    double dir = (y >= extFromY) ? 1.0 : -1.0;
    os << "<line x1=\"" << xa << "\" y1=\"" << extFromY << "\" x2=\"" << xa << "\" y2=\"" << (y + dir * 6.0)
       << "\" stroke=\"#B0BEC5\" stroke-width=\"0.9\" stroke-opacity=\"0.8\"/>\n";
    os << "<line x1=\"" << xb << "\" y1=\"" << extFromY << "\" x2=\"" << xb << "\" y2=\"" << (y + dir * 6.0)
       << "\" stroke=\"#B0BEC5\" stroke-width=\"0.9\" stroke-opacity=\"0.8\"/>\n";
    os << "<line x1=\"" << xa << "\" y1=\"" << y << "\" x2=\"" << xb << "\" y2=\"" << y
       << "\" stroke=\"#FFD54F\" stroke-width=\"1.3\" marker-start=\"url(#arrowEnd)\" marker-end=\"url(#arrowEnd)\"/>\n";
    double ty = labelBelow ? (y + 15.0) : (y - 6.0);
    double mx = 0.5 * (xa + xb);
    os << "<rect x=\"" << (mx - label.size() * 3.5 - 4) << "\" y=\"" << (ty - 11)
       << "\" width=\"" << (label.size() * 7.0 + 8) << "\" height=\"14\" fill=\"#0A1523\" fill-opacity=\"0.85\"/>\n";
    os << "<text x=\"" << mx << "\" y=\"" << ty
       << "\" fill=\"#FFD54F\" font-family=\"Consolas,monospace\" font-size=\"11\" text-anchor=\"middle\">"
       << escapeXml(label) << "</text>\n";
}

void drawDimensionV(std::ostringstream& os, double x, double y1, double y2, double extFromX,
                    const std::string& label, bool labelRight = true) {
    if (std::abs(y2 - y1) < 2.0) return;
    double ya = std::min(y1, y2);
    double yb = std::max(y1, y2);
    double dir = (x >= extFromX) ? 1.0 : -1.0;
    os << "<line x1=\"" << extFromX << "\" y1=\"" << ya << "\" x2=\"" << (x + dir * 6.0) << "\" y2=\"" << ya
       << "\" stroke=\"#B0BEC5\" stroke-width=\"0.9\" stroke-opacity=\"0.8\"/>\n";
    os << "<line x1=\"" << extFromX << "\" y1=\"" << yb << "\" x2=\"" << (x + dir * 6.0) << "\" y2=\"" << yb
       << "\" stroke=\"#B0BEC5\" stroke-width=\"0.9\" stroke-opacity=\"0.8\"/>\n";
    os << "<line x1=\"" << x << "\" y1=\"" << ya << "\" x2=\"" << x << "\" y2=\"" << yb
       << "\" stroke=\"#FFD54F\" stroke-width=\"1.3\" marker-start=\"url(#arrowEnd)\" marker-end=\"url(#arrowEnd)\"/>\n";
    double my = 0.5 * (ya + yb);
    double tx = labelRight ? (x + 8.0) : (x - 8.0);
    std::string anchor = labelRight ? "start" : "end";
    os << "<text x=\"" << tx << "\" y=\"" << (my + 4.0)
       << "\" fill=\"#FFD54F\" font-family=\"Consolas,monospace\" font-size=\"11\" text-anchor=\"" << anchor << "\">"
       << escapeXml(label) << "</text>\n";
}

void hslToRgb(double hDeg, double s, double l, int& r, int& g, int& b) {
    double c = (1.0 - std::abs(2.0 * l - 1.0)) * s;
    double hp = std::fmod(hDeg, 360.0) / 60.0;
    if (hp < 0.0) hp += 6.0;
    double x = c * (1.0 - std::abs(std::fmod(hp, 2.0) - 1.0));
    double r1 = 0, g1 = 0, b1 = 0;
    if (hp < 1.0)      { r1 = c; g1 = x; b1 = 0; }
    else if (hp < 2.0) { r1 = x; g1 = c; b1 = 0; }
    else if (hp < 3.0) { r1 = 0; g1 = c; b1 = x; }
    else if (hp < 4.0) { r1 = 0; g1 = x; b1 = c; }
    else if (hp < 5.0) { r1 = x; g1 = 0; b1 = c; }
    else               { r1 = c; g1 = 0; b1 = x; }
    double m = l - 0.5 * c;
    r = static_cast<int>(std::clamp((r1 + m) * 255.0, 0.0, 255.0));
    g = static_cast<int>(std::clamp((g1 + m) * 255.0, 0.0, 255.0));
    b = static_cast<int>(std::clamp((b1 + m) * 255.0, 0.0, 255.0));
}

bool grainParamsEqual(const GrainParams& a, const GrainParams& b) {
    return a.type == b.type &&
           std::abs(a.diameter - b.diameter) < 1e-7 &&
           std::abs(a.length - b.length) < 1e-7 &&
           a.inhibitedEnds == b.inhibitedEnds &&
           std::abs(a.coreDiameter - b.coreDiameter) < 1e-7 &&
           std::abs(a.coreOffset - b.coreOffset) < 1e-7 &&
           a.numFins == b.numFins &&
           std::abs(a.finWidth - b.finWidth) < 1e-7 &&
           std::abs(a.finLength - b.finLength) < 1e-7 &&
           a.invertedFins == b.invertedFins &&
           a.numPoints == b.numPoints &&
           std::abs(a.pointLength - b.pointLength) < 1e-7 &&
           std::abs(a.pointWidth - b.pointWidth) < 1e-7 &&
           std::abs(a.slotWidth - b.slotWidth) < 1e-7 &&
           std::abs(a.slotLength - b.slotLength) < 1e-7 &&
           std::abs(a.slotOffset - b.slotOffset) < 1e-7 &&
           std::abs(a.rodDiameter - b.rodDiameter) < 1e-7 &&
           std::abs(a.supportDiameter - b.supportDiameter) < 1e-7 &&
           std::abs(a.forwardCoreDiameter - b.forwardCoreDiameter) < 1e-7 &&
           std::abs(a.aftCoreDiameter - b.aftCoreDiameter) < 1e-7 &&
           std::abs(a.spokeLength2 - b.spokeLength2) < 1e-7 &&
           std::abs(a.spokeWidth2 - b.spokeWidth2) < 1e-7;
}

double inferChamberDiameter(const Motor& motor) {
    double maxD = 0.0;
    for (const auto& g : motor.grains) {
        maxD = std::max(maxD, g.params.diameter);
    }
    if (maxD <= 0.0) {
        maxD = std::max(0.05, motor.nozzle.throat * motor.nozzle.convEntranceRatio);
    }
    return maxD;
}

double inferGamma(const Motor& motor, double pChamber) {
    if (!motor.propellant.tabs.empty()) {
        return motor.propellant.getCombustionProperties(pChamber).k;
    }
    return 1.22;
}

bool writeTextFile(const std::string& path, const std::string& content) {
    std::ofstream ofs(path, std::ios::binary);
    if (!ofs.is_open()) return false;
    ofs << content;
    return ofs.good();
}

} // namespace

namespace detail {

std::string buildMotorAssemblyBlueprintSVG(const Motor& motor, const SimResult& sim,
                                           UnitSystem units, bool xmlHeader) {
    const int W = 1400;
    const int H = 860;
    std::ostringstream os;
    if (xmlHeader) {
        os << "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n";
    }
    os << "<svg xmlns=\"http://www.w3.org/2000/svg\" viewBox=\"0 0 " << W << " " << H
       << "\" width=\"100%\" height=\"100%\" style=\"background:#0A1523;\">\n";

    writeSvgGridAndBorder(os, W, H,
                          "HYPERMOTOR // MOTOR ASSEMBLY LONGITUDINAL CUTAWAY",
                          "DWG NO: HM-ASM-001");

    const double chamberDia = inferChamberDiameter(motor);
    const double casingWall = std::max(0.002, motor.config.casingWallThicknessM);
    const double casingOD = chamberDia + 2.0 * casingWall;
    const double linerThick = 0.0018;
    const double fwdClosureLen = std::max(0.018, chamberDia * 0.22);
    const double grainGap = (motor.grains.size() > 1) ? 0.003 : 0.0;

    double propStackLen = 0.0;
    for (size_t i = 0; i < motor.grains.size(); ++i) {
        propStackLen += std::max(0.005, motor.grains[i].params.length);
        if (i + 1 < motor.grains.size()) propStackLen += grainGap;
    }
    if (propStackLen <= 0.0) propStackLen = 0.15;

    const double pChamber = (sim.maxPressure > 1e5) ? sim.maxPressure : 4.0e6;
    const double gamma = inferGamma(motor, pChamber);
    const auto stations = motor.nozzle.generateAxisymmetricProfile(80, chamberDia, gamma, pChamber);
    const double nozzleLen = stations.empty()
        ? motor.nozzle.getTotalLength(chamberDia)
        : stations.back().x;

    const double aftRetainerExtra = 0.008;
    const double totalMotorLen = fwdClosureLen + propStackLen + nozzleLen;
    const double maxRadial = std::max(casingOD * 0.5, motor.nozzle.exit * 0.5 + casingWall);

    // Drawing viewport for assembly
    const double drawLeft = 175.0;
    const double drawRight = 1230.0;
    const double drawTop = 140.0;
    const double drawBottom = 520.0;
    const double cy = 0.5 * (drawTop + drawBottom);

    double scaleX = (drawRight - drawLeft) / std::max(0.05, totalMotorLen);
    double scaleY = (drawBottom - drawTop) * 0.44 / std::max(0.01, maxRadial);
    // Keep realistic aspect ratio, but clamp extreme slenderness so radial detail stays readable
    double scale = std::min(scaleX, scaleY);
    if (scaleX / scale > 2.4) {
        // Long slender motor: keep proportional if feasible, or cap distortion slightly while keeping readable
        scale = std::min(scaleY, scaleX * 1.0);
    }
    // Use isotropic scale centered nicely
    double pixelLen = totalMotorLen * scale;
    double x0 = 0.5 * (drawLeft + drawRight - pixelLen);
    auto sx = [&](double xMeters) { return x0 + xMeters * scale; };
    auto sy = [&](double rMeters) { return cy - rMeters * scale; }; // r > 0 is top, r < 0 is bottom

    const double rCasOut = casingOD * 0.5;
    const double rCasIn = chamberDia * 0.5 + linerThick;
    const double rChamb = chamberDia * 0.5;

    // 1. Casing outer & inner walls (spans forward closure through nozzle convergent/retainer)
    const double casingEndX = fwdClosureLen + propStackLen + std::min(nozzleLen * 0.55, nozzleLen) + aftRetainerExtra;
    const double xCasStart = sx(0.0);
    const double xCasEnd = sx(casingEndX);

    // Top casing wall
    os << "<rect x=\"" << xCasStart << "\" y=\"" << sy(rCasOut)
       << "\" width=\"" << (xCasEnd - xCasStart) << "\" height=\"" << ((rCasOut - rCasIn) * scale)
       << "\" fill=\"url(#casingHatch)\" stroke=\"#81D4FA\" stroke-width=\"1.4\"/>\n";
    // Bottom casing wall
    os << "<rect x=\"" << xCasStart << "\" y=\"" << sy(-rCasIn)
       << "\" width=\"" << (xCasEnd - xCasStart) << "\" height=\"" << ((rCasOut - rCasIn) * scale)
       << "\" fill=\"url(#casingHatch)\" stroke=\"#81D4FA\" stroke-width=\"1.4\"/>\n";

    // Thermal liner sleeve along propellant bay
    double xPropStart = sx(fwdClosureLen);
    double xPropEnd = sx(fwdClosureLen + propStackLen);
    os << "<rect x=\"" << xPropStart << "\" y=\"" << sy(rCasIn)
       << "\" width=\"" << (xPropEnd - xPropStart) << "\" height=\"" << ((rCasIn - rChamb) * scale)
       << "\" fill=\"#37474F\" stroke=\"#607D8B\" stroke-width=\"0.8\"/>\n";
    os << "<rect x=\"" << xPropStart << "\" y=\"" << sy(-rChamb)
       << "\" width=\"" << (xPropEnd - xPropStart) << "\" height=\"" << ((rCasIn - rChamb) * scale)
       << "\" fill=\"#37474F\" stroke=\"#607D8B\" stroke-width=\"0.8\"/>\n";

    // 2. Forward Closure
    double xFwdEnd = sx(fwdClosureLen);
    os << "<rect x=\"" << xCasStart << "\" y=\"" << sy(rCasIn)
       << "\" width=\"" << (xFwdEnd - xCasStart) << "\" height=\"" << (2.0 * rCasIn * scale)
       << "\" fill=\"#1B3148\" stroke=\"#81D4FA\" stroke-width=\"1.3\"/>\n";
    // O-ring grooves on forward closure
    double oRingW = std::max(3.0, fwdClosureLen * 0.14 * scale);
    double oRingH = std::max(2.5, casingWall * 0.55 * scale);
    double oRingX = xCasStart + (xFwdEnd - xCasStart) * 0.45;
    os << "<rect x=\"" << oRingX << "\" y=\"" << (sy(rCasIn) - oRingH * 0.4)
       << "\" width=\"" << oRingW << "\" height=\"" << oRingH << "\" rx=\"1.5\" fill=\"#FF5252\"/>\n";
    os << "<rect x=\"" << oRingX << "\" y=\"" << (sy(-rCasIn) - oRingH * 0.6)
       << "\" width=\"" << oRingW << "\" height=\"" << oRingH << "\" rx=\"1.5\" fill=\"#FF5252\"/>\n";

    // 3. Propellant Grains
    double curX = fwdClosureLen;
    for (size_t i = 0; i < motor.grains.size(); ++i) {
        const auto& gp = motor.grains[i].params;
        double gLen = std::max(0.005, gp.length);
        double gRad = std::max(0.005, gp.diameter * 0.5);
        double gx1 = sx(curX);
        double gx2 = sx(curX + gLen);

        double rFwdTop = 0.0, rAftTop = 0.0, rFwdBot = 0.0, rAftBot = 0.0;
        if (gp.type == GrainType::EndBurner) {
            rFwdTop = rAftTop = rFwdBot = rAftBot = 0.0;
        } else if (gp.type == GrainType::Conical) {
            rFwdTop = rFwdBot = std::min(gRad * 0.92, gp.forwardCoreDiameter * 0.5);
            rAftTop = rAftBot = std::min(gRad * 0.92, gp.aftCoreDiameter * 0.5);
        } else if (gp.type == GrainType::MoonBurner) {
            double rC = std::min(gRad * 0.85, gp.coreDiameter * 0.5);
            double off = std::clamp(gp.coreOffset, -gRad + rC, gRad - rC);
            rFwdTop = rAftTop = std::max(0.0, rC + off);
            rFwdBot = rAftBot = std::max(0.0, rC - off);
        } else {
            double rC = std::min(gRad * 0.92, gp.coreDiameter * 0.5);
            rFwdTop = rAftTop = rFwdBot = rAftBot = rC;
        }

        if (gp.type == GrainType::EndBurner) {
            os << "<rect x=\"" << gx1 << "\" y=\"" << sy(gRad)
               << "\" width=\"" << (gx2 - gx1) << "\" height=\"" << (2.0 * gRad * scale)
               << "\" fill=\"url(#propHatch)\" stroke=\"#FFAB40\" stroke-width=\"1.2\"/>\n";
        } else {
            // Top propellant polygon
            os << "<polygon points=\""
               << gx1 << "," << sy(gRad) << " "
               << gx2 << "," << sy(gRad) << " "
               << gx2 << "," << sy(rAftTop) << " "
               << gx1 << "," << sy(rFwdTop)
               << "\" fill=\"url(#propHatch)\" stroke=\"#FFAB40\" stroke-width=\"1.2\"/>\n";
            // Bottom propellant polygon
            os << "<polygon points=\""
               << gx1 << "," << sy(-rFwdBot) << " "
               << gx2 << "," << sy(-rAftBot) << " "
               << gx2 << "," << sy(-gRad) << " "
               << gx1 << "," << sy(-gRad)
               << "\" fill=\"url(#propHatch)\" stroke=\"#FFAB40\" stroke-width=\"1.2\"/>\n";
        }

        // Rod-tube central rod
        if (gp.type == GrainType::RodTube && gp.rodDiameter > 0.0) {
            double rRod = std::min(rFwdTop * 0.85, gp.rodDiameter * 0.5);
            os << "<rect x=\"" << gx1 << "\" y=\"" << sy(rRod)
               << "\" width=\"" << (gx2 - gx1) << "\" height=\"" << (2.0 * rRod * scale)
               << "\" fill=\"url(#propHatch)\" stroke=\"#FFCA28\" stroke-width=\"1.1\"/>\n";
        }

        // Fin / Star / Slot projection dashed envelope
        if (gp.type == GrainType::Finocyl || gp.type == GrainType::WagonWheel) {
            double rEnv = std::min(gRad * 0.96, gp.coreDiameter * 0.5 + gp.finLength);
            os << "<line x1=\"" << gx1 << "\" y1=\"" << sy(rEnv) << "\" x2=\"" << gx2 << "\" y2=\"" << sy(rEnv)
               << "\" stroke=\"#FFCC80\" stroke-width=\"0.9\" stroke-dasharray=\"5 3\"/>\n";
            os << "<line x1=\"" << gx1 << "\" y1=\"" << sy(-rEnv) << "\" x2=\"" << gx2 << "\" y2=\"" << sy(-rEnv)
               << "\" stroke=\"#FFCC80\" stroke-width=\"0.9\" stroke-dasharray=\"5 3\"/>\n";
        } else if (gp.type == GrainType::Star) {
            double rEnv = std::min(gRad * 0.96, gp.pointLength);
            os << "<line x1=\"" << gx1 << "\" y1=\"" << sy(rEnv) << "\" x2=\"" << gx2 << "\" y2=\"" << sy(rEnv)
               << "\" stroke=\"#FFCC80\" stroke-width=\"0.9\" stroke-dasharray=\"5 3\"/>\n";
            os << "<line x1=\"" << gx1 << "\" y1=\"" << sy(-rEnv) << "\" x2=\"" << gx2 << "\" y2=\"" << sy(-rEnv)
               << "\" stroke=\"#FFCC80\" stroke-width=\"0.9\" stroke-dasharray=\"5 3\"/>\n";
        }

        // End inhibition markers (Top = forward/left end, Bottom = aft/right end)
        const bool inhibFwd = (gp.inhibitedEnds == InhibitedEnds::Top || gp.inhibitedEnds == InhibitedEnds::Both);
        const bool inhibAft = (gp.inhibitedEnds == InhibitedEnds::Bottom || gp.inhibitedEnds == InhibitedEnds::Both);
        if (inhibFwd) {
            os << "<line x1=\"" << gx1 << "\" y1=\"" << sy(gRad) << "\" x2=\"" << gx1 << "\" y2=\"" << sy(rFwdTop)
               << "\" stroke=\"#FF5252\" stroke-width=\"3.2\"/>\n";
            os << "<line x1=\"" << gx1 << "\" y1=\"" << sy(-rFwdBot) << "\" x2=\"" << gx1 << "\" y2=\"" << sy(-gRad)
               << "\" stroke=\"#FF5252\" stroke-width=\"3.2\"/>\n";
        }
        if (inhibAft) {
            os << "<line x1=\"" << gx2 << "\" y1=\"" << sy(gRad) << "\" x2=\"" << gx2 << "\" y2=\"" << sy(rAftTop)
               << "\" stroke=\"#FF5252\" stroke-width=\"3.2\"/>\n";
            os << "<line x1=\"" << gx2 << "\" y1=\"" << sy(-rAftBot) << "\" x2=\"" << gx2 << "\" y2=\"" << sy(-gRad)
               << "\" stroke=\"#FF5252\" stroke-width=\"3.2\"/>\n";
        }

        // Grain index label
        os << "<text x=\"" << (0.5 * (gx1 + gx2)) << "\" y=\"" << (sy(gRad) - 7.0)
           << "\" fill=\"#FFCC80\" font-family=\"Consolas,monospace\" font-size=\"10\" text-anchor=\"middle\">G"
           << (i + 1) << "</text>\n";

        curX += gLen + grainGap;
    }

    // 4. Nozzle Cutaway (starts at fwdClosureLen + propStackLen)
    const double xNozBase = fwdClosureLen + propStackLen;
    if (!stations.empty()) {
        double rOuterExit = std::max(motor.nozzle.exit * 0.5 + 0.004, motor.nozzle.throat * 0.5 + 0.010);
        // Top nozzle wall polygon: inner contour forward->aft, then outer housing back
        os << "<polygon points=\"";
        for (const auto& st : stations) {
            os << sx(xNozBase + st.x) << "," << sy(st.radius) << " ";
        }
        os << sx(xNozBase + stations.back().x) << "," << sy(std::min(rCasIn, std::max(stations.back().radius + 0.004, rOuterExit))) << " ";
        os << sx(xNozBase + stations.front().x) << "," << sy(rCasIn) << "\" "
           << "fill=\"url(#nozzleHatch)\" stroke=\"#80CBC4\" stroke-width=\"1.4\"/>\n";

        // Bottom nozzle wall polygon
        os << "<polygon points=\"";
        for (const auto& st : stations) {
            os << sx(xNozBase + st.x) << "," << sy(-st.radius) << " ";
        }
        os << sx(xNozBase + stations.back().x) << "," << sy(-std::min(rCasIn, std::max(stations.back().radius + 0.004, rOuterExit))) << " ";
        os << sx(xNozBase + stations.front().x) << "," << sy(-rCasIn) << "\" "
           << "fill=\"url(#nozzleHatch)\" stroke=\"#80CBC4\" stroke-width=\"1.4\"/>\n";
    }

    // 5. Centerline
    os << "<line x1=\"" << (xCasStart - 25.0) << "\" y1=\"" << cy << "\" x2=\"" << (sx(totalMotorLen) + 30.0)
       << "\" y2=\"" << cy << "\" stroke=\"#4FC3F7\" stroke-width=\"1.0\" stroke-dasharray=\"16 5 3 5\" stroke-opacity=\"0.8\"/>\n";

    // 6. CAD Dimensions
    drawDimensionH(os, xCasStart, sx(totalMotorLen), drawBottom + 36.0, sy(-rCasOut),
                   "TOTAL LENGTH: " + fmtLen(totalMotorLen, units, true));
    drawDimensionH(os, xPropStart, xPropEnd, drawBottom + 6.0, sy(-rCasOut),
                   "PROPELLANT STACK: " + fmtLen(propStackLen, units));
    drawDimensionH(os, sx(xNozBase), sx(totalMotorLen), drawTop - 28.0, sy(rCasOut),
                   "NOZZLE: " + fmtLen(nozzleLen, units), false);
    if (!motor.grains.empty()) {
        double g1x1 = sx(fwdClosureLen);
        double g1x2 = sx(fwdClosureLen + motor.grains[0].params.length);
        drawDimensionH(os, g1x1, g1x2, drawTop - 28.0, sy(rCasOut),
                       "GRAIN L: " + fmtLen(motor.grains[0].params.length, units), false);
    }

    drawDimensionV(os, xCasStart - 46.0, sy(rCasOut), sy(-rCasOut), xCasStart,
                   "OD " + fmtLen(casingOD, units), false);
    drawDimensionV(os, xCasStart - 16.0, sy(rChamb), sy(-rChamb), xPropStart,
                   "ID " + fmtLen(chamberDia, units), false);

    // Throat & exit dimensions on right
    double xExitPlane = sx(totalMotorLen);
    drawDimensionV(os, xExitPlane + 28.0, sy(motor.nozzle.exit * 0.5), sy(-motor.nozzle.exit * 0.5), xExitPlane,
                   "De " + fmtLen(motor.nozzle.exit, units), true);
    drawDimensionV(os, xExitPlane + 108.0, sy(motor.nozzle.throat * 0.5), sy(-motor.nozzle.throat * 0.5), xExitPlane,
                   "Dt " + fmtLen(motor.nozzle.throat, units), true);

    // Callouts & Legend box (bottom-left)
    os << "<rect x=\"36\" y=\"630\" width=\"540\" height=\"186\" fill=\"#0D1B2A\" stroke=\"#2C587C\" stroke-width=\"1.2\"/>\n"
       << "<text x=\"50\" y=\"654\" fill=\"#81D4FA\" font-family=\"Consolas,monospace\" font-size=\"12\" font-weight=\"bold\">ASSEMBLY NOTES &amp; LEGEND</text>\n";
    // Swatches
    os << "<rect x=\"50\" y=\"670\" width=\"24\" height=\"14\" fill=\"url(#casingHatch)\" stroke=\"#81D4FA\" stroke-width=\"1\"/>\n"
       << "<text x=\"84\" y=\"681\" fill=\"#CFD8DC\" font-family=\"Consolas,monospace\" font-size=\"11\">Casing Wall ("
       << fmtLen(casingWall, units) << ", Yield " << fmtPres(motor.config.casingYieldStrengthPa, units) << ")</text>\n";
    os << "<rect x=\"50\" y=\"694\" width=\"24\" height=\"14\" fill=\"url(#propHatch)\" stroke=\"#FFAB40\" stroke-width=\"1\"/>\n"
       << "<text x=\"84\" y=\"705\" fill=\"#CFD8DC\" font-family=\"Consolas,monospace\" font-size=\"11\">Propellant Grains ("
       << motor.grains.size() << "x "
       << (motor.grains.empty() ? std::string("None") : grainTypeToString(motor.grains[0].params.type))
       << ", Gap " << fmtLen(grainGap, units) << ")</text>\n";
    os << "<rect x=\"50\" y=\"718\" width=\"24\" height=\"14\" fill=\"url(#nozzleHatch)\" stroke=\"#80CBC4\" stroke-width=\"1\"/>\n"
       << "<text x=\"84\" y=\"729\" fill=\"#CFD8DC\" font-family=\"Consolas,monospace\" font-size=\"11\">Nozzle ("
       << (motor.nozzle.contourType == NozzleContourType::BellRao ? "Rao Parabolic Bell" : "Conical")
       << ", eps=" << fmt(motor.nozzle.expansionRatio(), 2) << ")</text>\n";
    os << "<line x1=\"50\" y1=\"749\" x2=\"74\" y2=\"749\" stroke=\"#FF5252\" stroke-width=\"3.5\"/>\n"
       << "<text x=\"84\" y=\"753\" fill=\"#CFD8DC\" font-family=\"Consolas,monospace\" font-size=\"11\">Inhibited Grain End Liner ("
       << (motor.grains.empty() ? std::string("N/A") : inhibitedEndsToString(motor.grains[0].params.inhibitedEnds))
       << ")</text>\n";
    os << "<text x=\"50\" y=\"782\" fill=\"#90CAF9\" font-family=\"Consolas,monospace\" font-size=\"11\">Port/Throat Ratio: "
       << fmt(sim.portToThroatRatio, 2) << "   |   Peak Mach: " << fmt(sim.peakMachOverall, 3)
       << "   |   Isp: " << fmt(sim.specificImpulse, 1) << " s</text>\n"
       << "<text x=\"50\" y=\"802\" fill=\"#90CAF9\" font-family=\"Consolas,monospace\" font-size=\"11\">Propellant Mass: "
       << fmtMass(sim.propellantMass, units) << "   |   Vol Loading: " << fmt(sim.initialVolumeLoading, 1) << "%</text>\n";

    // ISO/ASME Title Block (bottom-right: x=600..1364, y=630..816)
    const double tbX = 600.0, tbY = 630.0, tbW = 764.0, tbH = 186.0;
    os << "<rect x=\"" << tbX << "\" y=\"" << tbY << "\" width=\"" << tbW << "\" height=\"" << tbH
       << "\" fill=\"#0D1B2A\" stroke=\"#4FC3F7\" stroke-width=\"1.6\"/>\n";
    os << "<line x1=\"" << tbX << "\" y1=\"" << (tbY + 42) << "\" x2=\"" << (tbX + tbW) << "\" y2=\"" << (tbY + 42)
       << "\" stroke=\"#4FC3F7\" stroke-width=\"1.1\"/>\n";
    os << "<line x1=\"" << tbX << "\" y1=\"" << (tbY + 90) << "\" x2=\"" << (tbX + tbW) << "\" y2=\"" << (tbY + 90)
       << "\" stroke=\"#3874A8\" stroke-width=\"1\"/>\n";
    os << "<line x1=\"" << tbX << "\" y1=\"" << (tbY + 138) << "\" x2=\"" << (tbX + tbW) << "\" y2=\"" << (tbY + 138)
       << "\" stroke=\"#3874A8\" stroke-width=\"1\"/>\n";
    os << "<line x1=\"" << (tbX + 260) << "\" y1=\"" << (tbY + 42) << "\" x2=\"" << (tbX + 260) << "\" y2=\"" << (tbY + tbH)
       << "\" stroke=\"#3874A8\" stroke-width=\"1\"/>\n";
    os << "<line x1=\"" << (tbX + 520) << "\" y1=\"" << (tbY + 42) << "\" x2=\"" << (tbX + 520) << "\" y2=\"" << (tbY + tbH)
       << "\" stroke=\"#3874A8\" stroke-width=\"1\"/>\n";

    os << "<text x=\"" << (tbX + 14) << "\" y=\"" << (tbY + 27)
       << "\" fill=\"#FFFFFF\" font-family=\"Consolas,monospace\" font-size=\"16\" font-weight=\"bold\">MOTOR: "
       << escapeXml(motor.name) << "</text>\n";
    os << "<text x=\"" << (tbX + tbW - 14) << "\" y=\"" << (tbY + 27)
       << "\" fill=\"#FFD54F\" font-family=\"Consolas,monospace\" font-size=\"15\" font-weight=\"bold\" text-anchor=\"end\">CLASS: "
       << escapeXml(sim.impulseClass.empty() ? "N/A" : sim.impulseClass) << "</text>\n";

    auto cell = [&](double cx0, double cy0, const std::string& k, const std::string& v) {
        os << "<text x=\"" << (cx0 + 10) << "\" y=\"" << (cy0 + 16)
           << "\" fill=\"#64B5F6\" font-family=\"Consolas,monospace\" font-size=\"10\">" << escapeXml(k) << "</text>\n";
        os << "<text x=\"" << (cx0 + 10) << "\" y=\"" << (cy0 + 36)
           << "\" fill=\"#ECEFF1\" font-family=\"Consolas,monospace\" font-size=\"13\" font-weight=\"bold\">" << escapeXml(v) << "</text>\n";
    };

    cell(tbX,       tbY + 42,  "PROPELLANT",     motor.propellant.name);
    cell(tbX + 260, tbY + 42,  "TOTAL IMPULSE",  fmt(sim.totalImpulse, 1) + " N*s");
    cell(tbX + 520, tbY + 42,  "PEAK PRESSURE",  fmtPres(sim.maxPressure, units));

    cell(tbX,       tbY + 90,  "BURN TIME",      fmt(sim.burnTime, 2) + " s");
    cell(tbX + 260, tbY + 90,  "THROAT / EXIT DIA", fmtLen(motor.nozzle.throat, units) + " / " + fmtLen(motor.nozzle.exit, units));
    cell(tbX + 520, tbY + 90,  "CASING OD",      fmtLen(casingOD, units));

    cell(tbX,       tbY + 138, "TOTAL LENGTH",   fmtLen(totalMotorLen, units));
    cell(tbX + 260, tbY + 138, "HOOP SAFETY FACTOR", (sim.hoopSafetyFactor > 0 ? fmt(sim.hoopSafetyFactor, 2) + "x" : "N/A"));
    cell(tbX + 520, tbY + 138, "UNITS / STANDARD", std::string(units == UnitSystem::SI ? "SI (mm, MPa, N)" : "Imperial (in, psi, lbf)") + " | ASME Y14.5");

    os << "</svg>\n";
    return os.str();
}

std::string buildNozzleBlueprintSVG(const Motor& motor, const SimResult& sim,
                                    UnitSystem units, bool xmlHeader) {
    const int W = 1400;
    const int H = 860;
    std::ostringstream os;
    if (xmlHeader) {
        os << "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n";
    }
    os << "<svg xmlns=\"http://www.w3.org/2000/svg\" viewBox=\"0 0 " << W << " " << H
       << "\" width=\"100%\" height=\"100%\" style=\"background:#0A1523;\">\n";

    writeSvgGridAndBorder(os, W, H,
                          "HYPERMOTOR // NOZZLE ENGINEERING BLUEPRINT & CNC TABLE",
                          "DWG NO: HM-NOZ-002");

    const double chamberDia = inferChamberDiameter(motor);
    const double pChamber = (sim.maxPressure > 1e5) ? sim.maxPressure : 4.0e6;
    const double gamma = inferGamma(motor, pChamber);
    const auto stations = motor.nozzle.generateAxisymmetricProfile(120, chamberDia, gamma, pChamber);

    // Drawing region on left (x: 70..830, y: 120..590)
    const double drawLeft = 90.0;
    const double drawRight = 810.0;
    const double drawTop = 140.0;
    const double drawBottom = 570.0;
    const double cy = 0.5 * (drawTop + drawBottom);

    double totalLen = stations.empty() ? motor.nozzle.getTotalLength(chamberDia) : stations.back().x;
    totalLen = std::max(0.01, totalLen);
    double maxR = motor.nozzle.exit * 0.5;
    for (const auto& st : stations) maxR = std::max(maxR, st.radius);
    double outerR = std::max(maxR + 0.012, chamberDia * 0.5);

    double scaleX = (drawRight - drawLeft) / totalLen;
    double scaleY = (drawBottom - drawTop) * 0.44 / std::max(0.005, outerR);
    double scale = std::min(scaleX, scaleY);
    double x0 = 0.5 * (drawLeft + drawRight - totalLen * scale);

    auto sx = [&](double xM) { return x0 + xM * scale; };
    auto sy = [&](double rM) { return cy - rM * scale; };

    // Nozzle walls
    if (!stations.empty()) {
        double rHousing = std::max(stations.front().radius + 0.008, outerR);
        os << "<polygon points=\"";
        for (const auto& st : stations) {
            os << sx(st.x) << "," << sy(st.radius) << " ";
        }
        os << sx(stations.back().x) << "," << sy(std::min(rHousing, stations.back().radius + 0.010)) << " "
           << sx(stations.front().x) << "," << sy(rHousing) << "\" "
           << "fill=\"url(#nozzleHatch)\" stroke=\"#80CBC4\" stroke-width=\"1.6\"/>\n";

        os << "<polygon points=\"";
        for (const auto& st : stations) {
            os << sx(st.x) << "," << sy(-st.radius) << " ";
        }
        os << sx(stations.back().x) << "," << sy(-std::min(rHousing, stations.back().radius + 0.010)) << " "
           << sx(stations.front().x) << "," << sy(-rHousing) << "\" "
           << "fill=\"url(#nozzleHatch)\" stroke=\"#80CBC4\" stroke-width=\"1.6\"/>\n";
    }

    // Centerline
    os << "<line x1=\"" << (x0 - 25.0) << "\" y1=\"" << cy << "\" x2=\"" << (sx(totalLen) + 35.0)
       << "\" y2=\"" << cy << "\" stroke=\"#4FC3F7\" stroke-width=\"1.0\" stroke-dasharray=\"14 4 3 4\"/>\n";

    // Locate throat station (minimum radius)
    size_t throatIdx = 0;
    if (!stations.empty()) {
        for (size_t i = 1; i < stations.size(); ++i) {
            if (stations[i].radius < stations[throatIdx].radius) throatIdx = i;
        }
        double xThroat = sx(stations[throatIdx].x);
        os << "<line x1=\"" << xThroat << "\" y1=\"" << (sy(outerR) - 18) << "\" x2=\"" << xThroat
           << "\" y2=\"" << (sy(-outerR) + 18) << "\" stroke=\"#FFAB40\" stroke-width=\"1.0\" stroke-dasharray=\"5 4\"/>\n";
        os << "<text x=\"" << xThroat << "\" y=\"" << (sy(outerR) - 24)
           << "\" fill=\"#FFAB40\" font-family=\"Consolas,monospace\" font-size=\"10\" text-anchor=\"middle\">THROAT M=1.00</text>\n";
    }

    // Area-ratio / Mach annotation markers along the contour
    if (stations.size() > 10) {
        std::vector<size_t> markIndices = {
            0,
            throatIdx / 2,
            throatIdx,
            throatIdx + (stations.size() - 1 - throatIdx) / 3,
            throatIdx + 2 * (stations.size() - 1 - throatIdx) / 3,
            stations.size() - 1
        };
        for (size_t k = 0; k < markIndices.size(); ++k) {
            size_t idx = std::min(markIndices[k], stations.size() - 1);
            const auto& st = stations[idx];
            double px = sx(st.x);
            double py = sy(st.radius);
            double sign = (k % 2 == 0) ? -1.0 : 1.0;
            double ly = (k % 2 == 0) ? (py - 28.0) : (sy(-st.radius) + 32.0);
            double pyAnchor = (k % 2 == 0) ? py : sy(-st.radius);
            (void)sign;
            os << "<circle cx=\"" << px << "\" cy=\"" << pyAnchor << "\" r=\"3\" fill=\"#4FC3F7\"/>\n";
            os << "<line x1=\"" << px << "\" y1=\"" << pyAnchor << "\" x2=\"" << px << "\" y2=\"" << ly
               << "\" stroke=\"#4FC3F7\" stroke-width=\"0.9\"/>\n";
            os << "<text x=\"" << px << "\" y=\"" << (k % 2 == 0 ? ly - 4 : ly + 11)
               << "\" fill=\"#E0F2FE\" font-family=\"Consolas,monospace\" font-size=\"9.5\" text-anchor=\"middle\">"
               << "A/At=" << fmt(st.areaRatio, 2) << " M=" << fmt(st.mach, 2) << "</text>\n";
        }
    }

    // Dimension lines
    drawDimensionH(os, x0, sx(totalLen), drawBottom + 32.0, sy(-outerR),
                   "NOZZLE LENGTH: " + fmtLen(totalLen, units));
    if (!stations.empty()) {
        double rInlet = stations.front().radius * 2.0;
        drawDimensionV(os, x0 - 24.0, sy(stations.front().radius), sy(-stations.front().radius), x0,
                       "Din " + fmtLen(rInlet, units), false);
    }
    drawDimensionV(os, sx(totalLen) + 24.0, sy(motor.nozzle.exit * 0.5), sy(-motor.nozzle.exit * 0.5), sx(totalLen),
                   "De " + fmtLen(motor.nozzle.exit, units), true);
    if (!stations.empty()) {
        double xt = sx(stations[throatIdx].x);
        drawDimensionV(os, xt + 16.0, sy(motor.nozzle.throat * 0.5), sy(-motor.nozzle.throat * 0.5), xt,
                       "Dt " + fmtLen(motor.nozzle.throat, units), true);
    }

    // Angle & Contour annotations
    os << "<text x=\"70\" y=\"635\" fill=\"#FFD54F\" font-family=\"Consolas,monospace\" font-size=\"12\">"
       << "CONVERGENT HALF-ANGLE: " << fmt(motor.nozzle.convAngle, 1) << " deg   |   "
       << "THROAT LAND: " << fmtLen(motor.nozzle.throatLength, units) << "   |   "
       << "EXPANSION RATIO (Ae/At): " << fmt(motor.nozzle.expansionRatio(), 2) << "</text>\n";
    os << "<text x=\"70\" y=\"658\" fill=\"#80CBC4\" font-family=\"Consolas,monospace\" font-size=\"12\">"
       << "CONTOUR: " << (motor.nozzle.contourType == NozzleContourType::BellRao
                          ? ("RAO PARABOLIC BELL (" + fmt(motor.nozzle.bellLengthPercent, 0) + "% of 15 deg cone)")
                          : ("CONICAL (" + fmt(motor.nozzle.divAngle, 1) + " deg half-angle)"))
       << "   |   EFFICIENCY: " << fmt(motor.nozzle.efficiency * 100.0, 1) << "%</text>\n";

    // Embedded CNC Machining Coordinate Table (right side: x=865..1364, y=80..650)
    const double tblX = 865.0;
    const double tblY = 80.0;
    const double tblW = 499.0;
    const double tblH = 576.0;
    os << "<rect x=\"" << tblX << "\" y=\"" << tblY << "\" width=\"" << tblW << "\" height=\"" << tblH
       << "\" fill=\"#0D1B2A\" stroke=\"#4FC3F7\" stroke-width=\"1.4\"/>\n";
    os << "<rect x=\"" << tblX << "\" y=\"" << tblY << "\" width=\"" << tblW << "\" height=\"28\" fill=\"#15304B\"/>\n";
    os << "<text x=\"" << (tblX + 12) << "\" y=\"" << (tblY + 19)
       << "\" fill=\"#E0F2FE\" font-family=\"Consolas,monospace\" font-size=\"12\" font-weight=\"bold\">CNC MACHINING COORDINATE TABLE ("
       << lengthUnitLabel(units) << ")</text>\n";

    const double colX[6] = {tblX + 10, tblX + 58, tblX + 150, tblX + 242, tblX + 334, tblX + 422};
    const char* headers[6] = {"STN", "X", "RADIUS", "DIA", "A/At", "MACH"};
    double hdrY = tblY + 48;
    for (int c = 0; c < 6; ++c) {
        os << "<text x=\"" << colX[c] << "\" y=\"" << hdrY
           << "\" fill=\"#64B5F6\" font-family=\"Consolas,monospace\" font-size=\"11\" font-weight=\"bold\">"
           << headers[c] << "</text>\n";
    }
    os << "<line x1=\"" << tblX << "\" y1=\"" << (hdrY + 6) << "\" x2=\"" << (tblX + tblW) << "\" y2=\"" << (hdrY + 6)
       << "\" stroke=\"#3874A8\" stroke-width=\"1\"/>\n";

    const int maxRows = 20;
    int numPts = static_cast<int>(stations.size());
    int rowCount = std::min(maxRows, numPts);
    int prec = (units == UnitSystem::SI) ? 2 : 3;
    for (int r = 0; r < rowCount; ++r) {
        size_t idx = (rowCount == 1) ? 0 : static_cast<size_t>((r * (numPts - 1)) / (rowCount - 1));
        const auto& st = stations[idx];
        double ry = hdrY + 24.0 + r * 24.0;
        if (r % 2 == 1) {
            os << "<rect x=\"" << (tblX + 2) << "\" y=\"" << (ry - 14) << "\" width=\"" << (tblW - 4)
               << "\" height=\"22\" fill=\"#102438\" fill-opacity=\"0.6\"/>\n";
        }
        bool isThroat = (idx == throatIdx);
        std::string rowColor = isThroat ? "#FFD54F" : "#CFD8DC";
        os << "<text x=\"" << colX[0] << "\" y=\"" << ry << "\" fill=\"" << rowColor << "\" font-family=\"Consolas,monospace\" font-size=\"10.5\">" << (r + 1) << "</text>\n";
        os << "<text x=\"" << colX[1] << "\" y=\"" << ry << "\" fill=\"" << rowColor << "\" font-family=\"Consolas,monospace\" font-size=\"10.5\">" << fmt(lengthToDisplay(st.x, units), prec) << "</text>\n";
        os << "<text x=\"" << colX[2] << "\" y=\"" << ry << "\" fill=\"" << rowColor << "\" font-family=\"Consolas,monospace\" font-size=\"10.5\">" << fmt(lengthToDisplay(st.radius, units), prec) << "</text>\n";
        os << "<text x=\"" << colX[3] << "\" y=\"" << ry << "\" fill=\"" << rowColor << "\" font-family=\"Consolas,monospace\" font-size=\"10.5\">" << fmt(lengthToDisplay(st.radius * 2.0, units), prec) << "</text>\n";
        os << "<text x=\"" << colX[4] << "\" y=\"" << ry << "\" fill=\"" << rowColor << "\" font-family=\"Consolas,monospace\" font-size=\"10.5\">" << fmt(st.areaRatio, 2) << "</text>\n";
        os << "<text x=\"" << colX[5] << "\" y=\"" << ry << "\" fill=\"" << rowColor << "\" font-family=\"Consolas,monospace\" font-size=\"10.5\">" << fmt(st.mach, 2) << "</text>\n";
    }

    // Bottom Title & Aerothermal Losses Block
    os << "<rect x=\"36\" y=\"678\" width=\"1328\" height=\"138\" fill=\"#0D1B2A\" stroke=\"#4FC3F7\" stroke-width=\"1.4\"/>\n";
    os << "<text x=\"52\" y=\"704\" fill=\"#FFFFFF\" font-family=\"Consolas,monospace\" font-size=\"14\" font-weight=\"bold\">NOZZLE PERFORMANCE &amp; LOSS FACTORS — "
       << escapeXml(motor.name) << "</text>\n";
    os << "<text x=\"52\" y=\"732\" fill=\"#CFD8DC\" font-family=\"Consolas,monospace\" font-size=\"12\">"
       << "Divergence Loss Factor: " << fmt(motor.nozzle.getDivergenceLosses(), 4)
       << "   |   Throat Loss Factor: " << fmt(motor.nozzle.getThroatLosses(), 4)
       << "   |   Skin Loss Factor: " << fmt(motor.nozzle.getSkinLosses(), 4) << "</text>\n";
    os << "<text x=\"52\" y=\"758\" fill=\"#CFD8DC\" font-family=\"Consolas,monospace\" font-size=\"12\">"
       << "Chamber Pressure (ref): " << fmtPres(pChamber, units)
       << "   |   Exit Mach: " << (stations.empty() ? std::string("N/A") : fmt(stations.back().mach, 2))
       << "   |   Avg Cf: " << fmt(sim.avgCf, 3)
       << "   |   c*: " << fmt(sim.cStar, 1) << " m/s</text>\n";
    os << "<text x=\"52\" y=\"784\" fill=\"#90CAF9\" font-family=\"Consolas,monospace\" font-size=\"11\">"
       << "Slag Coeff: " << fmt(motor.nozzle.slagCoeff, 3)
       << "   |   Erosion Coeff: " << fmt(motor.nozzle.erosionCoeff, 6)
       << "   |   Flow Separation Fraction: " << fmt(sim.flowSeparationFraction * 100.0, 1) << "%</text>\n";

    os << "</svg>\n";
    return os.str();
}

std::string buildGrainCrossSectionsSVG(const Motor& motor, int mapDim, int numContours,
                                       UnitSystem units, bool xmlHeader) {
    const int nGrains = static_cast<int>(motor.grains.size());
    const int cols = (nGrains <= 1) ? 1 : (nGrains <= 4 ? 2 : 3);
    const int rows = (nGrains == 0) ? 1 : ((nGrains + cols - 1) / cols);
    const int W = 1400;
    const int cellH = (rows == 1) ? 540 : 380;
    const int headerH = 95;
    const int footerH = 90;
    const int H = std::max(720, headerH + rows * cellH + footerH);

    std::ostringstream os;
    if (xmlHeader) {
        os << "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n";
    }
    os << "<svg xmlns=\"http://www.w3.org/2000/svg\" viewBox=\"0 0 " << W << " " << H
       << "\" width=\"100%\" height=\"100%\" style=\"background:#0A1523;\">\n";

    writeSvgGridAndBorder(os, W, H,
                          "HYPERMOTOR // GRAIN CROSS-SECTION & REGRESSION ISOCHRONES",
                          "DWG NO: HM-GRN-003");

    if (nGrains == 0) {
        os << "<text x=\"700\" y=\"360\" fill=\"#FFAB40\" font-family=\"Consolas,monospace\" font-size=\"20\" text-anchor=\"middle\">"
           << "NO PROPELLANT GRAINS DEFINED IN MOTOR</text>\n";
        os << "</svg>\n";
        return os.str();
    }

    // Cache GrainCrossSectionData for identical grain definitions
    struct CachedCross {
        GrainParams params;
        GrainCrossSectionData data;
        double web = 0.0;
    };
    std::vector<CachedCross> cache;

    const double gridLeft = 40.0;
    const double gridW = W - 80.0;
    const double cellW = gridW / cols;

    for (int gi = 0; gi < nGrains; ++gi) {
        const Grain& grain = motor.grains[gi];
        int foundIdx = -1;
        for (size_t ci = 0; ci < cache.size(); ++ci) {
            if (grainParamsEqual(cache[ci].params, grain.params)) {
                foundIdx = static_cast<int>(ci);
                break;
            }
        }
        if (foundIdx < 0) {
            CachedCross cc;
            cc.params = grain.params;
            cc.data = grain.generateCrossSectionData(mapDim, numContours);
            cc.web = grain.getWebLeft(0.0);
            cache.push_back(std::move(cc));
            foundIdx = static_cast<int>(cache.size() - 1);
        }

        const auto& cs = cache[foundIdx].data;
        const double webM = cache[foundIdx].web;

        int col = gi % cols;
        int row = gi / cols;
        double cx0 = gridLeft + col * cellW;
        double cy0 = headerH + row * cellH;
        double pad = 12.0;
        double boxW = cellW - 2 * pad;
        double boxH = cellH - 2 * pad;

        os << "<rect x=\"" << (cx0 + pad) << "\" y=\"" << (cy0 + pad)
           << "\" width=\"" << boxW << "\" height=\"" << boxH
           << "\" rx=\"6\" fill=\"#0D1B2A\" stroke=\"#2C587C\" stroke-width=\"1.3\"/>\n";

        double centerX = cx0 + cellW * 0.5;
        double centerY = cy0 + pad + boxH * 0.45;
        double Rpx = std::min(boxW * 0.34, boxH * 0.34);

        // Outer casing boundary & propellant OD
        os << "<circle cx=\"" << centerX << "\" cy=\"" << centerY << "\" r=\"" << (Rpx + 6.0)
           << "\" fill=\"#122436\" stroke=\"#81D4FA\" stroke-width=\"2.0\"/>\n";
        os << "<circle cx=\"" << centerX << "\" cy=\"" << centerY << "\" r=\"" << Rpx
           << "\" fill=\"#231B16\" stroke=\"#FFAB40\" stroke-width=\"1.4\"/>\n";

        // Draw initial port shape from coreMap==0 inside mask==0 using small rects or contour[0], plus regression contours
        // Render initial port dark fill by sampling coreMap on a clean coarse grid if contours[0] isn't closed,
        // or draw regression contours directly with color-coded ramp!
        if (cs.dim > 0 && cs.coreMap.size() == static_cast<size_t>(cs.dim * cs.dim)) {
            int step = std::max(1, cs.dim / 96);
            double cellPx = (2.0 * Rpx) / cs.dim * step;
            os << "<g fill=\"#071019\" stroke=\"none\">\n";
            for (int iy = 0; iy < cs.dim; iy += step) {
                for (int ix = 0; ix < cs.dim; ix += step) {
                    size_t idx = static_cast<size_t>(iy) * cs.dim + ix;
                    if (cs.mask[idx] == 0 && cs.coreMap[idx] == 0) {
                        double nx = -1.0 + 2.0 * ix / std::max(1, cs.dim - 1);
                        double ny = -1.0 + 2.0 * iy / std::max(1, cs.dim - 1);
                        double px = centerX + nx * Rpx - 0.5 * cellPx;
                        double py = centerY + ny * Rpx - 0.5 * cellPx;
                        os << "<rect x=\"" << fmt(px, 1) << "\" y=\"" << fmt(py, 1)
                           << "\" width=\"" << fmt(cellPx + 0.6, 1) << "\" height=\"" << fmt(cellPx + 0.6, 1) << "\"/>\n";
                    }
                }
            }
            os << "</g>\n";
        }

        // Regression isochrone contours
        size_t nc = cs.contours.size();
        for (size_t ci = 0; ci < nc; ++ci) {
            double t = (nc <= 1) ? 0.0 : static_cast<double>(ci) / static_cast<double>(nc - 1);
            // Hue from 15 deg (fiery orange-red at t=0) through 55 (yellow) to 195 (cyan-blue at burnout)
            double hue = 15.0 + t * 180.0;
            int r = 255, g = 180, b = 80;
            hslToRgb(hue, 0.90, 0.58, r, g, b);
            char colHex[16];
            std::snprintf(colHex, sizeof(colHex), "#%02X%02X%02X", r, g, b);
            double sw = (ci == 0) ? 1.8 : 1.05;

            for (const auto& poly : cs.contours[ci]) {
                if (poly.size() < 2) continue;
                os << "<polyline fill=\"none\" stroke=\"" << colHex << "\" stroke-width=\"" << sw << "\" points=\"";
                for (const auto& pt : poly) {
                    double px = centerX + pt.x * Rpx;
                    double py = centerY + pt.y * Rpx;
                    os << fmt(px, 1) << "," << fmt(py, 1) << " ";
                }
                os << "\"/>\n";
            }
        }

        // Crosshair axes
        os << "<line x1=\"" << (centerX - Rpx - 10) << "\" y1=\"" << centerY
           << "\" x2=\"" << (centerX + Rpx + 10) << "\" y2=\"" << centerY
           << "\" stroke=\"#4FC3F7\" stroke-width=\"0.6\" stroke-dasharray=\"6 4\" stroke-opacity=\"0.5\"/>\n";
        os << "<line x1=\"" << centerX << "\" y1=\"" << (centerY - Rpx - 10)
           << "\" x2=\"" << centerX << "\" y2=\"" << (centerY + Rpx + 10)
           << "\" stroke=\"#4FC3F7\" stroke-width=\"0.6\" stroke-dasharray=\"6 4\" stroke-opacity=\"0.5\"/>\n";

        // Grain header & bottom metadata
        os << "<text x=\"" << (cx0 + pad + 14) << "\" y=\"" << (cy0 + pad + 24)
           << "\" fill=\"#E0F2FE\" font-family=\"Consolas,monospace\" font-size=\"13\" font-weight=\"bold\">"
           << "GRAIN #" << (gi + 1) << " — " << escapeXml(grainTypeToString(grain.params.type)) << "</text>\n";

        // Inhibited-end badge (top-right inside cell)
        std::string inhibStr = inhibitedEndsToString(grain.params.inhibitedEnds);
        std::string inhibColor = (grain.params.inhibitedEnds == InhibitedEnds::Neither) ? "#64B5F6" : "#FF5252";
        os << "<rect x=\"" << (cx0 + cellW - pad - 134) << "\" y=\"" << (cy0 + pad + 9)
           << "\" width=\"122\" height=\"20\" rx=\"4\" fill=\"#102438\" stroke=\"" << inhibColor << "\" stroke-width=\"1\"/>\n";
        os << "<text x=\"" << (cx0 + cellW - pad - 73) << "\" y=\"" << (cy0 + pad + 23)
           << "\" fill=\"" << inhibColor << "\" font-family=\"Consolas,monospace\" font-size=\"10.5\" text-anchor=\"middle\">Inhib: "
           << escapeXml(inhibStr) << "</text>\n";

        double infoY = cy0 + pad + boxH - 36.0;
        os << "<text x=\"" << centerX << "\" y=\"" << infoY
           << "\" fill=\"#FFD54F\" font-family=\"Consolas,monospace\" font-size=\"11.5\" text-anchor=\"middle\">"
           << "OD: " << fmtLen(grain.params.diameter, units)
           << "  |  L: " << fmtLen(grain.params.length, units)
           << "  |  Web: " << fmtLen(webM, units) << "</text>\n";
        os << "<text x=\"" << centerX << "\" y=\"" << (infoY + 18.0)
           << "\" fill=\"#90CAF9\" font-family=\"Consolas,monospace\" font-size=\"10.5\" text-anchor=\"middle\">"
           << escapeXml(grain.getDetailsString(units)) << "</text>\n";
    }

    // Bottom Legend Bar
    double legY = H - 72.0;
    os << "<rect x=\"40\" y=\"" << legY << "\" width=\"" << (W - 80) << "\" height=\"38\" fill=\"#0D1B2A\" stroke=\"#3874A8\" stroke-width=\"1.1\"/>\n";
    os << "<text x=\"58\" y=\"" << (legY + 23) << "\" fill=\"#E0F2FE\" font-family=\"Consolas,monospace\" font-size=\"11.5\">ISOCHRONE REGRESSION:</text>\n";
    for (int s = 0; s < 16; ++s) {
        double t = s / 15.0;
        int r, g, b;
        hslToRgb(15.0 + t * 180.0, 0.90, 0.58, r, g, b);
        char colHex[16];
        std::snprintf(colHex, sizeof(colHex), "#%02X%02X%02X", r, g, b);
        os << "<rect x=\"" << (235 + s * 18) << "\" y=\"" << (legY + 11) << "\" width=\"16\" height=\"16\" fill=\"" << colHex << "\"/>\n";
    }
    os << "<text x=\"535\" y=\"" << (legY + 23)
       << "\" fill=\"#B0BEC5\" font-family=\"Consolas,monospace\" font-size=\"11\">0% (Initial Burn Front)  ->  100% Web Burnout</text>\n";

    os << "</svg>\n";
    return os.str();
}

} // namespace detail

bool exportMotorAssemblyBlueprintSVG(const Motor& motor, const SimResult& sim,
                                     const std::string& path, UnitSystem units) {
    return writeTextFile(path, detail::buildMotorAssemblyBlueprintSVG(motor, sim, units, true));
}

bool exportNozzleBlueprintSVG(const Motor& motor, const SimResult& sim,
                              const std::string& path, UnitSystem units) {
    return writeTextFile(path, detail::buildNozzleBlueprintSVG(motor, sim, units, true));
}

bool exportGrainCrossSectionsSVG(const Motor& motor, const std::string& path,
                                 int mapDim, int numContours, UnitSystem units) {
    return writeTextFile(path, detail::buildGrainCrossSectionsSVG(motor, mapDim, numContours, units, true));
}

} // namespace hypermotor
