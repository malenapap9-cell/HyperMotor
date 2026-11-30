#include "hypermotor/diagrams.hpp"
#include "hypermotor/units.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <string>
#include <vector>

namespace hypermotor {

namespace detail {
std::string buildMotorAssemblyBlueprintSVG(const Motor& motor, const SimResult& sim,
                                           UnitSystem units, bool xmlHeader);
std::string buildNozzleBlueprintSVG(const Motor& motor, const SimResult& sim,
                                    UnitSystem units, bool xmlHeader);
std::string buildGrainCrossSectionsSVG(const Motor& motor, int mapDim, int numContours,
                                       UnitSystem units, bool xmlHeader);
} // namespace detail

namespace {

std::string escapeHtml(const std::string& s) {
    std::string out;
    out.reserve(s.size() + 8);
    for (char c : s) {
        switch (c) {
            case '&':  out += "&amp;"; break;
            case '<':  out += "&lt;"; break;
            case '>':  out += "&gt;"; break;
            case '"':  out += "&quot;"; break;
            case '\'': out += "&#39;"; break;
            default:   out += c; break;
        }
    }
    return out;
}

std::string fmt(double v, int prec = 2) {
    if (!std::isfinite(v)) return "0";
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(prec) << v;
    return oss.str();
}

std::string buildInlineTimeSeriesSVG(const std::string& title,
                                     const std::string& yLabel,
                                     const std::vector<double>& xs,
                                     const std::vector<double>& ys1,
                                     const std::string& name1,
                                     const std::string& col1,
                                     const std::vector<double>& ys2 = {},
                                     const std::string& name2 = "",
                                     const std::string& col2 = "",
                                     double limitY = -1.0,
                                     const std::string& limitLabel = "") {
    const int W = 640, H = 290;
    const int pl = 64, pr = 22, pt = 36, pb = 42;
    const int cw = W - pl - pr, ch = H - pt - pb;

    double xMin = xs.empty() ? 0.0 : xs.front();
    double xMax = xs.empty() ? 1.0 : std::max(xs.back(), xMin + 1e-4);
    double yMax = 1e-6;
    for (double v : ys1) if (std::isfinite(v)) yMax = std::max(yMax, v);
    for (double v : ys2) if (std::isfinite(v)) yMax = std::max(yMax, v);
    if (limitY > 0.0) yMax = std::max(yMax, limitY * 1.08);
    yMax *= 1.12;

    std::ostringstream os;
    os << "<svg xmlns=\"http://www.w3.org/2000/svg\" viewBox=\"0 0 " << W << " " << H << "\" class=\"chart-svg\">\n";
    os << "<rect width=\"" << W << "\" height=\"" << H << "\" rx=\"8\" fill=\"#0B1422\"/>\n";
    os << "<text x=\"16\" y=\"23\" fill=\"#E2E8F0\" font-size=\"13\" font-weight=\"bold\" font-family=\"Consolas,monospace\">"
       << escapeHtml(title) << "</text>\n";
    os << "<rect x=\"" << pl << "\" y=\"" << pt << "\" width=\"" << cw << "\" height=\"" << ch
       << "\" fill=\"#070D17\" stroke=\"#243B55\" stroke-width=\"1\"/>\n";

    for (int g = 0; g <= 4; ++g) {
        double f = g / 4.0;
        double gy = pt + ch - f * ch;
        os << "<line x1=\"" << pl << "\" y1=\"" << gy << "\" x2=\"" << (pl + cw) << "\" y2=\"" << gy
           << "\" stroke=\"#1A2E47\" stroke-dasharray=\"3 3\"/>\n";
        double val = f * yMax;
        int prec = (yMax >= 100.0) ? 0 : (yMax >= 10.0 ? 1 : 2);
        os << "<text x=\"" << (pl - 7) << "\" y=\"" << (gy + 4)
           << "\" fill=\"#94A3B8\" font-size=\"10\" font-family=\"Consolas,monospace\" text-anchor=\"end\">"
           << fmt(val, prec) << "</text>\n";
    }
    for (int g = 0; g <= 5; ++g) {
        double f = g / 5.0;
        double gx = pl + f * cw;
        os << "<line x1=\"" << gx << "\" y1=\"" << pt << "\" x2=\"" << gx << "\" y2=\"" << (pt + ch)
           << "\" stroke=\"#1A2E47\" stroke-dasharray=\"3 3\"/>\n";
        os << "<text x=\"" << gx << "\" y=\"" << (pt + ch + 15)
           << "\" fill=\"#94A3B8\" font-size=\"10\" font-family=\"Consolas,monospace\" text-anchor=\"middle\">"
           << fmt(xMin + f * (xMax - xMin), 2) << "</text>\n";
    }
    os << "<text x=\"" << (pl + cw * 0.5) << "\" y=\"" << (H - 7)
       << "\" fill=\"#94A3B8\" font-size=\"10.5\" font-family=\"Consolas,monospace\" text-anchor=\"middle\">Time (s)</text>\n";
    os << "<text x=\"16\" y=\"" << (pt + ch * 0.5)
       << "\" fill=\"#94A3B8\" font-size=\"10.5\" font-family=\"Consolas,monospace\" text-anchor=\"middle\" transform=\"rotate(-90 16 "
       << (pt + ch * 0.5) << ")\">" << escapeHtml(yLabel) << "</text>\n";

    auto emitCurve = [&](const std::vector<double>& ys, const std::string& col, bool fillUnder) {
        size_t n = std::min(xs.size(), ys.size());
        if (n < 2) return;
        std::ostringstream pts;
        size_t stride = std::max<size_t>(1, n / 280);
        for (size_t i = 0; i < n; i += stride) {
            double px = pl + ((xs[i] - xMin) / (xMax - xMin)) * cw;
            double py = pt + ch - std::clamp(ys[i] / yMax, 0.0, 1.0) * ch;
            pts << fmt(px, 1) << "," << fmt(py, 1) << " ";
        }
        if ((n - 1) % stride != 0) {
            double px = pl + ((xs.back() - xMin) / (xMax - xMin)) * cw;
            double py = pt + ch - std::clamp(ys.back() / yMax, 0.0, 1.0) * ch;
            pts << fmt(px, 1) << "," << fmt(py, 1) << " ";
        }
        if (fillUnder) {
            os << "<polygon points=\"" << pl << "," << (pt + ch) << " " << pts.str()
               << (pl + cw) << "," << (pt + ch) << "\" fill=\"" << col << "\" fill-opacity=\"0.14\"/>\n";
        }
        os << "<polyline fill=\"none\" stroke=\"" << col << "\" stroke-width=\"2.2\" points=\"" << pts.str() << "\"/>\n";
    };

    emitCurve(ys1, col1, true);
    if (!ys2.empty()) emitCurve(ys2, col2, false);

    if (limitY > 0.0 && limitY <= yMax) {
        double ly = pt + ch - (limitY / yMax) * ch;
        os << "<line x1=\"" << pl << "\" y1=\"" << ly << "\" x2=\"" << (pl + cw) << "\" y2=\"" << ly
           << "\" stroke=\"#EF4444\" stroke-width=\"1.4\" stroke-dasharray=\"6 4\"/>\n";
        if (!limitLabel.empty()) {
            os << "<text x=\"" << (pl + cw - 6) << "\" y=\"" << (ly - 5)
               << "\" fill=\"#FCA5A5\" font-size=\"10\" font-family=\"Consolas,monospace\" text-anchor=\"end\">"
               << escapeHtml(limitLabel) << "</text>\n";
        }
    }

    // Legend
    os << "<text x=\"" << (pl + cw - 8) << "\" y=\"23\" fill=\"" << col1
       << "\" font-size=\"10.5\" font-family=\"Consolas,monospace\" text-anchor=\"end\">"
       << escapeHtml(name1) << (name2.empty() ? "" : "  |  ") << escapeHtml(name2) << "</text>\n";

    os << "</svg>\n";
    return os.str();
}

} // namespace

bool exportEngineeringReportHTML(const Motor& motor, const SimResult& sim,
                                 const std::string& path,
                                 const OptimizationReport* optReport,
                                 UnitSystem units) {
    std::ofstream ofs(path, std::ios::binary);
    if (!ofs.is_open()) return false;

    double chamberDia = 0.0;
    for (const auto& g : motor.grains) chamberDia = std::max(chamberDia, g.params.diameter);
    if (chamberDia <= 0.0) chamberDia = std::max(0.05, motor.nozzle.throat * motor.nozzle.convEntranceRatio);
    double pRef = (sim.maxPressure > 1e5) ? sim.maxPressure : 4.0e6;
    double gamma = motor.propellant.tabs.empty() ? 1.22 : motor.propellant.getCombustionProperties(pRef).k;
    auto stations = motor.nozzle.generateAxisymmetricProfile(24, chamberDia, gamma, pRef);

    int errCnt = 0, warnCnt = 0;
    for (const auto& a : sim.alerts) {
        if (a.level == AlertLevel::Error) ++errCnt;
        else if (a.level == AlertLevel::Warning) ++warnCnt;
    }

    std::vector<double> dispForce(sim.force.size()), dispP(sim.pressure.size()), dispPe(sim.exitPressure.size());
    for (size_t i = 0; i < sim.force.size(); ++i) dispForce[i] = forceToDisplay(sim.force[i], units);
    for (size_t i = 0; i < sim.pressure.size(); ++i) dispP[i] = pressureToDisplay(sim.pressure[i], units);
    for (size_t i = 0; i < sim.exitPressure.size(); ++i) dispPe[i] = pressureToDisplay(sim.exitPressure[i], units);

    std::ostringstream html;
    html << "<!DOCTYPE html>\n<html lang=\"en\">\n<head>\n<meta charset=\"UTF-8\">\n"
         << "<meta name=\"viewport\" content=\"width=device-width, initial-scale=1.0\">\n"
         << "<title>HyperMotor Engineering Dossier — " << escapeHtml(motor.name) << "</title>\n"
         << "<style>\n"
         << ":root{--bg:#080F1A;--card:#0E1828;--card2:#132136;--border:#233B59;--text:#E2E8F0;--muted:#94A3B8;--accent:#38BDF8;--amber:#FBBF24;--ok:#4ADE80;--warn:#FB923C;--err:#F87171;}\n"
         << "*{box-sizing:border-box;}\n"
         << "body{margin:0;padding:24px;background:var(--bg);color:var(--text);font-family:'Segoe UI',system-ui,-apple-system,sans-serif;line-height:1.45;}\n"
         << ".container{max-width:1360px;margin:0 auto;}\n"
         << ".hero{display:flex;flex-wrap:wrap;justify-content:space-between;align-items:center;gap:16px;padding:22px 26px;background:linear-gradient(135deg,#0F213B,#0B1422);border:1px solid var(--border);border-radius:12px;margin-bottom:20px;}\n"
         << ".hero h1{margin:0 0 6px;font-size:24px;letter-spacing:0.3px;color:#F8FAFC;}\n"
         << ".hero-sub{color:var(--muted);font-size:13.5px;}\n"
         << ".badges{display:flex;gap:10px;align-items:center;flex-wrap:wrap;}\n"
         << ".pill{padding:6px 13px;border-radius:999px;font-family:Consolas,monospace;font-size:12.5px;font-weight:700;background:#162C49;border:1px solid var(--accent);color:var(--accent);}\n"
         << ".pill.ok{border-color:var(--ok);color:var(--ok);background:#0E291D;}\n"
         << ".pill.warn{border-color:var(--warn);color:var(--warn);background:#2C1A0E;}\n"
         << ".pill.err{border-color:var(--err);color:var(--err);background:#2D1215;}\n"
         << ".btn-print{padding:7px 14px;border-radius:8px;border:1px solid var(--border);background:var(--card2);color:var(--text);cursor:pointer;font-size:12.5px;}\n"
         << ".btn-print:hover{border-color:var(--accent);color:var(--accent);}\n"
         << ".nav{display:flex;flex-wrap:wrap;gap:8px;margin-bottom:20px;}\n"
         << ".nav a{color:var(--muted);text-decoration:none;font-size:12.5px;padding:6px 12px;border-radius:6px;background:var(--card);border:1px solid var(--border);}\n"
         << ".nav a:hover{color:var(--accent);border-color:var(--accent);}\n"
         << ".section{background:var(--card);border:1px solid var(--border);border-radius:12px;padding:20px 22px;margin-bottom:20px;}\n"
         << ".section h2{margin:0 0 14px;font-size:16px;text-transform:uppercase;letter-spacing:0.8px;color:var(--accent);border-bottom:1px solid var(--border);padding-bottom:8px;}\n"
         << ".kpi-grid{display:grid;grid-template-columns:repeat(auto-fill,minmax(210px,1fr));gap:12px;}\n"
         << ".kpi{background:var(--card2);border:1px solid var(--border);border-left:4px solid var(--accent);border-radius:8px;padding:12px 14px;}\n"
         << ".kpi.ok{border-left-color:var(--ok);} .kpi.warn{border-left-color:var(--warn);} .kpi.err{border-left-color:var(--err);} .kpi.amber{border-left-color:var(--amber);}\n"
         << ".kpi-label{font-size:11.5px;color:var(--muted);text-transform:uppercase;letter-spacing:0.5px;}\n"
         << ".kpi-val{font-size:19px;font-weight:700;font-family:Consolas,monospace;margin-top:4px;color:#F8FAFC;}\n"
         << ".kpi-sub{font-size:11.5px;color:var(--muted);margin-top:2px;font-family:Consolas,monospace;}\n"
         << ".charts-grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(460px,1fr));gap:16px;}\n"
         << ".chart-svg{width:100%;height:auto;border:1px solid var(--border);border-radius:8px;display:block;}\n"
         << ".svg-frame{width:100%;border:1px solid var(--border);border-radius:8px;overflow:hidden;background:#0A1523;margin-bottom:14px;}\n"
         << ".svg-frame svg{display:block;width:100%;height:auto;}\n"
         << "table{width:100%;border-collapse:collapse;font-size:12.5px;font-family:Consolas,monospace;}\n"
         << "th,td{padding:8px 10px;border-bottom:1px solid var(--border);text-align:left;}\n"
         << "th{color:var(--accent);background:var(--card2);font-weight:700;}\n"
         << "tr:hover td{background:rgba(56,189,248,0.06);}\n"
         << ".tag{display:inline-block;padding:2px 8px;border-radius:4px;font-size:11px;font-weight:700;}\n"
         << ".tag-info{background:#122A46;color:#7DD3FC;} .tag-warn{background:#3A220D;color:#FDBA74;} .tag-err{background:#3B1418;color:#FCA5A5;} .tag-ok{background:#0E2C1E;color:#86EFAC;}\n"
         << "@media print{body{background:#fff;color:#0f172a;padding:10px;} .section,.hero,.kpi{background:#fff;border-color:#cbd5e1;color:#0f172a;} .btn-print,.nav{display:none;} .kpi-val,h1,h2{color:#0f172a;}}\n"
         << "</style>\n</head>\n<body>\n<div class=\"container\">\n";

    // Hero
    html << "<div class=\"hero\">\n<div>\n"
         << "<h1>" << escapeHtml(motor.name) << "</h1>\n"
         << "<div class=\"hero-sub\">Propellant: <strong>" << escapeHtml(motor.propellant.name) << "</strong>"
         << " &bull; Grains: <strong>" << motor.grains.size() << "x "
         << (motor.grains.empty() ? std::string("None") : grainTypeToString(motor.grains[0].params.type)) << "</strong>"
         << " &bull; Nozzle: <strong>" << (motor.nozzle.contourType == NozzleContourType::BellRao ? "Rao Bell" : "Conical")
         << " (&epsilon;=" << fmt(motor.nozzle.expansionRatio(), 2) << ")</strong>"
         << " &bull; Units: <strong>" << (units == UnitSystem::SI ? "SI" : "Imperial") << "</strong></div>\n</div>\n"
         << "<div class=\"badges\">\n"
         << "<span class=\"pill\">" << escapeHtml(sim.impulseClass.empty() ? "N/A" : sim.impulseClass) << "</span>\n";
    if (errCnt > 0) {
        html << "<span class=\"pill err\">" << errCnt << " Errors / " << warnCnt << " Warnings</span>\n";
    } else if (warnCnt > 0) {
        html << "<span class=\"pill warn\">" << warnCnt << " Warnings</span>\n";
    } else {
        html << "<span class=\"pill ok\">ALL CHECKS NOMINAL</span>\n";
    }
    html << "<button class=\"btn-print\" onclick=\"window.print()\">Print / Save PDF</button>\n"
         << "</div>\n</div>\n";

    // Nav
    html << "<div class=\"nav\">\n"
         << "<a href=\"#kpis\">KPI Scorecard</a>\n"
         << "<a href=\"#telemetry\">Ballistic Curves</a>\n"
         << "<a href=\"#blueprints\">CAD Blueprints</a>\n"
         << "<a href=\"#alerts\">Safety &amp; Alerts</a>\n"
         << "<a href=\"#grains\">Grain Geometry</a>\n"
         << "<a href=\"#nozzle\">Nozzle Stations</a>\n";
    if (optReport != nullptr && !optReport->topCandidates.empty()) {
        html << "<a href=\"#optimizer\">Optimizer Ranking</a>\n";
    }
    html << "</div>\n";

    // KPI Scorecard
    int pPrec = (units == UnitSystem::SI) ? 2 : 0;
    int lPrec = (units == UnitSystem::SI) ? 1 : 3;
    auto kpiCard = [&](const std::string& label, const std::string& val, const std::string& sub, const std::string& cls = "") {
        html << "<div class=\"kpi " << cls << "\"><div class=\"kpi-label\">" << escapeHtml(label)
             << "</div><div class=\"kpi-val\">" << escapeHtml(val)
             << "</div><div class=\"kpi-sub\">" << escapeHtml(sub) << "</div></div>\n";
    };

    html << "<div class=\"section\" id=\"kpis\">\n<h2>Performance &amp; Structural Scorecard</h2>\n<div class=\"kpi-grid\">\n";
    kpiCard("Total Impulse", fmt(sim.totalImpulse, 1) + " N*s", "Class: " + (sim.impulseClass.empty() ? "N/A" : sim.impulseClass));
    kpiCard("Burn Time", fmt(sim.burnTime, 2) + " s", "Neutrality: " + fmt(sim.thrustNeutralityScore, 3));
    kpiCard("Avg / Peak Thrust", fmt(forceToDisplay(sim.avgThrust, units), 1) + " " + forceUnitLabel(units),
            "Peak: " + fmt(forceToDisplay(sim.maxThrust, units), 1) + " " + forceUnitLabel(units), "amber");
    kpiCard("Peak Chamber Pressure", fmt(pressureToDisplay(sim.maxPressure, units), pPrec) + " " + pressureUnitLabel(units),
            "Avg: " + fmt(pressureToDisplay(sim.avgPressure, units), pPrec) + " | Limit: " + fmt(pressureToDisplay(motor.config.maxPressure, units), pPrec),
            sim.maxPressure <= motor.config.maxPressure ? "ok" : "err");
    kpiCard("Specific Impulse & c*", fmt(sim.specificImpulse, 1) + " s", "c*: " + fmt(sim.cStar, 0) + " m/s | Cf: " + fmt(sim.avgCf, 3));
    kpiCard("Propellant Mass", fmt(massToDisplay(sim.propellantMass, units), 3) + " " + massUnitLabel(units),
            "Vol Loading: " + fmt(sim.initialVolumeLoading, 1) + "%");
    kpiCard("Port/Throat & Peak Mach", fmt(sim.portToThroatRatio, 2) + " : 1",
            "Peak Mach: " + fmt(sim.peakMachOverall, 3) + " | Peak G: " + fmt(sim.peakMassFluxOverall, 0) + " kg/m^2s",
            (sim.portToThroatRatio >= motor.config.minPortThroat && sim.peakMachOverall <= motor.config.maxMachNumber) ? "ok" : "warn");
    kpiCard("Hoop Safety Factor", sim.hoopSafetyFactor > 0 ? fmt(sim.hoopSafetyFactor, 2) + "x" : "N/A",
            "Flow Sep: " + fmt(sim.flowSeparationFraction * 100.0, 1) + "%",
            (sim.hoopSafetyFactor >= 1.5 || sim.hoopSafetyFactor <= 0.0) ? "ok" : "err");
    if (motor.config.enableFlightSim) {
        kpiCard("1-DOF Flight Apogee", fmt(sim.apogeeAltitudeM, 0) + " m",
                "Max V: " + fmt(sim.maxVelocityMS, 0) + " m/s | Rail: " + fmt(sim.railExitVelocityMS, 1) + " m/s | " + fmt(sim.maxAccelG, 1) + " G");
    }
    html << "</div>\n</div>\n";

    // Ballistic Telemetry Charts
    html << "<div class=\"section\" id=\"telemetry\">\n<h2>Ballistic &amp; Flight Telemetry</h2>\n<div class=\"charts-grid\">\n";
    html << buildInlineTimeSeriesSVG("Thrust vs Time", "Thrust (" + forceUnitLabel(units) + ")",
                                     sim.time, dispForce, "Thrust", "#38BDF8",
                                     {}, "", "", forceToDisplay(sim.avgThrust, units),
                                     "Avg " + fmt(forceToDisplay(sim.avgThrust, units), 1));
    html << buildInlineTimeSeriesSVG("Chamber & Exit Pressure vs Time", "Pressure (" + pressureUnitLabel(units) + ")",
                                     sim.time, dispP, "P_chamber", "#FBBF24",
                                     dispPe, "P_exit", "#2DD4BF",
                                     pressureToDisplay(motor.config.maxPressure, units),
                                     "Max Limit " + fmt(pressureToDisplay(motor.config.maxPressure, units), pPrec));
    html << buildInlineTimeSeriesSVG("Kn (Ab/At) vs Time", "Kn",
                                     sim.time, sim.kn, "Kn (init=" + fmt(sim.initialKn, 1) + ", peak=" + fmt(sim.peakKn, 1) + ")", "#4ADE80");
    if (motor.config.enableFlightSim && !sim.flightTime.empty()) {
        html << buildInlineTimeSeriesSVG("1-DOF Flight Altitude & Velocity", "Altitude (m) / Vel (m/s)",
                                         sim.flightTime, sim.flightAltitudeM, "Altitude (m)", "#C084FC",
                                         sim.flightVelocityMS, "Velocity (m/s)", "#60A5FA");
    } else {
        html << buildInlineTimeSeriesSVG("Peak Core Mach Number vs Time", "Mach",
                                         sim.time, sim.peakMach, "Core Mach", "#FB923C",
                                         {}, "", "", motor.config.maxMachNumber,
                                         "Limit M=" + fmt(motor.config.maxMachNumber, 2));
    }
    html << "</div>\n</div>\n";

    // Inline CAD Blueprints
    html << "<div class=\"section\" id=\"blueprints\">\n<h2>CAD Engineering Blueprints</h2>\n";
    html << "<div class=\"svg-frame\">" << detail::buildMotorAssemblyBlueprintSVG(motor, sim, units, false) << "</div>\n";
    html << "<div class=\"svg-frame\">" << detail::buildNozzleBlueprintSVG(motor, sim, units, false) << "</div>\n";
    html << "<div class=\"svg-frame\">" << detail::buildGrainCrossSectionsSVG(motor, 220, 10, units, false) << "</div>\n";
    html << "</div>\n";

    // Alerts Table
    html << "<div class=\"section\" id=\"alerts\">\n<h2>Design Validation &amp; Safety Alerts</h2>\n";
    if (sim.alerts.empty()) {
        html << "<p style=\"color:#86EFAC;\">No errors or warnings raised by the ballistic and structural validator.</p>\n";
    } else {
        html << "<table><thead><tr><th>Severity</th><th>Category</th><th>Location</th><th>Message</th></tr></thead><tbody>\n";
        for (const auto& a : sim.alerts) {
            std::string sevCls = "tag-info", sevTxt = "INFO";
            if (a.level == AlertLevel::Warning) { sevCls = "tag-warn"; sevTxt = "WARNING"; }
            else if (a.level == AlertLevel::Error) { sevCls = "tag-err"; sevTxt = "ERROR"; }
            std::string typeTxt = (a.type == AlertType::Geometry) ? "Geometry"
                                : (a.type == AlertType::Constraint ? "Constraint" : "Value");
            html << "<tr><td><span class=\"tag " << sevCls << "\">" << sevTxt << "</span></td>"
                 << "<td>" << typeTxt << "</td>"
                 << "<td>" << escapeHtml(a.location) << "</td>"
                 << "<td>" << escapeHtml(a.message) << "</td></tr>\n";
        }
        html << "</tbody></table>\n";
    }
    html << "</div>\n";

    // Grain Geometry Table
    html << "<div class=\"section\" id=\"grains\">\n<h2>Propellant Grain Stack Specification</h2>\n"
         << "<table><thead><tr><th>#</th><th>Geometry Type</th><th>OD (" << lengthUnitLabel(units) << ")</th>"
         << "<th>Length (" << lengthUnitLabel(units) << ")</th><th>Initial Web (" << lengthUnitLabel(units) << ")</th>"
         << "<th>Inhibited Ends</th><th>Details</th></tr></thead><tbody>\n";
    for (size_t i = 0; i < motor.grains.size(); ++i) {
        const auto& g = motor.grains[i];
        html << "<tr><td>G" << (i + 1) << "</td>"
             << "<td>" << escapeHtml(grainTypeToString(g.params.type)) << "</td>"
             << "<td>" << fmt(lengthToDisplay(g.params.diameter, units), lPrec) << "</td>"
             << "<td>" << fmt(lengthToDisplay(g.params.length, units), lPrec) << "</td>"
             << "<td>" << fmt(lengthToDisplay(g.getWebLeft(0.0), units), lPrec) << "</td>"
             << "<td>" << escapeHtml(inhibitedEndsToString(g.params.inhibitedEnds)) << "</td>"
             << "<td>" << escapeHtml(g.getDetailsString(units)) << "</td></tr>\n";
    }
    html << "</tbody></table>\n</div>\n";

    // Nozzle Station Table
    html << "<div class=\"section\" id=\"nozzle\">\n<h2>Nozzle Contour &amp; 1D Isentropic Stations</h2>\n"
         << "<table><thead><tr><th>Station</th><th>X (" << lengthUnitLabel(units) << ")</th>"
         << "<th>Radius (" << lengthUnitLabel(units) << ")</th><th>Diameter (" << lengthUnitLabel(units) << ")</th>"
         << "<th>A / At</th><th>Mach</th><th>P / P0</th><th>T / T0</th></tr></thead><tbody>\n";
    for (size_t i = 0; i < stations.size(); ++i) {
        const auto& st = stations[i];
        html << "<tr><td>" << (i + 1) << "</td>"
             << "<td>" << fmt(lengthToDisplay(st.x, units), lPrec) << "</td>"
             << "<td>" << fmt(lengthToDisplay(st.radius, units), lPrec) << "</td>"
             << "<td>" << fmt(lengthToDisplay(st.radius * 2.0, units), lPrec) << "</td>"
             << "<td>" << fmt(st.areaRatio, 3) << "</td>"
             << "<td>" << fmt(st.mach, 3) << "</td>"
             << "<td>" << fmt(st.pressureRatio, 4) << "</td>"
             << "<td>" << fmt(st.tempRatio, 4) << "</td></tr>\n";
    }
    html << "</tbody></table>\n</div>\n";

    // Optimizer Table (if provided)
    if (optReport != nullptr && !optReport->topCandidates.empty()) {
        html << "<div class=\"section\" id=\"optimizer\">\n<h2>Multi-Objective Optimizer Ranked Solutions</h2>\n"
             << "<p style=\"color:#94A3B8;font-size:13px;\">Evaluated <strong>" << optReport->totalSimulations
             << "</strong> motor designs in <strong>" << fmt(optReport->elapsedMs, 1) << " ms</strong> ("
             << fmt(optReport->simsPerSecond, 1) << " sims/s).</p>\n"
             << "<table><thead><tr><th>Rank</th><th>Status</th><th>Score</th><th>Impulse (N*s)</th>"
             << "<th>Burn (s)</th><th>Peak P (" << pressureUnitLabel(units) << ")</th><th>Mach</th><th>Hoop SF</th>"
             << "<th>Grains</th><th>Dt / De (" << lengthUnitLabel(units) << ")</th><th>Rationale</th></tr></thead><tbody>\n";
        for (size_t i = 0; i < optReport->topCandidates.size(); ++i) {
            const auto& c = optReport->topCandidates[i];
            std::string gDesc = std::to_string(c.motor.grains.size()) + "x "
                              + (c.motor.grains.empty() ? std::string("None") : grainTypeToString(c.motor.grains[0].params.type));
            html << "<tr><td>#" << (i + 1) << "</td>"
                 << "<td><span class=\"tag " << (c.feasible ? "tag-ok" : "tag-warn") << "\">"
                 << (c.feasible ? "FEASIBLE" : "PENALTY") << "</span></td>"
                 << "<td>" << fmt(c.totalScore, 4) << "</td>"
                 << "<td>" << fmt(c.result.totalImpulse, 1) << "</td>"
                 << "<td>" << fmt(c.result.burnTime, 2) << "</td>"
                 << "<td>" << fmt(pressureToDisplay(c.result.maxPressure, units), pPrec) << "</td>"
                 << "<td>" << fmt(c.result.peakMachOverall, 3) << "</td>"
                 << "<td>" << fmt(c.result.hoopSafetyFactor, 2) << "x</td>"
                 << "<td>" << escapeHtml(gDesc) << "</td>"
                 << "<td>" << fmt(lengthToDisplay(c.motor.nozzle.throat, units), lPrec) << " / "
                 << fmt(lengthToDisplay(c.motor.nozzle.exit, units), lPrec) << "</td>"
                 << "<td>" << escapeHtml(c.rationale) << "</td></tr>\n";
        }
        html << "</tbody></table>\n</div>\n";
    }

    html << "<div style=\"text-align:center;color:#64748B;font-size:12px;margin-top:24px;\">"
         << "Generated by HyperMotor Rocket Motor CAD &amp; Ballistics Studio</div>\n"
         << "</div>\n</body>\n</html>\n";

    ofs << html.str();
    return ofs.good();
}

} // namespace hypermotor
