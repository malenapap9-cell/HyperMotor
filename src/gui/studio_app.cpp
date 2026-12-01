#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif

#include "studio_app.hpp"

#include "hypermotor/io.hpp"
#include "hypermotor/propellant.hpp"
#include "hypermotor/units.hpp"

#include <windows.h>
#include <commdlg.h>
#include <shlobj.h>

#include <imgui_internal.h>
#include <imgui_stdlib.h>
#include <implot.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <numeric>
#include <sstream>

namespace hypermotor::gui {

namespace {

std::string openFileDialog(HWND owner, const char* filter, const char* title) {
    char fileBuf[MAX_PATH] = {};
    OPENFILENAMEA ofn{};
    ofn.lStructSize = sizeof(ofn);
    ofn.hwndOwner = owner;
    ofn.lpstrFilter = filter;
    ofn.lpstrFile = fileBuf;
    ofn.nMaxFile = MAX_PATH;
    ofn.lpstrTitle = title;
    ofn.Flags = OFN_PATHMUSTEXIST | OFN_FILEMUSTEXIST | OFN_NOCHANGEDIR;
    if (::GetOpenFileNameA(&ofn)) {
        return std::string(fileBuf);
    }
    return {};
}

std::string saveFileDialog(HWND owner, const char* filter, const char* defExt,
                           const char* defaultName, const char* title) {
    char fileBuf[MAX_PATH] = {};
    if (defaultName && defaultName[0]) {
        std::snprintf(fileBuf, sizeof(fileBuf), "%s", defaultName);
    }
    OPENFILENAMEA ofn{};
    ofn.lStructSize = sizeof(ofn);
    ofn.hwndOwner = owner;
    ofn.lpstrFilter = filter;
    ofn.lpstrDefExt = defExt;
    ofn.lpstrFile = fileBuf;
    ofn.nMaxFile = MAX_PATH;
    ofn.lpstrTitle = title;
    ofn.Flags = OFN_OVERWRITEPROMPT | OFN_PATHMUSTEXIST | OFN_NOCHANGEDIR;
    if (::GetSaveFileNameA(&ofn)) {
        return std::string(fileBuf);
    }
    return {};
}

std::string browseFolderDialog(HWND owner, const char* title) {
    BROWSEINFOA bi{};
    bi.hwndOwner = owner;
    bi.lpszTitle = title;
    bi.ulFlags = BIF_RETURNONLYFSDIRS | BIF_NEWDIALOGSTYLE;
    LPITEMIDLIST pidl = ::SHBrowseForFolderA(&bi);
    if (!pidl) {
        return {};
    }
    char path[MAX_PATH] = {};
    bool ok = ::SHGetPathFromIDListA(pidl, path) == TRUE;
    ::CoTaskMemFree(pidl);
    return ok ? std::string(path) : std::string{};
}

int findPropellantBySubstring(const std::string& substr) {
    const auto& props = getDefaultPropellants();
    for (int i = 0; i < static_cast<int>(props.size()); ++i) {
        if (props[i].name.find(substr) != std::string::npos) {
            return i;
        }
    }
    return props.empty() ? -1 : 0;
}

double interpSeries(const std::vector<double>& ts, const std::vector<double>& vs, double t) {
    if (ts.empty() || vs.empty() || ts.size() != vs.size()) {
        return 0.0;
    }
    if (t <= ts.front()) return vs.front();
    if (t >= ts.back()) return vs.back();
    auto it = std::lower_bound(ts.begin(), ts.end(), t);
    size_t hi = static_cast<size_t>(it - ts.begin());
    if (hi == 0) return vs.front();
    size_t lo = hi - 1;
    double dt = ts[hi] - ts[lo];
    double alpha = (dt > 1e-12) ? (t - ts[lo]) / dt : 0.0;
    return vs[lo] + alpha * (vs[hi] - vs[lo]);
}

double interpGrainChannel(const std::vector<double>& ts,
                          const std::vector<std::vector<double>>& ch,
                          int grainIdx, double t) {
    if (ts.empty() || ch.size() != ts.size() || grainIdx < 0) return 0.0;
    if (static_cast<size_t>(grainIdx) >= ch.front().size()) return 0.0;
    if (t <= ts.front()) return ch.front()[grainIdx];
    if (t >= ts.back()) return ch.back()[grainIdx];
    auto it = std::lower_bound(ts.begin(), ts.end(), t);
    size_t hi = static_cast<size_t>(it - ts.begin());
    if (hi == 0) return ch.front()[grainIdx];
    size_t lo = hi - 1;
    double dt = ts[hi] - ts[lo];
    double alpha = (dt > 1e-12) ? (t - ts[lo]) / dt : 0.0;
    return ch[lo][grainIdx] + alpha * (ch[hi][grainIdx] - ch[lo][grainIdx]);
}

bool sliderDouble(const char* label, double* v, double vMin, double vMax, const char* fmt = "%.2f") {
    return ImGui::SliderScalar(label, ImGuiDataType_Double, v, &vMin, &vMax, fmt);
}

bool inputLengthDisplay(const char* label, double& valMeters, UnitSystem sys,
                        double minM = 0.0001, double maxM = 5.0, const char* fmt = "%.2f") {
    double disp = lengthToDisplay(valMeters, sys);
    std::string fullLabel = std::string(label) + " (" + lengthUnitLabel(sys) + ")";
    if (ImGui::InputDouble(fullLabel.c_str(), &disp, 0.0, 0.0, fmt)) {
        double m = std::clamp(lengthFromDisplay(disp, sys), minM, maxM);
        valMeters = m;
        return true;
    }
    return false;
}

bool inputPressureDisplay(const char* label, double& valPa, UnitSystem sys,
                          double minPa = 1e4, double maxPa = 5e7, const char* fmt = "%.3f") {
    double disp = pressureToDisplay(valPa, sys);
    std::string fullLabel = std::string(label) + " (" + pressureUnitLabel(sys) + ")";
    if (ImGui::InputDouble(fullLabel.c_str(), &disp, 0.0, 0.0, fmt)) {
        double pa = std::clamp(pressureFromDisplay(disp, sys), minPa, maxPa);
        valPa = pa;
        return true;
    }
    return false;
}

bool inputMassDisplay(const char* label, double& valKg, UnitSystem sys,
                      double minKg = 0.05, double maxKg = 5000.0, const char* fmt = "%.2f") {
    double disp = massToDisplay(valKg, sys);
    std::string fullLabel = std::string(label) + " (" + massUnitLabel(sys) + ")";
    if (ImGui::InputDouble(fullLabel.c_str(), &disp, 0.0, 0.0, fmt)) {
        double kg = std::clamp(massFromDisplay(disp, sys), minKg, maxKg);
        valKg = kg;
        return true;
    }
    return false;
}

void drawKpiCard(const char* title, const char* value, const char* sub, ImVec4 accentCol) {
    ImGui::PushStyleColor(ImGuiCol_ChildBg, ImVec4(0.10f, 0.13f, 0.18f, 1.0f));
    ImGui::PushStyleColor(ImGuiCol_Border, accentCol);
    ImGui::PushStyleVar(ImGuiStyleVar_ChildRounding, 6.0f);
    ImGui::PushStyleVar(ImGuiStyleVar_ChildBorderSize, 1.2f);
    std::string cid = std::string("##kpi_") + title;
    if (ImGui::BeginChild(cid.c_str(), ImVec2(0, 66), ImGuiChildFlags_Borders)) {
        ImGui::TextColored(ImVec4(0.65f, 0.72f, 0.82f, 1.0f), "%s", title);
        ImGui::SetWindowFontScale(1.18f);
        ImGui::TextColored(accentCol, "%s", value);
        ImGui::SetWindowFontScale(1.0f);
        if (sub && sub[0]) {
            ImGui::TextDisabled("%s", sub);
        }
    }
    ImGui::EndChild();
    ImGui::PopStyleVar(2);
    ImGui::PopStyleColor(2);
}

const char* presetName(int idx) {
    switch (idx) {
    case 0: return "KNSU BATES (M-Class)";
    case 1: return "White Lightning Finocyl";
    case 2: return "Blue Thunder Star";
    case 3: return "Warp 9 MoonBurner";
    case 4: return "KNDX Conical Tapered";
    case 5: return "WagonWheel High-Thrust";
    default: return "Preset";
    }
}

const char* sweepMetricName(int idx) {
    switch (idx) {
    case 0: return "Total Impulse (Ns)";
    case 1: return "Max Pressure (MPa)";
    case 2: return "Burn Time (s)";
    case 3: return "Specific Impulse (s)";
    case 4: return "Port / Throat Ratio";
    default: return "Metric";
    }
}

} // namespace

// ============================================================================
// DxTexture
// ============================================================================

void DxTexture::release() {
    if (srv) {
        srv->Release();
        srv = nullptr;
    }
    width = 0;
    height = 0;
}

bool DxTexture::uploadRgba(ID3D11Device* device, const RgbaImage& img) {
    release();
    if (!device || img.width <= 0 || img.height <= 0) {
        return false;
    }
    size_t required = static_cast<size_t>(img.width) * static_cast<size_t>(img.height) * 4;
    if (img.pixels.size() < required) {
        return false;
    }

    D3D11_TEXTURE2D_DESC desc{};
    desc.Width = static_cast<UINT>(img.width);
    desc.Height = static_cast<UINT>(img.height);
    desc.MipLevels = 1;
    desc.ArraySize = 1;
    desc.Format = DXGI_FORMAT_R8G8B8A8_UNORM;
    desc.SampleDesc.Count = 1;
    desc.SampleDesc.Quality = 0;
    desc.Usage = D3D11_USAGE_DEFAULT;
    desc.BindFlags = D3D11_BIND_SHADER_RESOURCE;

    D3D11_SUBRESOURCE_DATA initData{};
    initData.pSysMem = img.pixels.data();
    initData.SysMemPitch = static_cast<UINT>(img.width * 4);

    ID3D11Texture2D* tex = nullptr;
    if (FAILED(device->CreateTexture2D(&desc, &initData, &tex)) || !tex) {
        return false;
    }

    D3D11_SHADER_RESOURCE_VIEW_DESC srvDesc{};
    srvDesc.Format = desc.Format;
    srvDesc.ViewDimension = D3D11_SRV_DIMENSION_TEXTURE2D;
    srvDesc.Texture2D.MipLevels = 1;

    HRESULT hr = device->CreateShaderResourceView(tex, &srvDesc, &srv);
    tex->Release();
    if (FAILED(hr) || !srv) {
        srv = nullptr;
        return false;
    }

    width = img.width;
    height = img.height;
    return true;
}

// ============================================================================
// StudioApp Lifecycle & Theme
// ============================================================================

StudioApp::StudioApp() = default;

StudioApp::~StudioApp() {
    shutdown();
}

void StudioApp::applyAerospaceTheme() {
    ImGui::StyleColorsDark();
    ImPlot::StyleColorsDark();

    ImGuiStyle& s = ImGui::GetStyle();
    s.WindowPadding = ImVec2(10.0f, 10.0f);
    s.FramePadding = ImVec2(8.0f, 5.0f);
    s.CellPadding = ImVec2(6.0f, 4.0f);
    s.ItemSpacing = ImVec2(8.0f, 6.0f);
    s.ScrollbarSize = 13.0f;
    s.WindowRounding = 4.0f;
    s.ChildRounding = 6.0f;
    s.FrameRounding = 5.0f;
    s.PopupRounding = 5.0f;
    s.GrabRounding = 4.0f;
    s.TabRounding = 5.0f;
    s.WindowBorderSize = 1.0f;
    s.ChildBorderSize = 1.0f;
    s.FrameBorderSize = 1.0f;

    ImVec4* c = s.Colors;
    c[ImGuiCol_WindowBg]        = ImVec4(0.055f, 0.071f, 0.098f, 1.00f);
    c[ImGuiCol_ChildBg]         = ImVec4(0.078f, 0.102f, 0.141f, 1.00f);
    c[ImGuiCol_PopupBg]         = ImVec4(0.086f, 0.114f, 0.157f, 0.98f);
    c[ImGuiCol_Border]          = ImVec4(0.180f, 0.235f, 0.322f, 1.00f);
    c[ImGuiCol_FrameBg]         = ImVec4(0.110f, 0.145f, 0.200f, 1.00f);
    c[ImGuiCol_FrameBgHovered]  = ImVec4(0.149f, 0.200f, 0.278f, 1.00f);
    c[ImGuiCol_FrameBgActive]   = ImVec4(0.180f, 0.255f, 0.365f, 1.00f);
    c[ImGuiCol_TitleBg]         = ImVec4(0.047f, 0.063f, 0.086f, 1.00f);
    c[ImGuiCol_TitleBgActive]   = ImVec4(0.078f, 0.110f, 0.161f, 1.00f);
    c[ImGuiCol_MenuBarBg]       = ImVec4(0.067f, 0.086f, 0.122f, 1.00f);
    c[ImGuiCol_Header]          = ImVec4(0.145f, 0.290f, 0.490f, 0.70f);
    c[ImGuiCol_HeaderHovered]   = ImVec4(0.180f, 0.400f, 0.680f, 0.85f);
    c[ImGuiCol_HeaderActive]    = ImVec4(0.220f, 0.480f, 0.820f, 1.00f);
    c[ImGuiCol_Button]          = ImVec4(0.140f, 0.260f, 0.420f, 1.00f);
    c[ImGuiCol_ButtonHovered]   = ImVec4(0.196f, 0.380f, 0.620f, 1.00f);
    c[ImGuiCol_ButtonActive]    = ImVec4(0.235f, 0.470f, 0.760f, 1.00f);
    c[ImGuiCol_CheckMark]       = ImVec4(0.250f, 0.740f, 0.980f, 1.00f);
    c[ImGuiCol_SliderGrab]      = ImVec4(0.240f, 0.640f, 0.950f, 1.00f);
    c[ImGuiCol_SliderGrabActive]= ImVec4(0.350f, 0.780f, 1.000f, 1.00f);
    c[ImGuiCol_Tab]             = ImVec4(0.094f, 0.125f, 0.176f, 1.00f);
    c[ImGuiCol_TabHovered]      = ImVec4(0.176f, 0.345f, 0.565f, 1.00f);
    c[ImGuiCol_TabSelected]     = ImVec4(0.157f, 0.325f, 0.545f, 1.00f);
    c[ImGuiCol_TableHeaderBg]   = ImVec4(0.105f, 0.140f, 0.195f, 1.00f);
    c[ImGuiCol_TableRowBg]      = ImVec4(0.070f, 0.090f, 0.125f, 1.00f);
    c[ImGuiCol_TableRowBgAlt]   = ImVec4(0.090f, 0.115f, 0.158f, 1.00f);

    ImPlotStyle& ps = ImPlot::GetStyle();
    ps.PlotBorderSize = 1.0f;
    ps.PlotPadding = ImVec2(10.0f, 10.0f);
    ps.Colors[ImPlotCol_PlotBg] = ImVec4(0.055f, 0.071f, 0.098f, 1.00f);
    ps.Colors[ImPlotCol_FrameBg] = ImVec4(0.078f, 0.102f, 0.141f, 1.00f);
    ps.Colors[ImPlotCol_PlotBorder] = ImVec4(0.20f, 0.27f, 0.36f, 1.00f);
}

void StudioApp::init(ID3D11Device* device, ID3D11DeviceContext* context, void* hwnd) {
    device_ = device;
    context_ = context;
    hwnd_ = hwnd;

    const auto& props = getDefaultPropellants();
    optPropSelected_.assign(props.size(), 0);
    for (size_t i = 0; i < props.size(); ++i) {
        if (props[i].name.find("KNSU") != std::string::npos ||
            props[i].name.find("White Lightning") != std::string::npos ||
            props[i].name.find("Blue Thunder") != std::string::npos ||
            props[i].name.find("Warp 9") != std::string::npos) {
            optPropSelected_[i] = 1;
        }
    }

    const auto& gtypes = allGrainTypes();
    optGrainSelected_.assign(gtypes.size(), 0);
    for (size_t i = 0; i < gtypes.size(); ++i) {
        if (gtypes[i] == GrainType::BATES || gtypes[i] == GrainType::Finocyl ||
            gtypes[i] == GrainType::Star || gtypes[i] == GrainType::WagonWheel) {
            optGrainSelected_[i] = 1;
        }
    }

    applyPreset(0);
}

void StudioApp::joinAllWorkers() {
    optCancel_ = true;
    sweepCancel_ = true;
    mcCancel_ = true;
    if (optThread_.joinable()) optThread_.join();
    if (sweepThread_.joinable()) sweepThread_.join();
    if (mcThread_.joinable()) mcThread_.join();
}

void StudioApp::shutdown() {
    joinAllWorkers();
    grainPreviewTex_.release();
    animGrainTex_.release();
    nozzleMachTex_.release();
    motorCutawayTex_.release();
    sweepPngTex_.release();
}

void StudioApp::applyPreset(int presetIndex) {
    const auto& props = getDefaultPropellants();
    motor_ = Motor();
    motor_.config.mapDim = 320;
    motor_.config.timestep = 0.01;
    motor_.config.enableFlightSim = true;

    GrainParams gp;
    int propIdx = 0;
    int grainCount = 4;

    switch (presetIndex) {
    case 0: // KNSU BATES
        motor_.name = "KNSU M1850 BATES";
        propIdx = findPropellantBySubstring("KNSU");
        gp.type = GrainType::BATES;
        gp.diameter = 0.098;
        gp.length = 0.150;
        gp.coreDiameter = 0.032;
        grainCount = 4;
        motor_.nozzle.throat = 0.024;
        motor_.nozzle.exit = 0.068;
        motor_.nozzle.contourType = NozzleContourType::Conical;
        break;
    case 1: // White Lightning Finocyl
        motor_.name = "White Lightning Finocyl";
        propIdx = findPropellantBySubstring("White Lightning");
        gp.type = GrainType::Finocyl;
        gp.diameter = 0.098;
        gp.length = 0.175;
        gp.coreDiameter = 0.034;
        gp.numFins = 6;
        gp.finWidth = 0.008;
        gp.finLength = 0.018;
        grainCount = 3;
        motor_.nozzle.throat = 0.023;
        motor_.nozzle.exit = 0.066;
        motor_.nozzle.contourType = NozzleContourType::BellRao;
        motor_.nozzle.bellLengthPercent = 80.0;
        break;
    case 2: // Blue Thunder Star
        motor_.name = "Blue Thunder Star";
        propIdx = findPropellantBySubstring("Blue Thunder");
        gp.type = GrainType::Star;
        gp.diameter = 0.075;
        gp.length = 0.200;
        gp.numPoints = 6;
        gp.pointLength = 0.024;
        gp.pointWidth = 0.010;
        grainCount = 2;
        motor_.nozzle.throat = 0.020;
        motor_.nozzle.exit = 0.056;
        motor_.nozzle.contourType = NozzleContourType::Conical;
        break;
    case 3: // Warp 9 MoonBurner
        motor_.name = "Warp 9 MoonBurner";
        propIdx = findPropellantBySubstring("Warp 9");
        gp.type = GrainType::MoonBurner;
        gp.diameter = 0.075;
        gp.length = 0.180;
        gp.coreDiameter = 0.022;
        gp.coreOffset = 0.014;
        grainCount = 2;
        motor_.nozzle.throat = 0.022;
        motor_.nozzle.exit = 0.058;
        motor_.nozzle.contourType = NozzleContourType::Conical;
        break;
    case 4: // KNDX Conical
        motor_.name = "KNDX Conical Tapered";
        propIdx = findPropellantBySubstring("KNDX");
        gp.type = GrainType::Conical;
        gp.diameter = 0.098;
        gp.length = 0.160;
        gp.forwardCoreDiameter = 0.024;
        gp.aftCoreDiameter = 0.044;
        grainCount = 3;
        motor_.nozzle.throat = 0.022;
        motor_.nozzle.exit = 0.064;
        motor_.nozzle.contourType = NozzleContourType::BellRao;
        break;
    case 5: // WagonWheel
    default:
        motor_.name = "Red Lightning WagonWheel";
        propIdx = findPropellantBySubstring("Red");
        gp.type = GrainType::WagonWheel;
        gp.diameter = 0.130;
        gp.length = 0.180;
        gp.coreDiameter = 0.036;
        gp.numFins = 6;
        gp.finLength = 0.020;
        gp.finWidth = 0.008;
        gp.spokeLength2 = 0.012;
        gp.spokeWidth2 = 0.005;
        grainCount = 3;
        motor_.nozzle.throat = 0.032;
        motor_.nozzle.exit = 0.092;
        motor_.nozzle.contourType = NozzleContourType::BellRao;
        break;
    }

    if (propIdx >= 0 && propIdx < static_cast<int>(props.size())) {
        motor_.propellant = props[propIdx];
        selectedPresetPropIdx_ = propIdx;
    }
    motor_.grains.clear();
    for (int i = 0; i < grainCount; ++i) {
        motor_.grains.emplace_back(gp);
    }

    selectedGrainIdx_ = 0;
    animGrainIdx_ = 0;
    animTime_ = 0.0f;
    animPlaying_ = false;
    grainPreviewDirty_ = true;
    currentFilePath_.clear();

    runSimulationSync();
    statusMessage_ = std::string("Loaded preset: ") + presetName(presetIndex);
}

void StudioApp::runSimulationSync() {
    sim_ = motor_.runSimulation();
    hasSim_ = true;
    simDirty_ = false;
    simTexturesDirty_ = true;
    grainPreviewDirty_ = true;
    lastUploadedAnimTime_ = -1.0f;

    if (sim_.success) {
        char buf[160];
        std::snprintf(buf, sizeof(buf),
                      "Sim OK | %s | Impulse: %.0f Ns | Max P: %.2f MPa | Burn: %.2fs | Apogee: %.0f m",
                      sim_.impulseClass.c_str(), sim_.totalImpulse,
                      paToMPa(sim_.maxPressure), sim_.burnTime, sim_.apogeeAltitudeM);
        statusMessage_ = buf;
    } else {
        statusMessage_ = "Simulation failed - check Alerts in Performance tab";
    }
}

void StudioApp::refreshGrainPreviewTexture() {
    if (!grainPreviewDirty_ || !device_) return;
    grainPreviewDirty_ = false;
    if (motor_.grains.empty()) {
        grainPreviewTex_.release();
        return;
    }
    int idx = std::clamp(selectedGrainIdx_, 0, static_cast<int>(motor_.grains.size()) - 1);
    RgbaImage img = renderGrainRegressionImage(motor_.grains[idx], 260, 260, -1.0, 192);
    grainPreviewTex_.uploadRgba(device_, img);
}

void StudioApp::refreshSimTextures() {
    if (!simTexturesDirty_ || !device_ || !hasSim_) return;
    simTexturesDirty_ = false;
    RgbaImage machImg = renderNozzleMachFieldImage(motor_, sim_, 900, 420);
    nozzleMachTex_.uploadRgba(device_, machImg);
    RgbaImage cutImg = renderMotorCutawayImage(motor_, sim_, 1200, 420);
    motorCutawayTex_.uploadRgba(device_, cutImg);
}

void StudioApp::refreshAnimTexture() {
    if (!device_ || motor_.grains.empty()) return;
    int gIdx = std::clamp(animGrainIdx_, 0, static_cast<int>(motor_.grains.size()) - 1);
    if (std::abs(animTime_ - lastUploadedAnimTime_) < 1e-4f && gIdx == lastUploadedAnimGrain_) {
        return;
    }
    lastUploadedAnimTime_ = animTime_;
    lastUploadedAnimGrain_ = gIdx;

    double regM = -1.0;
    if (hasSim_ && !sim_.time.empty() && sim_.grainRegression.size() == sim_.time.size()) {
        regM = interpGrainChannel(sim_.time, sim_.grainRegression, gIdx, static_cast<double>(animTime_));
    }
    RgbaImage img = renderGrainRegressionImage(motor_.grains[gIdx], 440, 440, regM, 256);
    animGrainTex_.uploadRgba(device_, img);
}

// ============================================================================
// File & Export Actions
// ============================================================================

void StudioApp::actionOpenMotor() {
    std::string path = openFileDialog(
        static_cast<HWND>(hwnd_),
        "Motor Files (*.json;*.ric)\0*.json;*.ric\0HyperMotor JSON (*.json)\0*.json\0OpenMotor (*.ric)\0*.ric\0All Files (*.*)\0*.*\0",
        "Open Rocket Motor File");
    if (path.empty()) return;

    Motor loaded;
    std::string err;
    if (loadMotorFile(loaded, path, &err)) {
        motor_ = std::move(loaded);
        currentFilePath_ = path;
        selectedGrainIdx_ = 0;
        animGrainIdx_ = 0;
        animTime_ = 0.0f;
        grainPreviewDirty_ = true;
        runSimulationSync();
        statusMessage_ = "Loaded: " + path;
    } else {
        statusMessage_ = "Load failed: " + err;
    }
}

void StudioApp::actionSaveMotor() {
    if (currentFilePath_.empty()) {
        actionSaveMotorAs();
        return;
    }
    std::filesystem::path p(currentFilePath_);
    bool ok = (p.extension() == ".ric") ? saveOpenMotorRIC(motor_, currentFilePath_)
                                        : saveMotorJSON(motor_, currentFilePath_);
    statusMessage_ = ok ? ("Saved: " + currentFilePath_) : ("Save failed: " + currentFilePath_);
}

void StudioApp::actionSaveMotorAs() {
    std::string path = saveFileDialog(
        static_cast<HWND>(hwnd_),
        "HyperMotor JSON (*.json)\0*.json\0OpenMotor RIC (*.ric)\0*.ric\0",
        "json", "motor_design.json", "Save Rocket Motor File");
    if (path.empty()) return;

    std::filesystem::path p(path);
    bool ok = (p.extension() == ".ric") ? saveOpenMotorRIC(motor_, path)
                                        : saveMotorJSON(motor_, path);
    if (ok) {
        currentFilePath_ = path;
        statusMessage_ = "Saved: " + path;
    } else {
        statusMessage_ = "Save failed: " + path;
    }
}

void StudioApp::actionExportRasp() {
    if (!hasSim_ || simDirty_) runSimulationSync();
    std::string path = saveFileDialog(
        static_cast<HWND>(hwnd_),
        "RASP Thrust Curve (*.eng)\0*.eng\0", "eng", "hypermotor.eng", "Export RASP .eng");
    if (path.empty()) return;
    bool ok = exportRaspENG(motor_, sim_, path);
    statusMessage_ = ok ? ("Exported RASP .eng: " + path) : "RASP export failed";
}

void StudioApp::actionExportCSV() {
    if (!hasSim_ || simDirty_) runSimulationSync();
    std::string path = saveFileDialog(
        static_cast<HWND>(hwnd_),
        "CSV Time-Series (*.csv)\0*.csv\0", "csv", "hypermotor_sim.csv", "Export Simulation CSV");
    if (path.empty()) return;
    bool ok = exportSimCSV(motor_, sim_, path);
    statusMessage_ = ok ? ("Exported CSV: " + path) : "CSV export failed";
}

void StudioApp::actionExportSVGBlueprints() {
    if (!hasSim_ || simDirty_) runSimulationSync();
    std::string dir = browseFolderDialog(static_cast<HWND>(hwnd_), "Select Folder for SVG CAD Blueprints");
    if (dir.empty()) return;
    std::filesystem::path d(dir);
    bool ok1 = exportMotorAssemblyBlueprintSVG(motor_, sim_, (d / "motor_assembly.svg").string(), units_);
    bool ok2 = exportNozzleBlueprintSVG(motor_, sim_, (d / "nozzle_blueprint.svg").string(), units_);
    bool ok3 = exportGrainCrossSectionsSVG(motor_, (d / "grain_cross_sections.svg").string(), 256, 12, units_);
    statusMessage_ = (ok1 && ok2 && ok3)
        ? ("Exported 3 SVG CAD Blueprints to " + dir)
        : "Some SVG blueprint exports failed";
}

void StudioApp::actionExportPNGs() {
    if (!hasSim_ || simDirty_) runSimulationSync();
    std::string dir = browseFolderDialog(static_cast<HWND>(hwnd_), "Select Folder for PNG Renders");
    if (dir.empty()) return;
    std::filesystem::path d(dir);
    bool ok = true;
    if (!motor_.grains.empty()) {
        int idx = std::clamp(selectedGrainIdx_, 0, static_cast<int>(motor_.grains.size()) - 1);
        ok &= exportGrainRegressionPNG(motor_.grains[idx], (d / "grain_regression.png").string(), 720);
    }
    ok &= exportNozzleMachFieldPNG(motor_, sim_, (d / "nozzle_mach_field.png").string());
    ok &= exportMotorCutawayPNG(motor_, sim_, (d / "motor_cutaway.png").string());
    ok &= exportPerformanceDashboardPNG(motor_, sim_, (d / "performance_dashboard.png").string(), units_);
    statusMessage_ = ok ? ("Exported PNG renders to " + dir) : "Some PNG exports failed";
}

void StudioApp::actionExportHTMLReport() {
    if (!hasSim_ || simDirty_) runSimulationSync();
    std::string path = saveFileDialog(
        static_cast<HWND>(hwnd_),
        "HTML Engineering Report (*.html)\0*.html\0", "html",
        "hypermotor_report.html", "Export HTML Engineering Report");
    if (path.empty()) return;
    const OptimizationReport* optPtr = hasOptReport_ ? &optReport_ : nullptr;
    bool ok = exportEngineeringReportHTML(motor_, sim_, path, optPtr, units_);
    statusMessage_ = ok ? ("Exported HTML Report: " + path) : "HTML Report export failed";
}

void StudioApp::actionExportFullPackage() {
    if (!hasSim_ || simDirty_) runSimulationSync();
    std::string dir = browseFolderDialog(static_cast<HWND>(hwnd_), "Select Output Folder for Full Engineering Package");
    if (dir.empty()) return;
    const OptimizationReport* optPtr = hasOptReport_ ? &optReport_ : nullptr;
    bool ok = exportDesignPackageAll(motor_, sim_, dir, optPtr, units_);
    statusMessage_ = ok ? ("Exported Full Engineering Package to " + dir)
                        : "Full package export encountered errors";
}

// ============================================================================
// Main Frame & Top Chrome
// ============================================================================

void StudioApp::renderFrame(float dtSeconds) {
    if (ImGui::IsKeyPressed(ImGuiKey_F5)) {
        runSimulationSync();
    }

    if (sweepTexDirty_ && device_) {
        std::lock_guard<std::mutex> lock(sweepMutex_);
        if (hasSweepResult_) {
            RgbaImage img = renderSweepHeatmapImage(sweepResult_, sweepMetricIdx_, 840, 620);
            sweepPngTex_.uploadRgba(device_, img);
        }
        sweepTexDirty_ = false;
    }

    const ImGuiViewport* vp = ImGui::GetMainViewport();
    ImGui::SetNextWindowPos(vp->WorkPos);
    ImGui::SetNextWindowSize(vp->WorkSize);

    ImGuiWindowFlags rootFlags =
        ImGuiWindowFlags_MenuBar |
        ImGuiWindowFlags_NoTitleBar |
        ImGuiWindowFlags_NoCollapse |
        ImGuiWindowFlags_NoResize |
        ImGuiWindowFlags_NoMove |
        ImGuiWindowFlags_NoBringToFrontOnFocus |
        ImGuiWindowFlags_NoNavFocus;

    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(8.0f, 6.0f));
    ImGui::Begin("##HyperMotorStudioRoot", nullptr, rootFlags);
    ImGui::PopStyleVar();

    renderMenuBar();
    renderToolbarAndKpiBar();

    float statusH = ImGui::GetFrameHeight() + 8.0f;
    float bodyH = std::max(120.0f, ImGui::GetContentRegionAvail().y - statusH);
    if (ImGui::BeginChild("##MainWorkspaceBody", ImVec2(0, bodyH), ImGuiChildFlags_None)) {
        if (ImGui::BeginTabBar("##WorkspaceTabs", ImGuiTabBarFlags_FittingPolicyResizeDown)) {
            if (ImGui::BeginTabItem("  1. Motor & Propellant Designer  ")) {
                renderTabDesigner();
                ImGui::EndTabItem();
            }
            if (ImGui::BeginTabItem("  2. Performance Charts & Flight Telemetry  ")) {
                renderTabCharts();
                ImGui::EndTabItem();
            }
            if (ImGui::BeginTabItem("  3. CAD Blueprints, Mach Field & Burn Animator  ")) {
                renderTabBlueprintsAndAnimator(dtSeconds);
                ImGui::EndTabItem();
            }
            if (ImGui::BeginTabItem("  4. Multi-Scenario Optimizer, Sweep & Monte Carlo  ")) {
                renderTabOptimizerLab();
                ImGui::EndTabItem();
            }
            ImGui::EndTabBar();
        }
    }
    ImGui::EndChild();

    renderStatusBar();
    ImGui::End();
}

void StudioApp::renderMenuBar() {
    if (!ImGui::BeginMenuBar()) return;

    if (ImGui::BeginMenu("File")) {
        if (ImGui::MenuItem("Open Motor (.json / .ric)...")) actionOpenMotor();
        if (ImGui::MenuItem("Save Motor")) actionSaveMotor();
        if (ImGui::MenuItem("Save Motor As...")) actionSaveMotorAs();
        ImGui::Separator();
        if (ImGui::MenuItem("Export RASP (.eng)...")) actionExportRasp();
        if (ImGui::MenuItem("Export Time-Series (.csv)...")) actionExportCSV();
        if (ImGui::MenuItem("Export SVG Blueprints...")) actionExportSVGBlueprints();
        if (ImGui::MenuItem("Export PNG Renders...")) actionExportPNGs();
        if (ImGui::MenuItem("Export HTML Engineering Report...")) actionExportHTMLReport();
        if (ImGui::MenuItem("Export Full Design Package...")) actionExportFullPackage();
        ImGui::Separator();
        if (ImGui::MenuItem("Exit")) ::PostQuitMessage(0);
        ImGui::EndMenu();
    }

    if (ImGui::BeginMenu("Presets")) {
        for (int i = 0; i < 6; ++i) {
            if (ImGui::MenuItem(presetName(i))) {
                applyPreset(i);
            }
        }
        ImGui::EndMenu();
    }

    if (ImGui::BeginMenu("Units")) {
        if (ImGui::MenuItem("SI (mm, MPa, N, kg, m)", nullptr, units_ == UnitSystem::SI)) {
            units_ = UnitSystem::SI;
        }
        if (ImGui::MenuItem("Imperial (in, psi, lbf, lb, ft)", nullptr, units_ == UnitSystem::Imperial)) {
            units_ = UnitSystem::Imperial;
        }
        ImGui::EndMenu();
    }

    if (ImGui::BeginMenu("Simulation")) {
        if (ImGui::MenuItem("Run Simulation", "F5")) runSimulationSync();
        if (ImGui::MenuItem("Pin Current Result for Comparison", nullptr, false, hasSim_)) {
            pinnedMotor_ = motor_;
            pinnedSim_ = sim_;
            pinnedLabel_ = motor_.name + " (" + sim_.impulseClass + ")";
            hasPinned_ = true;
            statusMessage_ = "Pinned scenario: " + pinnedLabel_;
        }
        if (ImGui::MenuItem("Clear Pinned Comparison", nullptr, false, hasPinned_)) {
            hasPinned_ = false;
            pinnedLabel_.clear();
        }
        ImGui::EndMenu();
    }

    ImGui::EndMenuBar();
}

void StudioApp::renderToolbarAndKpiBar() {
    ImGui::PushStyleColor(ImGuiCol_ChildBg, ImVec4(0.082f, 0.106f, 0.145f, 1.0f));
    if (ImGui::BeginChild("##ToolbarStrip", ImVec2(0, 74), ImGuiChildFlags_Borders)) {
        // Row 1: Action buttons
        static int quickPresetIdx = 0;
        ImGui::SetNextItemWidth(205.0f);
        if (ImGui::Combo("##QuickPreset", &quickPresetIdx,
                         "KNSU BATES (M-Class)\0White Lightning Finocyl\0Blue Thunder Star\0Warp 9 MoonBurner\0KNDX Conical Tapered\0WagonWheel High-Thrust\0")) {
            applyPreset(quickPresetIdx);
        }
        ImGui::SameLine();
        if (ImGui::Button("Open")) actionOpenMotor();
        ImGui::SameLine();
        if (ImGui::Button("Save")) actionSaveMotor();
        ImGui::SameLine();
        if (ImGui::Button("Export All")) actionExportFullPackage();
        ImGui::SameLine();

        const char* unitBtn = (units_ == UnitSystem::SI) ? "Units: SI" : "Units: Imperial";
        if (ImGui::Button(unitBtn)) {
            units_ = (units_ == UnitSystem::SI) ? UnitSystem::Imperial : UnitSystem::SI;
        }
        ImGui::SameLine();

        ImGui::SetNextItemWidth(175.0f);
        ImGui::InputText("##MotorNameQuick", &motor_.name);
        ImGui::SameLine();

        ImVec4 runCol = simDirty_ ? ImVec4(0.85f, 0.48f, 0.10f, 1.0f) : ImVec4(0.11f, 0.56f, 0.36f, 1.0f);
        ImGui::PushStyleColor(ImGuiCol_Button, runCol);
        ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(runCol.x + 0.10f, runCol.y + 0.10f, runCol.z + 0.10f, 1.0f));
        if (ImGui::Button("Run Simulation (F5)")) {
            runSimulationSync();
        }
        ImGui::PopStyleColor(2);

        ImGui::SameLine();
        if (ImGui::Button(hasPinned_ ? "Update Pin" : "Pin Compare") && hasSim_) {
            pinnedMotor_ = motor_;
            pinnedSim_ = sim_;
            pinnedLabel_ = motor_.name + " (" + sim_.impulseClass + ")";
            hasPinned_ = true;
            statusMessage_ = "Pinned: " + pinnedLabel_;
        }
        if (hasPinned_) {
            ImGui::SameLine();
            if (ImGui::Button("Unpin")) {
                hasPinned_ = false;
                pinnedLabel_.clear();
            }
        }

        // Row 2: Live KPI Pill Bar
        if (hasSim_) {
            ImVec4 clsCol = sim_.success ? ImVec4(0.22f, 0.80f, 0.98f, 1.0f)
                                         : ImVec4(0.95f, 0.32f, 0.32f, 1.0f);
            ImGui::TextColored(clsCol, "[%s]", sim_.impulseClass.empty() ? "N/A" : sim_.impulseClass.c_str());
            ImGui::SameLine();
            ImGui::Text("| Impulse: %.0f Ns", sim_.totalImpulse);
            ImGui::SameLine();
            ImGui::Text("| Peak P: %.2f %s",
                        pressureToDisplay(sim_.maxPressure, units_), pressureUnitLabel(units_).c_str());
            ImGui::SameLine();
            ImGui::Text("| Burn: %.2f s", sim_.burnTime);
            ImGui::SameLine();
            ImGui::Text("| Isp: %.1f s", sim_.specificImpulse);
            ImGui::SameLine();
            if (motor_.config.enableFlightSim) {
                double apogeeDisp = (units_ == UnitSystem::SI) ? sim_.apogeeAltitudeM
                                                               : sim_.apogeeAltitudeM * 3.28084;
                const char* altUnit = (units_ == UnitSystem::SI) ? "m" : "ft";
                ImGui::Text("| Apogee: %.0f %s", apogeeDisp, altUnit);
                ImGui::SameLine();
            }
            ImVec4 sfCol = (sim_.hoopSafetyFactor >= 1.5) ? ImVec4(0.25f, 0.88f, 0.45f, 1.0f)
                         : (sim_.hoopSafetyFactor >= 1.1) ? ImVec4(0.95f, 0.72f, 0.20f, 1.0f)
                                                         : ImVec4(0.96f, 0.30f, 0.30f, 1.0f);
            ImGui::TextColored(sfCol, "| Hoop SF: %.2f", sim_.hoopSafetyFactor);
            ImGui::SameLine();
            ImGui::Text("| P/T: %.2f", sim_.portToThroatRatio);
        } else {
            ImGui::TextDisabled("Press F5 or click Run Simulation to compute ballistics.");
        }
    }
    ImGui::EndChild();
    ImGui::PopStyleColor();
}

void StudioApp::renderStatusBar() {
    ImGui::Separator();
    if (simDirty_) {
        ImGui::TextColored(ImVec4(0.96f, 0.72f, 0.22f, 1.0f), "[MODIFIED]");
        ImGui::SameLine();
    } else {
        ImGui::TextColored(ImVec4(0.28f, 0.86f, 0.48f, 1.0f), "[SYNCED]");
        ImGui::SameLine();
    }
    ImGui::Text("%s", statusMessage_.c_str());
    if (!currentFilePath_.empty()) {
        ImGui::SameLine();
        ImGui::TextDisabled(" | File: %s", currentFilePath_.c_str());
    }
}

// ============================================================================
// Tab 1: Motor & Propellant Designer (3-Column Layout)
// ============================================================================

void StudioApp::renderTabDesigner() {
    refreshGrainPreviewTexture();

    if (ImGui::BeginTable("##Designer3Col", 3,
                          ImGuiTableFlags_Resizable | ImGuiTableFlags_BordersInnerV |
                              ImGuiTableFlags_SizingStretchProp,
                          ImVec2(0, -1))) {
        ImGui::TableSetupColumn("Grain Stack & Geometry", ImGuiTableColumnFlags_WidthStretch, 0.34f);
        ImGui::TableSetupColumn("Nozzle & Solver Config", ImGuiTableColumnFlags_WidthStretch, 0.32f);
        ImGui::TableSetupColumn("Propellant & Burn Curve", ImGuiTableColumnFlags_WidthStretch, 0.34f);
        ImGui::TableHeadersRow();

        ImGui::TableNextRow();
        ImGui::TableSetColumnIndex(0);
        if (ImGui::BeginChild("##ColGrains", ImVec2(0, -1), ImGuiChildFlags_None)) {
            renderGrainStackColumn();
        }
        ImGui::EndChild();

        ImGui::TableSetColumnIndex(1);
        if (ImGui::BeginChild("##ColNozzle", ImVec2(0, -1), ImGuiChildFlags_None)) {
            renderNozzleAndConfigColumn();
        }
        ImGui::EndChild();

        ImGui::TableSetColumnIndex(2);
        if (ImGui::BeginChild("##ColPropellant", ImVec2(0, -1), ImGuiChildFlags_None)) {
            renderPropellantColumn();
        }
        ImGui::EndChild();

        ImGui::EndTable();
    }
}

void StudioApp::renderGrainStackColumn() {
    ImGui::TextColored(ImVec4(0.35f, 0.78f, 1.0f, 1.0f), "Grain Stack (%zu grains)", motor_.grains.size());

    if (ImGui::Button("Add")) {
        Grain g;
        if (!motor_.grains.empty()) g = motor_.grains.back();
        motor_.grains.push_back(g);
        selectedGrainIdx_ = static_cast<int>(motor_.grains.size()) - 1;
        simDirty_ = true;
        grainPreviewDirty_ = true;
    }
    ImGui::SameLine();
    if (ImGui::Button("Duplicate") && !motor_.grains.empty()) {
        int idx = std::clamp(selectedGrainIdx_, 0, static_cast<int>(motor_.grains.size()) - 1);
        motor_.grains.insert(motor_.grains.begin() + idx + 1, motor_.grains[idx]);
        selectedGrainIdx_ = idx + 1;
        simDirty_ = true;
        grainPreviewDirty_ = true;
    }
    ImGui::SameLine();
    if (ImGui::Button("Up") && selectedGrainIdx_ > 0 && selectedGrainIdx_ < static_cast<int>(motor_.grains.size())) {
        std::swap(motor_.grains[selectedGrainIdx_], motor_.grains[selectedGrainIdx_ - 1]);
        --selectedGrainIdx_;
        simDirty_ = true;
        grainPreviewDirty_ = true;
    }
    ImGui::SameLine();
    if (ImGui::Button("Down") && selectedGrainIdx_ >= 0 &&
        selectedGrainIdx_ + 1 < static_cast<int>(motor_.grains.size())) {
        std::swap(motor_.grains[selectedGrainIdx_], motor_.grains[selectedGrainIdx_ + 1]);
        ++selectedGrainIdx_;
        simDirty_ = true;
        grainPreviewDirty_ = true;
    }
    ImGui::SameLine();
    if (ImGui::Button("Delete") && motor_.grains.size() > 1) {
        int idx = std::clamp(selectedGrainIdx_, 0, static_cast<int>(motor_.grains.size()) - 1);
        motor_.grains.erase(motor_.grains.begin() + idx);
        selectedGrainIdx_ = std::clamp(selectedGrainIdx_, 0, static_cast<int>(motor_.grains.size()) - 1);
        simDirty_ = true;
        grainPreviewDirty_ = true;
    }

    if (ImGui::BeginChild("##GrainListBox", ImVec2(0, 110), ImGuiChildFlags_Borders)) {
        for (int i = 0; i < static_cast<int>(motor_.grains.size()); ++i) {
            const GrainParams& gp = motor_.grains[i].params;
            char rowBuf[160];
            std::snprintf(rowBuf, sizeof(rowBuf), "#%d  %s  (OD %.1f x L %.1f %s)",
                          i + 1,
                          grainTypeToString(gp.type).c_str(),
                          lengthToDisplay(gp.diameter, units_),
                          lengthToDisplay(gp.length, units_),
                          lengthUnitLabel(units_).c_str());
            if (ImGui::Selectable(rowBuf, selectedGrainIdx_ == i)) {
                selectedGrainIdx_ = i;
                grainPreviewDirty_ = true;
            }
        }
    }
    ImGui::EndChild();

    if (motor_.grains.empty()) return;
    selectedGrainIdx_ = std::clamp(selectedGrainIdx_, 0, static_cast<int>(motor_.grains.size()) - 1);
    Grain& g = motor_.grains[selectedGrainIdx_];
    GrainParams& p = g.params;
    bool changed = false;

    ImGui::SeparatorText("Active Grain Parameters");
    const auto& types = allGrainTypes();
    std::string curTypeName = grainTypeToString(p.type);
    if (ImGui::BeginCombo("Grain Type", curTypeName.c_str())) {
        for (GrainType gt : types) {
            bool sel = (gt == p.type);
            if (ImGui::Selectable(grainTypeToString(gt).c_str(), sel)) {
                p.type = gt;
                changed = true;
            }
        }
        ImGui::EndCombo();
    }

    std::string curEnds = inhibitedEndsToString(p.inhibitedEnds);
    if (ImGui::BeginCombo("Inhibited Ends", curEnds.c_str())) {
        for (InhibitedEnds ie : {InhibitedEnds::Neither, InhibitedEnds::Top,
                                 InhibitedEnds::Bottom, InhibitedEnds::Both}) {
            if (ImGui::Selectable(inhibitedEndsToString(ie).c_str(), ie == p.inhibitedEnds)) {
                p.inhibitedEnds = ie;
                changed = true;
            }
        }
        ImGui::EndCombo();
    }

    changed |= inputLengthDisplay("Outer Diameter", p.diameter, units_, 0.010, 1.0);
    changed |= inputLengthDisplay("Grain Length", p.length, units_, 0.010, 3.0);

    switch (p.type) {
    case GrainType::BATES:
        changed |= inputLengthDisplay("Core Diameter", p.coreDiameter, units_, 0.002, p.diameter * 0.95);
        break;
    case GrainType::Finocyl:
        changed |= inputLengthDisplay("Core Diameter", p.coreDiameter, units_, 0.002, p.diameter * 0.90);
        changed |= ImGui::InputInt("Number of Fins", &p.numFins);
        p.numFins = std::clamp(p.numFins, 2, 24);
        changed |= inputLengthDisplay("Fin Width", p.finWidth, units_, 0.001, p.diameter * 0.4);
        changed |= inputLengthDisplay("Fin Length", p.finLength, units_, 0.001, p.diameter * 0.48);
        changed |= ImGui::Checkbox("Inverted Fins", &p.invertedFins);
        break;
    case GrainType::Star:
        changed |= ImGui::InputInt("Star Points", &p.numPoints);
        p.numPoints = std::clamp(p.numPoints, 3, 24);
        changed |= inputLengthDisplay("Point Length (Radius)", p.pointLength, units_, 0.003, p.diameter * 0.48);
        changed |= inputLengthDisplay("Point Width", p.pointWidth, units_, 0.001, p.diameter * 0.45);
        break;
    case GrainType::MoonBurner:
        changed |= inputLengthDisplay("Core Diameter", p.coreDiameter, units_, 0.002, p.diameter * 0.90);
        changed |= inputLengthDisplay("Core Offset", p.coreOffset, units_, 0.0, p.diameter * 0.45);
        break;
    case GrainType::CGrain:
    case GrainType::DGrain:
        changed |= inputLengthDisplay("Slot Width", p.slotWidth, units_, 0.001, p.diameter * 0.90);
        changed |= inputLengthDisplay("Slot Length", p.slotLength, units_, 0.002, p.diameter * 0.95);
        changed |= inputLengthDisplay("Slot Offset", p.slotOffset, units_, -p.diameter * 0.4, p.diameter * 0.4);
        break;
    case GrainType::XCore:
        changed |= inputLengthDisplay("Slot Width", p.slotWidth, units_, 0.001, p.diameter * 0.80);
        changed |= inputLengthDisplay("Slot Length", p.slotLength, units_, 0.002, p.diameter * 0.95);
        break;
    case GrainType::RodTube:
        changed |= inputLengthDisplay("Tube Core Diameter", p.coreDiameter, units_, 0.004, p.diameter * 0.95);
        changed |= inputLengthDisplay("Rod Diameter", p.rodDiameter, units_, 0.002, p.coreDiameter * 0.90);
        changed |= inputLengthDisplay("Support Diameter", p.supportDiameter, units_, 0.0, p.rodDiameter * 0.90);
        break;
    case GrainType::Conical:
        changed |= inputLengthDisplay("Forward Core Dia", p.forwardCoreDiameter, units_, 0.002, p.diameter * 0.95);
        changed |= inputLengthDisplay("Aft Core Dia", p.aftCoreDiameter, units_, 0.002, p.diameter * 0.95);
        break;
    case GrainType::EndBurner:
        ImGui::TextDisabled("EndBurner burns axially from uninhibited ends.");
        break;
    case GrainType::WagonWheel:
        changed |= inputLengthDisplay("Core Diameter", p.coreDiameter, units_, 0.002, p.diameter * 0.90);
        changed |= ImGui::InputInt("Primary Spokes", &p.numFins);
        p.numFins = std::clamp(p.numFins, 2, 16);
        changed |= inputLengthDisplay("Primary Spoke Len", p.finLength, units_, 0.001, p.diameter * 0.45);
        changed |= inputLengthDisplay("Primary Spoke Width", p.finWidth, units_, 0.001, p.diameter * 0.4);
        changed |= inputLengthDisplay("Secondary Spoke Len", p.spokeLength2, units_, 0.0, p.diameter * 0.45);
        changed |= inputLengthDisplay("Secondary Spoke Width", p.spokeWidth2, units_, 0.001, p.diameter * 0.3);
        break;
    }

    if (ImGui::Button("Apply Grain Params to All Grains")) {
        for (auto& other : motor_.grains) {
            other.params = p;
        }
        changed = true;
    }

    if (changed) {
        simDirty_ = true;
        grainPreviewDirty_ = true;
    }

    auto alerts = g.validate();
    for (const auto& a : alerts) {
        ImVec4 col = (a.level == AlertLevel::Error)   ? ImVec4(0.95f, 0.30f, 0.30f, 1.0f)
                   : (a.level == AlertLevel::Warning) ? ImVec4(0.95f, 0.72f, 0.22f, 1.0f)
                                                      : ImVec4(0.45f, 0.80f, 1.0f, 1.0f);
        ImGui::TextColored(col, "[%s] %s", a.location.c_str(), a.message.c_str());
    }

    ImGui::SeparatorText("Cross-Section Preview");
    if (grainPreviewTex_.valid()) {
        float availW = std::min(220.0f, ImGui::GetContentRegionAvail().x);
        ImGui::Image(grainPreviewTex_.imTexRef(), ImVec2(availW, availW));
    }
    QuickStats qs = motor_.getQuickResults();
    ImGui::TextDisabled("Vol Load: %.1f%% | Init Kn: %.1f | Prop Mass: %.3f %s",
                        qs.volumeLoading, qs.initialKn,
                        massToDisplay(qs.propellantMass, units_), massUnitLabel(units_).c_str());
}

void StudioApp::renderNozzleAndConfigColumn() {
    ImGui::TextColored(ImVec4(0.35f, 0.78f, 1.0f, 1.0f), "Nozzle Designer");
    Nozzle& n = motor_.nozzle;
    bool changed = false;

    int contourIdx = (n.contourType == NozzleContourType::BellRao) ? 1 : 0;
    if (ImGui::Combo("Contour Type", &contourIdx, "Conical\0Rao Parabolic Bell\0")) {
        n.contourType = (contourIdx == 1) ? NozzleContourType::BellRao : NozzleContourType::Conical;
        changed = true;
    }

    changed |= inputLengthDisplay("Throat Diameter", n.throat, units_, 0.002, 0.30);
    changed |= inputLengthDisplay("Exit Diameter", n.exit, units_, n.throat + 0.001, 0.80);
    ImGui::TextColored(ImVec4(0.65f, 0.88f, 1.0f, 1.0f),
                       "Expansion Ratio (Ae/At): %.2f", n.expansionRatio());

    changed |= ImGui::InputDouble("Divergence Angle (deg)", &n.divAngle, 0.5, 2.0, "%.1f");
    n.divAngle = std::clamp(n.divAngle, 4.0, 35.0);
    changed |= ImGui::InputDouble("Convergence Angle (deg)", &n.convAngle, 1.0, 5.0, "%.1f");
    n.convAngle = std::clamp(n.convAngle, 15.0, 75.0);
    changed |= inputLengthDisplay("Throat Land Length", n.throatLength, units_, 0.0, 0.10);
    changed |= ImGui::InputDouble("Conv Entrance Ratio", &n.convEntranceRatio, 0.1, 0.5, "%.2f");
    n.convEntranceRatio = std::clamp(n.convEntranceRatio, 1.2, 8.0);
    if (n.contourType == NozzleContourType::BellRao) {
        changed |= sliderDouble("Bell Length (%)", &n.bellLengthPercent, 60.0, 100.0, "%.0f%%");
    }
    changed |= sliderDouble("Nozzle Efficiency", &n.efficiency, 0.70, 1.05, "%.3f");
    changed |= ImGui::InputDouble("Slag Coeff (m*Pa/s)", &n.slagCoeff, 0.0, 0.0, "%.3e");
    changed |= ImGui::InputDouble("Erosion Coeff (m/s/Pa)", &n.erosionCoeff, 0.0, 0.0, "%.3e");

    ImGui::SeparatorText("Solver & Safety Config");
    SimConfig& cfg = motor_.config;
    changed |= ImGui::InputDouble("Timestep (s)", &cfg.timestep, 0.001, 0.005, "%.4f");
    cfg.timestep = std::clamp(cfg.timestep, 0.0005, 0.05);
    changed |= ImGui::SliderInt("EDT Map Dim", &cfg.mapDim, 128, 768);
    changed |= inputPressureDisplay("Ambient Pressure", cfg.ambPressure, units_, 100.0, 5e5);
    changed |= inputPressureDisplay("Max Pressure Limit", cfg.maxPressure, units_, 5e5, 4e7);
    changed |= ImGui::Checkbox("Transient Chamber Solver (0D RK4)", &cfg.enableTransientSolver);
    changed |= ImGui::Checkbox("Erosive Burning (Lenoir-Robillard)", &cfg.enableErosiveBurning);
    if (cfg.enableErosiveBurning) {
        changed |= ImGui::InputDouble("Erosive Beta", &cfg.erosiveBeta, 1.0, 5.0, "%.1f");
    }

    ImGui::SeparatorText("Casing Structural Check");
    changed |= inputLengthDisplay("Casing Wall Thickness", cfg.casingWallThicknessM, units_, 0.0005, 0.05);
    changed |= inputPressureDisplay("Casing Yield Strength", cfg.casingYieldStrengthPa, units_, 20e6, 2000e6);

    ImGui::SeparatorText("1-DOF Rocket Flight Telemetry");
    changed |= ImGui::Checkbox("Enable 1-DOF Flight Sim", &cfg.enableFlightSim);
    if (cfg.enableFlightSim) {
        changed |= inputMassDisplay("Vehicle Dry Mass", cfg.rocketDryMassKg, units_, 0.1, 2000.0);
        changed |= inputLengthDisplay("Airframe Diameter", cfg.rocketDiameterM, units_, 0.01, 1.5);
        changed |= ImGui::InputDouble("Drag Coeff (Cd)", &cfg.rocketCd, 0.02, 0.1, "%.2f");
        cfg.rocketCd = std::clamp(cfg.rocketCd, 0.10, 2.0);
        changed |= ImGui::InputDouble("Launch Rail Length (m)", &cfg.railLengthM, 0.2, 1.0, "%.2f");
        cfg.railLengthM = std::clamp(cfg.railLengthM, 0.5, 30.0);
    }

    if (changed) {
        simDirty_ = true;
    }
}

void StudioApp::renderPropellantColumn() {
    ImGui::TextColored(ImVec4(0.35f, 0.78f, 1.0f, 1.0f), "Propellant Library & Burn Curve");
    const auto& presets = getDefaultPropellants();
    Propellant& prop = motor_.propellant;
    bool changed = false;

    const char* curPresetLabel = (selectedPresetPropIdx_ >= 0 &&
                                  selectedPresetPropIdx_ < static_cast<int>(presets.size()))
                                     ? presets[selectedPresetPropIdx_].name.c_str()
                                     : "Custom";
    if (ImGui::BeginCombo("Preset Library (20)", curPresetLabel)) {
        for (int i = 0; i < static_cast<int>(presets.size()); ++i) {
            bool sel = (i == selectedPresetPropIdx_);
            if (ImGui::Selectable(presets[i].name.c_str(), sel)) {
                prop = presets[i];
                selectedPresetPropIdx_ = i;
                changed = true;
            }
        }
        ImGui::EndCombo();
    }

    if (ImGui::InputText("Propellant Name", &prop.name)) {
        selectedPresetPropIdx_ = -1;
        changed = true;
    }
    if (units_ == UnitSystem::SI) {
        changed |= ImGui::InputDouble("Density (kg/m^3)", &prop.density, 10.0, 50.0, "%.1f");
        prop.density = std::clamp(prop.density, 500.0, 3000.0);
    } else {
        double lbIn3 = kgm3ToLbIn3(prop.density);
        if (ImGui::InputDouble("Density (lb/in^3)", &lbIn3, 0.001, 0.01, "%.4f")) {
            prop.density = std::clamp(lbIn3ToKgm3(lbIn3), 500.0, 3000.0);
            changed = true;
        }
    }

    double grainTempC = motor_.config.grainTempK - 273.15;
    if (sliderDouble("Grain Temp (C)", &grainTempC, -20.0, 55.0, "%.1f C")) {
        motor_.config.grainTempK = grainTempC + 273.15;
        changed = true;
    }
    changed |= ImGui::InputDouble("Temp Sensitivity sigma_p (1/K)", &prop.tempSensitivitySigmaP, 0.0005, 0.001, "%.4f");

    ImGui::SeparatorText("Burn Rate Tabs");
    if (ImGui::Button("Add Tab")) {
        PropellantTab t;
        if (!prop.tabs.empty()) {
            t = prop.tabs.back();
            t.minPressure = t.maxPressure;
            t.maxPressure = t.minPressure + 3.0e6;
        }
        prop.tabs.push_back(t);
        changed = true;
    }
    ImGui::SameLine();
    if (ImGui::Button("Remove Last Tab") && prop.tabs.size() > 1) {
        prop.tabs.pop_back();
        changed = true;
    }

    if (ImGui::BeginTable("##PropTabs", 7,
                          ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg |
                              ImGuiTableFlags_ScrollX | ImGuiTableFlags_SizingFixedFit,
                          ImVec2(0, 145))) {
        ImGui::TableSetupColumn(units_ == UnitSystem::SI ? "Pmin(MPa)" : "Pmin(psi)",
                                ImGuiTableColumnFlags_WidthFixed, 82.0f);
        ImGui::TableSetupColumn(units_ == UnitSystem::SI ? "Pmax(MPa)" : "Pmax(psi)",
                                ImGuiTableColumnFlags_WidthFixed, 82.0f);
        ImGui::TableSetupColumn("a (SI)", ImGuiTableColumnFlags_WidthFixed, 82.0f);
        ImGui::TableSetupColumn("n", ImGuiTableColumnFlags_WidthFixed, 68.0f);
        ImGui::TableSetupColumn("k", ImGuiTableColumnFlags_WidthFixed, 68.0f);
        ImGui::TableSetupColumn("T (K)", ImGuiTableColumnFlags_WidthFixed, 76.0f);
        ImGui::TableSetupColumn("M", ImGuiTableColumnFlags_WidthFixed, 68.0f);
        ImGui::TableHeadersRow();

        for (int i = 0; i < static_cast<int>(prop.tabs.size()); ++i) {
            PropellantTab& tab = prop.tabs[i];
            ImGui::TableNextRow();
            ImGui::PushID(i);

            ImGui::TableSetColumnIndex(0);
            double pMinD = pressureToDisplay(tab.minPressure, units_);
            ImGui::SetNextItemWidth(-1);
            if (ImGui::InputDouble("##pmin", &pMinD, 0, 0, "%.2f")) {
                tab.minPressure = std::max(0.0, pressureFromDisplay(pMinD, units_));
                changed = true;
            }

            ImGui::TableSetColumnIndex(1);
            double pMaxD = pressureToDisplay(tab.maxPressure, units_);
            ImGui::SetNextItemWidth(-1);
            if (ImGui::InputDouble("##pmax", &pMaxD, 0, 0, "%.2f")) {
                tab.maxPressure = std::max(tab.minPressure + 1e4, pressureFromDisplay(pMaxD, units_));
                changed = true;
            }

            ImGui::TableSetColumnIndex(2);
            ImGui::SetNextItemWidth(-1);
            if (ImGui::InputDouble("##a", &tab.a, 0, 0, "%.3e")) changed = true;

            ImGui::TableSetColumnIndex(3);
            ImGui::SetNextItemWidth(-1);
            if (ImGui::InputDouble("##n", &tab.n, 0, 0, "%.3f")) changed = true;

            ImGui::TableSetColumnIndex(4);
            ImGui::SetNextItemWidth(-1);
            if (ImGui::InputDouble("##k", &tab.k, 0, 0, "%.3f")) changed = true;

            ImGui::TableSetColumnIndex(5);
            ImGui::SetNextItemWidth(-1);
            if (ImGui::InputDouble("##t", &tab.t, 0, 0, "%.0f")) changed = true;

            ImGui::TableSetColumnIndex(6);
            ImGui::SetNextItemWidth(-1);
            if (ImGui::InputDouble("##m", &tab.m, 0, 0, "%.2f")) changed = true;

            ImGui::PopID();
        }
        ImGui::EndTable();
    }

    if (changed) {
        simDirty_ = true;
    }

    ImGui::SeparatorText("Burn Rate vs Pressure");
    if (!prop.tabs.empty()) {
        double pMin = std::max(1.0e5, prop.getMinimumValidPressure());
        double pMax = std::max(pMin + 1.0e6, prop.getMaximumValidPressure());
        constexpr int N = 80;
        std::vector<double> xs(N), ysCur(N), ysRef(N);
        for (int i = 0; i < N; ++i) {
            double frac = static_cast<double>(i) / (N - 1);
            double pPa = pMin + frac * (pMax - pMin);
            xs[i] = pressureToDisplay(pPa, units_);
            double rCur = prop.getBurnRate(pPa, motor_.config.grainTempK);
            double rRef = prop.getBurnRate(pPa, prop.refTempK);
            ysCur[i] = (units_ == UnitSystem::SI) ? (rCur * 1000.0) : (mToIn(rCur));
            ysRef[i] = (units_ == UnitSystem::SI) ? (rRef * 1000.0) : (mToIn(rRef));
        }

        const char* xLbl = (units_ == UnitSystem::SI) ? "Pressure (MPa)" : "Pressure (psi)";
        const char* yLbl = (units_ == UnitSystem::SI) ? "Burn Rate (mm/s)" : "Burn Rate (in/s)";
        if (ImPlot::BeginPlot("##BurnRateCurve", ImVec2(-1, 225))) {
            ImPlot::SetupAxes(xLbl, yLbl, ImPlotAxisFlags_AutoFit, ImPlotAxisFlags_AutoFit);
            ImPlotSpec sRef(ImPlotProp_LineColor, ImVec4(0.55f, 0.65f, 0.78f, 0.7f),
                            ImPlotProp_LineWeight, 1.5f);
            ImPlot::PlotLine("Ref (20 C)", xs.data(), ysRef.data(), N, sRef);
            ImPlotSpec sCur(ImPlotProp_LineColor, ImVec4(0.25f, 0.80f, 1.00f, 1.0f),
                            ImPlotProp_LineWeight, 2.5f);
            ImPlot::PlotLine("Active Temp", xs.data(), ysCur.data(), N, sCur);
            ImPlot::EndPlot();
        }
    }
}

// ============================================================================
// Tab 2: Performance Charts & Flight Telemetry
// ============================================================================

void StudioApp::renderTabCharts() {
    if (!hasSim_) {
        ImGui::TextDisabled("No simulation results yet. Press F5 to run.");
        return;
    }

    // KPI Cards Row
    if (ImGui::BeginTable("##KpiCardsRow", 6, ImGuiTableFlags_SizingStretchSame)) {
        ImGui::TableNextRow();
        char v1[64], s1[64], v2[64], s2[64], v3[64], s3[64];
        char v4[64], s4[64], v5[64], s5[64], v6[64], s6[64];

        std::snprintf(v1, sizeof(v1), "%.0f Ns", sim_.totalImpulse);
        std::snprintf(s1, sizeof(s1), "%s | Burn %.2fs", sim_.impulseClass.c_str(), sim_.burnTime);

        std::snprintf(v2, sizeof(v2), "%.0f %s", forceToDisplay(sim_.avgThrust, units_), forceUnitLabel(units_).c_str());
        std::snprintf(s2, sizeof(s2), "Peak: %.0f %s", forceToDisplay(sim_.maxThrust, units_), forceUnitLabel(units_).c_str());

        std::snprintf(v3, sizeof(v3), "%.2f %s", pressureToDisplay(sim_.maxPressure, units_), pressureUnitLabel(units_).c_str());
        std::snprintf(s3, sizeof(s3), "Avg: %.2f %s", pressureToDisplay(sim_.avgPressure, units_), pressureUnitLabel(units_).c_str());

        std::snprintf(v4, sizeof(v4), "%.1f s", sim_.specificImpulse);
        std::snprintf(s4, sizeof(s4), "C*: %.0f m/s | Cf: %.2f", sim_.cStar, sim_.avgCf);

        std::snprintf(v5, sizeof(v5), "%.2f %s", massToDisplay(sim_.propellantMass, units_), massUnitLabel(units_).c_str());
        std::snprintf(s5, sizeof(s5), "Load: %.1f%% | P/T: %.2f", sim_.initialVolumeLoading, sim_.portToThroatRatio);

        double apDisp = (units_ == UnitSystem::SI) ? sim_.apogeeAltitudeM : sim_.apogeeAltitudeM * 3.28084;
        std::snprintf(v6, sizeof(v6), "%.0f %s", apDisp, (units_ == UnitSystem::SI) ? "m" : "ft");
        std::snprintf(s6, sizeof(s6), "Max %.1f G | SF %.2f", sim_.maxAccelG, sim_.hoopSafetyFactor);

        ImGui::TableSetColumnIndex(0); drawKpiCard("Total Impulse", v1, s1, ImVec4(0.24f, 0.78f, 1.0f, 1.0f));
        ImGui::TableSetColumnIndex(1); drawKpiCard("Avg / Peak Thrust", v2, s2, ImVec4(0.98f, 0.64f, 0.18f, 1.0f));
        ImGui::TableSetColumnIndex(2); drawKpiCard("Peak Chamber Pressure", v3, s3, ImVec4(0.95f, 0.36f, 0.36f, 1.0f));
        ImGui::TableSetColumnIndex(3); drawKpiCard("Specific Impulse", v4, s4, ImVec4(0.32f, 0.88f, 0.56f, 1.0f));
        ImGui::TableSetColumnIndex(4); drawKpiCard("Propellant & Port", v5, s5, ImVec4(0.66f, 0.55f, 0.98f, 1.0f));
        ImGui::TableSetColumnIndex(5); drawKpiCard("Flight Apogee & SF", v6, s6, ImVec4(0.35f, 0.85f, 0.90f, 1.0f));
        ImGui::EndTable();
    }

    // Alerts Panel
    if (!sim_.alerts.empty()) {
        if (ImGui::BeginChild("##AlertsBox", ImVec2(0, 74), ImGuiChildFlags_Borders)) {
            for (const auto& a : sim_.alerts) {
                ImVec4 col = (a.level == AlertLevel::Error)   ? ImVec4(1.0f, 0.34f, 0.34f, 1.0f)
                           : (a.level == AlertLevel::Warning) ? ImVec4(1.0f, 0.74f, 0.24f, 1.0f)
                                                              : ImVec4(0.45f, 0.82f, 1.0f, 1.0f);
                const char* lvl = (a.level == AlertLevel::Error) ? "ERROR"
                                : (a.level == AlertLevel::Warning) ? "WARN" : "INFO";
                ImGui::TextColored(col, "[%s] (%s) %s", lvl, a.location.c_str(), a.message.c_str());
            }
        }
        ImGui::EndChild();
    }

    if (hasPinned_) {
        ImGui::TextColored(ImVec4(0.98f, 0.80f, 0.25f, 1.0f),
                           "Comparing against Pinned Scenario: %s", pinnedLabel_.c_str());
    }

    if (sim_.time.empty()) return;
    int nPts = static_cast<int>(sim_.time.size());

    std::vector<double> thrustDisp(nPts), mdotDisp(nPts), pDisp(nPts), peDisp(nPts), volPct(nPts);
    for (int i = 0; i < nPts; ++i) {
        thrustDisp[i] = forceToDisplay(sim_.force[i], units_);
        mdotDisp[i] = massToDisplay(sim_.totalMassFlow[i], units_);
        pDisp[i] = pressureToDisplay(sim_.pressure[i], units_);
        peDisp[i] = (i < static_cast<int>(sim_.exitPressure.size()))
                        ? pressureToDisplay(sim_.exitPressure[i], units_) : 0.0;
        volPct[i] = (i < static_cast<int>(sim_.volumeLoading.size()))
                        ? sim_.volumeLoading[i] : 0.0;
    }

    std::vector<double> pinThrustDisp, pinPDisp;
    if (hasPinned_ && !pinnedSim_.time.empty()) {
        pinThrustDisp.resize(pinnedSim_.time.size());
        pinPDisp.resize(pinnedSim_.time.size());
        for (size_t i = 0; i < pinnedSim_.time.size(); ++i) {
            pinThrustDisp[i] = forceToDisplay(pinnedSim_.force[i], units_);
            pinPDisp[i] = pressureToDisplay(pinnedSim_.pressure[i], units_);
        }
    }

    const float plotH = 270.0f;
    if (ImGui::BeginTable("##ChartsGrid", 2, ImGuiTableFlags_Resizable | ImGuiTableFlags_SizingStretchSame)) {
        // Plot 1: Thrust & Mass Flow
        ImGui::TableNextRow();
        ImGui::TableSetColumnIndex(0);
        if (ImPlot::BeginPlot("Thrust & Mass Flow vs Time", ImVec2(-1, plotH))) {
            std::string fLbl = "Thrust (" + forceUnitLabel(units_) + ")";
            std::string mLbl = "Mass Flow (" + massUnitLabel(units_) + "/s)";
            ImPlot::SetupAxis(ImAxis_X1, "Time (s)", ImPlotAxisFlags_AutoFit);
            ImPlot::SetupAxis(ImAxis_Y1, fLbl.c_str(), ImPlotAxisFlags_AutoFit);
            ImPlot::SetupAxis(ImAxis_Y2, mLbl.c_str(), ImPlotAxisFlags_AuxDefault | ImPlotAxisFlags_AutoFit);

            ImPlot::SetAxes(ImAxis_X1, ImAxis_Y1);
            ImPlot::PlotLine("Thrust", sim_.time.data(), thrustDisp.data(), nPts,
                             ImPlotSpec(ImPlotProp_LineColor, ImVec4(0.25f, 0.80f, 1.0f, 1.0f),
                                        ImPlotProp_LineWeight, 2.5f));
            if (hasPinned_ && !pinnedSim_.time.empty()) {
                ImPlot::PlotLine("Pinned Thrust", pinnedSim_.time.data(), pinThrustDisp.data(),
                                 static_cast<int>(pinnedSim_.time.size()),
                                 ImPlotSpec(ImPlotProp_LineColor, ImVec4(0.98f, 0.80f, 0.25f, 0.85f),
                                            ImPlotProp_LineWeight, 2.0f));
            }

            ImPlot::SetAxes(ImAxis_X1, ImAxis_Y2);
            ImPlot::PlotLine("Mass Flow", sim_.time.data(), mdotDisp.data(), nPts,
                             ImPlotSpec(ImPlotProp_LineColor, ImVec4(0.45f, 0.90f, 0.55f, 0.9f),
                                        ImPlotProp_LineWeight, 1.8f));
            ImPlot::EndPlot();
        }

        // Plot 2: Chamber Pressure & Exit Pressure
        ImGui::TableSetColumnIndex(1);
        if (ImPlot::BeginPlot("Chamber & Exit Pressure vs Time", ImVec2(-1, plotH))) {
            std::string pLbl = "Pressure (" + pressureUnitLabel(units_) + ")";
            ImPlot::SetupAxes("Time (s)", pLbl.c_str(), ImPlotAxisFlags_AutoFit, ImPlotAxisFlags_AutoFit);

            ImPlot::PlotLine("Chamber P", sim_.time.data(), pDisp.data(), nPts,
                             ImPlotSpec(ImPlotProp_LineColor, ImVec4(0.98f, 0.44f, 0.32f, 1.0f),
                                        ImPlotProp_LineWeight, 2.5f));
            ImPlot::PlotLine("Exit P", sim_.time.data(), peDisp.data(), nPts,
                             ImPlotSpec(ImPlotProp_LineColor, ImVec4(0.65f, 0.58f, 0.98f, 0.9f),
                                        ImPlotProp_LineWeight, 1.8f));

            double pLimit = pressureToDisplay(motor_.config.maxPressure, units_);
            ImPlotSpec limSpec(ImPlotProp_LineColor, ImVec4(1.0f, 0.25f, 0.25f, 0.85f),
                               ImPlotProp_LineWeight, 1.5f,
                               ImPlotProp_Flags, ImPlotInfLinesFlags_Horizontal);
            ImPlot::PlotInfLines("Max P Limit", &pLimit, 1, limSpec);

            double sepThresh = pressureToDisplay(motor_.config.sepPressureRatio * motor_.config.ambPressure, units_);
            ImPlotSpec sepSpec(ImPlotProp_LineColor, ImVec4(0.95f, 0.78f, 0.25f, 0.7f),
                               ImPlotProp_LineWeight, 1.2f,
                               ImPlotProp_Flags, ImPlotInfLinesFlags_Horizontal);
            ImPlot::PlotInfLines("Flow Sep Threshold", &sepThresh, 1, sepSpec);

            if (hasPinned_ && !pinnedSim_.time.empty()) {
                ImPlot::PlotLine("Pinned P", pinnedSim_.time.data(), pinPDisp.data(),
                                 static_cast<int>(pinnedSim_.time.size()),
                                 ImPlotSpec(ImPlotProp_LineColor, ImVec4(0.98f, 0.80f, 0.25f, 0.85f),
                                            ImPlotProp_LineWeight, 2.0f));
            }
            ImPlot::EndPlot();
        }

        // Plot 3: Kn & Core Mach
        ImGui::TableNextRow();
        ImGui::TableSetColumnIndex(0);
        if (ImPlot::BeginPlot("Kn & Peak Core Mach vs Time", ImVec2(-1, plotH))) {
            ImPlot::SetupAxis(ImAxis_X1, "Time (s)", ImPlotAxisFlags_AutoFit);
            ImPlot::SetupAxis(ImAxis_Y1, "Kn (Ab/At)", ImPlotAxisFlags_AutoFit);
            ImPlot::SetupAxis(ImAxis_Y2, "Core Mach", ImPlotAxisFlags_AuxDefault | ImPlotAxisFlags_AutoFit);

            ImPlot::SetAxes(ImAxis_X1, ImAxis_Y1);
            ImPlot::PlotLine("Kn", sim_.time.data(), sim_.kn.data(), nPts,
                             ImPlotSpec(ImPlotProp_LineColor, ImVec4(0.32f, 0.85f, 0.88f, 1.0f),
                                        ImPlotProp_LineWeight, 2.2f));
            ImPlot::SetAxes(ImAxis_X1, ImAxis_Y2);
            ImPlot::PlotLine("Peak Mach", sim_.time.data(), sim_.peakMach.data(), nPts,
                             ImPlotSpec(ImPlotProp_LineColor, ImVec4(0.98f, 0.62f, 0.25f, 1.0f),
                                        ImPlotProp_LineWeight, 2.0f));
            ImPlot::EndPlot();
        }

        // Plot 4: Grain Web Left & Volume Loading
        ImGui::TableSetColumnIndex(1);
        if (ImPlot::BeginPlot("Grain Web Left & Volume Loading vs Time", ImVec2(-1, plotH))) {
            std::string wLbl = "Web Left (" + lengthUnitLabel(units_) + ")";
            ImPlot::SetupAxis(ImAxis_X1, "Time (s)", ImPlotAxisFlags_AutoFit);
            ImPlot::SetupAxis(ImAxis_Y1, wLbl.c_str(), ImPlotAxisFlags_AutoFit);
            ImPlot::SetupAxis(ImAxis_Y2, "Vol Loading (%)", ImPlotAxisFlags_AuxDefault | ImPlotAxisFlags_AutoFit);

            if (!sim_.grainWeb.empty() && !sim_.grainWeb.front().empty()) {
                int numG = static_cast<int>(sim_.grainWeb.front().size());
                int showG = std::min(numG, 4);
                ImPlot::SetAxes(ImAxis_X1, ImAxis_Y1);
                for (int gi = 0; gi < showG; ++gi) {
                    std::vector<double> wDisp(nPts);
                    for (int ti = 0; ti < nPts; ++ti) {
                        wDisp[ti] = lengthToDisplay(sim_.grainWeb[ti][gi], units_);
                    }
                    char lbl[32];
                    std::snprintf(lbl, sizeof(lbl), "Grain %d Web", gi + 1);
                    ImPlot::PlotLine(lbl, sim_.time.data(), wDisp.data(), nPts,
                                     ImPlotSpec(ImPlotProp_LineWeight, 2.0f));
                }
            }

            ImPlot::SetAxes(ImAxis_X1, ImAxis_Y2);
            ImPlot::PlotLine("Vol Loading %", sim_.time.data(), volPct.data(), nPts,
                             ImPlotSpec(ImPlotProp_LineColor, ImVec4(0.75f, 0.78f, 0.85f, 0.8f),
                                        ImPlotProp_LineWeight, 1.8f));
            ImPlot::EndPlot();
        }

        // Plot 5: 1-DOF Rocket Flight Telemetry
        if (motor_.config.enableFlightSim && !sim_.flightTime.empty()) {
            ImGui::TableNextRow();
            ImGui::TableSetColumnIndex(0);
            int fn = static_cast<int>(sim_.flightTime.size());
            std::vector<double> altDisp(fn), velDisp(fn);
            for (int i = 0; i < fn; ++i) {
                altDisp[i] = (units_ == UnitSystem::SI) ? sim_.flightAltitudeM[i] : sim_.flightAltitudeM[i] * 3.28084;
                velDisp[i] = velocityToDisplay(sim_.flightVelocityMS[i], units_);
            }
            if (ImPlot::BeginPlot("1-DOF Flight Altitude & Velocity", ImVec2(-1, plotH))) {
                const char* aLbl = (units_ == UnitSystem::SI) ? "Altitude (m)" : "Altitude (ft)";
                std::string vLbl = "Velocity (" + velocityUnitLabel(units_) + ")";
                ImPlot::SetupAxis(ImAxis_X1, "Flight Time (s)", ImPlotAxisFlags_AutoFit);
                ImPlot::SetupAxis(ImAxis_Y1, aLbl, ImPlotAxisFlags_AutoFit);
                ImPlot::SetupAxis(ImAxis_Y2, vLbl.c_str(), ImPlotAxisFlags_AuxDefault | ImPlotAxisFlags_AutoFit);

                ImPlot::SetAxes(ImAxis_X1, ImAxis_Y1);
                ImPlot::PlotLine("Altitude", sim_.flightTime.data(), altDisp.data(), fn,
                                 ImPlotSpec(ImPlotProp_LineColor, ImVec4(0.32f, 0.88f, 0.98f, 1.0f),
                                            ImPlotProp_LineWeight, 2.4f));
                ImPlot::SetAxes(ImAxis_X1, ImAxis_Y2);
                ImPlot::PlotLine("Velocity", sim_.flightTime.data(), velDisp.data(), fn,
                                 ImPlotSpec(ImPlotProp_LineColor, ImVec4(0.40f, 0.90f, 0.52f, 1.0f),
                                            ImPlotProp_LineWeight, 2.0f));
                ImPlot::EndPlot();
            }

            ImGui::TableSetColumnIndex(1);
            if (ImPlot::BeginPlot("1-DOF Flight Acceleration (G)", ImVec2(-1, plotH))) {
                ImPlot::SetupAxes("Flight Time (s)", "Acceleration (G)",
                                  ImPlotAxisFlags_AutoFit, ImPlotAxisFlags_AutoFit);
                ImPlot::PlotLine("Accel (G)", sim_.flightTime.data(), sim_.flightAccelG.data(), fn,
                                 ImPlotSpec(ImPlotProp_LineColor, ImVec4(0.98f, 0.58f, 0.25f, 1.0f),
                                            ImPlotProp_LineWeight, 2.2f));
                ImPlot::EndPlot();
            }
        }

        ImGui::EndTable();
    }
}

// ============================================================================
// Tab 3: CAD Blueprints, Mach Field & Live Burn Animator
// ============================================================================

void StudioApp::renderTabBlueprintsAndAnimator(float dtSeconds) {
    refreshSimTextures();

    float maxT = (hasSim_ && !sim_.time.empty()) ? static_cast<float>(sim_.time.back()) : 1.0f;
    if (maxT <= 0.0f) maxT = 1.0f;

    if (animPlaying_) {
        animTime_ += dtSeconds * animSpeed_;
        if (animTime_ >= maxT) {
            animTime_ = 0.0f;
        }
    }
    refreshAnimTexture();

    // Controls + Export Bar
    if (ImGui::BeginChild("##Tab3Controls", ImVec2(0, 72), ImGuiChildFlags_Borders)) {
        if (ImGui::Button(animPlaying_ ? "Pause" : "Play")) {
            animPlaying_ = !animPlaying_;
        }
        ImGui::SameLine();
        if (ImGui::Button("Reset")) {
            animPlaying_ = false;
            animTime_ = 0.0f;
        }
        ImGui::SameLine();

        static int speedIdx = 2;
        const float speedVals[] = {0.25f, 0.5f, 1.0f, 2.0f};
        ImGui::SetNextItemWidth(78.0f);
        if (ImGui::Combo("Speed", &speedIdx, "0.25x\00.5x\01.0x\02.0x\0")) {
            animSpeed_ = speedVals[speedIdx];
        }
        ImGui::SameLine();

        if (!motor_.grains.empty()) {
            ImGui::SetNextItemWidth(110.0f);
            char gLbl[32];
            std::snprintf(gLbl, sizeof(gLbl), "Grain %d", animGrainIdx_ + 1);
            if (ImGui::BeginCombo("Anim Grain", gLbl)) {
                for (int gi = 0; gi < static_cast<int>(motor_.grains.size()); ++gi) {
                    char item[32];
                    std::snprintf(item, sizeof(item), "Grain %d", gi + 1);
                    if (ImGui::Selectable(item, gi == animGrainIdx_)) {
                        animGrainIdx_ = gi;
                        lastUploadedAnimTime_ = -1.0f;
                    }
                }
                ImGui::EndCombo();
            }
            ImGui::SameLine();
        }

        ImGui::SetNextItemWidth(260.0f);
        ImGui::SliderFloat("Burn Time (s)", &animTime_, 0.0f, maxT, "%.3f s");

        ImGui::SameLine();
        if (ImGui::Button("Export SVGs")) actionExportSVGBlueprints();
        ImGui::SameLine();
        if (ImGui::Button("Export PNGs")) actionExportPNGs();
        ImGui::SameLine();
        if (ImGui::Button("Export HTML Report")) actionExportHTMLReport();

        if (hasSim_ && !sim_.time.empty()) {
            double pNow = interpSeries(sim_.time, sim_.pressure, animTime_);
            double fNow = interpSeries(sim_.time, sim_.force, animTime_);
            double knNow = interpSeries(sim_.time, sim_.kn, animTime_);
            double regNow = interpGrainChannel(sim_.time, sim_.grainRegression, animGrainIdx_, animTime_);
            double webNow = interpGrainChannel(sim_.time, sim_.grainWeb, animGrainIdx_, animTime_);
            ImGui::Text("t = %.3f s  |  Reg: %.2f %s  |  Web Left: %.2f %s  |  P: %.2f %s  |  Thrust: %.0f %s  |  Kn: %.1f",
                        animTime_,
                        lengthToDisplay(regNow, units_), lengthUnitLabel(units_).c_str(),
                        lengthToDisplay(webNow, units_), lengthUnitLabel(units_).c_str(),
                        pressureToDisplay(pNow, units_), pressureUnitLabel(units_).c_str(),
                        forceToDisplay(fNow, units_), forceUnitLabel(units_).c_str(),
                        knNow);
        }
    }
    ImGui::EndChild();

    // Top row: Live Grain Animator + Nozzle Mach Field
    if (ImGui::BeginTable("##Tab3TopViews", 2, ImGuiTableFlags_Resizable | ImGuiTableFlags_SizingStretchSame)) {
        ImGui::TableNextRow();
        ImGui::TableSetColumnIndex(0);
        if (ImGui::BeginChild("##AnimGrainPane", ImVec2(0, 340), ImGuiChildFlags_Borders)) {
            ImGui::TextColored(ImVec4(0.35f, 0.78f, 1.0f, 1.0f), "Live Grain Regression Animator");
            if (animGrainTex_.valid()) {
                ImVec2 avail = ImGui::GetContentRegionAvail();
                float side = std::max(120.0f, std::min(avail.x, avail.y));
                ImGui::Image(animGrainTex_.imTexRef(), ImVec2(side, side));
            } else {
                ImGui::TextDisabled("No grain texture available.");
            }
        }
        ImGui::EndChild();

        ImGui::TableSetColumnIndex(1);
        if (ImGui::BeginChild("##NozzleMachPane", ImVec2(0, 340), ImGuiChildFlags_Borders)) {
            ImGui::TextColored(ImVec4(0.35f, 0.78f, 1.0f, 1.0f), "Nozzle Mach Field & Supersonic Shock-Diamond Plume");
            if (nozzleMachTex_.valid()) {
                ImVec2 avail = ImGui::GetContentRegionAvail();
                float aspect = static_cast<float>(nozzleMachTex_.width) / static_cast<float>(nozzleMachTex_.height);
                float w = avail.x;
                float h = w / aspect;
                if (h > avail.y) {
                    h = avail.y;
                    w = h * aspect;
                }
                ImGui::Image(nozzleMachTex_.imTexRef(), ImVec2(std::max(100.0f, w), std::max(80.0f, h)));
            } else {
                ImGui::TextDisabled("Run simulation to generate Mach field.");
            }
        }
        ImGui::EndChild();
        ImGui::EndTable();
    }

    // Bottom row: Full Motor Cutaway PNG + Interactive Vector CAD Cross-Section
    if (ImGui::BeginTable("##Tab3BottomViews", 2, ImGuiTableFlags_Resizable | ImGuiTableFlags_SizingStretchSame)) {
        ImGui::TableNextRow();
        ImGui::TableSetColumnIndex(0);
        if (ImGui::BeginChild("##MotorCutawayPane", ImVec2(0, 290), ImGuiChildFlags_Borders)) {
            ImGui::TextColored(ImVec4(0.35f, 0.78f, 1.0f, 1.0f), "Full Motor Cutaway Render");
            if (motorCutawayTex_.valid()) {
                ImVec2 avail = ImGui::GetContentRegionAvail();
                float aspect = static_cast<float>(motorCutawayTex_.width) / static_cast<float>(motorCutawayTex_.height);
                float w = avail.x;
                float h = w / aspect;
                if (h > avail.y) {
                    h = avail.y;
                    w = h * aspect;
                }
                ImGui::Image(motorCutawayTex_.imTexRef(), ImVec2(std::max(100.0f, w), std::max(80.0f, h)));
            }
        }
        ImGui::EndChild();

        ImGui::TableSetColumnIndex(1);
        if (ImGui::BeginChild("##VectorCadPane", ImVec2(0, 290), ImGuiChildFlags_Borders)) {
            ImGui::TextColored(ImVec4(0.35f, 0.78f, 1.0f, 1.0f), "Interactive Vector CAD Cross-Section (Drag to Pan, Wheel to Zoom)");
            ImGui::SameLine();
            if (ImGui::SmallButton("Reset View")) {
                cadZoom_ = 1.0f;
                cadPan_ = ImVec2(0.0f, 0.0f);
            }
            ImVec2 avail = ImGui::GetContentRegionAvail();
            renderVectorMotorCad(ImVec2(std::max(150.0f, avail.x), std::max(120.0f, avail.y)));
        }
        ImGui::EndChild();
        ImGui::EndTable();
    }
}

void StudioApp::renderVectorMotorCad(const ImVec2& canvasSize) {
    ImVec2 p0 = ImGui::GetCursorScreenPos();
    ImGui::InvisibleButton("##VectorCadCanvas", canvasSize,
                           ImGuiButtonFlags_MouseButtonLeft | ImGuiButtonFlags_MouseButtonMiddle);
    bool hovered = ImGui::IsItemHovered();
    if (hovered) {
        float wheel = ImGui::GetIO().MouseWheel;
        if (wheel != 0.0f) {
            cadZoom_ = std::clamp(cadZoom_ * (1.0f + wheel * 0.12f), 0.35f, 6.0f);
        }
        if (ImGui::IsMouseDragging(ImGuiMouseButton_Left) || ImGui::IsMouseDragging(ImGuiMouseButton_Middle)) {
            ImVec2 delta = ImGui::GetIO().MouseDelta;
            cadPan_.x += delta.x;
            cadPan_.y += delta.y;
        }
    }

    ImDrawList* dl = ImGui::GetWindowDrawList();
    dl->PushClipRect(p0, ImVec2(p0.x + canvasSize.x, p0.y + canvasSize.y), true);
    dl->AddRectFilled(p0, ImVec2(p0.x + canvasSize.x, p0.y + canvasSize.y), IM_COL32(12, 16, 24, 255));

    // Compute total assembly bounds in meters
    double maxOD = 0.05;
    double propLen = 0.0;
    const double spacer = 0.004;
    for (size_t i = 0; i < motor_.grains.size(); ++i) {
        maxOD = std::max(maxOD, motor_.grains[i].params.diameter);
        propLen += motor_.grains[i].params.length;
        if (i + 1 < motor_.grains.size()) propLen += spacer;
    }
    double nozLen = motor_.nozzle.getTotalLength(maxOD);
    double totalLen = std::max(0.05, propLen + nozLen);
    double maxDia = std::max(maxOD + 2.0 * motor_.config.casingWallThicknessM, motor_.nozzle.exit);

    float scale = static_cast<float>(std::min(
        (canvasSize.x * 0.78) / totalLen,
        (canvasSize.y * 0.56) / maxDia)) * cadZoom_;
    ImVec2 origin(p0.x + canvasSize.x * 0.11f + cadPan_.x,
                  p0.y + canvasSize.y * 0.50f + cadPan_.y);

    auto toScreen = [&](double xM, double rM) -> ImVec2 {
        return ImVec2(origin.x + static_cast<float>(xM) * scale,
                      origin.y - static_cast<float>(rM) * scale);
    };

    // Subtle CAD grid
    for (float gx = p0.x; gx < p0.x + canvasSize.x; gx += 32.0f) {
        dl->AddLine(ImVec2(gx, p0.y), ImVec2(gx, p0.y + canvasSize.y), IM_COL32(25, 34, 48, 120));
    }
    for (float gy = p0.y; gy < p0.y + canvasSize.y; gy += 32.0f) {
        dl->AddLine(ImVec2(p0.x, gy), ImVec2(p0.x + canvasSize.x, gy), IM_COL32(25, 34, 48, 120));
    }

    // Centerline (dash-dot style)
    dl->AddLine(toScreen(-0.02, 0.0), toScreen(totalLen + 0.03, 0.0), IM_COL32(90, 140, 190, 150), 1.0f);

    // Casing outer & inner walls
    double rIn = 0.5 * maxOD;
    double rOut = rIn + motor_.config.casingWallThicknessM;
    dl->AddRectFilled(toScreen(0.0, rOut), toScreen(propLen + 0.01, rIn), IM_COL32(130, 145, 165, 220));
    dl->AddRectFilled(toScreen(0.0, -rIn), toScreen(propLen + 0.01, -rOut), IM_COL32(130, 145, 165, 220));
    dl->AddRectFilled(toScreen(-0.012, rOut), toScreen(0.0, -rOut), IM_COL32(105, 120, 140, 230)); // Forward closure

    // Grains
    double curX = 0.0;
    for (size_t i = 0; i < motor_.grains.size(); ++i) {
        const GrainParams& gp = motor_.grains[i].params;
        double rG = 0.5 * gp.diameter;
        double rCoreFwd = 0.0;
        double rCoreAft = 0.0;
        if (gp.type == GrainType::Conical) {
            rCoreFwd = 0.5 * gp.forwardCoreDiameter;
            rCoreAft = 0.5 * gp.aftCoreDiameter;
        } else if (gp.type != GrainType::EndBurner) {
            rCoreFwd = rCoreAft = 0.5 * gp.coreDiameter;
        }

        ImVec2 topPts[4] = {
            toScreen(curX, rG),
            toScreen(curX + gp.length, rG),
            toScreen(curX + gp.length, rCoreAft),
            toScreen(curX, rCoreFwd)
        };
        ImVec2 botPts[4] = {
            toScreen(curX, -rCoreFwd),
            toScreen(curX + gp.length, -rCoreAft),
            toScreen(curX + gp.length, -rG),
            toScreen(curX, -rG)
        };
        dl->AddConvexPolyFilled(topPts, 4, IM_COL32(215, 140, 55, 220));
        dl->AddConvexPolyFilled(botPts, 4, IM_COL32(215, 140, 55, 220));
        dl->AddPolyline(topPts, 4, IM_COL32(255, 200, 110, 255), ImDrawFlags_Closed, 1.2f);
        dl->AddPolyline(botPts, 4, IM_COL32(255, 200, 110, 255), ImDrawFlags_Closed, 1.2f);

        curX += gp.length + spacer;
    }

    // Nozzle axisymmetric contour
    double pRef = hasSim_ && sim_.maxPressure > 0.0 ? sim_.maxPressure : 4.0e6;
    double gammaRef = motor_.propellant.getCombustionProperties(pRef).k;
    auto stations = motor_.nozzle.generateAxisymmetricProfile(40, maxOD, gammaRef, pRef);
    if (stations.size() >= 2) {
        std::vector<ImVec2> upperWall, lowerWall;
        upperWall.reserve(stations.size());
        lowerWall.reserve(stations.size());
        for (const auto& st : stations) {
            upperWall.push_back(toScreen(propLen + st.x, st.radius));
            lowerWall.push_back(toScreen(propLen + st.x, -st.radius));
        }
        dl->AddPolyline(upperWall.data(), static_cast<int>(upperWall.size()), IM_COL32(95, 210, 255, 255), 0, 2.2f);
        dl->AddPolyline(lowerWall.data(), static_cast<int>(lowerWall.size()), IM_COL32(95, 210, 255, 255), 0, 2.2f);
    }

    // Dimension Callouts
    char dimBuf[128];
    std::snprintf(dimBuf, sizeof(dimBuf), "Total L: %.1f %s | OD: %.1f %s",
                  lengthToDisplay(totalLen, units_), lengthUnitLabel(units_).c_str(),
                  lengthToDisplay(maxOD, units_), lengthUnitLabel(units_).c_str());
    dl->AddText(ImVec2(p0.x + 10.0f, p0.y + 8.0f), IM_COL32(210, 230, 250, 240), dimBuf);

    std::snprintf(dimBuf, sizeof(dimBuf), "Throat: %.1f %s | Exit: %.1f %s (Eps %.2f)",
                  lengthToDisplay(motor_.nozzle.throat, units_), lengthUnitLabel(units_).c_str(),
                  lengthToDisplay(motor_.nozzle.exit, units_), lengthUnitLabel(units_).c_str(),
                  motor_.nozzle.expansionRatio());
    dl->AddText(ImVec2(p0.x + 10.0f, p0.y + canvasSize.y - 22.0f), IM_COL32(140, 220, 255, 240), dimBuf);

    dl->PopClipRect();
}

// ============================================================================
// Tab 4: Multi-Scenario Optimizer, What-If Sweep & Monte Carlo Lab
// ============================================================================

void StudioApp::renderTabOptimizerLab() {
    if (ImGui::BeginTabBar("##OptLabSubTabs")) {
        if (ImGui::BeginTabItem("A. Multi-Scenario Optimizer")) {
            renderSubTabOptimizer();
            ImGui::EndTabItem();
        }
        if (ImGui::BeginTabItem("B. 2D Parametric Sweep")) {
            renderSubTabSweep2D();
            ImGui::EndTabItem();
        }
        if (ImGui::BeginTabItem("C. Monte Carlo Reliability")) {
            renderSubTabMonteCarlo();
            ImGui::EndTabItem();
        }
        ImGui::EndTabBar();
    }
}

void StudioApp::startOptimizerAsync() {
    if (optRunning_) return;
    if (optThread_.joinable()) optThread_.join();

    OptimizerSettings cfg = optSettings_;
    const auto& props = getDefaultPropellants();
    cfg.candidatePropellantIndices.clear();
    for (size_t i = 0; i < optPropSelected_.size() && i < props.size(); ++i) {
        if (optPropSelected_[i]) cfg.candidatePropellantIndices.push_back(static_cast<int>(i));
    }
    const auto& gtypes = allGrainTypes();
    cfg.candidateGrainTypes.clear();
    for (size_t i = 0; i < optGrainSelected_.size() && i < gtypes.size(); ++i) {
        if (optGrainSelected_[i]) cfg.candidateGrainTypes.push_back(gtypes[i]);
    }

    Motor baseCopy = motor_;
    optCancel_ = false;
    optProgress_ = 0.0f;
    optRunning_ = true;
    {
        std::lock_guard<std::mutex> lock(optMutex_);
        optStatus_ = "Starting optimization...";
    }

    optThread_ = std::thread([this, baseCopy, cfg]() {
        OptimizationReport rep = runMultiObjectiveOptimization(
            baseCopy, cfg, [this](float p, const std::string& st) -> bool {
                optProgress_ = p;
                std::lock_guard<std::mutex> lock(optMutex_);
                optStatus_ = st;
                return !optCancel_.load();
            });
        {
            std::lock_guard<std::mutex> lock(optMutex_);
            optReport_ = std::move(rep);
            hasOptReport_ = true;
            char buf[128];
            std::snprintf(buf, sizeof(buf), "Done: %d sims in %.0f ms (%.1f sims/s)",
                          optReport_.totalSimulations, optReport_.elapsedMs, optReport_.simsPerSecond);
            optStatus_ = buf;
        }
        optProgress_ = 1.0f;
        optRunning_ = false;
    });
}

void StudioApp::renderSubTabOptimizer() {
    if (ImGui::BeginTable("##OptSplit", 2, ImGuiTableFlags_Resizable | ImGuiTableFlags_SizingStretchProp, ImVec2(0, -1))) {
        ImGui::TableSetupColumn("Settings", ImGuiTableColumnFlags_WidthStretch, 0.38f);
        ImGui::TableSetupColumn("Results", ImGuiTableColumnFlags_WidthStretch, 0.62f);
        ImGui::TableNextRow();

        // Left: Bounds, Candidates, Targets, Constraints
        ImGui::TableSetColumnIndex(0);
        if (ImGui::BeginChild("##OptLeftCfg", ImVec2(0, -1), ImGuiChildFlags_Borders)) {
            bool running = optRunning_.load();
            if (!running) {
                ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.12f, 0.56f, 0.36f, 1.0f));
                if (ImGui::Button("Start Optimization", ImVec2(-1, 32))) {
                    startOptimizerAsync();
                }
                ImGui::PopStyleColor();
            } else {
                ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.75f, 0.22f, 0.22f, 1.0f));
                if (ImGui::Button("Cancel Optimization", ImVec2(-1, 32))) {
                    optCancel_ = true;
                }
                ImGui::PopStyleColor();
            }

            std::string stCopy;
            {
                std::lock_guard<std::mutex> lock(optMutex_);
                stCopy = optStatus_;
            }
            ImGui::ProgressBar(optProgress_.load(), ImVec2(-1, 18));
            ImGui::TextWrapped("%s", stCopy.c_str());

            if (ImGui::CollapsingHeader("Design Targets", ImGuiTreeNodeFlags_DefaultOpen)) {
                OptimizationTargets& tg = optSettings_.targets;
                ImGui::Checkbox("Target Impulse (Ns)", &tg.useTargetImpulse);
                if (tg.useTargetImpulse) ImGui::InputDouble("##tgtImp", &tg.targetImpulseNs, 100, 500, "%.0f");
                ImGui::Checkbox("Target Burn Time (s)", &tg.useTargetBurnTime);
                if (tg.useTargetBurnTime) ImGui::InputDouble("##tgtBurn", &tg.targetBurnTimeS, 0.1, 0.5, "%.2f");
                ImGui::Checkbox("Target Avg Thrust (N)", &tg.useTargetAvgThrust);
                if (tg.useTargetAvgThrust) ImGui::InputDouble("##tgtAvgF", &tg.targetAvgThrustN, 50, 200, "%.0f");
                ImGui::Checkbox("Target Peak Thrust (N)", &tg.useTargetPeakThrust);
                if (tg.useTargetPeakThrust) ImGui::InputDouble("##tgtPeakF", &tg.targetPeakThrustN, 50, 200, "%.0f");
                ImGui::Checkbox("Target Apogee (m)", &tg.useTargetApogee);
                if (tg.useTargetApogee) ImGui::InputDouble("##tgtApogee", &tg.targetApogeeM, 100, 500, "%.0f");

                int goalIdx = static_cast<int>(tg.profileGoal);
                if (ImGui::Combo("Thrust Profile", &goalIdx,
                                 "Any\0Neutral / Flat\0Progressive\0Regressive\0Maximize Isp\0")) {
                    tg.profileGoal = static_cast<ThrustProfileGoal>(goalIdx);
                }
            }

            if (ImGui::CollapsingHeader("Hard Constraints", ImGuiTreeNodeFlags_DefaultOpen)) {
                OptimizationTargets& tg = optSettings_.targets;
                inputPressureDisplay("Max Pressure", tg.maxPressurePa, units_, 5e5, 4e7);
                inputLengthDisplay("Max Motor Length", tg.maxLengthM, units_, 0.1, 5.0);
                inputLengthDisplay("Max Diameter", tg.maxDiameterM, units_, 0.02, 1.0);
                inputMassDisplay("Max Propellant Mass", tg.maxPropellantMassKg, units_, 0.1, 500.0);
                ImGui::InputDouble("Max Core Mach", &tg.maxMach, 0.05, 0.1, "%.2f");
                ImGui::InputDouble("Min Port/Throat", &tg.minPortThroat, 0.1, 0.5, "%.2f");
                ImGui::InputDouble("Min Hoop SF", &tg.minHoopSafetyFactor, 0.1, 0.25, "%.2f");
                ImGui::Checkbox("Require No Flow Separation", &tg.requireNoFlowSeparation);
            }

            if (ImGui::CollapsingHeader("Search Parameter Bounds", ImGuiTreeNodeFlags_DefaultOpen)) {
                auto drawBound = [&](const char* lbl, ParamBound& pb, bool isLen) {
                    ImGui::PushID(lbl);
                    ImGui::Checkbox(lbl, &pb.enabled);
                    if (pb.enabled) {
                        if (isLen) {
                            double mn = lengthToDisplay(pb.minVal, units_);
                            double mx = lengthToDisplay(pb.maxVal, units_);
                            ImGui::SetNextItemWidth(95);
                            if (ImGui::InputDouble("Min", &mn, 0, 0, "%.1f")) pb.minVal = lengthFromDisplay(mn, units_);
                            ImGui::SameLine();
                            ImGui::SetNextItemWidth(95);
                            if (ImGui::InputDouble("Max", &mx, 0, 0, "%.1f")) pb.maxVal = lengthFromDisplay(mx, units_);
                        } else {
                            ImGui::SetNextItemWidth(95);
                            ImGui::InputDouble("Min", &pb.minVal, 0, 0, "%.2f");
                            ImGui::SameLine();
                            ImGui::SetNextItemWidth(95);
                            ImGui::InputDouble("Max", &pb.maxVal, 0, 0, "%.2f");
                        }
                    }
                    ImGui::PopID();
                };

                drawBound("Diameter", optSettings_.diameter, true);
                drawBound("Grain Length", optSettings_.grainLength, true);
                drawBound("Grain Count", optSettings_.grainCount, false);
                drawBound("Core Diameter", optSettings_.coreDiameter, true);
                drawBound("Fin Count", optSettings_.finCount, false);
                drawBound("Fin Length", optSettings_.finLength, true);
                drawBound("Fin Width", optSettings_.finWidth, true);
                drawBound("Star Points", optSettings_.starPoints, false);
                drawBound("Point Length", optSettings_.pointLength, true);
                drawBound("Point Width", optSettings_.pointWidth, true);
                drawBound("Core Offset", optSettings_.coreOffset, true);
                drawBound("Throat Diameter", optSettings_.throatDiameter, true);
                drawBound("Expansion Ratio", optSettings_.expansionRatio, false);
                drawBound("Div Angle (deg)", optSettings_.divAngle, false);
            }

            if (ImGui::CollapsingHeader("Candidate Grain Types")) {
                const auto& gtypes = allGrainTypes();
                for (size_t i = 0; i < gtypes.size() && i < optGrainSelected_.size(); ++i) {
                    bool b = optGrainSelected_[i] != 0;
                    if (ImGui::Checkbox(grainTypeToString(gtypes[i]).c_str(), &b)) {
                        optGrainSelected_[i] = b ? 1 : 0;
                    }
                }
            }

            if (ImGui::CollapsingHeader("Candidate Propellants")) {
                const auto& props = getDefaultPropellants();
                for (size_t i = 0; i < props.size() && i < optPropSelected_.size(); ++i) {
                    bool b = optPropSelected_[i] != 0;
                    if (ImGui::Checkbox(props[i].name.c_str(), &b)) {
                        optPropSelected_[i] = b ? 1 : 0;
                    }
                }
            }

            if (ImGui::CollapsingHeader("Evolution Settings")) {
                ImGui::InputInt("Population", &optSettings_.populationSize);
                optSettings_.populationSize = std::clamp(optSettings_.populationSize, 8, 200);
                ImGui::InputInt("Generations", &optSettings_.generations);
                optSettings_.generations = std::clamp(optSettings_.generations, 2, 100);
                ImGui::InputInt("Screen MapDim", &optSettings_.screenMapDim);
                optSettings_.screenMapDim = std::clamp(optSettings_.screenMapDim, 96, 320);
                ImGui::InputInt("Final MapDim", &optSettings_.finalMapDim);
                optSettings_.finalMapDim = std::clamp(optSettings_.finalMapDim, 192, 640);
            }
        }
        ImGui::EndChild();

        // Right: Convergence + Top-15 Pareto Solutions Table
        ImGui::TableSetColumnIndex(1);
        if (ImGui::BeginChild("##OptRightRes", ImVec2(0, -1), ImGuiChildFlags_Borders)) {
            OptimizationReport reportCopy;
            bool hasRep = false;
            {
                std::lock_guard<std::mutex> lock(optMutex_);
                if (hasOptReport_) {
                    reportCopy = optReport_;
                    hasRep = true;
                }
            }

            if (hasRep && !reportCopy.convergenceBestCost.empty()) {
                if (ImPlot::BeginPlot("Optimizer Convergence (Best Cost vs Generation)", ImVec2(-1, 210))) {
                    ImPlot::SetupAxes("Generation", "Objective + Penalty Cost",
                                      ImPlotAxisFlags_AutoFit, ImPlotAxisFlags_AutoFit);
                    ImPlot::PlotLine("Best Cost", reportCopy.convergenceBestCost.data(),
                                     static_cast<int>(reportCopy.convergenceBestCost.size()),
                                     1.0, 1.0,
                                     ImPlotSpec(ImPlotProp_LineColor, ImVec4(0.25f, 0.85f, 0.95f, 1.0f),
                                                ImPlotProp_LineWeight, 2.4f,
                                                ImPlotProp_Marker, ImPlotMarker_Circle));
                    ImPlot::EndPlot();
                }
            } else {
                ImGui::TextDisabled("Configure targets and click Start Optimization to search across grain & propellant combinations.");
            }

            if (hasRep && !reportCopy.topCandidates.empty()) {
                ImGui::SeparatorText("Top-15 Pareto Solutions");
                ImGuiTableFlags tf = ImGuiTableFlags_Sortable | ImGuiTableFlags_RowBg |
                                     ImGuiTableFlags_Borders | ImGuiTableFlags_ScrollY |
                                     ImGuiTableFlags_ScrollX | ImGuiTableFlags_SizingFixedFit;
                if (ImGui::BeginTable("##ParetoTable", 10, tf, ImVec2(0, -1))) {
                    ImGui::TableSetupColumn("#", ImGuiTableColumnFlags_WidthFixed, 30.0f);
                    ImGui::TableSetupColumn("Propellant", ImGuiTableColumnFlags_WidthFixed, 155.0f);
                    ImGui::TableSetupColumn("Grain", ImGuiTableColumnFlags_WidthFixed, 90.0f);
                    ImGui::TableSetupColumn("Class", ImGuiTableColumnFlags_WidthFixed, 70.0f);
                    ImGui::TableSetupColumn("Impulse (Ns)", ImGuiTableColumnFlags_DefaultSort | ImGuiTableColumnFlags_WidthFixed, 95.0f);
                    ImGui::TableSetupColumn("Burn (s)", ImGuiTableColumnFlags_WidthFixed, 72.0f);
                    ImGui::TableSetupColumn(units_ == UnitSystem::SI ? "Max P (MPa)" : "Max P (psi)", ImGuiTableColumnFlags_WidthFixed, 90.0f);
                    ImGui::TableSetupColumn("Isp (s)", ImGuiTableColumnFlags_WidthFixed, 68.0f);
                    ImGui::TableSetupColumn("Feasible", ImGuiTableColumnFlags_WidthFixed, 70.0f);
                    ImGui::TableSetupColumn("Actions", ImGuiTableColumnFlags_NoSort | ImGuiTableColumnFlags_WidthFixed, 175.0f);
                    ImGui::TableHeadersRow();

                    std::vector<int> order(reportCopy.topCandidates.size());
                    std::iota(order.begin(), order.end(), 0);
                    if (ImGuiTableSortSpecs* sortSpecs = ImGui::TableGetSortSpecs()) {
                        if (sortSpecs->SpecsCount > 0) {
                            const ImGuiTableColumnSortSpecs& sp = sortSpecs->Specs[0];
                            bool asc = (sp.SortDirection == ImGuiSortDirection_Ascending);
                            std::sort(order.begin(), order.end(), [&](int a, int b) {
                                const auto& ca = reportCopy.topCandidates[a];
                                const auto& cb = reportCopy.topCandidates[b];
                                double va = 0.0, vb = 0.0;
                                switch (sp.ColumnIndex) {
                                case 4: va = ca.result.totalImpulse; vb = cb.result.totalImpulse; break;
                                case 5: va = ca.result.burnTime; vb = cb.result.burnTime; break;
                                case 6: va = ca.result.maxPressure; vb = cb.result.maxPressure; break;
                                case 7: va = ca.result.specificImpulse; vb = cb.result.specificImpulse; break;
                                case 8: va = ca.feasible ? 1.0 : 0.0; vb = cb.feasible ? 1.0 : 0.0; break;
                                default: va = a; vb = b; break;
                                }
                                return asc ? (va < vb) : (va > vb);
                            });
                        }
                    }

                    for (int rowPos = 0; rowPos < static_cast<int>(order.size()); ++rowPos) {
                        int idx = order[rowPos];
                        const CandidateSolution& cand = reportCopy.topCandidates[idx];
                        ImGui::TableNextRow();
                        ImGui::PushID(idx);

                        ImGui::TableSetColumnIndex(0);
                        ImGui::Text("%d", idx + 1);

                        ImGui::TableSetColumnIndex(1);
                        ImGui::TextUnformatted(cand.motor.propellant.name.c_str());

                        ImGui::TableSetColumnIndex(2);
                        std::string gName = cand.motor.grains.empty()
                            ? "-" : grainTypeToString(cand.motor.grains[0].params.type);
                        ImGui::Text("%zux %s", cand.motor.grains.size(), gName.c_str());

                        ImGui::TableSetColumnIndex(3);
                        ImGui::TextUnformatted(cand.result.impulseClass.c_str());

                        ImGui::TableSetColumnIndex(4);
                        ImGui::Text("%.0f", cand.result.totalImpulse);

                        ImGui::TableSetColumnIndex(5);
                        ImGui::Text("%.2f", cand.result.burnTime);

                        ImGui::TableSetColumnIndex(6);
                        ImGui::Text("%.2f", pressureToDisplay(cand.result.maxPressure, units_));

                        ImGui::TableSetColumnIndex(7);
                        ImGui::Text("%.1f", cand.result.specificImpulse);

                        ImGui::TableSetColumnIndex(8);
                        if (cand.feasible) {
                            ImGui::TextColored(ImVec4(0.25f, 0.90f, 0.45f, 1.0f), "YES");
                        } else {
                            ImGui::TextColored(ImVec4(0.95f, 0.35f, 0.35f, 1.0f), "NO");
                        }

                        ImGui::TableSetColumnIndex(9);
                        if (ImGui::SmallButton("Apply")) {
                            motor_ = cand.motor;
                            sim_ = cand.result;
                            hasSim_ = true;
                            simDirty_ = false;
                            grainPreviewDirty_ = true;
                            simTexturesDirty_ = true;
                            lastUploadedAnimTime_ = -1.0f;
                            selectedGrainIdx_ = 0;
                            animGrainIdx_ = 0;
                            statusMessage_ = "Applied optimizer candidate #" + std::to_string(idx + 1);
                        }
                        ImGui::SameLine();
                        if (ImGui::SmallButton("Pin")) {
                            pinnedMotor_ = cand.motor;
                            pinnedSim_ = cand.result;
                            pinnedLabel_ = "Opt #" + std::to_string(idx + 1) + " (" + cand.result.impulseClass + ")";
                            hasPinned_ = true;
                            statusMessage_ = "Pinned: " + pinnedLabel_;
                        }
                        if (!cand.rationale.empty() && ImGui::IsItemHovered()) {
                            ImGui::SetTooltip("%s", cand.rationale.c_str());
                        }

                        ImGui::PopID();
                    }
                    ImGui::EndTable();
                }
            }
        }
        ImGui::EndChild();
        ImGui::EndTable();
    }
}

void StudioApp::startSweepAsync() {
    if (sweepRunning_) return;
    if (sweepThread_.joinable()) sweepThread_.join();

    Motor baseCopy = motor_;
    SweepAxis ax = sweepAxisX_;
    SweepAxis ay = sweepAxisY_;
    sweepCancel_ = false;
    sweepProgress_ = 0.0f;
    sweepRunning_ = true;
    {
        std::lock_guard<std::mutex> lock(sweepMutex_);
        sweepStatus_ = "Running 2D sweep...";
    }

    sweepThread_ = std::thread([this, baseCopy, ax, ay]() {
        SweepResult2D res = runParametricSweep2D(
            baseCopy, ax, ay, [this](float p, const std::string& st) -> bool {
                sweepProgress_ = p;
                std::lock_guard<std::mutex> lock(sweepMutex_);
                sweepStatus_ = st;
                return !sweepCancel_.load();
            });
        {
            std::lock_guard<std::mutex> lock(sweepMutex_);
            sweepResult_ = std::move(res);
            hasSweepResult_ = true;
            sweepTexDirty_ = true;
            char buf[96];
            std::snprintf(buf, sizeof(buf), "Sweep complete in %.0f ms", sweepResult_.elapsedMs);
            sweepStatus_ = buf;
        }
        sweepProgress_ = 1.0f;
        sweepRunning_ = false;
    });
}

void StudioApp::renderSubTabSweep2D() {
    auto axisCombo = [](const char* label, SweepAxis& ax) {
        int cur = static_cast<int>(ax.param);
        if (ImGui::Combo(label, &cur,
                         "Throat Diameter\0Core Diameter\0Grain Length\0Grain Count\0Expansion Ratio\0Fin Length\0Grain Diameter\0")) {
            ax.param = static_cast<SweepParameter>(cur);
        }
    };

    if (ImGui::BeginChild("##SweepTopBar", ImVec2(0, 128), ImGuiChildFlags_Borders)) {
        if (ImGui::BeginTable("##SweepCfgTbl", 3, ImGuiTableFlags_SizingStretchSame)) {
            ImGui::TableNextRow();
            ImGui::TableSetColumnIndex(0);
            axisCombo("X Axis", sweepAxisX_);
            ImGui::InputDouble("X Min (SI)", &sweepAxisX_.minVal, 0, 0, "%.4f");
            ImGui::InputDouble("X Max (SI)", &sweepAxisX_.maxVal, 0, 0, "%.4f");
            ImGui::SliderInt("X Steps", &sweepAxisX_.steps, 4, 32);

            ImGui::TableSetColumnIndex(1);
            axisCombo("Y Axis", sweepAxisY_);
            ImGui::InputDouble("Y Min (SI)", &sweepAxisY_.minVal, 0, 0, "%.4f");
            ImGui::InputDouble("Y Max (SI)", &sweepAxisY_.maxVal, 0, 0, "%.4f");
            ImGui::SliderInt("Y Steps", &sweepAxisY_.steps, 4, 32);

            ImGui::TableSetColumnIndex(2);
            if (ImGui::Combo("Metric", &sweepMetricIdx_,
                             "Total Impulse (Ns)\0Max Pressure (MPa)\0Burn Time (s)\0Specific Impulse (s)\0Port / Throat\0")) {
                sweepTexDirty_ = true;
            }
            if (!sweepRunning_) {
                if (ImGui::Button("Run 2D Sweep", ImVec2(-1, 32))) startSweepAsync();
            } else {
                if (ImGui::Button("Cancel Sweep", ImVec2(-1, 32))) sweepCancel_ = true;
            }
            ImGui::ProgressBar(sweepProgress_.load(), ImVec2(-1, 18));
            std::string stCopy;
            {
                std::lock_guard<std::mutex> lock(sweepMutex_);
                stCopy = sweepStatus_;
            }
            ImGui::TextDisabled("%s", stCopy.c_str());
            ImGui::EndTable();
        }
    }
    ImGui::EndChild();

    SweepResult2D sweepCopy;
    bool hasSweep = false;
    {
        std::lock_guard<std::mutex> lock(sweepMutex_);
        if (hasSweepResult_) {
            sweepCopy = sweepResult_;
            hasSweep = true;
        }
    }
    if (!hasSweep || sweepCopy.xValues.empty() || sweepCopy.yValues.empty()) {
        ImGui::TextDisabled("Configure X/Y sweep axes and click Run 2D Sweep.");
        return;
    }

    int cols = static_cast<int>(sweepCopy.xValues.size());
    int rows = static_cast<int>(sweepCopy.yValues.size());
    const std::vector<double>* src = &sweepCopy.totalImpulse;
    if (sweepMetricIdx_ == 1) src = &sweepCopy.maxPressureMPa;
    else if (sweepMetricIdx_ == 2) src = &sweepCopy.burnTime;
    else if (sweepMetricIdx_ == 3) src = &sweepCopy.specificImpulse;
    else if (sweepMetricIdx_ == 4) src = &sweepCopy.portToThroat;

    if (static_cast<int>(src->size()) == rows * cols) {
        std::vector<double> flipped(rows * cols);
        std::vector<double> feasX, feasY, infeasX, infeasY;
        for (int y = 0; y < rows; ++y) {
            for (int x = 0; x < cols; ++x) {
                flipped[(rows - 1 - y) * cols + x] = (*src)[y * cols + x];
                if (y * cols + x < static_cast<int>(sweepCopy.feasibleMask.size())) {
                    if (sweepCopy.feasibleMask[y * cols + x]) {
                        feasX.push_back(sweepCopy.xValues[x]);
                        feasY.push_back(sweepCopy.yValues[y]);
                    } else {
                        infeasX.push_back(sweepCopy.xValues[x]);
                        infeasY.push_back(sweepCopy.yValues[y]);
                    }
                }
            }
        }

        if (ImGui::BeginTable("##SweepPlots", 2, ImGuiTableFlags_Resizable | ImGuiTableFlags_SizingStretchSame)) {
            ImGui::TableNextRow();
            ImGui::TableSetColumnIndex(0);
            ImPlot::PushColormap(ImPlotColormap_Viridis);
            if (ImPlot::BeginPlot(sweepMetricName(sweepMetricIdx_), ImVec2(-1, 440))) {
                std::string xl = sweepParameterName(sweepCopy.axisX.param);
                std::string yl = sweepParameterName(sweepCopy.axisY.param);
                ImPlot::SetupAxes(xl.c_str(), yl.c_str(), ImPlotAxisFlags_AutoFit, ImPlotAxisFlags_AutoFit);

                double dx = (cols > 1) ? 0.5 * (sweepCopy.xValues.back() - sweepCopy.xValues.front()) / (cols - 1) : 0.01;
                double dy = (rows > 1) ? 0.5 * (sweepCopy.yValues.back() - sweepCopy.yValues.front()) / (rows - 1) : 0.01;
                ImPlotPoint bMin(sweepCopy.xValues.front() - dx, sweepCopy.yValues.front() - dy);
                ImPlotPoint bMax(sweepCopy.xValues.back() + dx, sweepCopy.yValues.back() + dy);

                ImPlot::PlotHeatmap("##SweepHM", flipped.data(), rows, cols, 0.0, 0.0,
                                    nullptr, bMin, bMax);
                if (!infeasX.empty()) {
                    ImPlot::PlotScatter("Infeasible", infeasX.data(), infeasY.data(),
                                        static_cast<int>(infeasX.size()),
                                        ImPlotSpec(ImPlotProp_Marker, ImPlotMarker_Cross,
                                                   ImPlotProp_MarkerSize, 5.0f,
                                                   ImPlotProp_LineColor, ImVec4(1.0f, 0.25f, 0.25f, 0.9f)));
                }
                ImPlot::EndPlot();
            }
            ImPlot::PopColormap();

            ImGui::TableSetColumnIndex(1);
            if (sweepPngTex_.valid()) {
                ImVec2 avail = ImGui::GetContentRegionAvail();
                float aspect = static_cast<float>(sweepPngTex_.width) / static_cast<float>(sweepPngTex_.height);
                float w = avail.x;
                float h = w / aspect;
                if (h > 440.0f) { h = 440.0f; w = h * aspect; }
                ImGui::Image(sweepPngTex_.imTexRef(), ImVec2(std::max(120.0f, w), std::max(100.0f, h)));
            }
            ImGui::EndTable();
        }
    }
}

void StudioApp::startMonteCarloAsync() {
    if (mcRunning_) return;
    if (mcThread_.joinable()) mcThread_.join();

    Motor nomCopy = motor_;
    ToleranceSpec tol = mcTol_;
    int trials = mcTrials_;
    mcCancel_ = false;
    mcProgress_ = 0.0f;
    mcRunning_ = true;
    {
        std::lock_guard<std::mutex> lock(mcMutex_);
        mcStatus_ = "Running Monte Carlo trials...";
    }

    mcThread_ = std::thread([this, nomCopy, tol, trials]() {
        MonteCarloReport rep = runMonteCarloAnalysis(
            nomCopy, tol, trials, [this](float p, const std::string& st) -> bool {
                mcProgress_ = p;
                std::lock_guard<std::mutex> lock(mcMutex_);
                mcStatus_ = st;
                return !mcCancel_.load();
            });
        {
            std::lock_guard<std::mutex> lock(mcMutex_);
            mcReport_ = std::move(rep);
            hasMcReport_ = true;
            char buf[128];
            std::snprintf(buf, sizeof(buf), "Completed %d trials in %.0f ms",
                          mcReport_.numTrials, mcReport_.elapsedMs);
            mcStatus_ = buf;
        }
        mcProgress_ = 1.0f;
        mcRunning_ = false;
    });
}

void StudioApp::renderSubTabMonteCarlo() {
    if (ImGui::BeginChild("##McCfgBar", ImVec2(0, 128), ImGuiChildFlags_Borders)) {
        if (ImGui::BeginTable("##McCfgTbl", 3, ImGuiTableFlags_SizingStretchSame)) {
            ImGui::TableNextRow();
            ImGui::TableSetColumnIndex(0);
            ImGui::InputDouble("Burn Rate 'a' Rel Std", &mcTol_.burnRateCoeffRelStd, 0.005, 0.01, "%.3f");
            ImGui::InputDouble("Density Rel Std", &mcTol_.densityRelStd, 0.002, 0.005, "%.3f");
            ImGui::InputDouble("Nozzle Eff Std", &mcTol_.nozzleEffStd, 0.002, 0.01, "%.3f");

            ImGui::TableSetColumnIndex(1);
            inputLengthDisplay("Throat Tol Std", mcTol_.throatDiaStdM, units_, 0.0, 0.005, "%.3f");
            inputLengthDisplay("Core Tol Std", mcTol_.coreDiaStdM, units_, 0.0, 0.005, "%.3f");
            ImGui::InputDouble("Grain Temp Std (K)", &mcTol_.grainTempStdK, 1.0, 2.0, "%.1f");

            ImGui::TableSetColumnIndex(2);
            ImGui::SliderInt("Trials", &mcTrials_, 25, 1000);
            if (!mcRunning_) {
                if (ImGui::Button("Run Monte Carlo", ImVec2(-1, 32))) startMonteCarloAsync();
            } else {
                if (ImGui::Button("Cancel Monte Carlo", ImVec2(-1, 32))) mcCancel_ = true;
            }
            ImGui::ProgressBar(mcProgress_.load(), ImVec2(-1, 18));
            std::string stCopy;
            {
                std::lock_guard<std::mutex> lock(mcMutex_);
                stCopy = mcStatus_;
            }
            ImGui::TextDisabled("%s", stCopy.c_str());
            ImGui::EndTable();
        }
    }
    ImGui::EndChild();

    MonteCarloReport repCopy;
    bool hasMc = false;
    {
        std::lock_guard<std::mutex> lock(mcMutex_);
        if (hasMcReport_) {
            repCopy = mcReport_;
            hasMc = true;
        }
    }
    if (!hasMc || repCopy.numTrials <= 0) {
        ImGui::TextDisabled("Configure manufacturing/environmental tolerances and click Run Monte Carlo.");
        return;
    }

    // Summary KPIs
    if (ImGui::BeginTable("##McKpis", 4, ImGuiTableFlags_SizingStretchSame)) {
        ImGui::TableNextRow();
        char v1[64], s1[64], v2[64], s2[64], v3[64], s3[64], v4[64], s4[64];
        std::snprintf(v1, sizeof(v1), "%.2f%%", repCopy.overpressureProb * 100.0);
        std::snprintf(s1, sizeof(s1), "%d / %d trials | Mach>lim: %.1f%%",
                      repCopy.overpressureCount, repCopy.numTrials, repCopy.machExceedProb * 100.0);

        std::snprintf(v2, sizeof(v2), "%.0f +/- %.0f Ns", repCopy.impulseMean, repCopy.impulseStd);
        std::snprintf(s2, sizeof(s2), "P5: %.0f | P95: %.0f Ns", repCopy.impulseP5, repCopy.impulseP95);

        std::snprintf(v3, sizeof(v3), "%.2f +/- %.2f MPa", repCopy.maxPMeanMPa, repCopy.maxPStdMPa);
        std::snprintf(s3, sizeof(s3), "P95: %.2f | P99: %.2f MPa", repCopy.maxPP95MPa, repCopy.maxPP99MPa);

        std::snprintf(v4, sizeof(v4), "%.0f +/- %.0f m", repCopy.apogeeMeanM, repCopy.apogeeStdM);
        std::snprintf(s4, sizeof(s4), "P5: %.0f | P95: %.0f m", repCopy.apogeeP5M, repCopy.apogeeP95M);

        ImVec4 opCol = (repCopy.overpressureProb > 0.05) ? ImVec4(0.98f, 0.32f, 0.32f, 1.0f)
                     : (repCopy.overpressureProb > 0.001) ? ImVec4(0.96f, 0.72f, 0.22f, 1.0f)
                                                          : ImVec4(0.28f, 0.88f, 0.48f, 1.0f);
        ImGui::TableSetColumnIndex(0); drawKpiCard("Overpressure Prob", v1, s1, opCol);
        ImGui::TableSetColumnIndex(1); drawKpiCard("Impulse Spread", v2, s2, ImVec4(0.25f, 0.78f, 1.0f, 1.0f));
        ImGui::TableSetColumnIndex(2); drawKpiCard("Peak Pressure Spread", v3, s3, ImVec4(0.96f, 0.56f, 0.24f, 1.0f));
        ImGui::TableSetColumnIndex(3); drawKpiCard("Apogee Spread", v4, s4, ImVec4(0.35f, 0.85f, 0.88f, 1.0f));
        ImGui::EndTable();
    }

    if (ImGui::BeginTable("##McPlots", 2, ImGuiTableFlags_Resizable | ImGuiTableFlags_SizingStretchSame)) {
        int en = static_cast<int>(repCopy.envTime.size());
        ImGui::TableNextRow();
        ImGui::TableSetColumnIndex(0);
        if (en > 0 && ImPlot::BeginPlot("Pressure P5 / P50 / P95 Envelope", ImVec2(-1, 235))) {
            ImPlot::SetupAxes("Time (s)", "Pressure (MPa)", ImPlotAxisFlags_AutoFit, ImPlotAxisFlags_AutoFit);
            std::vector<double> p5(en), p50(en), p95(en);
            for (int i = 0; i < en; ++i) {
                p5[i] = paToMPa(repCopy.pressureP5[i]);
                p50[i] = paToMPa(repCopy.pressureP50[i]);
                p95[i] = paToMPa(repCopy.pressureP95[i]);
            }
            ImPlot::PlotShaded("P5-P95 Band", repCopy.envTime.data(), p5.data(), p95.data(), en,
                               ImPlotSpec(ImPlotProp_FillColor, ImVec4(0.96f, 0.42f, 0.30f, 1.0f),
                                          ImPlotProp_FillAlpha, 0.28f));
            ImPlot::PlotLine("Median P50", repCopy.envTime.data(), p50.data(), en,
                             ImPlotSpec(ImPlotProp_LineColor, ImVec4(0.98f, 0.48f, 0.35f, 1.0f),
                                        ImPlotProp_LineWeight, 2.4f));
            ImPlot::EndPlot();
        }

        ImGui::TableSetColumnIndex(1);
        if (en > 0 && ImPlot::BeginPlot("Thrust P5 / P50 / P95 Envelope", ImVec2(-1, 235))) {
            ImPlot::SetupAxes("Time (s)", "Thrust (N)", ImPlotAxisFlags_AutoFit, ImPlotAxisFlags_AutoFit);
            ImPlot::PlotShaded("P5-P95 Band", repCopy.envTime.data(),
                               repCopy.thrustP5.data(), repCopy.thrustP95.data(), en,
                               ImPlotSpec(ImPlotProp_FillColor, ImVec4(0.24f, 0.78f, 1.0f, 1.0f),
                                          ImPlotProp_FillAlpha, 0.28f));
            ImPlot::PlotLine("Median P50", repCopy.envTime.data(), repCopy.thrustP50.data(), en,
                             ImPlotSpec(ImPlotProp_LineColor, ImVec4(0.24f, 0.82f, 1.0f, 1.0f),
                                        ImPlotProp_LineWeight, 2.4f));
            ImPlot::EndPlot();
        }

        ImGui::TableNextRow();
        ImGui::TableSetColumnIndex(0);
        if (!repCopy.maxPressuresMPa.empty() && ImPlot::BeginPlot("Peak Pressure Histogram (MPa)", ImVec2(-1, 215))) {
            ImPlot::SetupAxes("Peak Pressure (MPa)", "Trial Count", ImPlotAxisFlags_AutoFit, ImPlotAxisFlags_AutoFit);
            ImPlot::PlotHistogram("Peak P", repCopy.maxPressuresMPa.data(),
                                  static_cast<int>(repCopy.maxPressuresMPa.size()),
                                  18, 0.9, ImPlotRange(),
                                  ImPlotSpec(ImPlotProp_FillColor, ImVec4(0.96f, 0.45f, 0.32f, 0.85f)));
            ImPlot::EndPlot();
        }

        ImGui::TableSetColumnIndex(1);
        if (!repCopy.impulses.empty() && ImPlot::BeginPlot("Total Impulse Histogram (Ns)", ImVec2(-1, 215))) {
            ImPlot::SetupAxes("Total Impulse (Ns)", "Trial Count", ImPlotAxisFlags_AutoFit, ImPlotAxisFlags_AutoFit);
            ImPlot::PlotHistogram("Impulse", repCopy.impulses.data(),
                                  static_cast<int>(repCopy.impulses.size()),
                                  18, 0.9, ImPlotRange(),
                                  ImPlotSpec(ImPlotProp_FillColor, ImVec4(0.28f, 0.78f, 0.98f, 0.85f)));
            ImPlot::EndPlot();
        }

        ImGui::EndTable();
    }
}

bool StudioApp::runHeadlessUiSelfTest() {
    ImGuiContext* prevImGui = ImGui::GetCurrentContext();
    ImPlotContext* prevImPlot = ImPlot::GetCurrentContext();

    ImGuiContext* ctx = ImGui::CreateContext();
    ImPlotContext* pctx = ImPlot::CreateContext();
    ImGui::SetCurrentContext(ctx);
    ImPlot::SetCurrentContext(pctx);

    ImGuiIO& io = ImGui::GetIO();
    io.IniFilename = nullptr;
    io.DisplaySize = ImVec2(1600.0f, 960.0f);
    io.DeltaTime = 1.0f / 60.0f;
    unsigned char* texPixels = nullptr;
    int texW = 0, texH = 0;
    io.Fonts->GetTexDataAsRGBA32(&texPixels, &texW, &texH);
    io.Fonts->SetTexID((ImTextureID)(intptr_t)1);

    int totalErrors = 0;
    {
        StudioApp app;
        app.applyPreset(0);

        // Populate Optimizer Report (exercises ##ParetoTable + convergence plot)
        app.optReport_.convergenceBestCost = {120.0, 45.0, 12.0, 2.5};
        app.optReport_.totalSimulations = 40;
        app.optReport_.elapsedMs = 15.0;
        app.optReport_.simsPerSecond = 2666.0;
        for (int i = 0; i < 2; ++i) {
            CandidateSolution c;
            c.motor = app.motor_;
            c.result = app.sim_;
            c.feasible = (i == 0);
            c.objectiveCost = 0.5 + i;
            c.totalScore = c.objectiveCost;
            c.rationale = "Headless UI check candidate";
            app.optReport_.topCandidates.push_back(std::move(c));
        }
        app.hasOptReport_ = true;

        // Populate 2D Sweep Report (exercises ##SweepCfgTbl + ##SweepPlots)
        app.sweepResult_.axisX = app.sweepAxisX_;
        app.sweepResult_.axisX.steps = 2;
        app.sweepResult_.axisY = app.sweepAxisY_;
        app.sweepResult_.axisY.steps = 2;
        app.sweepResult_.xValues = {0.020, 0.028};
        app.sweepResult_.yValues = {0.025, 0.035};
        app.sweepResult_.totalImpulse = {1000.0, 1100.0, 1200.0, 1300.0};
        app.sweepResult_.maxPressureMPa = {3.5, 4.0, 4.5, 5.0};
        app.sweepResult_.burnTime = {1.5, 1.6, 1.7, 1.8};
        app.sweepResult_.specificImpulse = {130.0, 132.0, 134.0, 136.0};
        app.sweepResult_.portToThroat = {2.5, 2.6, 2.7, 2.8};
        app.sweepResult_.feasibleMask = {1, 1, 0, 1};
        app.hasSweepResult_ = true;

        // Populate Monte Carlo Report (exercises ##McCfgTbl + ##McKpis + ##McPlots)
        app.mcReport_.numTrials = 10;
        app.mcReport_.overpressureCount = 0;
        app.mcReport_.overpressureProb = 0.0;
        app.mcReport_.machExceedProb = 0.0;
        app.mcReport_.impulses = {1000.0, 1010.0, 995.0, 1005.0};
        app.mcReport_.maxPressuresMPa = {4.1, 4.2, 4.0, 4.15};
        app.mcReport_.envTime = {0.0, 0.5, 1.0};
        app.mcReport_.pressureP5 = {1e5, 3.8e6, 1e5};
        app.mcReport_.pressureP50 = {1e5, 4.1e6, 1e5};
        app.mcReport_.pressureP95 = {1e5, 4.4e6, 1e5};
        app.mcReport_.thrustP5 = {0.0, 900.0, 0.0};
        app.mcReport_.thrustP50 = {0.0, 1000.0, 0.0};
        app.mcReport_.thrustP95 = {0.0, 1100.0, 0.0};
        app.hasMcReport_ = true;

        auto runFrameStep = [&](auto&& drawFn) {
            ImGui::NewFrame();
            ImGui::SetNextWindowPos(ImVec2(0, 0));
            ImGui::SetNextWindowSize(io.DisplaySize);
            ImGui::Begin("##SelfTestRoot", nullptr,
                         ImGuiWindowFlags_MenuBar | ImGuiWindowFlags_NoDecoration);
            drawFn();
            ImGui::End();
            totalErrors += GImGui->ErrorCountCurrentFrame;
            ImGui::EndFrame();
        };

        runFrameStep([&]() {
            app.renderMenuBar();
            app.renderToolbarAndKpiBar();
            app.renderTabDesigner();
        });
        runFrameStep([&]() { app.renderTabCharts(); });
        runFrameStep([&]() { app.renderTabBlueprintsAndAnimator(1.0f / 60.0f); });
        runFrameStep([&]() { app.renderSubTabOptimizer(); });
        runFrameStep([&]() { app.renderSubTabSweep2D(); });
        runFrameStep([&]() { app.renderSubTabMonteCarlo(); });
    }

    ImPlot::DestroyContext(pctx);
    ImGui::DestroyContext(ctx);
    ImGui::SetCurrentContext(prevImGui);
    ImPlot::SetCurrentContext(prevImPlot);
    return totalErrors == 0;
}

} // namespace hypermotor::gui

