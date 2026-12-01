#pragma once

#include <cstdint>

#include "hypermotor/diagrams.hpp"
#include "hypermotor/motor.hpp"
#include "hypermotor/optimizer.hpp"

#include <d3d11.h>
#include <imgui.h>

#include <atomic>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace hypermotor::gui {

struct DxTexture {
    ID3D11ShaderResourceView* srv = nullptr;
    int width = 0;
    int height = 0;

    void release();
    bool uploadRgba(ID3D11Device* device, const RgbaImage& img);
    ImTextureRef imTexRef() const { return ImTextureRef((ImTextureID)(intptr_t)srv); }
    bool valid() const { return srv != nullptr && width > 0 && height > 0; }
};

class StudioApp {
public:
    StudioApp();
    ~StudioApp();

    StudioApp(const StudioApp&) = delete;
    StudioApp& operator=(const StudioApp&) = delete;

    void init(ID3D11Device* device, ID3D11DeviceContext* context, void* hwnd);
    void shutdown();

    void renderFrame(float dtSeconds);
    void applyPreset(int presetIndex);
    void runSimulationSync();

    static void applyAerospaceTheme();
    static bool runHeadlessUiSelfTest();

private:
    ID3D11Device* device_ = nullptr;
    ID3D11DeviceContext* context_ = nullptr;
    void* hwnd_ = nullptr;

    Motor motor_;
    SimResult sim_;
    bool hasSim_ = false;
    bool simDirty_ = true;
    UnitSystem units_ = UnitSystem::SI;
    std::string currentFilePath_;
    std::string statusMessage_ = "Ready";

    int selectedGrainIdx_ = 0;
    int selectedPresetPropIdx_ = 0;
    bool grainPreviewDirty_ = true;
    bool simTexturesDirty_ = true;

    // Pinned comparison scenario
    bool hasPinned_ = false;
    std::string pinnedLabel_;
    Motor pinnedMotor_;
    SimResult pinnedSim_;

    // DX11 rendered image textures
    DxTexture grainPreviewTex_;
    DxTexture animGrainTex_;
    DxTexture nozzleMachTex_;
    DxTexture motorCutawayTex_;
    DxTexture sweepPngTex_;

    // Tab 3: Burn Animator & Interactive CAD Viewer
    bool animPlaying_ = false;
    float animTime_ = 0.0f;
    float animSpeed_ = 1.0f;
    int animGrainIdx_ = 0;
    float lastUploadedAnimTime_ = -1.0f;
    int lastUploadedAnimGrain_ = -1;
    float cadZoom_ = 1.0f;
    ImVec2 cadPan_{0.0f, 0.0f};

    // Tab 4A: Multi-Scenario Optimizer
    OptimizerSettings optSettings_;
    std::vector<uint8_t> optPropSelected_;
    std::vector<uint8_t> optGrainSelected_;
    std::atomic<bool> optRunning_{false};
    std::atomic<bool> optCancel_{false};
    std::atomic<float> optProgress_{0.0f};
    std::mutex optMutex_;
    std::string optStatus_ = "Idle";
    OptimizationReport optReport_;
    bool hasOptReport_ = false;
    std::thread optThread_;

    // Tab 4B: 2D Parametric Sweep
    SweepAxis sweepAxisX_{SweepParameter::ThroatDiameter, 0.018, 0.036, 14};
    SweepAxis sweepAxisY_{SweepParameter::CoreDiameter, 0.020, 0.048, 14};
    int sweepMetricIdx_ = 0;
    std::atomic<bool> sweepRunning_{false};
    std::atomic<bool> sweepCancel_{false};
    std::atomic<float> sweepProgress_{0.0f};
    std::mutex sweepMutex_;
    std::string sweepStatus_ = "Idle";
    SweepResult2D sweepResult_;
    bool hasSweepResult_ = false;
    bool sweepTexDirty_ = false;
    std::thread sweepThread_;

    // Tab 4C: Monte Carlo Reliability Lab
    ToleranceSpec mcTol_;
    int mcTrials_ = 200;
    std::atomic<bool> mcRunning_{false};
    std::atomic<bool> mcCancel_{false};
    std::atomic<float> mcProgress_{0.0f};
    std::mutex mcMutex_;
    std::string mcStatus_ = "Idle";
    MonteCarloReport mcReport_;
    bool hasMcReport_ = false;
    std::thread mcThread_;

    // Top chrome & file operations
    void renderMenuBar();
    void renderToolbarAndKpiBar();
    void renderStatusBar();

    void actionOpenMotor();
    void actionSaveMotor();
    void actionSaveMotorAs();
    void actionExportRasp();
    void actionExportCSV();
    void actionExportSVGBlueprints();
    void actionExportPNGs();
    void actionExportHTMLReport();
    void actionExportFullPackage();

    // Workspace tabs
    void renderTabDesigner();
    void renderTabCharts();
    void renderTabBlueprintsAndAnimator(float dtSeconds);
    void renderTabOptimizerLab();

    // Sub-panels
    void renderGrainStackColumn();
    void renderNozzleAndConfigColumn();
    void renderPropellantColumn();
    void renderVectorMotorCad(const ImVec2& canvasSize);

    void renderSubTabOptimizer();
    void renderSubTabSweep2D();
    void renderSubTabMonteCarlo();

    void startOptimizerAsync();
    void startSweepAsync();
    void startMonteCarloAsync();
    void joinAllWorkers();

    void refreshGrainPreviewTexture();
    void refreshSimTextures();
    void refreshAnimTexture();
};

} // namespace hypermotor::gui
