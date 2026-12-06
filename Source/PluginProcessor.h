#pragma once

#include <JuceHeader.h>
#include <array>
#include <vector>
#include <memory>
#include <cmath>
#include <atomic>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

// AeroSphere Element Graph 16
// - Real 16-channel output bus (Discrete 16-Ch + 8 Stereo Pairs) with per-pair mute/solo/gain & metering
// - Modular Graph UI (Graph inspector + left +/- I/O controls + draggable nodes + patch cables + right-click Graph I/O & VST3 Plugins menu)
// - Real external VST3 plugin loader & scanner with custom/standard VST3 search paths (Windows C:\Program Files\Common Files\VST3, C:\Program Files\VST3, custom folders, and .vst3 file picker)
// - 3D Spherical Dome Spatial Engine (VBAP + Woodworth ITD + Pinna/Concha/Torso + 16-Ch Hadamard FDN)
class AeroSphereElementGraph16Processor : public juce::AudioProcessor
{
public:
    static constexpr int kMaxChannels = 32;
    static constexpr int kRealOutputChannels = 16;
    static constexpr int kNumRealStereoPairs = 8;
    static constexpr int kNumStereoPairs = 16;
    static constexpr int kDelayLineLen = 32768;
    static constexpr int kFdnOrder = 16;
    static constexpr int kFdnMaxSamples = 16384;
    static constexpr int kMaxGraphNodes = 24;

    enum class NodeType
    {
        AudioIn,
        AudioOut,
        AtmosSpatial3D,
        HostedVst3
    };

    struct GraphNode
    {
        int id = 0;
        NodeType type = NodeType::AudioIn;
        juce::String name;
        juce::String vendor;
        juce::String filePath;
        int numAudioIns = 2;
        int numAudioOuts = 16;
        float posX = 0.25f;
        float posY = 0.28f;
        bool bypassed = false;
        std::unique_ptr<juce::AudioPluginInstance> vst3Instance;
        std::unique_ptr<juce::AudioProcessorEditor> vst3Editor;
        std::unique_ptr<juce::DocumentWindow> vst3Window;
    };

    struct PatchCable
    {
        int srcNodeId = -1;
        int srcPin = 0;
        int dstNodeId = -1;
        int dstPin = 0;
    };

    struct Vec3
    {
        float x = 0.0f;
        float y = 1.0f;
        float z = 0.0f;
    };

    struct BiquadCoeffs
    {
        float b0 = 1.0f;
        float b1 = 0.0f;
        float b2 = 0.0f;
        float a1 = 0.0f;
        float a2 = 0.0f;
    };

    struct BiquadState
    {
        float z1 = 0.0f;
        float z2 = 0.0f;

        void reset() noexcept { z1 = 0.0f; z2 = 0.0f; }

        inline float process(float x, const BiquadCoeffs& c) noexcept
        {
            const float y = c.b0 * x + z1;
            z1 = c.b1 * x - c.a1 * y + z2;
            z2 = c.b2 * x - c.a2 * y;
            return y;
        }
    };

    struct FirstOrderFilter
    {
        float state = 0.0f;
        void reset() noexcept { state = 0.0f; }

        inline float processLowPass(float x, float alpha) noexcept
        {
            state += alpha * (x - state);
            return state;
        }
    };

    struct SpatialPairEngine
    {
        std::array<float, kDelayLineLen> ringL {};
        std::array<float, kDelayLineLen> ringR {};
        int writeIdx = 0;

        BiquadState headShadowL, headShadowR;
        BiquadState pinnaNotchL, pinnaNotchR;
        BiquadState conchaPeakL, conchaPeakR;
        BiquadState elevShelfL, elevShelfR;
        BiquadState bodyShelfL, bodyShelfR;
        BiquadState harshGuardL, harshGuardR;

        FirstOrderFilter airAbsorbL, airAbsorbR;
        float dcInL = 0.0f, dcOutL = 0.0f;
        float dcInR = 0.0f, dcOutR = 0.0f;

        float curGainL = 1.0f, curGainR = 1.0f;
        float curItdSampL = 0.0f, curItdSampR = 0.0f;
        float curTorsoSamp = 12.0f, curTorsoMix = 0.0f, curCrossfeed = 0.0f;

        void reset() noexcept
        {
            ringL.fill(0.0f);
            ringR.fill(0.0f);
            writeIdx = 0;
            headShadowL.reset(); headShadowR.reset();
            pinnaNotchL.reset(); pinnaNotchR.reset();
            conchaPeakL.reset(); conchaPeakR.reset();
            elevShelfL.reset(); elevShelfR.reset();
            bodyShelfL.reset(); bodyShelfR.reset();
            harshGuardL.reset(); harshGuardR.reset();
            airAbsorbL.reset(); airAbsorbR.reset();
            dcInL = dcOutL = dcInR = dcOutR = 0.0f;
            curGainL = curGainR = 1.0f;
            curItdSampL = curItdSampR = 0.0f;
            curTorsoSamp = 12.0f; curTorsoMix = 0.0f; curCrossfeed = 0.0f;
        }
    };

    struct HadamardFdnEngine
    {
        std::array<std::array<float, kFdnMaxSamples>, kFdnOrder> lines {};
        std::array<int, kFdnOrder> writePtrs {};
        std::array<float, kFdnOrder> dampStates {};
        std::array<float, kFdnOrder> lfoPhases {};

        void reset() noexcept
        {
            for (int i = 0; i < kFdnOrder; ++i)
            {
                lines[static_cast<size_t>(i)].fill(0.0f);
                writePtrs[static_cast<size_t>(i)] = 0;
                dampStates[static_cast<size_t>(i)] = 0.0f;
                lfoPhases[static_cast<size_t>(i)] = static_cast<float>(i) * (2.0f * static_cast<float>(M_PI) / static_cast<float>(kFdnOrder));
            }
        }

        void processSample(const std::array<float, kFdnOrder>& inVec,
                           std::array<float, kFdnOrder>& outVec,
                           double sampleRate, float roomNorm, float feedback, float dampAlpha) noexcept;
    };

    AeroSphereElementGraph16Processor();
    ~AeroSphereElementGraph16Processor() override;

    void prepareToPlay(double sampleRate, int samplesPerBlock) override;
    void releaseResources() override;

   #ifndef JucePlugin_PreferredChannelConfigurations
    bool isBusesLayoutSupported(const BusesLayout& layouts) const override;
   #endif

    void processBlock(juce::AudioBuffer<float>&, juce::MidiBuffer&) override;

    juce::AudioProcessorEditor* createEditor() override;
    bool hasEditor() const override { return true; }

    const juce::String getName() const override { return JucePlugin_Name; }
    bool acceptsMidi() const override { return true; }
    bool producesMidi() const override { return true; }
    bool isMidiEffect() const override { return false; }
    double getTailLengthSeconds() const override { return 1.25; }

    int getNumPrograms() override { return 1; }
    int getCurrentProgram() override { return 0; }
    void setCurrentProgram(int) override {}
    const juce::String getProgramName(int) override { return {}; }
    void changeProgramName(int, const juce::String&) override {}

    void getStateInformation(juce::MemoryBlock& destData) override;
    void setStateInformation(const void* data, int sizeInBytes) override;

    // VST3 path & plugin hosting API
    juce::StringArray getVst3SearchPaths() const;
    void addCustomVst3Path(const juce::String& folderPath);
    void removeCustomVst3Path(const juce::String& folderPath);
    void scanSystemVst3Plugins();
    const juce::OwnedArray<juce::PluginDescription>& getScannedVst3List() const noexcept { return scannedVst3s; }

    bool addVst3NodeToGraph(const juce::PluginDescription& desc, float xNorm, float yNorm, juce::String& errOut);
    bool addVst3FileToGraph(const juce::File& vst3File, float xNorm, float yNorm, juce::String& errOut);
    void addAtmosSpatialNodeToGraph(float xNorm, float yNorm);
    void removeNode(int nodeId);
    void openVst3EditorWindow(int nodeId);
    void connectPins(int srcNodeId, int srcPin, int dstNodeId, int dstPin);
    void autoRouteGraph();
    void gatherNodesLayout();

    float getOutputPeak(int ch) const noexcept
    {
        if (ch < 0 || ch >= kRealOutputChannels)
            return 0.0f;
        return outputPeaks[static_cast<size_t>(ch)].load();
    }

    bool audioInputsEnabled = true;
    bool audioOutputsEnabled = true;
    bool midiInputEnabled = true;
    bool midiOutputEnabled = true;
    int graphAudioInsCount = 16;
    int graphAudioOutsCount = 16;
    int graphMidiInsCount = 1;
    int graphMidiOutsCount = 1;
    juce::String graphName = "Graph 1";

    juce::CriticalSection graphLock;
    std::vector<std::shared_ptr<GraphNode>> nodes;
    std::vector<PatchCable> cables;
    juce::StringArray customVst3Paths;

    juce::AudioProcessorValueTreeState apvts;

private:
    static juce::AudioProcessorValueTreeState::ParameterLayout createParameterLayout();
    static Vec3 sphericalToCartesian(float azDeg, float elDeg) noexcept;
    static float readFractionalRing(const std::array<float, kDelayLineLen>& ring, int writeIdx, float delaySamples) noexcept;
    static float softNonDryBody(float x, float drive) noexcept;
    static float sanitize(float x) noexcept;

    static BiquadCoeffs designHighShelf(double sr, double freqHz, double gainDb, double q) noexcept;
    static BiquadCoeffs designLowShelf(double sr, double freqHz, double gainDb, double q) noexcept;
    static BiquadCoeffs designPeaking(double sr, double freqHz, double gainDb, double q) noexcept;
    static BiquadCoeffs designNotch(double sr, double freqHz, double q) noexcept;

    void initDefaultGraph();
    void initializeDomeNodes() noexcept;
    void updateAtmosAcousticBank(double sampleRate, float azDeg, float elDeg, float spreadNorm) noexcept;
    void compute3DObjectPair(int pairIdx, int activePairs, float azDeg, float elDeg, float spreadNorm,
                             bool keepRot, float& outGainL, float& outGainR,
                             float& outItdMsL, float& outItdMsR, float& outTorsoMs,
                             float& outTorsoMix, float& outCrossfeed, float& outScale) const noexcept;

    void renderAtmos3DBuffer(juce::AudioBuffer<float>& ioBuffer, int numSamples);

    juce::AudioPluginFormatManager formatManager;
    juce::OwnedArray<juce::PluginDescription> scannedVst3s;
    juce::KnownPluginList knownPlugins;

    std::array<Vec3, kMaxChannels> domeNodes {};
    std::array<SpatialPairEngine, kNumStereoPairs> pairEngines;
    HadamardFdnEngine fdnEngine;
    std::array<std::atomic<float>, kRealOutputChannels> outputPeaks {};

    BiquadCoeffs headShadowCoeffsL, headShadowCoeffsR;
    BiquadCoeffs pinnaNotchCoeffsL, pinnaNotchCoeffsR;
    BiquadCoeffs conchaPeakCoeffsL, conchaPeakCoeffsR;
    BiquadCoeffs elevShelfCoeffsL, elevShelfCoeffsR;
    BiquadCoeffs bodyShelfCoeffsL, bodyShelfCoeffsR;
    BiquadCoeffs harshGuardCoeffsL, harshGuardCoeffsR;

    std::atomic<float>* azimuthParam = nullptr;
    std::atomic<float>* elevationParam = nullptr;
    std::atomic<float>* activeChParam = nullptr;
    std::atomic<float>* spanParam = nullptr;
    std::atomic<float>* passThruParam = nullptr;

    double fs = 48000.0;
    int blockSize = 512;
    int nextNodeId = 1;

    float smAzimuthDeg = 0.0f;
    float smElevationDeg = 0.0f;
    float smSpan = 1.0f;

    juce::AudioBuffer<float> scratchA;
    juce::AudioBuffer<float> scratchB;
    juce::MidiBuffer scratchMidi;

    JUCE_DECLARE_NON_COPYABLE_WITH_LEAK_DETECTOR(AeroSphereElementGraph16Processor)
};
