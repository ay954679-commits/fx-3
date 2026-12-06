#include "PluginProcessor.h"
#include "PluginEditor.h"
#include <algorithm>

static auto makeReal16OutBuses()
{
    struct BusHelper : private juce::AudioProcessor
    {
        static BusesProperties create()
        {
            BusesProperties props;
            props.addBus(true,  "Input 16-Ch",  juce::AudioChannelSet::discreteChannels(16), true);
            props.addBus(false, "Output 16-Ch", juce::AudioChannelSet::discreteChannels(16), true);
            return props;
        }
    };
    return BusHelper::create();
}

static inline void fastHadamard16(std::array<float, 16>& v) noexcept
{
    for (int len = 1; len < 16; len <<= 1)
    {
        for (int i = 0; i < 16; i += (len << 1))
        {
            for (int j = 0; j < len; ++j)
            {
                const float a = v[static_cast<size_t>(i + j)];
                const float b = v[static_cast<size_t>(i + j + len)];
                v[static_cast<size_t>(i + j)]       = a + b;
                v[static_cast<size_t>(i + j + len)] = a - b;
            }
        }
    }
    constexpr float invSqrt16 = 0.25f;
    for (int i = 0; i < 16; ++i)
        v[static_cast<size_t>(i)] *= invSqrt16;
}

void AeroSphereElementGraph16Processor::HadamardFdnEngine::processSample(
    const std::array<float, kFdnOrder>& inVec,
    std::array<float, kFdnOrder>& outVec,
    double sampleRate, float roomNorm, float feedback, float dampAlpha) noexcept
{
    static constexpr std::array<float, kFdnOrder> kPrimeDelays48k {
        557.0f,  617.0f,  683.0f,  751.0f,
        823.0f,  887.0f,  967.0f,  1049.0f,
        1129.0f, 1213.0f, 1297.0f, 1381.0f,
        1471.0f, 1559.0f, 1657.0f, 1747.0f
    };

    const float srScale = static_cast<float>(sampleRate / 48000.0);
    const float sizeScale = 0.45f + 1.10f * juce::jlimit(0.0f, 1.0f, roomNorm);
    const float lfoInc = static_cast<float>(2.0 * M_PI * 0.40 / sampleRate);

    std::array<float, kFdnOrder> tapped {};

    for (int ch = 0; ch < kFdnOrder; ++ch)
    {
        const size_t idx = static_cast<size_t>(ch);
        lfoPhases[idx] += lfoInc * (1.0f + 0.06f * static_cast<float>(ch));
        if (lfoPhases[idx] > 2.0f * static_cast<float>(M_PI))
            lfoPhases[idx] -= 2.0f * static_cast<float>(M_PI);

        const float modSamp = 3.0f * std::sin(lfoPhases[idx]);
        const float delaySamp = juce::jlimit(
            8.0f,
            static_cast<float>(kFdnMaxSamples - 4),
            kPrimeDelays48k[idx] * srScale * sizeScale + modSamp);

        const float rPos = static_cast<float>(writePtrs[idx]) - delaySamp;
        int i0 = static_cast<int>(std::floor(rPos));
        const float frac = rPos - static_cast<float>(i0);
        i0 = ((i0 % kFdnMaxSamples) + kFdnMaxSamples) % kFdnMaxSamples;
        const int i1 = (i0 + 1) % kFdnMaxSamples;

        const float delayed = lines[idx][static_cast<size_t>(i0)] * (1.0f - frac)
                            + lines[idx][static_cast<size_t>(i1)] * frac;

        dampStates[idx] += dampAlpha * (delayed - dampStates[idx]);
        tapped[idx] = dampStates[idx];
        outVec[idx] = dampStates[idx];
    }

    fastHadamard16(tapped);

    for (int ch = 0; ch < kFdnOrder; ++ch)
    {
        const size_t idx = static_cast<size_t>(ch);
        const int w = writePtrs[idx];
        lines[idx][static_cast<size_t>(w)] = sanitize(inVec[idx] + feedback * tapped[idx]);
        writePtrs[idx] = (w + 1) % kFdnMaxSamples;
    }
}

AeroSphereElementGraph16Processor::AeroSphereElementGraph16Processor()
    : AudioProcessor(makeReal16OutBuses()),
      apvts(*this, nullptr, "AEROSPHERE_ELEMENT_GRAPH_16_STATE", createParameterLayout())
{
    formatManager.addDefaultFormats();
    initializeDomeNodes();

    for (int p = 0; p < kNumStereoPairs; ++p)
        pairEngines[static_cast<size_t>(p)].reset();

    for (int c = 0; c < kRealOutputChannels; ++c)
        outputPeaks[static_cast<size_t>(c)].store(0.0f);

    fdnEngine.reset();

    customVst3Paths.add("C:\\Program Files\\Common Files\\VST3");
    customVst3Paths.add("C:\\Program Files\\VST3");

    azimuthParam   = apvts.getRawParameterValue("azimuth_deg");
    elevationParam = apvts.getRawParameterValue("elevation_deg");
    activeChParam  = apvts.getRawParameterValue("active_channels");
    spanParam      = apvts.getRawParameterValue("azimuth_span");
    passThruParam  = apvts.getRawParameterValue("rotation_passthrough");

    updateAtmosAcousticBank(fs, 0.0f, 0.0f, 1.0f);
    initDefaultGraph();
}

AeroSphereElementGraph16Processor::~AeroSphereElementGraph16Processor()
{
    const juce::ScopedLock sl(graphLock);
    for (auto& n : nodes)
    {
        if (n != nullptr)
        {
            n->vst3Window.reset();
            n->vst3Editor.reset();
            if (n->vst3Instance != nullptr)
                n->vst3Instance->releaseResources();
        }
    }
    nodes.clear();
    cables.clear();
}

void AeroSphereElementGraph16Processor::initDefaultGraph()
{
    const juce::ScopedLock sl(graphLock);
    nodes.clear();
    cables.clear();
    nextNodeId = 1;

    auto nIn = std::make_shared<GraphNode>();
    nIn->id = nextNodeId++;
    nIn->type = NodeType::AudioIn;
    nIn->name = "Audio In";
    nIn->vendor = "Graph I/O";
    nIn->numAudioIns = 0;
    nIn->numAudioOuts = graphAudioInsCount;
    nIn->posX = 0.24f;
    nIn->posY = 0.28f;

    auto nAtmos = std::make_shared<GraphNode>();
    nAtmos->id = nextNodeId++;
    nAtmos->type = NodeType::AtmosSpatial3D;
    nAtmos->name = "Atmos 16-Out Dome";
    nAtmos->vendor = "AeroSphere";
    nAtmos->numAudioIns = 16;
    nAtmos->numAudioOuts = 16;
    nAtmos->posX = 0.50f;
    nAtmos->posY = 0.52f;

    auto nOut = std::make_shared<GraphNode>();
    nOut->id = nextNodeId++;
    nOut->type = NodeType::AudioOut;
    nOut->name = "Audio Out (16-Ch)";
    nOut->vendor = "Graph I/O";
    nOut->numAudioIns = graphAudioOutsCount;
    nOut->numAudioOuts = 0;
    nOut->posX = 0.78f;
    nOut->posY = 0.28f;

    const int idIn = nIn->id;
    const int idAtmos = nAtmos->id;
    const int idOut = nOut->id;

    nodes.push_back(std::move(nIn));
    nodes.push_back(std::move(nAtmos));
    nodes.push_back(std::move(nOut));

    for (int ch = 0; ch < 16; ++ch)
    {
        cables.push_back({ idIn, ch, idAtmos, ch });
        cables.push_back({ idAtmos, ch, idOut, ch });
    }
}

juce::StringArray AeroSphereElementGraph16Processor::getVst3SearchPaths() const
{
    juce::StringArray paths;
    for (int i = 0; i < formatManager.getNumFormats(); ++i)
    {
        auto* fmt = formatManager.getFormat(i);
        if (fmt != nullptr && fmt->getName().containsIgnoreCase("VST3"))
        {
            const auto defSearch = fmt->getDefaultLocationsToSearch();
            for (int j = 0; j < defSearch.getNumPaths(); ++j)
            {
                const auto p = defSearch[j].getFullPathName();
                if (!paths.contains(p))
                    paths.add(p);
            }
        }
    }

    for (const auto& p : customVst3Paths)
    {
        if (p.isNotEmpty() && !paths.contains(p))
            paths.add(p);
    }

    return paths;
}

void AeroSphereElementGraph16Processor::addCustomVst3Path(const juce::String& folderPath)
{
    const auto trimmed = folderPath.trim();
    if (trimmed.isNotEmpty() && !customVst3Paths.contains(trimmed))
        customVst3Paths.add(trimmed);
}

void AeroSphereElementGraph16Processor::removeCustomVst3Path(const juce::String& folderPath)
{
    customVst3Paths.removeString(folderPath);
}

void AeroSphereElementGraph16Processor::scanSystemVst3Plugins()
{
    scannedVst3s.clear();

    const auto allPaths = getVst3SearchPaths();
    juce::FileSearchPath searchPath;
    for (const auto& p : allPaths)
    {
        const juce::File f(p);
        if (f.exists())
            searchPath.add(f);
    }

    for (int i = 0; i < formatManager.getNumFormats(); ++i)
    {
        auto* fmt = formatManager.getFormat(i);
        if (fmt != nullptr && fmt->getName().containsIgnoreCase("VST3"))
        {
            for (const auto& file : searchPath.findChildFiles(juce::File::findFilesAndDirectories, true, "*.vst3"))
                knownPlugins.scanAndAddFile(file.getFullPathName(), true, scannedVst3s, *fmt);
        }
    }
}

bool AeroSphereElementGraph16Processor::addVst3NodeToGraph(const juce::PluginDescription& desc,
                                                          float xNorm, float yNorm, juce::String& errOut)
{
    juce::String errorMessage;
    auto instance = formatManager.createPluginInstance(desc, fs, blockSize, errorMessage);
    if (instance == nullptr)
    {
        errOut = "Failed to load VST3 (" + desc.name + "): " + errorMessage;
        return false;
    }

    auto layout = instance->getBusesLayout();
    const int targetCh = juce::jmin(kRealOutputChannels, juce::jmax(2, graphAudioOutsCount));
    for (int b = 0; b < layout.inputBuses.size(); ++b)
        layout.inputBuses.getReference(b) = juce::AudioChannelSet::discreteChannels(targetCh);
    for (int b = 0; b < layout.outputBuses.size(); ++b)
        layout.outputBuses.getReference(b) = juce::AudioChannelSet::discreteChannels(targetCh);
    instance->setBusesLayout(layout);
    instance->prepareToPlay(fs, blockSize);

    const juce::ScopedLock sl(graphLock);
    if (static_cast<int>(nodes.size()) >= kMaxGraphNodes)
    {
        errOut = "Maximum graph nodes reached.";
        return false;
    }

    auto node = std::make_shared<GraphNode>();
    node->id = nextNodeId++;
    node->type = NodeType::HostedVst3;
    node->name = desc.name;
    node->vendor = desc.manufacturerName.isNotEmpty() ? desc.manufacturerName : "VST3";
    node->filePath = desc.fileOrIdentifier;
    node->numAudioIns = juce::jlimit(2, kRealOutputChannels, juce::jmax(2, instance->getTotalNumInputChannels()));
    node->numAudioOuts = juce::jlimit(2, kRealOutputChannels, juce::jmax(2, instance->getTotalNumOutputChannels()));
    node->posX = juce::jlimit(0.12f, 0.88f, xNorm);
    node->posY = juce::jlimit(0.15f, 0.85f, yNorm);
    node->vst3Instance = std::move(instance);

    nodes.push_back(std::move(node));
    return true;
}

bool AeroSphereElementGraph16Processor::addVst3FileToGraph(const juce::File& vst3File,
                                                        float xNorm, float yNorm, juce::String& errOut)
{
    if (!vst3File.exists())
    {
        errOut = "Selected .vst3 file does not exist.";
        return false;
    }

    if (vst3File.getParentDirectory().getFullPathName().isNotEmpty())
        addCustomVst3Path(vst3File.getParentDirectory().getFullPathName());

    juce::OwnedArray<juce::PluginDescription> found;
    for (int i = 0; i < formatManager.getNumFormats(); ++i)
    {
        auto* fmt = formatManager.getFormat(i);
        if (fmt != nullptr && fmt->getName().containsIgnoreCase("VST3"))
            fmt->findAllTypesForFile(found, vst3File.getFullPathName());
    }

    if (found.isEmpty())
    {
        errOut = "No valid VST3 plugin found in file.";
        return false;
    }

    return addVst3NodeToGraph(*found.getFirst(), xNorm, yNorm, errOut);
}

void AeroSphereElementGraph16Processor::addAtmosSpatialNodeToGraph(float xNorm, float yNorm)
{
    const juce::ScopedLock sl(graphLock);
    if (static_cast<int>(nodes.size()) >= kMaxGraphNodes)
        return;

    auto node = std::make_shared<GraphNode>();
    node->id = nextNodeId++;
    node->type = NodeType::AtmosSpatial3D;
    node->name = "Atmos 16-Out Dome";
    node->vendor = "AeroSphere";
    node->numAudioIns = graphAudioInsCount;
    node->numAudioOuts = graphAudioOutsCount;
    node->posX = juce::jlimit(0.12f, 0.88f, xNorm);
    node->posY = juce::jlimit(0.15f, 0.85f, yNorm);
    nodes.push_back(std::move(node));
}

void AeroSphereElementGraph16Processor::removeNode(int nodeId)
{
    const juce::ScopedLock sl(graphLock);
    for (auto it = nodes.begin(); it != nodes.end(); ++it)
    {
        if ((*it) != nullptr && (*it)->id == nodeId)
        {
            if ((*it)->type == NodeType::AudioIn || (*it)->type == NodeType::AudioOut)
                return;

            (*it)->vst3Window.reset();
            (*it)->vst3Editor.reset();
            if ((*it)->vst3Instance != nullptr)
                (*it)->vst3Instance->releaseResources();

            nodes.erase(it);
            break;
        }
    }

    cables.erase(std::remove_if(cables.begin(), cables.end(),
                               [nodeId](const PatchCable& c) { return c.srcNodeId == nodeId || c.dstNodeId == nodeId; }),
                 cables.end());
}

void AeroSphereElementGraph16Processor::openVst3EditorWindow(int nodeId)
{
    const juce::ScopedLock sl(graphLock);
    for (auto& n : nodes)
    {
        if (n != nullptr && n->id == nodeId && n->type == NodeType::HostedVst3 && n->vst3Instance != nullptr)
        {
            if (n->vst3Window != nullptr)
            {
                n->vst3Window->setVisible(true);
                n->vst3Window->toFront(true);
                return;
            }

            auto* ed = n->vst3Instance->createEditorIfNeeded();
            if (ed == nullptr)
                return;

            struct HostedWindow final : public juce::DocumentWindow
            {
                HostedWindow(const juce::String& title, juce::Component* contentComp)
                    : juce::DocumentWindow(title,
                                           juce::Desktop::getInstance().getDefaultLookAndFeel()
                                               .findColour(juce::ResizableWindow::backgroundColourId),
                                           juce::DocumentWindow::closeButton)
                {
                    setUsingNativeTitleBar(true);
                    setContentOwned(contentComp, true);
                    centreWithSize(getWidth(), getHeight());
                    setVisible(true);
                }

                void closeButtonPressed() override
                {
                    setVisible(false);
                }
            };

            n->vst3Editor.reset(ed);
            n->vst3Window = std::make_unique<HostedWindow>(n->name + " (VST3)", n->vst3Editor.get());
            return;
        }
    }
}

void AeroSphereElementGraph16Processor::connectPins(int srcNodeId, int srcPin, int dstNodeId, int dstPin)
{
    if (srcNodeId == dstNodeId)
        return;

    const juce::ScopedLock sl(graphLock);
    cables.erase(std::remove_if(cables.begin(), cables.end(),
                               [dstNodeId, dstPin](const PatchCable& c) { return c.dstNodeId == dstNodeId && c.dstPin == dstPin; }),
                 cables.end());

    cables.push_back({ srcNodeId, srcPin, dstNodeId, dstPin });
}

void AeroSphereElementGraph16Processor::autoRouteGraph()
{
    const juce::ScopedLock sl(graphLock);
    cables.clear();

    int inId = -1, outId = -1;
    std::vector<std::shared_ptr<GraphNode>> fxNodes;

    for (const auto& n : nodes)
    {
        if (n == nullptr) continue;
        if (n->type == NodeType::AudioIn) inId = n->id;
        else if (n->type == NodeType::AudioOut) outId = n->id;
        else fxNodes.push_back(n);
    }

    if (inId < 0 || outId < 0)
        return;

    const int chCount = juce::jlimit(2, kRealOutputChannels, graphAudioOutsCount);

    if (fxNodes.empty())
    {
        for (int ch = 0; ch < chCount; ++ch)
            cables.push_back({ inId, ch, outId, ch });
        return;
    }

    for (int ch = 0; ch < chCount; ++ch)
        cables.push_back({ inId, ch % juce::jmax(1, fxNodes.front()->numAudioIns), fxNodes.front()->id, ch % juce::jmax(1, fxNodes.front()->numAudioIns) });

    for (size_t i = 0; i + 1 < fxNodes.size(); ++i)
    {
        const int srcOuts = juce::jmax(1, fxNodes[i]->numAudioOuts);
        const int dstIns  = juce::jmax(1, fxNodes[i + 1]->numAudioIns);
        for (int ch = 0; ch < chCount; ++ch)
            cables.push_back({ fxNodes[i]->id, ch % srcOuts, fxNodes[i + 1]->id, ch % dstIns });
    }

    const int lastOuts = juce::jmax(1, fxNodes.back()->numAudioOuts);
    for (int ch = 0; ch < chCount; ++ch)
        cables.push_back({ fxNodes.back()->id, ch % lastOuts, outId, ch });
}

void AeroSphereElementGraph16Processor::gatherNodesLayout()
{
    const juce::ScopedLock sl(graphLock);
    const int count = static_cast<int>(nodes.size());
    if (count == 0) return;

    int fxIndex = 0;
    int fxTotal = 0;
    for (const auto& n : nodes)
        if (n != nullptr && n->type != NodeType::AudioIn && n->type != NodeType::AudioOut)
            ++fxTotal;

    for (auto& n : nodes)
    {
        if (n == nullptr) continue;
        if (n->type == NodeType::AudioIn) { n->posX = 0.22f; n->posY = 0.28f; }
        else if (n->type == NodeType::AudioOut) { n->posX = 0.78f; n->posY = 0.28f; }
        else
        {
            const float t = static_cast<float>(fxIndex + 1) / static_cast<float>(fxTotal + 1);
            n->posX = 0.25f + 0.50f * t;
            n->posY = 0.56f;
            ++fxIndex;
        }
    }
}

void AeroSphereElementGraph16Processor::initializeDomeNodes() noexcept
{
    for (int i = 0; i < 16; ++i)
    {
        const float az = static_cast<float>(i) * (360.0f / 16.0f) - 180.0f;
        domeNodes[static_cast<size_t>(i)] = sphericalToCartesian(az, 0.0f);
    }

    for (int i = 0; i < 12; ++i)
    {
        const float az = static_cast<float>(i) * (360.0f / 12.0f) - 180.0f + 15.0f;
        domeNodes[static_cast<size_t>(16 + i)] = sphericalToCartesian(az, 35.0f);
    }

    for (int i = 0; i < 4; ++i)
    {
        const float az = static_cast<float>(i) * 90.0f - 135.0f;
        domeNodes[static_cast<size_t>(28 + i)] = sphericalToCartesian(az, 72.0f);
    }
}

AeroSphereElementGraph16Processor::Vec3 AeroSphereElementGraph16Processor::sphericalToCartesian(float azDeg, float elDeg) noexcept
{
    const float azRad = azDeg * static_cast<float>(M_PI) / 180.0f;
    const float elRad = elDeg * static_cast<float>(M_PI) / 180.0f;
    const float cosEl = std::cos(elRad);
    return {
        cosEl * std::sin(azRad),
        cosEl * std::cos(azRad),
        std::sin(elRad)
    };
}

juce::AudioProcessorValueTreeState::ParameterLayout AeroSphereElementGraph16Processor::createParameterLayout()
{
    std::vector<std::unique_ptr<juce::RangedAudioParameter>> params;

    params.push_back(std::make_unique<juce::AudioParameterFloat>(
        juce::ParameterID{ "azimuth_deg", 1 }, "Azimuth",
        juce::NormalisableRange<float>(-180.0f, 180.0f, 0.1f), 0.0f));

    params.push_back(std::make_unique<juce::AudioParameterFloat>(
        juce::ParameterID{ "elevation_deg", 1 }, "Elevation",
        juce::NormalisableRange<float>(-90.0f, 90.0f, 0.5f), 0.0f));

    params.push_back(std::make_unique<juce::AudioParameterInt>(
        juce::ParameterID{ "active_channels", 1 }, "Active 16-Ch Outs",
        2, 16, 16));

    params.push_back(std::make_unique<juce::AudioParameterFloat>(
        juce::ParameterID{ "azimuth_span", 1 }, "3D Dome Spread",
        juce::NormalisableRange<float>(0.0f, 100.0f, 0.5f), 100.0f));

    params.push_back(std::make_unique<juce::AudioParameterBool>(
        juce::ParameterID{ "rotation_passthrough", 1 }, "Keep Input Rotation",
        true));

    return { params.begin(), params.end() };
}

AeroSphereElementGraph16Processor::BiquadCoeffs AeroSphereElementGraph16Processor::designHighShelf(
    double sr, double freqHz, double gainDb, double q) noexcept
{
    const double A = std::pow(10.0, gainDb / 40.0);
    const double w0 = 2.0 * M_PI * juce::jlimit(20.0, sr * 0.45, freqHz) / sr;
    const double cosW = std::cos(w0);
    const double sinW = std::sin(w0);
    const double alpha = sinW / (2.0 * juce::jmax(0.1, q));
    const double twoSqrtAAlpha = 2.0 * std::sqrt(A) * alpha;

    const double b0 = A * ((A + 1.0) + (A - 1.0) * cosW + twoSqrtAAlpha);
    const double b1 = -2.0 * A * ((A - 1.0) + (A + 1.0) * cosW);
    const double b2 = A * ((A + 1.0) + (A - 1.0) * cosW - twoSqrtAAlpha);
    const double a0 = (A + 1.0) - (A - 1.0) * cosW + twoSqrtAAlpha;
    const double a1 = 2.0 * ((A - 1.0) - (A + 1.0) * cosW);
    const double a2 = (A + 1.0) - (A - 1.0) * cosW - twoSqrtAAlpha;

    return { static_cast<float>(b0 / a0), static_cast<float>(b1 / a0), static_cast<float>(b2 / a0),
             static_cast<float>(a1 / a0), static_cast<float>(a2 / a0) };
}

AeroSphereElementGraph16Processor::BiquadCoeffs AeroSphereElementGraph16Processor::designLowShelf(
    double sr, double freqHz, double gainDb, double q) noexcept
{
    const double A = std::pow(10.0, gainDb / 40.0);
    const double w0 = 2.0 * M_PI * juce::jlimit(20.0, sr * 0.45, freqHz) / sr;
    const double cosW = std::cos(w0);
    const double sinW = std::sin(w0);
    const double alpha = sinW / (2.0 * juce::jmax(0.1, q));
    const double twoSqrtAAlpha = 2.0 * std::sqrt(A) * alpha;

    const double b0 = A * ((A + 1.0) - (A - 1.0) * cosW + twoSqrtAAlpha);
    const double b1 = 2.0 * A * ((A - 1.0) - (A + 1.0) * cosW);
    const double b2 = A * ((A + 1.0) - (A - 1.0) * cosW - twoSqrtAAlpha);
    const double a0 = (A + 1.0) + (A - 1.0) * cosW + twoSqrtAAlpha;
    const double a1 = -2.0 * ((A - 1.0) + (A + 1.0) * cosW);
    const double a2 = (A + 1.0) + (A - 1.0) * cosW - twoSqrtAAlpha;

    return { static_cast<float>(b0 / a0), static_cast<float>(b1 / a0), static_cast<float>(b2 / a0),
             static_cast<float>(a1 / a0), static_cast<float>(a2 / a0) };
}

AeroSphereElementGraph16Processor::BiquadCoeffs AeroSphereElementGraph16Processor::designPeaking(
    double sr, double freqHz, double gainDb, double q) noexcept
{
    const double A = std::pow(10.0, gainDb / 40.0);
    const double w0 = 2.0 * M_PI * juce::jlimit(20.0, sr * 0.45, freqHz) / sr;
    const double cosW = std::cos(w0);
    const double sinW = std::sin(w0);
    const double alpha = sinW / (2.0 * juce::jmax(0.1, q));

    const double b0 = 1.0 + alpha * A;
    const double b1 = -2.0 * cosW;
    const double b2 = 1.0 - alpha * A;
    const double a0 = 1.0 + alpha / A;
    const double a1 = -2.0 * cosW;
    const double a2 = 1.0 - alpha / A;

    return { static_cast<float>(b0 / a0), static_cast<float>(b1 / a0), static_cast<float>(b2 / a0),
             static_cast<float>(a1 / a0), static_cast<float>(a2 / a0) };
}

AeroSphereElementGraph16Processor::BiquadCoeffs AeroSphereElementGraph16Processor::designNotch(
    double sr, double freqHz, double q) noexcept
{
    const double w0 = 2.0 * M_PI * juce::jlimit(20.0, sr * 0.45, freqHz) / sr;
    const double cosW = std::cos(w0);
    const double sinW = std::sin(w0);
    const double alpha = sinW / (2.0 * juce::jmax(0.2, q));

    const double b0 = 1.0;
    const double b1 = -2.0 * cosW;
    const double b2 = 1.0;
    const double a0 = 1.0 + alpha;
    const double a1 = -2.0 * cosW;
    const double a2 = 1.0 - alpha;

    return { static_cast<float>(b0 / a0), static_cast<float>(b1 / a0), static_cast<float>(b2 / a0),
             static_cast<float>(a1 / a0), static_cast<float>(a2 / a0) };
}

void AeroSphereElementGraph16Processor::updateAtmosAcousticBank(
    double sampleRate, float azDeg, float elDeg, float spreadNorm) noexcept
{
    const double sr = (sampleRate > 1000.0) ? sampleRate : 48000.0;
    const float azRad = azDeg * static_cast<float>(M_PI) / 180.0f;
    const float elNorm = juce::jlimit(-1.0f, 1.0f, elDeg / 90.0f);
    const float latSin = std::sin(azRad);
    const float frontCos = std::cos(azRad);

    const float shadowDbL = (latSin > 0.0f) ? (-5.0f * latSin * (1.0f - 0.35f * std::abs(elNorm))) : (1.1f * (-latSin));
    const float shadowDbR = (latSin < 0.0f) ? (5.0f * latSin * (1.0f - 0.35f * std::abs(elNorm))) : (1.1f * latSin);
    headShadowCoeffsL = designHighShelf(sr, 1850.0, shadowDbL, 0.65);
    headShadowCoeffsR = designHighShelf(sr, 1850.0, shadowDbR, 0.65);

    const double pinnaFreq = 7600.0 + 1800.0 * static_cast<double>(elNorm) + 450.0 * static_cast<double>(frontCos);
    pinnaNotchCoeffsL = designNotch(sr, pinnaFreq + 160.0 * latSin, 5.5);
    pinnaNotchCoeffsR = designNotch(sr, pinnaFreq - 160.0 * latSin, 5.5);

    const float conchaGain = 1.4f + 1.2f * std::max(0.0f, elNorm);
    conchaPeakCoeffsL = designPeaking(sr, 3850.0 + 220.0 * latSin, conchaGain, 1.45);
    conchaPeakCoeffsR = designPeaking(sr, 3850.0 - 220.0 * latSin, conchaGain, 1.45);

    const float elevDb = 2.6f + 1.6f * elNorm + 0.8f * spreadNorm;
    elevShelfCoeffsL = designHighShelf(sr, 10000.0, elevDb, 0.72);
    elevShelfCoeffsR = designHighShelf(sr, 10000.0, elevDb, 0.72);

    bodyShelfCoeffsL = designLowShelf(sr, 150.0, 1.4f, 0.75);
    bodyShelfCoeffsR = designLowShelf(sr, 150.0, 1.4f, 0.75);

    harshGuardCoeffsL = designPeaking(sr, 6500.0, -1.5f, 2.0);
    harshGuardCoeffsR = designPeaking(sr, 6500.0, -1.5f, 2.0);
}

void AeroSphereElementGraph16Processor::compute3DObjectPair(
    int pairIdx, int activePairs, float azDeg, float elDeg, float spreadNorm,
    bool keepRot, float& outGainL, float& outGainR,
    float& outItdMsL, float& outItdMsR, float& outTorsoMs,
    float& outTorsoMix, float& outCrossfeed, float& outScale) const noexcept
{
    const float safePairs = static_cast<float>(juce::jmax(1, activePairs));
    const float pairNorm = static_cast<float>(pairIdx) / safePairs;

    const Vec3& spkL = domeNodes[static_cast<size_t>((pairIdx * 2) % kMaxChannels)];
    const Vec3& spkR = domeNodes[static_cast<size_t>((pairIdx * 2 + 1) % kMaxChannels)];

    const float objAz = azDeg * spreadNorm + (pairNorm - 0.5f) * 360.0f * spreadNorm;
    const float objEl = juce::jlimit(-85.0f, 85.0f, elDeg + std::sin(pairNorm * 2.0f * static_cast<float>(M_PI)) * 20.0f * spreadNorm);
    const Vec3 objPos = sphericalToCartesian(objAz, objEl);

    const float dotL = juce::jlimit(-1.0f, 1.0f, objPos.x * spkL.x + objPos.y * spkL.y + objPos.z * spkL.z);
    const float dotR = juce::jlimit(-1.0f, 1.0f, objPos.x * spkR.x + objPos.y * spkR.y + objPos.z * spkR.z);

    const float wL = std::pow(0.5f * (dotL + 1.0f), 1.35f);
    const float wR = std::pow(0.5f * (dotR + 1.0f), 1.35f);
    const float normDenom = std::sqrt(wL * wL + wR * wR + 1e-6f);

    outGainL = wL / normDenom;
    outGainR = wR / normDenom;

    // Woodworth-Schlosberg Spherical Head ITD: (r / c) * (theta + sin(theta)), r/c = 0.255 ms
    const float thetaRad = std::asin(juce::jlimit(-1.0f, 1.0f, objPos.x));
    const float absTheta = std::abs(thetaRad);
    const float woodworthMs = 0.255f * (absTheta + std::sin(absTheta)) * (0.45f + 0.55f * spreadNorm);

    outItdMsL = (thetaRad > 0.0f) ? woodworthMs : 0.04f;
    outItdMsR = (thetaRad < 0.0f) ? woodworthMs : 0.04f;

    const float el01 = 0.5f + 0.5f * std::sin(objEl * static_cast<float>(M_PI) / 180.0f);
    outTorsoMs = 0.65f + 0.65f * el01;
    outTorsoMix = 0.13f * (0.4f + 0.6f * spreadNorm);
    outCrossfeed = 0.10f * spreadNorm;

    outScale = keepRot ? 1.0f : (1.0f / std::sqrt(safePairs * 0.5f));
}

float AeroSphereElementGraph16Processor::readFractionalRing(
    const std::array<float, kDelayLineLen>& ring, int writeIdx, float delaySamples) noexcept
{
    const float d = juce::jlimit(0.0f, static_cast<float>(kDelayLineLen - 4), delaySamples);
    const float rPos = static_cast<float>(writeIdx) - d;
    int i0 = static_cast<int>(std::floor(rPos));
    const float frac = rPos - static_cast<float>(i0);
    i0 = ((i0 % kDelayLineLen) + kDelayLineLen) % kDelayLineLen;
    const int i1 = (i0 + 1) % kDelayLineLen;

    return ring[static_cast<size_t>(i0)] * (1.0f - frac)
         + ring[static_cast<size_t>(i1)] * frac;
}

float AeroSphereElementGraph16Processor::softNonDryBody(float x, float drive) noexcept
{
    if (drive <= 0.001f)
        return x;

    const float k = 0.085f * drive;
    return (x + k * x * x * x) / (1.0f + 0.55f * k);
}

float AeroSphereElementGraph16Processor::sanitize(float x) noexcept
{
    if (!std::isfinite(x))
        return 0.0f;
    return juce::jlimit(-1.0f, 1.0f, x);
}

void AeroSphereElementGraph16Processor::prepareToPlay(double sampleRate, int samplesPerBlock)
{
    fs = (sampleRate > 1000.0) ? sampleRate : 48000.0;
    blockSize = (samplesPerBlock > 0) ? samplesPerBlock : 512;

    const int maxCh = juce::jmax(kRealOutputChannels, juce::jmax(getTotalNumInputChannels(), getTotalNumOutputChannels()));
    scratchA.setSize(maxCh, blockSize, false, true, true);
    scratchB.setSize(maxCh, blockSize, false, true, true);

    smAzimuthDeg   = (azimuthParam != nullptr) ? azimuthParam->load() : 0.0f;
    smElevationDeg = (elevationParam != nullptr) ? elevationParam->load() : 0.0f;
    smSpan         = ((spanParam != nullptr) ? spanParam->load() : 100.0f) * 0.01f;

    updateAtmosAcousticBank(fs, smAzimuthDeg, smElevationDeg, smSpan);

    for (int p = 0; p < kNumStereoPairs; ++p)
        pairEngines[static_cast<size_t>(p)].reset();

    fdnEngine.reset();

    const juce::ScopedLock sl(graphLock);
    for (auto& n : nodes)
    {
        if (n != nullptr && n->vst3Instance != nullptr)
            n->vst3Instance->prepareToPlay(fs, blockSize);
    }
}

void AeroSphereElementGraph16Processor::releaseResources()
{
    const juce::ScopedLock sl(graphLock);
    for (auto& n : nodes)
    {
        if (n != nullptr && n->vst3Instance != nullptr)
            n->vst3Instance->releaseResources();
    }
}

bool AeroSphereElementGraph16Processor::isBusesLayoutSupported(const BusesLayout& layouts) const
{
    const auto& mainIn = layouts.getMainInputChannelSet();
    const auto& mainOut = layouts.getMainOutputChannelSet();

    if (mainIn.isDisabled() || mainOut.isDisabled())
        return false;

    const int inCh = mainIn.size();
    const int outCh = mainOut.size();

    return (inCh >= 1 && inCh <= kRealOutputChannels) && (outCh == kRealOutputChannels || outCh == 2);
}

void AeroSphereElementGraph16Processor::renderAtmos3DBuffer(juce::AudioBuffer<float>& ioBuffer, int numSamples)
{
    const int totalIn = juce::jmin(kRealOutputChannels, ioBuffer.getNumChannels());
    const int totalOut = juce::jmin(kRealOutputChannels, ioBuffer.getNumChannels());
    if (totalIn == 0 || totalOut == 0 || numSamples == 0)
        return;

    const int reqCh = (activeChParam != nullptr) ? static_cast<int>(activeChParam->load()) : kRealOutputChannels;
    const int desiredCh = juce::jlimit(2, kRealOutputChannels, reqCh);
    const int activePairs = juce::jlimit(1, kNumRealStereoPairs, (desiredCh + 1) / 2);

    const float targetAzimuth = (azimuthParam != nullptr) ? azimuthParam->load() : 0.0f;
    const float targetElev    = (elevationParam != nullptr) ? elevationParam->load() : 0.0f;
    const float targetSpan    = ((spanParam != nullptr) ? spanParam->load() : 100.0f) * 0.01f;
    const bool keepRot        = (passThruParam != nullptr) ? (*passThruParam > 0.5f) : true;

    updateAtmosAcousticBank(fs, targetAzimuth, targetElev, targetSpan);

    std::vector<std::vector<float>> origIn(
        static_cast<size_t>(totalIn),
        std::vector<float>(static_cast<size_t>(numSamples), 0.0f));

    for (int ch = 0; ch < totalIn; ++ch)
        std::copy_n(ioBuffer.getReadPointer(ch), numSamples, origIn[static_cast<size_t>(ch)].begin());

    const float smoothAlpha = static_cast<float>(1.0 - std::exp(-2.0 * M_PI * 50.0 / fs));
    const float dcAlpha = static_cast<float>(1.0 - std::exp(-2.0 * M_PI * 16.0 / fs));
    const float airAlpha = static_cast<float>(1.0 - std::exp(-2.0 * M_PI * 16500.0 / fs));
    const float fdnDampAlpha = static_cast<float>(1.0 - std::exp(-2.0 * M_PI * 6500.0 / fs));
    const float fdnFeedback = 0.42f + 0.25f * targetSpan;
    const float fdnWetMix = 0.15f * targetSpan;

    std::array<float, kFdnOrder> fdnIn {};
    std::array<float, kFdnOrder> fdnOut {};

    for (int i = 0; i < numSamples; ++i)
    {
        smAzimuthDeg   += smoothAlpha * (targetAzimuth - smAzimuthDeg);
        smElevationDeg += smoothAlpha * (targetElev - smElevationDeg);
        smSpan         += smoothAlpha * (targetSpan - smSpan);

        for (int p = 0; p < kFdnOrder; ++p)
        {
            const int cL = (p * 2) % totalIn;
            const int cR = (p * 2 + 1) % totalIn;
            const float monoFeed = 0.5f * (origIn[static_cast<size_t>(cL)][static_cast<size_t>(i)]
                                         + origIn[static_cast<size_t>(cR)][static_cast<size_t>(i)]);
            fdnIn[static_cast<size_t>(p)] = (p < activePairs * 2) ? monoFeed : 0.0f;
        }

        if (fdnWetMix > 0.0005f)
            fdnEngine.processSample(fdnIn, fdnOut, fs, smSpan, fdnFeedback, fdnDampAlpha);
        else
            fdnOut.fill(0.0f);

        for (int pairIdx = 0; pairIdx < kNumRealStereoPairs; ++pairIdx)
        {
            const int chL = pairIdx * 2;
            const int chR = pairIdx * 2 + 1;
            if (chL >= kRealOutputChannels) break;

            const bool enabled = (pairIdx < activePairs) && (chL < desiredCh);
            float* outL = ioBuffer.getWritePointer(chL);
            float* outR = (chR < kRealOutputChannels) ? ioBuffer.getWritePointer(chR) : nullptr;

            if (!enabled)
            {
                outL[i] = 0.0f;
                if (outR != nullptr) outR[i] = 0.0f;
                continue;
            }

            float gL = 1.0f, gR = 1.0f, itdMsL = 0.0f, itdMsR = 0.0f;
            float torsoMs = 0.85f, torsoMix = 0.0f, crossfeed = 0.0f, scale = 1.0f;

            compute3DObjectPair(pairIdx, activePairs, smAzimuthDeg, smElevationDeg, smSpan, keepRot,
                                gL, gR, itdMsL, itdMsR, torsoMs, torsoMix, crossfeed, scale);

            auto& eng = pairEngines[static_cast<size_t>(pairIdx)];

            const float rawL = origIn[static_cast<size_t>(chL % totalIn)][static_cast<size_t>(i)];
            const float rawR = origIn[static_cast<size_t>(chR % totalIn)][static_cast<size_t>(i)];

            eng.ringL[static_cast<size_t>(eng.writeIdx)] = rawL;
            eng.ringR[static_cast<size_t>(eng.writeIdx)] = rawR;

            const float targetSampL = itdMsL * 0.001f * static_cast<float>(fs);
            const float targetSampR = itdMsR * 0.001f * static_cast<float>(fs);
            const float targetTorsoSamp = torsoMs * 0.001f * static_cast<float>(fs);

            eng.curGainL     += smoothAlpha * (gL - eng.curGainL);
            eng.curGainR     += smoothAlpha * (gR - eng.curGainR);
            eng.curItdSampL  += smoothAlpha * (targetSampL - eng.curItdSampL);
            eng.curItdSampR  += smoothAlpha * (targetSampR - eng.curItdSampR);
            eng.curTorsoSamp += smoothAlpha * (targetTorsoSamp - eng.curTorsoSamp);
            eng.curTorsoMix  += smoothAlpha * (torsoMix - eng.curTorsoMix);
            eng.curCrossfeed += smoothAlpha * (crossfeed - eng.curCrossfeed);

            const float directL = readFractionalRing(eng.ringL, eng.writeIdx, eng.curItdSampL);
            const float directR = readFractionalRing(eng.ringR, eng.writeIdx, eng.curItdSampR);

            const float torsoL = readFractionalRing(eng.ringL, eng.writeIdx, eng.curTorsoSamp);
            const float torsoR = readFractionalRing(eng.ringR, eng.writeIdx, eng.curTorsoSamp);

            const float crossL = readFractionalRing(eng.ringR, eng.writeIdx, eng.curItdSampL + 10.0f);
            const float crossR = readFractionalRing(eng.ringL, eng.writeIdx, eng.curItdSampR + 10.0f);

            eng.writeIdx = (eng.writeIdx + 1) % kDelayLineLen;

            float sigL = directL + eng.curTorsoMix * torsoL + eng.curCrossfeed * crossL;
            float sigR = directR + eng.curTorsoMix * torsoR + eng.curCrossfeed * crossR;

            sigL = eng.headShadowL.process(sigL, headShadowCoeffsL);
            sigR = eng.headShadowR.process(sigR, headShadowCoeffsR);

            sigL = eng.pinnaNotchL.process(sigL, pinnaNotchCoeffsL);
            sigR = eng.pinnaNotchR.process(sigR, pinnaNotchCoeffsR);

            sigL = eng.conchaPeakL.process(sigL, conchaPeakCoeffsL);
            sigR = eng.conchaPeakR.process(sigR, conchaPeakCoeffsR);

            sigL = eng.bodyShelfL.process(sigL, bodyShelfCoeffsL);
            sigR = eng.bodyShelfR.process(sigR, bodyShelfCoeffsR);

            sigL = eng.harshGuardL.process(sigL, harshGuardCoeffsL);
            sigR = eng.harshGuardR.process(sigR, harshGuardCoeffsR);

            sigL = eng.elevShelfL.process(sigL, elevShelfCoeffsL);
            sigR = eng.elevShelfR.process(sigR, elevShelfCoeffsR);

            sigL += fdnWetMix * fdnOut[static_cast<size_t>(pairIdx * 2)];
            sigR += fdnWetMix * fdnOut[static_cast<size_t>((pairIdx * 2 + 1) % kFdnOrder)];

            sigL = softNonDryBody(sigL, 0.35f);
            sigR = softNonDryBody(sigR, 0.35f);

            sigL = eng.airAbsorbL.processLowPass(sigL, airAlpha);
            sigR = eng.airAbsorbR.processLowPass(sigR, airAlpha);

            const float cleanL = sigL - eng.dcInL + (1.0f - dcAlpha) * eng.dcOutL;
            eng.dcInL = sigL;
            eng.dcOutL = cleanL;

            const float cleanR = sigR - eng.dcInR + (1.0f - dcAlpha) * eng.dcOutR;
            eng.dcInR = sigR;
            eng.dcOutR = cleanR;

            const float pannedL = keepRot ? cleanL : (cleanL * eng.curGainL * 1.4142f);
            const float pannedR = keepRot ? cleanR : (cleanR * eng.curGainR * 1.4142f);

            outL[i] = sanitize(pannedL * scale);
            if (outR != nullptr && chR < desiredCh)
                outR[i] = sanitize(pannedR * scale);
        }
    }
}

void AeroSphereElementGraph16Processor::processBlock(juce::AudioBuffer<float>& buffer, juce::MidiBuffer& midi)
{
    juce::ScopedNoDenormals noDenormals;

    const int totalIn = getTotalNumInputChannels();
    const int totalOut = getTotalNumOutputChannels();
    const int numSamples = buffer.getNumSamples();
    if (numSamples == 0 || totalIn == 0 || totalOut == 0)
        return;

    const int workCh = kRealOutputChannels;
    if (scratchA.getNumChannels() < workCh || scratchA.getNumSamples() < numSamples)
        scratchA.setSize(workCh, numSamples, false, true, true);
    if (scratchB.getNumChannels() < workCh || scratchB.getNumSamples() < numSamples)
        scratchB.setSize(workCh, numSamples, false, true, true);

    scratchA.clear();
    if (audioInputsEnabled)
    {
        for (int ch = 0; ch < workCh; ++ch)
            scratchA.copyFrom(ch, 0, buffer, ch % totalIn, 0, numSamples);
    }

    const juce::ScopedLock sl(graphLock);
    for (auto& node : nodes)
    {
        if (node == nullptr || node->bypassed)
            continue;

        if (node->type == NodeType::AtmosSpatial3D)
        {
            renderAtmos3DBuffer(scratchA, numSamples);
        }
        else if (node->type == NodeType::HostedVst3 && node->vst3Instance != nullptr)
        {
            const int instIn = juce::jmax(1, node->vst3Instance->getTotalNumInputChannels());
            const int instOut = juce::jmax(1, node->vst3Instance->getTotalNumOutputChannels());
            const int procCh = juce::jmax(instIn, instOut);

            juce::AudioBuffer<float> nodeBuf(procCh, numSamples);
            nodeBuf.clear();
            for (int c = 0; c < procCh; ++c)
                nodeBuf.copyFrom(c, 0, scratchA, c % workCh, 0, numSamples);

            scratchMidi = midi;
            node->vst3Instance->processBlock(nodeBuf, scratchMidi);

            for (int c = 0; c < workCh; ++c)
                scratchA.copyFrom(c, 0, nodeBuf, c % procCh, 0, numSamples);
        }
    }

    buffer.clear();
    const int activeOutsLimit = juce::jlimit(2, graphAudioOutsCount, kRealOutputChannels);

    for (int ch = 0; ch < totalOut; ++ch)
    {
        float peak = 0.0f;
        if (audioOutputsEnabled && ch < activeOutsLimit)
        {
            const int srcCh = ch % workCh;
            buffer.copyFrom(ch, 0, scratchA, srcCh, 0, numSamples);
            peak = buffer.getMagnitude(ch, 0, numSamples);
        }
        if (ch < kRealOutputChannels)
            outputPeaks[static_cast<size_t>(ch)].store(peak);
    }
}

juce::AudioProcessorEditor* AeroSphereElementGraph16Processor::createEditor()
{
    return new AeroSphereElementGraph16Editor(*this);
}

void AeroSphereElementGraph16Processor::getStateInformation(juce::MemoryBlock& destData)
{
    auto state = apvts.copyState();
    state.setProperty("graphName", graphName, nullptr);
    state.setProperty("graphAudioIns", graphAudioInsCount, nullptr);
    state.setProperty("graphAudioOuts", graphAudioOutsCount, nullptr);
    state.setProperty("vst3Paths", customVst3Paths.joinIntoString(";"), nullptr);
    std::unique_ptr<juce::XmlElement> xml(state.createXml());
    copyXmlToBinary(*xml, destData);
}

void AeroSphereElementGraph16Processor::setStateInformation(const void* data, int sizeInBytes)
{
    std::unique_ptr<juce::XmlElement> xmlState(getXmlFromBinary(data, sizeInBytes));
    if (xmlState != nullptr && xmlState->hasTagName(apvts.state.getType()))
    {
        auto vt = juce::ValueTree::fromXml(*xmlState);
        graphName = vt.getProperty("graphName", "Graph 1").toString();
        graphAudioInsCount = static_cast<int>(vt.getProperty("graphAudioIns", 16));
        graphAudioOutsCount = static_cast<int>(vt.getProperty("graphAudioOuts", 16));
        const auto pathsStr = vt.getProperty("vst3Paths", "").toString();
        if (pathsStr.isNotEmpty())
            customVst3Paths = juce::StringArray::fromTokens(pathsStr, ";", "");
        apvts.replaceState(vt);
    }
}

juce::AudioProcessor* JUCE_CALLTYPE createPluginFilter()
{
    return new AeroSphereElementGraph16Processor();
}
