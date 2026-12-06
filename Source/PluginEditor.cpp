#include "PluginEditor.h"
#include <map>

AeroSphereElementGraph16Editor::AeroSphereElementGraph16Editor(AeroSphereElementGraph16Processor& p)
    : AudioProcessorEditor(&p), audioProcessor(p)
{
    audioProcessor.scanSystemVst3Plugins();

    renderModeBox.addItem("Single", 1);
    renderModeBox.addItem("Dual", 2);
    renderModeBox.setSelectedId(1, juce::dontSendNotification);
    addAndMakeVisible(renderModeBox);

    velCurveBox.addItem("Linear", 1);
    velCurveBox.addItem("Exp", 2);
    velCurveBox.setSelectedId(1, juce::dontSendNotification);
    addAndMakeVisible(velCurveBox);

    midiChanBox.addItem("Omni", 1);
    for (int ch = 1; ch <= 16; ++ch)
        midiChanBox.addItem(juce::String(ch), ch + 1);
    midiChanBox.setSelectedId(1, juce::dontSendNotification);
    addAndMakeVisible(midiChanBox);

    programBox.addItem("None", 1);
    programBox.setSelectedId(1, juce::dontSendNotification);
    addAndMakeVisible(programBox);

    addAndMakeVisible(mapHotKeyBtn);
    addAndMakeVisible(clearHotKeyBtn);

    subAudioInBtn.onClick = [this]
    {
        audioProcessor.graphAudioInsCount = juce::jmax(2, audioProcessor.graphAudioInsCount - 1);
        repaint();
    };
    addAudioInBtn.onClick = [this]
    {
        audioProcessor.graphAudioInsCount = juce::jmin(16, audioProcessor.graphAudioInsCount + 1);
        repaint();
    };
    subAudioOutBtn.onClick = [this]
    {
        audioProcessor.graphAudioOutsCount = juce::jmax(2, audioProcessor.graphAudioOutsCount - 1);
        repaint();
    };
    addAudioOutBtn.onClick = [this]
    {
        audioProcessor.graphAudioOutsCount = juce::jmin(16, audioProcessor.graphAudioOutsCount + 1);
        repaint();
    };
    subMidiInBtn.onClick = [this]
    {
        audioProcessor.graphMidiInsCount = juce::jmax(0, audioProcessor.graphMidiInsCount - 1);
        repaint();
    };
    addMidiInBtn.onClick = [this]
    {
        audioProcessor.graphMidiInsCount = juce::jmin(16, audioProcessor.graphMidiInsCount + 1);
        repaint();
    };
    subMidiOutBtn.onClick = [this]
    {
        audioProcessor.graphMidiOutsCount = juce::jmax(0, audioProcessor.graphMidiOutsCount - 1);
        repaint();
    };
    addMidiOutBtn.onClick = [this]
    {
        audioProcessor.graphMidiOutsCount = juce::jmin(16, audioProcessor.graphMidiOutsCount + 1);
        repaint();
    };

    for (auto* b : { &subAudioInBtn, &addAudioInBtn, &subAudioOutBtn, &addAudioOutBtn,
                     &subMidiInBtn, &addMidiInBtn, &subMidiOutBtn, &addMidiOutBtn })
        addAndMakeVisible(b);

    viewBtn.onClick = [this] { audioProcessor.gatherNodesLayout(); repaint(); };
    addAndMakeVisible(viewBtn);

    vstPathBtn.onClick = [this] { openVst3PathManagerDialog(); };
    addAndMakeVisible(vstPathBtn);

    setSize(980, 540);
    startTimerHz(24);
}

void AeroSphereElementGraph16Editor::timerCallback()
{
    repaint();
}

juce::Rectangle<int> AeroSphereElementGraph16Editor::getCanvasBounds() const
{
    return juce::Rectangle<int>(215, 58, getWidth() - 227, getHeight() - 102);
}

juce::Rectangle<int> AeroSphereElementGraph16Editor::getNodeBounds(const AeroSphereElementGraph16Processor::GraphNode& n) const
{
    const auto canvas = getCanvasBounds();
    const int w = 138;
    const int h = 62;
    const int cx = canvas.getX() + static_cast<int>(n.posX * static_cast<float>(canvas.getWidth())) - w / 2;
    const int cy = canvas.getY() + static_cast<int>(n.posY * static_cast<float>(canvas.getHeight())) - h / 2;
    return juce::Rectangle<int>(cx, cy, w, h);
}

void AeroSphereElementGraph16Editor::openVst3PathManagerDialog()
{
    struct PathPanel final : public juce::Component
    {
        AeroSphereElementGraph16Processor& proc;
        juce::TextEditor pathEditor;
        juce::TextButton browseFolderBtn { "Browse Folder..." };
        juce::TextButton addPathBtn { "Add Path & Scan" };
        juce::TextButton rescanBtn { "Rescan All VST3" };
        juce::TextEditor listBox;
        std::unique_ptr<juce::FileChooser> folderChooser;

        explicit PathPanel(AeroSphereElementGraph16Processor& p) : proc(p)
        {
            addAndMakeVisible(pathEditor);
            addAndMakeVisible(browseFolderBtn);
            addAndMakeVisible(addPathBtn);
            addAndMakeVisible(rescanBtn);

            listBox.setMultiLine(true);
            listBox.setReadOnly(true);
            listBox.setScrollbarsShown(true);
            addAndMakeVisible(listBox);

            const auto currentPaths = proc.getVst3SearchPaths();
            if (currentPaths.size() > 0)
                pathEditor.setText(currentPaths[0]);

            browseFolderBtn.onClick = [this]
            {
                folderChooser = std::make_unique<juce::FileChooser>(
                    "Select VST3 Folder",
                    juce::File("C:\\Program Files\\Common Files\\VST3"));
                auto flags = juce::FileBrowserComponent::openMode | juce::FileBrowserComponent::canSelectDirectories;
                folderChooser->launchAsync(flags, [this](const juce::FileChooser& fc)
                {
                    const auto dir = fc.getResult();
                    if (dir.exists())
                    {
                        pathEditor.setText(dir.getFullPathName());
                        proc.addCustomVst3Path(dir.getFullPathName());
                        proc.scanSystemVst3Plugins();
                        refreshList();
                    }
                });
            };

            addPathBtn.onClick = [this]
            {
                if (pathEditor.getText().trim().isNotEmpty())
                {
                    proc.addCustomVst3Path(pathEditor.getText());
                    proc.scanSystemVst3Plugins();
                    refreshList();
                }
            };

            rescanBtn.onClick = [this]
            {
                proc.scanSystemVst3Plugins();
                refreshList();
            };

            refreshList();
            setSize(520, 320);
        }

        void refreshList()
        {
            juce::String txt;
            txt << "=== Active VST3 Search Paths ===\n";
            for (const auto& p : proc.getVst3SearchPaths())
                txt << "  • " << p << "\n";

            txt << "\n=== Found VST3 Plugins (" << proc.getScannedVst3List().size() << ") ===\n";
            for (int i = 0; i < proc.getScannedVst3List().size(); ++i)
            {
                const auto* d = proc.getScannedVst3List().getUnchecked(i);
                if (d != nullptr)
                    txt << "  [" << d->manufacturerName << "] " << d->name << " (" << d->fileOrIdentifier << ")\n";
            }
            listBox.setText(txt, false);
        }

        void resized() override
        {
            auto b = getLocalBounds().reduced(12);
            auto topRow = b.removeFromTop(26);
            pathEditor.setBounds(topRow.removeFromLeft(b.getWidth() - 120));
            topRow.removeFromLeft(6);
            browseFolderBtn.setBounds(topRow);

            b.removeFromTop(8);
            auto btnRow = b.removeFromTop(26);
            addPathBtn.setBounds(btnRow.removeFromLeft(140));
            btnRow.removeFromLeft(8);
            rescanBtn.setBounds(btnRow.removeFromLeft(140));

            b.removeFromTop(10);
            listBox.setBounds(b);
        }
    };

    juce::DialogWindow::LaunchOptions opts;
    auto* panel = new PathPanel(audioProcessor);
    opts.content.setOwned(panel);
    opts.dialogTitle = "VST3 Plugin Paths & Scanner";
    opts.componentToCentreAround = this;
    opts.dialogBackgroundColour = juce::Colour(0xff232323);
    opts.useNativeTitleBar = true;
    opts.resizable = true;
    pathDialog.reset(opts.launchAsync());
}

void AeroSphereElementGraph16Editor::openGraphContextMenu(juce::Point<int> screenPos)
{
    juce::PopupMenu menu;
    menu.addSectionHeader("Graph I/O");

    juce::PopupMenu::Item itemAIn("Audio Inputs");
    itemAIn.setTicked(audioProcessor.audioInputsEnabled);
    itemAIn.setAction([this] { audioProcessor.audioInputsEnabled = !audioProcessor.audioInputsEnabled; repaint(); });
    menu.addItem(itemAIn);

    juce::PopupMenu::Item itemAOut("Audio Outputs");
    itemAOut.setTicked(audioProcessor.audioOutputsEnabled);
    itemAOut.setAction([this] { audioProcessor.audioOutputsEnabled = !audioProcessor.audioOutputsEnabled; repaint(); });
    menu.addItem(itemAOut);

    juce::PopupMenu::Item itemMIn("MIDI Input");
    itemMIn.setTicked(audioProcessor.midiInputEnabled);
    itemMIn.setAction([this] { audioProcessor.midiInputEnabled = !audioProcessor.midiInputEnabled; repaint(); });
    menu.addItem(itemMIn);

    juce::PopupMenu::Item itemMOut("MIDI Output");
    itemMOut.setTicked(audioProcessor.midiOutputEnabled);
    itemMOut.setAction([this] { audioProcessor.midiOutputEnabled = !audioProcessor.midiOutputEnabled; repaint(); });
    menu.addItem(itemMOut);


    menu.addSeparator();
    menu.addItem("Change orientation...", [this] { audioProcessor.gatherNodesLayout(); repaint(); });
    menu.addItem("Gather nodes...", [this] { audioProcessor.gatherNodesLayout(); repaint(); });
    menu.addItem("Auto-route 16-Ch chain", [this] { audioProcessor.autoRouteGraph(); repaint(); });
    menu.addItem("Configure VST3 Paths...", [this] { openVst3PathManagerDialog(); });

    menu.addSeparator();
    menu.addSectionHeader("Plugins");

    menu.addItem("Atmos 16-Out Dome (AeroSphere)", [this]
    {
        audioProcessor.addAtmosSpatialNodeToGraph(0.50f, 0.52f);
        audioProcessor.autoRouteGraph();
        repaint();
    });

    menu.addItem("Load .vst3 File from Path...", [this]
    {
        const auto defaultDir = audioProcessor.getVst3SearchPaths().size() > 0
            ? juce::File(audioProcessor.getVst3SearchPaths()[0])
            : juce::File("C:\\Program Files\\Common Files\\VST3");

        fileChooser = std::make_unique<juce::FileChooser>("Select VST3 Plugin", defaultDir, "*.vst3");
        auto flags = juce::FileBrowserComponent::openMode | juce::FileBrowserComponent::canSelectFiles;
        fileChooser->launchAsync(flags, [this](const juce::FileChooser& fc)
        {
            const auto f = fc.getResult();
            if (!f.exists()) return;
            juce::String err;
            if (!audioProcessor.addVst3FileToGraph(f, 0.50f, 0.55f, err))
                juce::AlertWindow::showMessageBoxAsync(juce::MessageBoxIconType::WarningIcon, "VST3 Load Error", err);
            audioProcessor.autoRouteGraph();
            repaint();
        });
    });

    const auto& scanned = audioProcessor.getScannedVst3List();
    if (!scanned.isEmpty())
    {
        std::map<juce::String, juce::PopupMenu> byVendor;
        for (int i = 0; i < scanned.size(); ++i)
        {
            const auto* d = scanned.getUnchecked(i);
            if (d == nullptr) continue;
            const juce::String vName = d->manufacturerName.isNotEmpty() ? d->manufacturerName : "VST3";
            const juce::PluginDescription descCopy = *d;
            byVendor[vName].addItem(d->name, [this, descCopy]
            {
                juce::String err;
                if (!audioProcessor.addVst3NodeToGraph(descCopy, 0.50f, 0.55f, err))
                    juce::AlertWindow::showMessageBoxAsync(juce::MessageBoxIconType::WarningIcon, "VST3 Load Error", err);
                audioProcessor.autoRouteGraph();
                repaint();
            });
        }

        for (auto& kv : byVendor)
            menu.addSubMenu(kv.first, kv.second);
    }

    menu.showMenuAsync(juce::PopupMenu::Options().withTargetScreenArea(juce::Rectangle<int>(screenPos.x, screenPos.y, 1, 1)));

}

void AeroSphereElementGraph16Editor::mouseDown(const juce::MouseEvent& e)
{
    if (e.mods.isRightButtonDown())
    {
        openGraphContextMenu(localPointToGlobal(e.getPosition()));
        return;
    }

    const juce::ScopedLock sl(audioProcessor.graphLock);
    for (auto it = audioProcessor.nodes.rbegin(); it != audioProcessor.nodes.rend(); ++it)
    {
        if (*it == nullptr) continue;
        const auto nb = getNodeBounds(**it);
        if (nb.contains(e.getPosition()))
        {
            draggedNodeId = (*it)->id;
            return;
        }
    }
}

void AeroSphereElementGraph16Editor::mouseDoubleClick(const juce::MouseEvent& e)
{
    const juce::ScopedLock sl(audioProcessor.graphLock);
    for (auto it = audioProcessor.nodes.rbegin(); it != audioProcessor.nodes.rend(); ++it)
    {
        if (*it == nullptr) continue;
        const auto nb = getNodeBounds(**it);
        if (nb.contains(e.getPosition()))
        {
            if ((*it)->type == AeroSphereElementGraph16Processor::NodeType::HostedVst3)
                audioProcessor.openVst3EditorWindow((*it)->id);
            return;
        }
    }
}

void AeroSphereElementGraph16Editor::mouseDrag(const juce::MouseEvent& e)
{
    if (draggedNodeId < 0) return;
    const auto canvas = getCanvasBounds();
    const float nx = juce::jlimit(0.08f, 0.92f,
        static_cast<float>(e.getPosition().x - canvas.getX()) / static_cast<float>(juce::jmax(1, canvas.getWidth())));
    const float ny = juce::jlimit(0.10f, 0.90f,
        static_cast<float>(e.getPosition().y - canvas.getY()) / static_cast<float>(juce::jmax(1, canvas.getHeight())));

    const juce::ScopedLock sl(audioProcessor.graphLock);
    for (auto& n : audioProcessor.nodes)
    {
        if (n != nullptr && n->id == draggedNodeId)
        {
            n->posX = nx;
            n->posY = ny;
            break;
        }
    }
    repaint();
}

void AeroSphereElementGraph16Editor::mouseUp(const juce::MouseEvent&)
{
    draggedNodeId = -1;
}

void AeroSphereElementGraph16Editor::paint(juce::Graphics& g)
{
    g.fillAll(juce::Colour(0xff232323));

    // Top Transport & Graph Header Bar
    g.setColour(juce::Colour(0xff2c2c2c));
    g.fillRect(0, 0, getWidth(), 34);
    g.setColour(juce::Colour(0xff424242));
    g.drawHorizontalLine(34, 0.0f, static_cast<float>(getWidth()));

    g.setColour(juce::Colours::lightgrey);
    g.setFont(juce::Font(juce::FontOptions(11.0f).withStyle("Bold")));
    g.drawText("EXT   120.00   TAP   4 / 4", 12, 0, 180, 34, juce::Justification::centredLeft);
    g.drawText("1   1   1", 390, 0, 90, 34, juce::Justification::centred);

    // Left Graph Inspector Panel
    g.setColour(juce::Colour(0xff1e1e1e));
    g.fillRect(0, 35, 212, getHeight() - 35);
    g.setColour(juce::Colour(0xff3a3a3a));
    g.drawVerticalLine(212, 35.0f, static_cast<float>(getHeight()));

    g.setColour(juce::Colours::lightgrey);
    g.setFont(juce::Font(juce::FontOptions(10.5f).withStyle("Bold")));
    g.drawText("GRAPH", 10, 44, 180, 18, juce::Justification::centredLeft);

    const char* propLabels[] = { "Name", "Rendering Mode", "Velocity Curve", "MIDI Channel", "MIDI Program", "HotKey" };
    for (int i = 0; i < 6; ++i)
        g.drawText(propLabels[i], 8, 74 + i * 28, 86, 20, juce::Justification::centredLeft);

    g.setColour(juce::Colour(0xff2d2d2d));
    g.fillRect(96, 74, 108, 20);
    g.setColour(juce::Colours::white);
    g.setFont(juce::Font(juce::FontOptions(11.0f)));
    g.drawText(audioProcessor.graphName, 102, 74, 96, 20, juce::Justification::centredLeft);

    const char* ioLabels[] = { "Audio Ins", "Audio Outs", "MIDI Ins", "MIDI Outs" };
    const int ioVals[] = {
        audioProcessor.graphAudioInsCount,
        audioProcessor.graphAudioOutsCount,
        audioProcessor.graphMidiInsCount,
        audioProcessor.graphMidiOutsCount
    };
    g.setFont(juce::Font(juce::FontOptions(10.5f).withStyle("Bold")));
    for (int i = 0; i < 4; ++i)
    {
        const int y = 248 + i * 26;
        g.drawText(ioLabels[i], 8, y, 76, 20, juce::Justification::centredLeft);
        g.setColour(juce::Colour(0xff141414));
        g.fillRect(88, y, 54, 20);
        g.setColour(juce::Colours::white);
        g.drawText(juce::String(ioVals[i]), 88, y, 54, 20, juce::Justification::centred);
        g.setColour(juce::Colours::lightgrey);
    }

    // Graph Canvas Area
    const auto canvas = getCanvasBounds();
    g.setColour(juce::Colour(0xff2a2a2a));
    g.fillRect(canvas);
    g.setColour(juce::Colour(0xff3f3f3f));
    g.drawRect(canvas);

    g.setColour(juce::Colours::lightgrey);
    g.setFont(juce::Font(juce::FontOptions(11.5f).withStyle("Bold")));
    g.drawText(audioProcessor.graphName + "  |  16 Real Outputs Active  |  Right-Click for Graph I/O & VST3",
               canvas.getX() + 10, canvas.getY() + 6, canvas.getWidth() - 20, 20, juce::Justification::centredLeft);

    const juce::ScopedLock sl(audioProcessor.graphLock);

    // Draw patch cables
    for (const auto& c : audioProcessor.cables)
    {
        const AeroSphereElementGraph16Processor::GraphNode* src = nullptr;
        const AeroSphereElementGraph16Processor::GraphNode* dst = nullptr;
        for (const auto& n : audioProcessor.nodes)
        {
            if (n == nullptr) continue;
            if (n->id == c.srcNodeId) src = n.get();
            if (n->id == c.dstNodeId) dst = n.get();
        }
        if (src == nullptr || dst == nullptr) continue;

        const auto sb = getNodeBounds(*src);
        const auto db = getNodeBounds(*dst);
        const int srcPinVis = c.srcPin % 8;
        const int dstPinVis = c.dstPin % 8;
        const float x1 = static_cast<float>(sb.getX() + 14 + srcPinVis * 16);
        const float y1 = static_cast<float>(sb.getBottom());
        const float x2 = static_cast<float>(db.getX() + 14 + dstPinVis * 16);
        const float y2 = static_cast<float>(db.getY());

        juce::Path p;
        p.startNewSubPath(x1, y1);
        p.cubicTo(x1, y1 + 36.0f, x2, y2 - 36.0f, x2, y2);
        g.setColour(juce::Colour(0xff6ee7b7));
        g.strokePath(p, juce::PathStrokeType(1.8f));
    }

    // Draw nodes & pin dots
    for (const auto& n : audioProcessor.nodes)
    {
        if (n == nullptr) continue;
        const auto b = getNodeBounds(*n);

        g.setColour(n->type == AeroSphereElementGraph16Processor::NodeType::HostedVst3
                        ? juce::Colour(0xff9ca3af)
                        : juce::Colour(0xff8e8e8e));
        g.fillRoundedRectangle(b.toFloat(), 3.0f);
        g.setColour(juce::Colour(0xff4a4a4a));
        g.drawRoundedRectangle(b.toFloat(), 3.0f, 1.2f);

        g.setColour(juce::Colour(0xff181818));
        g.setFont(juce::Font(juce::FontOptions(11.0f).withStyle("Bold")));
        g.drawText(n->name, b.reduced(6, 12), juce::Justification::centredTop);

        g.setColour(juce::Colour(0xff2c2c2c));
        g.setFont(juce::Font(juce::FontOptions(9.5f)));
        g.drawText(n->type == AeroSphereElementGraph16Processor::NodeType::HostedVst3 ? "Dbl-Click UI" : n->vendor,
                   b.reduced(6, 28), juce::Justification::centredBottom);

        const int outPins = juce::jmin(8, juce::jmax(1, n->numAudioOuts));
        for (int pin = 0; pin < outPins; ++pin)
        {
            const float px = static_cast<float>(b.getX() + 14 + pin * 16);
            const float py = static_cast<float>(b.getBottom());
            g.setColour(juce::Colour(0xff4ade80));
            g.fillEllipse(px - 3.5f, py - 3.5f, 7.0f, 7.0f);
        }

        const int inPins = juce::jmin(8, juce::jmax(1, n->numAudioIns));
        for (int pin = 0; pin < inPins; ++pin)
        {
            const float px = static_cast<float>(b.getX() + 14 + pin * 16);
            const float py = static_cast<float>(b.getY());
            g.setColour(juce::Colour(0xff38bdf8));
            g.fillEllipse(px - 3.5f, py - 3.5f, 7.0f, 7.0f);
        }
    }

    // Bottom Real 16-Channel Output Meters Strip
    const int meterTop = canvas.getBottom() + 8;
    g.setColour(juce::Colour(0xff181818));
    g.fillRect(215, meterTop, getWidth() - 227, 28);
    g.setColour(juce::Colour(0xff3b3b3b));
    g.drawRect(215, meterTop, getWidth() - 227, 28);

    const int chW = (getWidth() - 243) / 16;
    for (int ch = 0; ch < 16; ++ch)
    {
        const float pk = juce::jlimit(0.0f, 1.0f, audioProcessor.getOutputPeak(ch));
        const int x = 223 + ch * chW;
        const int barW = juce::jmax(4, chW - 4);

        g.setColour(juce::Colour(0xff2c2c2c));
        g.fillRect(x, meterTop + 5, barW, 10);

        const int fillW = static_cast<int>(pk * static_cast<float>(barW));
        g.setColour(pk > 0.85f ? juce::Colour(0xfff87171) : juce::Colour(0xff4ade80));
        g.fillRect(x, meterTop + 5, fillW, 10);

        g.setColour(juce::Colours::lightgrey);
        g.setFont(juce::Font(juce::FontOptions(8.5f)));
        g.drawText(juce::String(ch + 1), x, meterTop + 16, barW, 10, juce::Justification::centred);
    }
}

void AeroSphereElementGraph16Editor::resized()
{
    renderModeBox.setBounds(96, 102, 108, 20);
    velCurveBox.setBounds(96, 130, 108, 20);
    midiChanBox.setBounds(96, 158, 108, 20);
    programBox.setBounds(96, 186, 108, 20);

    mapHotKeyBtn.setBounds(96, 214, 52, 20);
    clearHotKeyBtn.setBounds(152, 214, 52, 20);

    const int ioRows[] = { 248, 274, 300, 326 };
    juce::TextButton* minusBtns[] = { &subAudioInBtn, &subAudioOutBtn, &subMidiInBtn, &subMidiOutBtn };
    juce::TextButton* plusBtns[]  = { &addAudioInBtn, &addAudioOutBtn, &addMidiInBtn, &addMidiOutBtn };

    for (int i = 0; i < 4; ++i)
    {
        minusBtns[i]->setBounds(146, ioRows[i], 26, 20);
        plusBtns[i]->setBounds(176, ioRows[i], 26, 20);
    }

    viewBtn.setBounds(getWidth() - 56, 40, 44, 16);
    vstPathBtn.setBounds(getWidth() - 142, 40, 80, 16);
}
