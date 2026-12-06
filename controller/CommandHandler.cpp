#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <iomanip>
#include <iostream>
#include <future>
#include <limits>
#include <map>
#include <memory>
#include <set>
#include <thread>
#include <stdlib.h>
#include <stdio.h>
#include <errno.h>
#include <spawn.h>
#include <unistd.h>
#include <arpa/inet.h>
#include <sys/socket.h>
#include <sys/wait.h>

#include <mavlink.h>

#include <stdio.h>
#include <filesystem>
#include <fstream>
#include <sstream>
#include "CommandHandler.h"
#include "TunnelProtocol.h"
#include "TunnelProtocolLog.h"
#include "MonitoredProcess.h"
#include "formatString.h"
#include "jsonEscape.h"
#include "platformHelpers.h"
#include "log.h"
#include "channelizerTuner.h"
#include "MavlinkSystem.h"
#include "LogFileManager.h"
#include "TelemetryCache.h"
#include "BearingCalculator.h"
#include "PythonPulseMapper.h"
#include "timeHelpers.h"

// POSIX requires the application to declare this; glibc only does so under _GNU_SOURCE.
extern char **environ;

using namespace TunnelProtocol;

namespace {

// NaN and infinity are not valid JSON numbers.
std::string jsonNumber(double value, const char* format = "%.15g")
{
    return std::isfinite(value) ? formatString(format, value) : std::string("null");
}

} // namespace

CommandHandler::CommandHandler(MavlinkSystem* mavlink, TelemetryCache* telemetryCache, bool simulatorMode, const std::string& simulatorPreset, bool debugDetector, double simulatorSnrDb,
                               double simulatorTxBearingDeg, double simulatorInterfererSnrDb,
                               const std::string& simulatorAntenna, double simulatorPriPpm,
                               const SimulatorNoiseSource& simulatorNoiseSource, double detectorImpulseBlankFactor,
                               const SimulatorRateSwitch& simulatorRateSwitch)
    : _mavlink          (mavlink)
    , _telemetryCache   (telemetryCache)
    , _progress         ([mavlink](const OperationProgress_t& frame) { OperationProgress_t copy = frame; mavlink->sendTunnelMessage(&copy, sizeof(copy)); },
                         [](const std::string& line) { logDebug() << line; })
    , _dispatcher       (*this, *this, _progress, [mavlink](uint16_t status) { mavlink->setHeartbeatStatus(status); })
    , _homePath         (homeDir().c_str())
    , _simulatorMode    (simulatorMode)
    , _simulatorPreset  (simulatorPreset)
    , _simulatorSnrDb   (simulatorSnrDb)
    , _simulatorTxBearingDeg (simulatorTxBearingDeg)
    , _simulatorInterfererSnrDb (simulatorInterfererSnrDb)
    , _simulatorNoiseSource (simulatorNoiseSource)
    , _simulatorAntenna (simulatorAntenna)
    , _simulatorPriPpm  (simulatorPriPpm)
    , _debugDetector    (debugDetector)
    , _detectorImpulseBlankFactor (detectorImpulseBlankFactor)
    , _simulatorRateSwitch (simulatorRateSwitch)
{
    if (isRunningOnRPi()) {
        // When started at boot on the rPi the PATH environment variable may be minimal.
        // Because of this, the process fails to find the airspy_rx executable. So we need to explicitly specify
        // where the airspy executables are located. apt installs to /usr/bin, a source build to /usr/local/bin.
        for (const char* dir : {"/usr/bin/", "/usr/local/bin/"}) {
            if (access((std::string(dir) + "airspyhf_info").c_str(), X_OK) == 0
                || access((std::string(dir) + "airspy_info").c_str(), X_OK) == 0) {
                _airspyPath = dir;
                break;
            }
        }
        if (_airspyPath.empty()) {
            logDebug() << "CommandHandler::CommandHandler - Running on rPi. airspy tools not found in /usr/bin or /usr/local/bin";
        } else {
            logDebug() << "CommandHandler::CommandHandler - Running on rPi. airspy tools path:" << _airspyPath;
        }
    }

    _commandThread = std::thread(&CommandHandler::_commandThreadMain, this);

    using namespace std::placeholders;
    _mavlink->subscribeToMessage(MAVLINK_MSG_ID_TUNNEL, std::bind(&CommandHandler::_handleTunnelMessage, this, _1));
}

CommandHandler::~CommandHandler()
{
    {
        std::lock_guard<std::mutex> lock(_commandQueueMutex);
        _commandThreadExit = true;
    }
    _commandQueueCv.notify_one();
    if (_commandThread.joinable()) {
        _commandThread.join();
    }
}

void CommandHandler::_sendCommandAck(const AckInfo_t& ack)
{
    AckInfo_t copy = ack;
    _mavlink->sendTunnelMessage(&copy, sizeof(copy));
}

void CommandHandler::debug(const std::string& message) { logDebug() << message; }
void CommandHandler::info(const std::string& message)  { logDebug()  << message; }
void CommandHandler::error(const std::string& message) { logError() << message; }

std::string CommandHandler::detectionLogDir()
{
    return LogFileManager::instance()->logDir(LogFileManager::DETECTORS);
}

std::string CommandHandler::airspyStatus()
{
    return _simulatorMode ? "" : _checkForAirSpy();
}

bool CommandHandler::_stopDetectionAndWait()
{
    // Rotation-owned teardown: the caller reports it through _rotationProgress.
    _rotationTeardown = true;
    _dispatcher.stopDetection();
    _rotationTeardown = false;
    return _dispatcher.detection().waitWhile(DetectionCoordinator::State::Stopping, std::chrono::seconds(15));
}

void CommandHandler::_trackProcess(std::shared_ptr<MonitoredProcess> process)
{
    _processes.push_back(process);
    if (_rotationProgress.active()) {
        _rotationProgress.processStarted(process->name());
    } else {
        _progress.update(static_cast<uint32_t>(_processes.size()), process->name());
    }
}

void CommandHandler::_startDetector(LogFileManager* logFileManager, const TunnelProtocol::TagInfo_t& tagInfo, bool secondaryChannel)
{
    std::string commandStr  = formatString("%s/repos/uavrt_detection/uavrt_detection %s",
                                _homePath,
                                _tagDatabase.detectorConfigFileName(tagInfo, secondaryChannel).c_str());
    std::string logStem     = formatString("detector_%d", tagInfo.id + (secondaryChannel ? 1 : 0));
    std::string logPath     = logFileManager->filename(LogFileManager::DETECTORS, logStem.c_str(), "log");

    auto detectorProc = std::make_shared<MonitoredProcess>(
                                                _mavlink,
                                                "uavrt_detection",
                                                commandStr.c_str(),
                                                logPath.c_str(),
                                                MonitoredProcess::NoPipe,
                                                nullptr);
    detectorProc->start();
    _trackProcess(detectorProc);
}

void CommandHandler::_startPythonDetector(LogFileManager* logFileManager, const TunnelProtocol::TagInfo_t& tagInfo, bool secondaryChannel, bool isHFMode, double detectionMargin, double confidenceRatio, bool debugDetector, bool dumpSpectrogram, int controlPort)
{
    int     secondaryChannelIncrement   = secondaryChannel ? 1 : 0;
    int     tagId                       = tagInfo.id + secondaryChannelIncrement;
    int     portData                    = TagDatabase::detectorDataPort(tagInfo, isHFMode, secondaryChannel);
    int     sampleRate                  = isHFMode ? 3840 : 3750;
    _detectorSampleRate                 = sampleRate;
    double  tip                         = tagInfo.intra_pulse1_msecs / 1000.0;
    double  tp                          = tagInfo.pulse_width_msecs / 1000.0;
    double  centerFreqMhz              = double(tagInfo.channelizer_channel_center_frequency_hz) / 1000000.0;

    std::string repoDir     = formatString("%s/repos/MavlinkTagController2", _homePath);
    std::string venvPython  = formatString("%s/.venv/bin/python3", repoDir.c_str());
    std::string pythonCmd   = (access(venvPython.c_str(), X_OK) == 0) ? venvPython : std::string("python3");

    std::string commandStr  = formatString("\"%s\" -u \"%s/detector/pulse_detector.py\""
                                           " --tp %f --tip %f --fs %d --port %d"
                                           " --tag-id %d --freq %u --pulse-port %d"
                                           " --center-freq %f --pf %f"
                                           " --detection-margin %f --confidence-ratio %f"
                                           " --k %u",
                                pythonCmd.c_str(),
                                repoDir.c_str(),
                                tp, tip, sampleRate, portData,
                                tagId, tagInfo.frequency_hz, kPulseUdpPort,
                                centerFreqMhz, tagInfo.false_alarm_probability,
                                detectionMargin, confidenceRatio,
                                tagInfo.k);   // validated in _handleTag
    if (_debugDetector || debugDetector) {
        commandStr += " --debug";
    }
    if (_detectorImpulseBlankFactor > 0.0) {
        commandStr += formatString(" --impulse-blank-factor %f", _detectorImpulseBlankFactor);
    }
    if (controlPort > 0) {
        commandStr += formatString(" --control-port %d", controlPort);
    }

    // Always pass the log directory so the detector can write to it
    std::string detectorLogDir = logFileManager->logDir(LogFileManager::DETECTORS);
    if (!detectorLogDir.empty()) {
        commandStr += formatString(" --log-dir \"%s\"", detectorLogDir.c_str());
    }

    if (dumpSpectrogram && !detectorLogDir.empty()) {
        commandStr += " --dump-spectrogram";
    }

    // If the tag has a secondary PRI, pass it as --tip-secondary so the
    // detector runs multi-hypothesis rate-switch detection in a single process
    // instead of requiring a separate detector process for the second rate.
    if (tagInfo.intra_pulse2_msecs != 0) {
        double tipSecondary = tagInfo.intra_pulse2_msecs / 1000.0;
        commandStr += formatString(" --tip-secondary %f", tipSecondary);
    }

    std::string logStem = formatString("py_detector_%d", tagId);
    std::string logPath = logFileManager->filename(LogFileManager::DETECTORS, logStem.c_str(), "log");

    logDebug() << "Starting Python pulse detector:" << commandStr;

    std::string procName = formatString("pulse_detector_%d", tagId);
    auto detectorProc = std::make_shared<MonitoredProcess>(
                                                _mavlink,
                                                procName.c_str(),
                                                commandStr.c_str(),
                                                logPath.c_str(),
                                                MonitoredProcess::NoPipe,
                                                nullptr,
                                                false,
                                                [this, tagId](int exitCode) {
                                                    _handleDetectorProcessFailure(tagId, exitCode);
                                                });
    detectorProc->start();
    _trackProcess(detectorProc);
}

// session.json: the GCS request as received plus the rates/thresholds the
// detectors were actually launched with. Consumed by analyzer/flight_checks.py.
bool CommandHandler::_writeSessionInfo(const StartDetectionInfo_t& startDetection, AirSpyDeviceType deviceType, bool isHFMode)
{
    auto logFileManager = LogFileManager::instance();
    std::string path = logFileManager->filename(LogFileManager::DETECTORS, "session", "json");

    FILE* fp = fopen(path.c_str(), "w");
    if (fp == NULL) {
        logError() << "_writeSessionInfo fopen failed" << path << "-" << strerror(errno);
        return false;
    }

    const char* sdr = deviceType == AirSpyDeviceType::HF ? "airspyhf"
                    : deviceType == AirSpyDeviceType::MINI ? "airspy_mini"
                    : deviceType == AirSpyDeviceType::SIMULATOR ? "simulator" : "none";
    const int sampleRate = isHFMode ? 3840 : 3750;
    const double detectionMargin = startDetection.detection_margin > 0 ? startDetection.detection_margin : kDefaultDetectionMargin;
    const double confidenceRatio = startDetection.confidence_ratio > 0 ? startDetection.confidence_ratio : 1.3;

    fprintf(fp, "{\n");
    fprintf(fp, "  \"detection_mode\": \"python\",\n");
    fprintf(fp, "  \"sdr\": \"%s\",\n", sdr);
    fprintf(fp, "  \"radio_center_frequency_hz\": %u,\n", startDetection.radio_center_frequency_hz);
    fprintf(fp, "  \"gain\": %u,\n", startDetection.gain);
    fprintf(fp, "  \"detector_sample_rate_sps\": %d,\n", sampleRate);
    fprintf(fp, "  \"detection_margin_requested\": %s,\n", jsonNumber(startDetection.detection_margin).c_str());
    fprintf(fp, "  \"detection_margin\": %s,\n", jsonNumber(detectionMargin).c_str());
    fprintf(fp, "  \"confidence_ratio_requested\": %s,\n", jsonNumber(startDetection.confidence_ratio).c_str());
    fprintf(fp, "  \"confidence_ratio\": %s,\n", jsonNumber(confidenceRatio).c_str());
    fprintf(fp, "  \"debug_detector\": %s,\n", startDetection.debug_detector ? "true" : "false");
    fprintf(fp, "  \"dump_spectrogram\": %s,\n", startDetection.dump_spectrogram ? "true" : "false");
    {
        std::lock_guard<std::mutex> lock(_rotationMutex);
        if (_inRotation) {
            fprintf(fp, "  \"collection\": {\n");
            fprintf(fp, "    \"collection_id\": %u,\n", _collectionCoordinator.collectionId());
            fprintf(fp, "    \"n_slices\": %u,\n", _collectionNSlices);
            fprintf(fp, "    \"antenna_id\": %u,\n", _antennaId);
            fprintf(fp, "    \"antenna\": \"%s\"\n", AntennaPatterns::byId(_antennaId).name);
            fprintf(fp, "  },\n");
        }
    }
    fprintf(fp, "  \"tags\": [\n");

    bool first = true;
    for (const TagInfo_t& tag : _tagDatabase) {
        fprintf(fp, "%s    {\n", first ? "" : ",\n");
        first = false;
        fprintf(fp, "      \"id\": %u,\n", tag.id);
        fprintf(fp, "      \"name\": \"%s\",\n", jsonEscape(wireText(tag.name)).c_str());
        fprintf(fp, "      \"rate1_name\": \"%s\",\n", jsonEscape(wireText(tag.rate1_name)).c_str());
        fprintf(fp, "      \"rate2_name\": \"%s\",\n", jsonEscape(wireText(tag.rate2_name)).c_str());
        fprintf(fp, "      \"frequency_hz\": %u,\n", tag.frequency_hz);
        fprintf(fp, "      \"pulse_width_msecs\": %u,\n", tag.pulse_width_msecs);
        fprintf(fp, "      \"intra_pulse1_msecs\": %u,\n", tag.intra_pulse1_msecs);
        fprintf(fp, "      \"intra_pulse2_msecs\": %u,\n", tag.intra_pulse2_msecs);
        fprintf(fp, "      \"intra_pulse_uncertainty_msecs\": %u,\n", tag.intra_pulse_uncertainty_msecs);
        fprintf(fp, "      \"intra_pulse_jitter_msecs\": %u,\n", tag.intra_pulse_jitter_msecs);
        fprintf(fp, "      \"k\": %u,\n", tag.k);
        fprintf(fp, "      \"false_alarm_probability\": %s,\n", jsonNumber(tag.false_alarm_probability).c_str());
        fprintf(fp, "      \"channelizer_channel_number\": %u,\n", tag.channelizer_channel_number);
        fprintf(fp, "      \"channelizer_channel_center_frequency_hz\": %u,\n", tag.channelizer_channel_center_frequency_hz);
        fprintf(fp, "      \"ip1_mu\": %s,\n", jsonNumber(tag.ip1_mu).c_str());
        fprintf(fp, "      \"ip1_sigma\": %s,\n", jsonNumber(tag.ip1_sigma).c_str());
        fprintf(fp, "      \"ip2_mu\": %s,\n", jsonNumber(tag.ip2_mu).c_str());
        fprintf(fp, "      \"ip2_sigma\": %s\n", jsonNumber(tag.ip2_sigma).c_str());
        fprintf(fp, "    }");
    }
    fprintf(fp, "\n  ]\n}\n");
    const bool writeError = ferror(fp) != 0;
    const bool closeError = fclose(fp) != 0;
    if (writeError || closeError) {
        logError() << "_writeSessionInfo write failed" << path << "-" << strerror(errno);
        return false;
    }

    std::ifstream in(path);
    std::stringstream contents;
    contents << in.rdbuf();
    logDebug() << "SESSION INFO:" << path;
    logDebug() << contents.str();
    return true;
}

// SDR receiver + decimator/channelizer, shared by detection and IQ recording.
void CommandHandler::_startSdrFrontEnd(LogFileManager* logFileManager, AirSpyDeviceType deviceType, uint32_t radioCenterFrequencyHz, uint32_t gain)
{
    std::string commandStr;
    std::string logPath;
    std::string airspyChannelizeDir;
    std::string airspyChannelizeProcessName;
    std::string airspyChannelizeExecutable;
    std::string airspyReceiverProcessName;
    const double centerFrequencyMhz = (double)radioCenterFrequencyHz / 1000000.0;
    _sdrStopAnnounced = false;

    std::string sdrPathStatus;
    if (deviceType == AirSpyDeviceType::SIMULATOR) {
        // Simulator Pipeline: iq_simulator.py --(ZMQ)--> airspyhf_decimator -> UDP 10000/10001 -> detectors
        // The simulator generates IQ at 768 kHz on ZMQ PUB, identical to airspyhf_zeromq_rx.
        // Tags are generated at DC (freq_offset_hz=0), so the decimator uses --shift-khz 0.
        sdrPathStatus = _sdrPathStatusText(deviceType, centerFrequencyMhz);

        if (_simulatorPreset == "external") {
            // --simulator external: another program publishes the IQ on the same ZMQ
            // port in the same format, so iq_simulator.py is not started. Everything
            // downstream is unchanged. The decimator logs IQ_STALL if nothing arrives.
            const char* waiting = "Waiting for external IQ on tcp://127.0.0.1:5555";  // fits one 50-byte STATUSTEXT
            logDebug() << "SDR front end -" << waiting << "(iq_simulator.py not started)";
            _mavlink->sendStatusText(sdrPathStatus.c_str(), MAV_SEVERITY_INFO);
            _mavlink->sendStatusText(waiting, MAV_SEVERITY_INFO);
        } else {
            commandStr = _simulatorCommand(radioCenterFrequencyHz);
            logDebug() << "SDR front end - using IQ Simulator stream source";
            logDebug() << "  command:" << commandStr;

            _mavlink->sendStatusText(sdrPathStatus.c_str(), MAV_SEVERITY_INFO);

            logPath = logFileManager->filename(LogFileManager::DETECTORS, "iq_simulator", "log");
            auto simProc = std::make_shared<MonitoredProcess>(
                                                    _mavlink,
                                                    "iq_simulator",
                                                    commandStr.c_str(),
                                                    logPath.c_str(),
                                                    MonitoredProcess::NoPipe,
                                                    nullptr);
            simProc->start();
            _trackProcess(simProc);
        }

        // Start airspyhf_decimator (subscribes to ZMQ, decimates by 200 to get 3840 Hz)
        // --shift-khz 0 because the simulator generates tags at DC (no hardware DC spur to avoid)
        commandStr = formatString("%s/repos/MavlinkTagController2/build/decimator/airspyhf_decimator --input-rate 768000 --shift-khz 0 --ports 10000,10001",
                            _homePath);
        logPath = logFileManager->filename(LogFileManager::DETECTORS, "airspyhf_decimator", "log");
        auto decimatorProc = std::make_shared<MonitoredProcess>(
                                                _mavlink,
                                                "airspyhf_decimator",
                                                commandStr.c_str(),
                                                logPath.c_str(),
                                                MonitoredProcess::NoPipe,
                                                nullptr);
        decimatorProc->start();
        _trackProcess(decimatorProc);
    } else if (deviceType == AirSpyDeviceType::HF) {
        // HF Pipeline: airspyhf_zeromq_rx --(ZMQ)--> airspyhf_decimator -> UDP 10000/10001 -> detectors
        airspyReceiverProcessName = "airspyhf_zeromq_rx";
        sdrPathStatus = _sdrPathStatusText(deviceType, centerFrequencyMhz);

        // Tune 10 kHz above the requested center to keep the signal away from the AirSpy HF DC bin.
        // Then apply +10 kHz digital shift so the target is re-centered while the hardware DC spike moves to +10 kHz.
        // The -Z flag enables ZeroMQ PUB output on tcp://127.0.0.1:5555 (default).
        commandStr = formatString("%s/repos/MavlinkTagController2/build/airspyhf_zeromq/tools/src/airspyhf_zeromq_rx -Z -f %f -a 768000 -g off -m on",
                            _homePath,
                            centerFrequencyMhz + (static_cast<double>(kAirSpyHfFrequencyOffsetHz) / 1000000.0));
        logDebug() << "SDR front end - using AirSpy HF ZeroMQ stream source";

        _mavlink->sendStatusText(sdrPathStatus.c_str(), MAV_SEVERITY_INFO);

        logPath     = logFileManager->filename(LogFileManager::DETECTORS, airspyReceiverProcessName.c_str(), "log");
        auto airspyProc = std::make_shared<MonitoredProcess>(
                                                _mavlink,
                                                airspyReceiverProcessName.c_str(),
                                                commandStr.c_str(),
                                                logPath.c_str(),
                                                MonitoredProcess::NoPipe,
                                                nullptr,
                                                false,
                                                [this](int) { _announceSdrStopped(); });
        airspyProc->setFailureReportedByCallback();
        airspyProc->start();
        _trackProcess(airspyProc);

        // Start airspyhf_decimator (subscribes to ZMQ, decimates by 200 to get 3840 Hz)
        // --shift-khz 10 compensates for the +10 kHz receiver tune offset with this shifter convention.
        const int hfFrequencyShiftKhz = (kAirSpyHfFrequencyOffsetHz / 1000);
        commandStr = formatString("%s/repos/MavlinkTagController2/build/decimator/airspyhf_decimator --input-rate 768000 --shift-khz %d --ports 10000,10001",
                            _homePath,
                            hfFrequencyShiftKhz);
        logPath = logFileManager->filename(LogFileManager::DETECTORS, "airspyhf_decimator", "log");
        auto decimatorProc = std::make_shared<MonitoredProcess>(
                                                _mavlink,
                                                "airspyhf_decimator",
                                                commandStr.c_str(),
                                                logPath.c_str(),
                                                MonitoredProcess::NoPipe,
                                                nullptr);
        decimatorProc->start();
        _trackProcess(decimatorProc);
    } else {
        _airspyPipe = new bp::pipe();
        // Mini Pipeline: airspy_rx -> csdr-uavrt -> channelizer -> UDP 20000+ -> detectors
        airspyChannelizeDir = "airspy_channelize";
        airspyChannelizeProcessName = "airspy_channelize";
        airspyChannelizeExecutable = "airspy_channelize";
        airspyReceiverProcessName = "airspy_rx";
        sdrPathStatus = _sdrPathStatusText(deviceType, centerFrequencyMhz);

        commandStr  = formatString("%sairspy_rx -f %f -a 3000000 -r /dev/stdout -h %d -t 0",
                            _airspyPath.c_str(),
                            centerFrequencyMhz,
                            gain);
        logDebug() << "SDR front end - using AirSpy Mini stream source";

        _mavlink->sendStatusText(sdrPathStatus.c_str(), MAV_SEVERITY_INFO);

        logPath     = logFileManager->filename(LogFileManager::DETECTORS, airspyReceiverProcessName.c_str(), "log");
        auto airspyProc = std::make_shared<MonitoredProcess>(
                                                _mavlink,
                                                airspyReceiverProcessName.c_str(),
                                                commandStr.c_str(),
                                                logPath.c_str(),
                                                MonitoredProcess::OutputPipe,
                                                _airspyPipe);
        airspyProc->start();
        _trackProcess(airspyProc);

        logPath = logFileManager->filename(LogFileManager::DETECTORS, "csdr-uavrt", "log");
        auto csdrProc = std::make_shared<MonitoredProcess>(
                                                _mavlink,
                                                "csdr-uavrt",
                                                "csdr-uavrt fir_decimate_cc 8 0.05 HAMMING",
                                                logPath.c_str(),
                                                MonitoredProcess::InputPipe,
                                                _airspyPipe);
        csdrProc->start();
        _trackProcess(csdrProc);

        commandStr  = formatString("%s/repos/%s/%s %s",
                            _homePath,
                            airspyChannelizeDir.c_str(),
                            airspyChannelizeExecutable.c_str(),
                            _tagDatabase.channelizerCommandLine().c_str());
        logPath = logFileManager->filename(LogFileManager::DETECTORS, airspyChannelizeProcessName.c_str(), "log");
        auto channelizeProc = std::make_shared<MonitoredProcess>(
                                                    _mavlink,
                                                    airspyChannelizeProcessName.c_str(),
                                                    commandStr.c_str(),
                                                    logPath.c_str(),
                                                    MonitoredProcess::NoPipe,
                                                    nullptr);
        channelizeProc->start();
        _trackProcess(channelizeProc);
    }
}

// Shared by detection and IQ recording. Returns "" or the NACK message.
std::string CommandHandler::_checkSdrPipeline(const char* commandName, AirSpyDeviceType* deviceType)
{
    std::string airspyError;
    *deviceType = _simulatorMode ? AirSpyDeviceType::SIMULATOR : _connectedAirSpyType(&airspyError);
    if (*deviceType == AirSpyDeviceType::NONE) {
        logError() << commandName << "- ERROR: AirSpy detection failed: " << airspyError;
        return std::string("AirSpy detection failed: ") + airspyError;
    }

    const bool isHFMode = (*deviceType == AirSpyDeviceType::HF || *deviceType == AirSpyDeviceType::SIMULATOR);

    // Reject here rather than let the second per-tag process die on bind() 5 s later.
    if (const auto collision = _tagDatabase.findPortCollision(isHFMode)) {
        const char* pipeline = *deviceType == AirSpyDeviceType::SIMULATOR ? "IQ Simulator" : "AirSpy HF";
        const std::string error = isHFMode
            ? formatString("%s supports a single tag (one decimator channel); %zu configured", pipeline, _tagDatabase.size())
            : formatString("Tags %u and %u share channelizer channel %d", collision->tagIdA, collision->tagIdB,
                           (collision->port - 20000) / 2 + 1);
        logError() << commandName << "- ERROR:" << error << "- tags" << collision->tagIdA << "and" << collision->tagIdB
                   << "would both bind UDP port" << collision->port;
        return error;
    }
    return "";
}

std::string CommandHandler::startDetectionPipeline(const StartDetectionInfo_t& requestedStart)
{
    // DetectionCoordinator (via the dispatcher) has already claimed Starting,
    // so nothing else can launch a second process set while this runs.
    AirSpyDeviceType deviceType = AirSpyDeviceType::NONE;
    if (const std::string error = _checkSdrPipeline("START_DETECTION", &deviceType); !error.empty()) {
        return error;
    }

    bool isHFMode = (deviceType == AirSpyDeviceType::HF || deviceType == AirSpyDeviceType::SIMULATOR);

    auto logFileManager = LogFileManager::instance();

    // Claim the operation before any side effect so a refusal needs no undo.
    // SDR path processes + one detector per tag (uavrt: one more per dual-rate tag).
    // Inside a collection the rotation operation already owns the reporter and
    // takes these steps instead.
    uint32_t stepCount = deviceType == AirSpyDeviceType::MINI ? 3 : 2;
    for (const TunnelProtocol::TagInfo_t& tagInfo: _tagDatabase) {
        stepCount += (requestedStart.detection_mode != DETECTION_MODE_PYTHON && tagInfo.intra_pulse2_msecs != 0) ? 2 : 1;
    }
    const bool rotationOwnsProgress = _rotationProgress.active();
    if (rotationOwnsProgress) {
        _rotationProgress.setStartupProcessCount(stepCount);
    } else if (!_progress.begin(COMMAND_ID_START_DETECTION, requestedStart.header.request_id, "Starting detection", stepCount)) {
        const std::string busy = _progress.busyMessage();
        logError() << "START_DETECTION refused:" << busy;
        return busy;
    }

    // Freeze before the log dir is named and before DETECTING is published, so a
    // concurrent stop cannot unfreeze and then be re-frozen by this start.
    {
        std::lock_guard<std::mutex> lock(_logTagsMutex);
        _logTags = _tagDatabase;
    }
    _mavlink->setVehicleTimeFrozen(true);
    logFileManager->detectorsStarted();
    _mavlink->logClockSyncSessionStart();
    if (requestedStart.detection_mode == DETECTION_MODE_PYTHON) {
        // The Python detector is configured entirely via CLI; the legacy .config
        // files are only read by uavrt_detection. Record the request instead.
        if (!_writeSessionInfo(requestedStart, deviceType, isHFMode)) {
            _mavlink->sendStatusText("Write session info failed", MAV_SEVERITY_ALERT);
        }
    } else if (!_tagDatabase.writeDetectorConfigs(isHFMode)) {
        logError() << "CommandHandler::_handleEndTags: writeDetectorConfigs failed";
        _mavlink->sendStatusText("Write Detector Configs failed", MAV_SEVERITY_ALERT);
    }

    std::thread([this, startDetection = requestedStart, logFileManager, deviceType, rotationOwnsProgress]() {
        logDebug() << "START_DETECTION:";
        logDebug() << "\tradio_center_frequency_hz:" << startDetection.radio_center_frequency_hz;
        logDebug() << "\tdetection_margin:" << startDetection.detection_margin << " confidence_ratio:" << startDetection.confidence_ratio;
        logDebug() << "\tdebug_detector:" << startDetection.debug_detector;
        _startSdrFrontEnd(logFileManager, deviceType, startDetection.radio_center_frequency_hz, startDetection.gain);

        bool isHFMode = (deviceType == AirSpyDeviceType::HF || deviceType == AirSpyDeviceType::SIMULATOR);

        // Python detector thresholds — use defaults if not set (0 means use default)
        double detectionMargin = startDetection.detection_margin > 0 ? startDetection.detection_margin : kDefaultDetectionMargin;
        double confidenceRatio = startDetection.confidence_ratio > 0 ? startDetection.confidence_ratio : 1.3;
        if (startDetection.detection_margin < 0) {
            logError() << "Negative detection_margin (" << startDetection.detection_margin << "), using default:" << detectionMargin;
        }
        if (startDetection.confidence_ratio < 0) {
            logError() << "Negative confidence_ratio (" << startDetection.confidence_ratio << "), using default:" << confidenceRatio;
        }
        if (startDetection.detection_mode == DETECTION_MODE_PYTHON) {
            logDebug() << "Python detector thresholds: detectionMargin:" << detectionMargin << " confidenceRatio:" << confidenceRatio;
        }

        _mavlink->setDetectionMode(startDetection.detection_mode);

        for (const TunnelProtocol::TagInfo_t& tagInfo: _tagDatabase) {
            if (startDetection.detection_mode == DETECTION_MODE_PYTHON) {
                // Python detector handles both rates in a single process via
                // --tip-secondary, so only launch once per tag.
                bool debugDet = (startDetection.debug_detector != 0);
                bool dumpSpec = (startDetection.dump_spectrogram != 0);
                int controlPort = 0;
                {
                    std::lock_guard<std::mutex> lock(_rotationMutex);
                    const auto it = _detectorControlPorts.find(tagInfo.id);
                    if (it != _detectorControlPorts.end()) {
                        controlPort = it->second;
                    }
                }
                _startPythonDetector(logFileManager, tagInfo, false /* secondaryChannel */, isHFMode, detectionMargin, confidenceRatio, debugDet, dumpSpec, controlPort);
            } else {
                _startDetector(logFileManager, tagInfo, false /* secondaryChannel */);
                if (tagInfo.intra_pulse2_msecs != 0) {
                    _startDetector(logFileManager, tagInfo, true /* secondaryChannel */);
                }
            }
        }

        std::string startedStr = formatString("All processes started at center hz: %.3f", (double)startDetection.radio_center_frequency_hz / 1000000.0);
        _mavlink->sendStatusText(startedStr.c_str(), MAV_SEVERITY_INFO);
        if (!rotationOwnsProgress) {
            _progress.finish(true, "Detection running");
        }

        _dispatcher.detection().startFinished(true);
    }).detach();

    return ""; // Return empty string to indicate success
}

void CommandHandler::_closeSessionLogIfDone()
{
    // A running operation (teardown, analysis) is still part of the session that just ended.
    if (!_progress.busy()) {
        LogFileManager::instance()->sessionLogDone();
    }
}

void CommandHandler::_runPostFlightAnalysis(const std::string& logDir)
{
    std::string repoDir    = formatString("%s/repos/MavlinkTagController2", _homePath);
    std::string venvPython = formatString("%s/.venv/bin/python3", repoDir.c_str());
    std::string pythonCmd  = (access(venvPython.c_str(), X_OK) == 0) ? venvPython : std::string("python3");
    std::string script     = formatString("%s/analyzer/post_flight_analysis.py", repoDir.c_str());

    if (access(script.c_str(), R_OK) != 0) {
        logDebug() << "Post-flight analysis script not found:" << script;
        return;
    }

    logDebug() << "Running post-flight analysis:" << pythonCmd << "-u" << script << logDir;

    // posix_spawnp with an argv array: no shell, and exec failures come back as errno.
    // The running operation keeps SAVE/CLEAN_LOGS from touching the directory mid-run.
    if (!_progress.begin(COMMAND_ID_STOP_DETECTION, 0, "Post-flight analysis")) {
        logDebug() << "Post-flight analysis skipped: another operation is running";
        return;
    }
    std::thread([this, pythonCmd, script, logDir]() {
        char* const argv[] = {
            const_cast<char*>(pythonCmd.c_str()),
            const_cast<char*>("-u"),
            const_cast<char*>(script.c_str()),
            const_cast<char*>(logDir.c_str()),
            nullptr
        };

        pid_t pid = 0;
        int spawnErr = posix_spawnp(&pid, pythonCmd.c_str(), nullptr, nullptr, argv, environ);
        if (spawnErr != 0) {
            logDebug() << "Post-flight analysis: failed to launch" << pythonCmd << ":" << strerror(spawnErr);
            _progress.finish(false, "Analysis failed to launch");
            _closeSessionLogIfDone();
            return;
        }

        int rc = 0;
        if (waitpid(pid, &rc, 0) == -1) {
            logDebug() << "Post-flight analysis: waitpid() failed:" << strerror(errno);
            _progress.finish(false, "Analysis failed");
        } else if (WIFEXITED(rc)) {
            int exitCode = WEXITSTATUS(rc);
            if (exitCode == 0) {
                logDebug() << "Post-flight analysis completed successfully";
                _progress.finish(true, "Analysis complete");
            } else {
                logDebug() << "Post-flight analysis failed with exit code" << exitCode;
                _progress.finish(false, formatString("Analysis failed (exit %d)", exitCode));
            }
        } else if (WIFSIGNALED(rc)) {
            logDebug() << "Post-flight analysis killed by signal" << WTERMSIG(rc);
            _progress.finish(false, "Analysis killed");
        } else {
            logDebug() << "Post-flight analysis exited abnormally (wait status" << rc << ")";
            _progress.finish(false, "Analysis failed");
        }
        _closeSessionLogIfDone();
    }).detach();
}

void CommandHandler::stopDetectionPipeline(uint32_t requestId)
{
    // DetectionCoordinator has already claimed Stopping, so exactly one worker
    // walks and clears _processes and deletes _airspyPipe.
    logDebug() << "STOP_DETECTION tearing down";

    // Snapshot now: the caller may clear _inRotation before the thread below
    // reaches its checks (rotation teardown), which would wrongly unfreeze
    // time and run a per-detector analysis.
    bool inRotation;
    {
        std::lock_guard<std::mutex> lock(_rotationMutex);
        inRotation = _inRotation;
    }

    // Stop cannot be refused once the coordinator is Stopping; at worst it goes unreported.
    // Inside a collection the rotation operation reports the teardown as a finalize stage.
    // An operator STOP_DETECTION mid-rotation is not that teardown: the collection
    // stays open for a later FINISH, but the reporter must not stay busy until then.
    if (!_rotationTeardown) {
        _rotationProgress.finish(false, "Detection stopped");
    }
    const bool rotationOwnsProgress = _rotationProgress.active();
    if (!rotationOwnsProgress
        && !_progress.begin(COMMAND_ID_STOP_DETECTION, requestId, "Stopping detection", static_cast<uint32_t>(_processes.size()))) {
        logError() << "STOP_DETECTION progress unreported:" << _progress.busyMessage();
    }

    std::thread([this, inRotation, rotationOwnsProgress]() {
        const bool allExited = _terminateProcesses(!rotationOwnsProgress);

        _simPhase = 0;

        _mavlink->setDetectionMode(DETECTION_MODE_UAVRT);

        // Rotation keeps time frozen across all its per-heading detection
        // cycles and runs its own analysis after bearing computation.
        if (!inRotation) {
            _mavlink->setVehicleTimeFrozen(false);
        }

        auto logFileManager = LogFileManager::instance();

        // Capture log dir before detectorsStopped() clears it
        std::string detLogDir = logFileManager->logDir(LogFileManager::DETECTORS);

        logFileManager->detectorsStopped();

        // Finish before analysis begins and before HAS_TAGS is published, so
        // SAVE/CLEAN_LOGS see either "not idle" or the analysis as busy.
        if (!rotationOwnsProgress) {
            _progress.finish(allExited, allExited ? "Detection stopped" : "Detector process hung");
        }

        if (!inRotation && !detLogDir.empty()) {
            _runPostFlightAnalysis(detLogDir);
        }

        // Last: HAS_TAGS gates new START_* commands, so nothing can begin mid-teardown.
        // A child that survived SIGTERM may still own the SDR, so stay Stopping.
        if (allExited) {
            _dispatcher.detection().stopFinished();
        } else {
            logError() << "STOP_DETECTION - ERROR: a detector process did not exit; SDR stays reserved until controller restart";
            _mavlink->sendStatusText("#Detector process hung; restart controller", MAV_SEVERITY_ALERT);
        }
        _closeSessionLogIfDone();
    }).detach();
}

// Shared by detection and IQ recording teardown. Returns false if a child outlived SIGTERM.
bool CommandHandler::_terminateProcesses(bool reportProgress)
{
    // Signal all first so the exits overlap, then share one deadline so
    // several hung children cost one timeout total, not one each.
    for (const auto& process : _processes) {
        process->terminate();
    }
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    bool allExited = true;
    uint32_t exited = 0;
    for (const auto& process : _processes) {
        const auto remaining = std::chrono::duration_cast<std::chrono::milliseconds>(
            deadline - std::chrono::steady_clock::now());
        const bool ok = process->waitForExit(std::max(remaining, std::chrono::milliseconds(0)));
        allExited = ok && allExited;
        if (ok && reportProgress) {
            _progress.update(++exited, process->name());
        }
    }
    _processes.clear();

    delete _airspyPipe;
    _airspyPipe = NULL;

    return allExited;
}

std::string CommandHandler::startIqRecordingPipeline(const StartIqRecording_t& info)
{
    // DetectionCoordinator has already claimed RecordStarting.
    {
        // A collection left open by an operator STOP still owns the frozen clock and the rotation log dir.
        std::lock_guard<std::mutex> lock(_rotationMutex);
        if (_inRotation) {
            logError() << "START_IQ_RECORDING refused: collection" << _collectionCoordinator.collectionId() << "still open";
            return "Collection still open; finish or cancel it first";
        }
    }
    AirSpyDeviceType deviceType = AirSpyDeviceType::NONE;
    if (const std::string error = _checkSdrPipeline("START_IQ_RECORDING", &deviceType); !error.empty()) {
        return error;
    }
    const bool isHFMode = (deviceType == AirSpyDeviceType::HF || deviceType == AirSpyDeviceType::SIMULATOR);

    const uint32_t stepCount = (deviceType == AirSpyDeviceType::MINI ? 3 : 2) + static_cast<uint32_t>(_tagDatabase.size());
    if (!_progress.begin(COMMAND_ID_START_IQ_RECORDING, info.header.request_id, "Starting IQ recording", stepCount)) {
        const std::string busy = _progress.busyMessage();
        logError() << "START_IQ_RECORDING refused:" << busy;
        return busy;
    }

    // Frozen like detection: a clock step mid-recording would break the IQ timestamps.
    _mavlink->setVehicleTimeFrozen(true);
    auto logFileManager = LogFileManager::instance();
    logFileManager->detectorsStarted("CalibrationSweep");
    _mavlink->logClockSyncSessionStart();

    std::thread([this, info, logFileManager, deviceType, isHFMode]() {
        logDebug() << "START_IQ_RECORDING radio_center_frequency_hz:" << info.radio_center_frequency_hz;
        _startSdrFrontEnd(logFileManager, deviceType, info.radio_center_frequency_hz, info.gain);
        for (const TunnelProtocol::TagInfo_t& tagInfo : _tagDatabase) {
            _startIqRecorder(logFileManager, tagInfo, isHFMode);
        }
        _mavlink->sendStatusText("IQ recording started", MAV_SEVERITY_INFO);
        _progress.finish(true, "Recording IQ");
        _dispatcher.detection().recordStartFinished(true);
    }).detach();

    return "";
}

void CommandHandler::stopIqRecordingPipeline(uint32_t requestId)
{
    logDebug() << "STOP_IQ_RECORDING tearing down";
    if (!_progress.begin(COMMAND_ID_STOP_IQ_RECORDING, requestId, "Stopping IQ recording", static_cast<uint32_t>(_processes.size()))) {
        logError() << "STOP_IQ_RECORDING progress unreported:" << _progress.busyMessage();
    }

    std::thread([this]() {
        const bool allExited = _terminateProcesses(true /* reportProgress */);
        _mavlink->setVehicleTimeFrozen(false);
        LogFileManager::instance()->detectorsStopped();
        _progress.finish(allExited, allExited ? "IQ recording stopped" : "Recorder process hung");

        // A child that survived SIGTERM may still own the SDR, so stay RecordStopping.
        if (allExited) {
            _dispatcher.detection().recordStopFinished();
        } else {
            logError() << "STOP_IQ_RECORDING - ERROR: a process did not exit; SDR stays reserved until controller restart";
            _mavlink->sendStatusText("#Recorder process hung; restart controller", MAV_SEVERITY_ALERT);
        }
        _closeSessionLogIfDone();
    }).detach();
}

void CommandHandler::_startIqRecorder(LogFileManager* logFileManager, const TunnelProtocol::TagInfo_t& tagInfo, bool isHFMode)
{
    std::string repoDir     = formatString("%s/repos/MavlinkTagController2", _homePath);
    std::string venvPython  = formatString("%s/.venv/bin/python3", repoDir.c_str());
    std::string pythonCmd   = (access(venvPython.c_str(), X_OK) == 0) ? venvPython : std::string("python3");

    std::string commandStr  = formatString("\"%s\" -u \"%s/detector/iq_recorder.py\" --port %d --tag-id %u --fs %d --out-dir \"%s\"",
                                pythonCmd.c_str(),
                                repoDir.c_str(),
                                TagDatabase::detectorDataPort(tagInfo, isHFMode, false /* secondaryChannel */),
                                tagInfo.id,
                                isHFMode ? 3840 : 3750,
                                logFileManager->logDir(LogFileManager::DETECTORS).c_str());

    std::string logStem = formatString("iq_recorder_%u", tagInfo.id);
    std::string logPath = logFileManager->filename(LogFileManager::DETECTORS, logStem.c_str(), "log");

    logDebug() << "Starting IQ recorder:" << commandStr;

    auto recorderProc = std::make_shared<MonitoredProcess>(
                                                _mavlink,
                                                logStem.c_str(),
                                                commandStr.c_str(),
                                                logPath.c_str(),
                                                MonitoredProcess::NoPipe,
                                                nullptr);
    recorderProc->start();
    _trackProcess(recorderProc);
}

void CommandHandler::handleUavrtPulse(const UDPPulseInfo_T& udpPulseInfo)
{
    // uavrt_detection signals liveness with a frequency_hz == 0 report over UDP
    if (udpPulseInfo.frequency_hz == 0) {
        _sendDetectorHeartbeat((uint32_t)udpPulseInfo.tag_id, DETECTION_MODE_UAVRT);
        return;
    }

    PulseInfo_t pulseInfo;

    memset(&pulseInfo, 0, sizeof(pulseInfo));

    pulseInfo.header.command                = COMMAND_ID_PULSE;
    pulseInfo.tag_id                        = (uint32_t)udpPulseInfo.tag_id;
    pulseInfo.frequency_hz                  = (uint32_t)udpPulseInfo.frequency_hz;

    const auto cachedTelemetry = _telemetryCache->telemetryForTime(udpPulseInfo.start_time_seconds);
    if (!cachedTelemetry) {
        logError() << formatString("Pulse pose: no telemetry within 1 s of %.3f (tag_id %u); sending no-fix pose",
                                   udpPulseInfo.start_time_seconds, pulseInfo.tag_id);
    }
    const TelemetryCache::TelemetryCacheEntry_t telemetry = cachedTelemetry.value_or(TelemetryCache::TelemetryCacheEntry_t {});

    if (std::isfinite(udpPulseInfo.detection_status)
              && static_cast<uint8_t>(udpPulseInfo.detection_status) == kNoPulseDetectionStatus) {
        // No pulse detected this cycle — forward noise floor to GCS
        pulseInfo.detection_status      = kNoPulseDetectionStatus;
        pulseInfo.confirmed_status      = 0;
        pulseInfo.stft_score            = udpPulseInfo.stft_score;
        pulseInfo.noise_psd             = udpPulseInfo.noise_psd;
        pulseInfo.group_seq_counter     = (uint16_t)udpPulseInfo.group_seq_counter;
        pulseInfo.start_time_seconds    = udpPulseInfo.start_time_seconds;

        logVerbose() << formatString("NO DETECTION Id: %2u score_ratio: %.3f noise_psd: %5.1g freq: %9u lat/lon/yaw/alt: %3.6f %3.6f %4.0f %3.0f",
                                   pulseInfo.tag_id,
                                   udpPulseInfo.stft_score,
                                   pulseInfo.noise_psd,
                                   pulseInfo.frequency_hz,
                                   telemetry.position.latitude,
                                   telemetry.position.longitude,
                                   telemetry.attitudeEuler.yawDegrees,
                                   telemetry.position.relativeAltitude)
                     << _tagNameSuffix(pulseInfo.tag_id);
    } else {
        pulseInfo.start_time_seconds            = udpPulseInfo.start_time_seconds;
        pulseInfo.predict_next_start_seconds    = udpPulseInfo.predict_next_start_seconds;
        pulseInfo.snr                           = udpPulseInfo.snr;
        pulseInfo.stft_score                    = udpPulseInfo.stft_score;
        pulseInfo.group_seq_counter             = (uint16_t)udpPulseInfo.group_seq_counter;
        pulseInfo.group_ind                     = (uint16_t)udpPulseInfo.group_ind;
        pulseInfo.group_snr                     = udpPulseInfo.group_snr;
        pulseInfo.detection_status              = (uint8_t)udpPulseInfo.detection_status;
        pulseInfo.confirmed_status              = (uint8_t)udpPulseInfo.confirmed_status;
        pulseInfo.latitude                      = telemetry.position.latitude;
        pulseInfo.longitude                     = telemetry.position.longitude;
        pulseInfo.altitude_rel                  = telemetry.position.relativeAltitude;
        pulseInfo.roll_deg                      = telemetry.attitudeEuler.rollDegrees;
        pulseInfo.pitch_deg                     = telemetry.attitudeEuler.pitchDegrees;
        pulseInfo.yaw_deg                       = telemetry.attitudeEuler.yawDegrees;
        pulseInfo.noise_psd                     = udpPulseInfo.noise_psd;

        std::string pulseStatus = formatString("Conf: %u Id: %2u snr: %5.1f heading: %3.1f stft_score: %5.1g noise_psd: %5.1g freq: %9u seq: %u lat/lon/yaw/alt: %3.6f %3.6f %4.0f %3.0f",
                                        pulseInfo.confirmed_status,
                                        pulseInfo.tag_id,
                                        pulseInfo.snr,
                                        pulseInfo.yaw_deg,
                                        pulseInfo.stft_score,
                                        pulseInfo.noise_psd,
                                        pulseInfo.frequency_hz,
                                        pulseInfo.group_seq_counter,
                                        telemetry.position.latitude,
                                        telemetry.position.longitude,
                                        telemetry.attitudeEuler.yawDegrees,
                                        telemetry.position.relativeAltitude);
        pulseStatus += _tagNameSuffix(pulseInfo.tag_id);
        // Unconfirmed pulses arrive every cycle; only confirmed ones are default-level.
        if (pulseInfo.confirmed_status) {
            logDebug() << pulseStatus;
        } else {
            logVerbose() << pulseStatus;
        }
    }

    _mavlink->sendTunnelMessage(&pulseInfo, sizeof(pulseInfo));
}

void CommandHandler::_sendDetectorHeartbeat(uint32_t tagId, uint32_t detectionMode)
{
    DetectorHeartbeat_t heartbeat;
    memset(&heartbeat, 0, sizeof(heartbeat));
    heartbeat.header.command = COMMAND_ID_DETECTOR_HEARTBEAT;
    heartbeat.tag_id         = tagId;
    heartbeat.detection_mode = detectionMode;

    _mavlink->sendTunnelMessage(&heartbeat, sizeof(heartbeat));
}

std::string CommandHandler::_tagNameSuffix(uint32_t detectorId) const
{
    std::lock_guard<std::mutex> lock(_logTagsMutex);
    return _logTags.nameSuffix(detectorId);
}

std::string CommandHandler::_tagRateSuffix(uint32_t tagId, uint8_t rateState) const
{
    std::lock_guard<std::mutex> lock(_logTagsMutex);
    return _logTags.rateSuffix(tagId, rateState);
}

void CommandHandler::_storeDwellPose(uint32_t sliceId, uint32_t tagId)
{
    const auto armedIt = _rotationSliceArmedSeconds.find({sliceId, tagId});
    if (armedIt == _rotationSliceArmedSeconds.end()) {
        logError() << "Dwell pose: no ARM time for slice:" << sliceId << "tag_id:" << tagId;
        return;
    }
    const double capturedSeconds = secondsSinceEpoch();
    const auto pose = _telemetryCache->meanTelemetry(armedIt->second, capturedSeconds);
    if (!pose) {
        logError() << formatString("Dwell pose: telemetry does not cover slice %u tag_id %u (%.1f s dwell)",
                                   sliceId, tagId, capturedSeconds - armedIt->second);
        return;
    }
    _rotationSlicePose.insert_or_assign({sliceId, tagId}, *pose);
    logDebug() << formatString("Dwell pose: slice %u tag_id %u lat/lon %.7f %.7f alt %.1f yaw %.1f over %.1f s",
                               sliceId, tagId, pose->position.latitude, pose->position.longitude,
                               pose->position.relativeAltitude, pose->attitudeEuler.yawDegrees,
                               capturedSeconds - armedIt->second);
}

TelemetryCache::TelemetryCacheEntry_t CommandHandler::_pulsePose(const TagTrackerDetectorProtocol::Header& header,
                                                                 double startTimeSeconds)
{
    {
        std::lock_guard<std::mutex> lock(_rotationMutex);
        const bool rotationSlice = _inRotation
            && _collectionCoordinator.collectionId() == header.collection_id
            && _rotationSliceHeadings.count(header.slice_id) != 0;
        if (rotationSlice) {
            const auto poseIt = _rotationSlicePose.find({header.slice_id, header.tag_id});
            if (poseIt != _rotationSlicePose.end()) {
                return poseIt->second;
            }
            logError() << "Pulse pose: no dwell pose for slice:" << header.slice_id << "tag_id:" << header.tag_id
                       << "- using the pose at the pulse time";
        }
    }
    if (const auto pose = _telemetryCache->telemetryForTime(startTimeSeconds)) {
        return *pose;
    }
    logError() << formatString("Pulse pose: no telemetry within 1 s of %.3f (tag_id %u slice %u); sending no-fix pose",
                               startTimeSeconds, header.tag_id, header.slice_id);
    return TelemetryCache::TelemetryCacheEntry_t {};
}

void CommandHandler::_handlePythonPulse(const TagTrackerDetectorProtocol::Header& header,
                                        const TagTrackerDetectorProtocol::PulsePayload& payload)
{
    const uint32_t collectionId = header.collection_id;
    const uint32_t sliceId      = header.slice_id;
    const uint8_t  candidateId  = payload.candidate_id;

    TelemetryCache::TelemetryCacheEntry_t telemetry = _pulsePose(header, payload.start_time_seconds);

    PythonPulseInfo_t pulseInfo = buildPythonPulseInfo(header, payload, telemetry);

    if (payload.detection_status == kNoPulseDetectionStatus) {
        logVerbose() << formatString("NO DETECTION Id: %2u score_ratio: %.3f noise_psd: %5.1g freq: %9u lat/lon/yaw/alt: %3.6f %3.6f %4.0f %3.0f",
                                   pulseInfo.tag_id,
                                   pulseInfo.score_ratio,
                                   pulseInfo.noise_psd,
                                   pulseInfo.frequency_hz,
                                   pulseInfo.latitude,
                                   pulseInfo.longitude,
                                   pulseInfo.yaw_deg,
                                   pulseInfo.altitude_rel)
                     << _tagNameSuffix(pulseInfo.tag_id);
    } else {
        std::string pulseStatus = formatString("Conf: %u Id: %2u snr: %5.1f heading: %3.1f score_ratio: %.3f noise_psd: %5.1g freq: %9u seq: %u rate_state: %u lat/lon/yaw/alt: %3.6f %3.6f %4.0f %3.0f",
                                               pulseInfo.confirmed_status,
                                               pulseInfo.tag_id,
                                               pulseInfo.snr,
                                               pulseInfo.yaw_deg,
                                               pulseInfo.score_ratio,
                                               pulseInfo.noise_psd,
                                               pulseInfo.frequency_hz,
                                               pulseInfo.cycle_counter,
                                               pulseInfo.rate_state,
                                               pulseInfo.latitude,
                                               pulseInfo.longitude,
                                               pulseInfo.yaw_deg,
                                               pulseInfo.altitude_rel);
        pulseStatus += _tagNameSuffix(pulseInfo.tag_id) + _tagRateSuffix(pulseInfo.tag_id, pulseInfo.rate_state);
        if (pulseInfo.confirmed_status) {
            logDebug() << pulseStatus;
        } else {
            logVerbose() << pulseStatus;
        }
    }

    bool inRotation = false;
    uint8_t liveCandidate = 0;
    {
        std::lock_guard<std::mutex> lock(_rotationMutex);
        inRotation = _inRotation;
        liveCandidate = _liveCandidateFor(pulseInfo.tag_id);
    }
    // The GCS live view follows one lock candidate per tag: the provisional
    // lock until another candidate's pattern fit clearly overtakes it.
    if (!inRotation
        || (candidateId == liveCandidate && CollectionCoordinator::forwardPulseToGcs(pulseInfo.detection_status))) {
        _mavlink->sendTunnelMessage(&pulseInfo, sizeof(pulseInfo));
    }

    std::vector<PythonPulseInfo_t> replay;
    {
        std::lock_guard<std::mutex> lock(_rotationMutex);
        const auto headingIt = _rotationSliceHeadings.find(sliceId);
        if (_inRotation
            && _collectionCoordinator.collectionId() == collectionId
            && headingIt != _rotationSliceHeadings.end()) {

            // Store every armed heading: detections carry power, no-detections
            // are censored observations the bearing fit uses as nulls.
            RotationSlice slice;
            slice.slice_id          = sliceId;
            slice.candidate_id      = candidateId;
            slice.heading_deg       = headingIt->second;
            slice.detected          = pulseInfo.detection_status != kNoPulseDetectionStatus;
            // Locked measurements carry the fold score of an independent
            // sighting of this candidate on this slice, 0 if found only by a
            // frequency-only re-search of the slice.
            slice.sighted           = pulseInfo.detection_status == kConfirmedDetectionStatus
                                      && pulseInfo.score_ratio > 0.0;
            slice.snr_db            = pulseInfo.snr;
            slice.signal_power      = pulseInfo.signal_psd;
            slice.noise_psd         = pulseInfo.noise_psd;
            slice.confirmed_status  = pulseInfo.confirmed_status;
            slice.tag_id            = pulseInfo.tag_id;
            slice.latitude          = pulseInfo.latitude;
            slice.longitude         = pulseInfo.longitude;
            slice.altitude_rel      = pulseInfo.altitude_rel;
            slice.pulse_info        = pulseInfo;
            auto stored = std::find_if(
                _rotationSlices.begin(), _rotationSlices.end(),
                [&slice](const RotationSlice& item) {
                    return item.slice_id == slice.slice_id
                        && item.tag_id == slice.tag_id
                        && item.candidate_id == slice.candidate_id;
                });
            if (stored == _rotationSlices.end()) {
                stored = _rotationSlices.insert(_rotationSlices.end(), slice);
            } else if (CollectionCoordinator::replacesStoredReport(
                           stored->pulse_info.detection_status, stored->confirmed_status,
                           pulseInfo.detection_status, slice.confirmed_status)) {
                *stored = slice;
            }

            if (slice.detected) {
                logDebug() << "Rotation slice stored: tag_id:" << slice.tag_id
                          << " candidate:" << static_cast<unsigned>(slice.candidate_id)
                          << " heading:" << slice.heading_deg
                          << " snr:" << slice.snr_db
                          << " signal_power:" << slice.signal_power
                          << " confirmed:" << slice.confirmed_status
                          << " sighted:" << slice.sighted;
                if (pulseInfo.detection_status == kConfirmedDetectionStatus) {
                    replay = _updateLiveCandidate(slice.tag_id);
                }
            } else {
                const bool storedAsNoDetection = !stored->detected;
                logDebug() << (storedAsNoDetection ? "Rotation no-detection stored:"
                                                   : "Rotation no-detection ignored, locked result kept:")
                          << " tag_id:" << slice.tag_id
                          << " candidate:" << static_cast<unsigned>(slice.candidate_id)
                          << " heading:" << slice.heading_deg;
                // Lets the GCS clear a value it holds for this heading (e.g.
                // an acquisition hit, or a previous live candidate's).
                if (storedAsNoDetection && candidateId == _liveCandidateFor(slice.tag_id)) {
                    replay.push_back(pulseInfo);
                }
            }
        }
    }

    for (auto& info : replay) {
        _mavlink->sendTunnelMessage(&info, sizeof(info));
    }
}

uint8_t CommandHandler::_liveCandidateFor(uint32_t tagId) const
{
    const auto it = _liveCandidate.find(tagId);
    return it == _liveCandidate.end() ? 0 : it->second;
}

BearingCalculator CommandHandler::_bearingCalculatorFor(const std::vector<RotationSlice>& slices) const
{
    BearingCalculator calculator(AntennaPatterns::byId(_antennaId));
    for (const auto& slice : slices) {
        if (slice.detected) {
            calculator.addSlice(slice.heading_deg, slice.signal_power, slice.tag_id, slice.snr_db,
                                slice.candidate_id, slice.sighted, slice.noise_psd);
        } else {
            calculator.addNoDetection(slice.heading_deg, slice.tag_id, slice.noise_psd, slice.candidate_id);
        }
    }
    return calculator;
}

std::vector<TunnelProtocol::PythonPulseInfo_t> CommandHandler::_updateLiveCandidate(uint32_t tagId)
{
    std::vector<RotationSlice> tagSlices;
    for (const auto& slice : _rotationSlices) {
        if (slice.tag_id == tagId) {
            tagSlices.push_back(slice);
        }
    }
    BearingCalculator calculator = _bearingCalculatorFor(tagSlices);
    uint32_t nCandidates = 0;
    const uint8_t live = _liveCandidateFor(tagId);
    const BearingCalculator::Result* liveResult = nullptr;
    const BearingCalculator::Result* best = nullptr;
    const auto candidates = calculator.solveCandidates();
    for (const auto& c : candidates) {
        nCandidates = c.n_candidates;
        if (c.candidate_id == live) {
            liveResult = &c;
        }
        if (c.candidate_id != live && c.n_valid_slices >= kLiveCandidateMinSlices
            && (best == nullptr || c.r_squared > best->r_squared)) {
            best = &c;
        }
    }
    if (nCandidates < 2 || best == nullptr) {
        return {};
    }
    const float liveConfidence = liveResult ? liveResult->r_squared : 0.0f;
    if (best->r_squared < liveConfidence + kLiveCandidateSwitchMargin) {
        return {};
    }

    _liveCandidate[tagId] = best->candidate_id;
    std::vector<PythonPulseInfo_t> replay;
    for (const auto& slice : _rotationSlices) {
        if (slice.tag_id == tagId && slice.candidate_id == best->candidate_id
            && CollectionCoordinator::shownOnGcs(slice.pulse_info.detection_status)) {
            replay.push_back(slice.pulse_info);
        }
    }
    logDebug() << formatString("Live candidate switch: tag_id: %u  %u -> %u  confidence %.3f -> %.3f  bearing %.1f  replaying %zu slices",
                              tagId, live, best->candidate_id, liveConfidence, best->r_squared,
                              best->bearing_deg, replay.size());
    return replay;
}

void CommandHandler::heartbeatTick()
{
    _progress.resendIfRunning();
    for (const std::string& stall : _rotationProgress.computeTick()) {
        logError() << stall;
    }
    if (const auto iqStall = _rotationProgress.iqTick()) {
        logError() << *iqStall;
        _announceSdrStopped();
    }
}

void CommandHandler::_announceSdrStopped()
{
    if (!_sdrStopAnnounced.exchange(true)) {
        _mavlink->sendStatusText("#VHF stopped streaming. Check USB connection", MAV_SEVERITY_ERROR);
    }
}

void CommandHandler::_handleDetectorCaptured(const TagTrackerDetectorProtocol::Header& header, bool captureInferred)
{
    bool accepted = false;
    bool sliceComplete = false;
    bool awaitAnalysis = false;
    {
        std::lock_guard<std::mutex> lock(_rotationMutex);
        const auto result = _collectionCoordinator.detectorCaptured(
            header.collection_id, header.slice_id, header.tag_id);
        accepted = result == CollectionCoordinator::Result::Accepted;
        sliceComplete = accepted && _collectionCoordinator.state() == CollectionCoordinator::State::Ready;
        awaitAnalysis = accepted && _collectionCoordinator.sliceAwaitingAnalysis();
        logDebug() << "Detector SLICE_CAPTURED: tag_id:" << header.tag_id << "slice:" << header.slice_id
                   << "result:" << CollectionCoordinator::resultName(result)
                   << "captured:" << _collectionCoordinator.completedDetectorCount() << "/" << _collectionCoordinator.expectedDetectorCount()
                   << (awaitAnalysis ? "(last slice: SLICE_COMPLETE waits for analysis)" : "");
        if (accepted) {
            if (captureInferred) {
                logError() << "Dwell pose: capture end unknown (SLICE_CAPTURED lost) for slice:" << header.slice_id
                           << "tag_id:" << header.tag_id;
            } else {
                _storeDwellPose(header.slice_id, header.tag_id);
            }
        }
    }
    if (accepted) {
        _rotationProgress.analysisQueued(header.tag_id);
    }
    if (sliceComplete) {
        _rotationProgress.sliceComplete(header.slice_id);
        _sendCollectionStatus(header.collection_id, header.slice_id,
                              COLLECTION_STATUS_SLICE_COMPLETE);
    } else if (awaitAnalysis) {
        _rotationProgress.sliceCaptured(header.slice_id);
    }
}

void CommandHandler::handlePythonDetectorMessage(
    const TagTrackerDetectorProtocol::Header& header,
    const TagTrackerDetectorProtocol::PulsePayload* pulsePayload,
    uint32_t errorCode,
    const TagTrackerDetectorProtocol::SliceProgressPayload* progressPayload,
    const TagTrackerDetectorProtocol::ComputeProgressPayload* computePayload)
{
    using TagTrackerDetectorProtocol::MessageType;

    const auto messageType = static_cast<MessageType>(header.message_type);
    if (messageType == MessageType::Heartbeat) {
        _sendDetectorHeartbeat(header.tag_id, DETECTION_MODE_PYTHON);
        return;
    }

    if (messageType == MessageType::Ready) {
        std::lock_guard<std::mutex> lock(_rotationMutex);
        if (_collectionCoordinator.state() == CollectionCoordinator::State::Starting) {
            const auto result = _collectionCoordinator.detectorReady(
                _collectionCoordinator.collectionId(), header.tag_id);
            if (result == CollectionCoordinator::Result::Accepted) {
                _rotationProgress.detectorReady(static_cast<uint32_t>(_collectionCoordinator.readyDetectorCount()));
            }
            if (result == CollectionCoordinator::Result::Accepted
                && _collectionCoordinator.state() == CollectionCoordinator::State::Ready) {
                _collectionReady.notify_all();
            }
        }
        return;
    }

    if (messageType == MessageType::Armed) {
        bool allArmed = false;
        float headingDeg = 0.0f;
        {
            std::lock_guard<std::mutex> lock(_rotationMutex);
            const auto result = _collectionCoordinator.detectorArmed(
                header.collection_id, header.slice_id, header.tag_id);
            // Duplicate ARMEDs come from a re-ARM after the GCS missed our
            // SLICE_ARMED; replay it so the retry can complete.
            allArmed = (result == CollectionCoordinator::Result::Accepted
                        || result == CollectionCoordinator::Result::Duplicate)
                && _collectionCoordinator.sliceArmed();
            headingDeg = _collectionCoordinator.headingDeg();
            logDebug() << "Detector ARMED: tag_id:" << header.tag_id << "slice:" << header.slice_id
                       << "result:" << CollectionCoordinator::resultName(result)
                       << "armed:" << _collectionCoordinator.armedDetectorCount() << "/" << _collectionCoordinator.expectedDetectorCount();
        }
        if (allArmed) {
            _rotationProgress.sliceArmed(header.slice_id, headingDeg);
            _sendCollectionStatus(header.collection_id, header.slice_id,
                                  COLLECTION_STATUS_SLICE_ARMED);
        }
        return;
    }

    if (messageType == MessageType::SliceProgress) {
        if (progressPayload == nullptr) {
            return;
        }
        if (progressPayload->sample_rate_hz == 0 || progressPayload->samples_needed == 0
            || static_cast<int>(progressPayload->sample_rate_hz) != _detectorSampleRate) {
            // Warn and ignore: the report is progress evidence only, and a detector that
            // really stalls is caught by the GCS watchdog.
            logError() << "Detector SLICE_PROGRESS invalid: collection:" << header.collection_id << "slice:" << header.slice_id
                       << "tag_id:" << header.tag_id << "samples_needed:" << progressPayload->samples_needed
                       << "sample_rate_hz:" << progressPayload->sample_rate_hz << "expected:" << _detectorSampleRate;
            return;
        }
        {
            std::lock_guard<std::mutex> lock(_rotationMutex);
            if (_collectionCoordinator.state() != CollectionCoordinator::State::CollectingSlice
                || _collectionCoordinator.collectionId() != header.collection_id
                || _collectionCoordinator.sliceId() != header.slice_id
                || !_collectionCoordinator.isExpectedDetector(header.tag_id)) {
                return;   // stale: a report from a slice already completed or cancelled, or a stray detector
            }
        }
        const auto progressResult = _rotationProgress.sliceProgress(header.slice_id, header.tag_id, progressPayload->samples_have,
                                                                    progressPayload->samples_needed, progressPayload->sample_rate_hz);
        if (progressResult == RotationProgress::ProgressResult::SegmentChanged) {
            logError() << "Detector SLICE_PROGRESS segment length changed mid-slice, ignored: collection:" << header.collection_id
                       << "slice:" << header.slice_id << "tag_id:" << header.tag_id
                       << "samples_needed:" << progressPayload->samples_needed << "sample_rate_hz:" << progressPayload->sample_rate_hz;
        }
        return;
    }

    if (messageType == MessageType::SliceCaptured) {
        _handleDetectorCaptured(header, false);
        return;
    }

    if (messageType == MessageType::ComputeProgress) {
        if (computePayload == nullptr) {
            return;
        }
        bool impliesCapture = false;
        {
            std::lock_guard<std::mutex> lock(_rotationMutex);
            if (!_collectionCoordinator.isLiveSlice(header.collection_id, header.slice_id)
                || !_collectionCoordinator.isExpectedDetector(header.tag_id)) {
                return;   // stale: a slice already analysed or a cancelled collection
            }
            impliesCapture = _collectionCoordinator.awaitingCapture(header.collection_id, header.slice_id, header.tag_id);
        }
        if (impliesCapture) {
            // Both SLICE_CAPTURED copies were lost; waiting for CYCLE_COMPLETE would trip the GCS stall watchdog.
            logDebug() << "Detector COMPUTE_PROGRESS implies lost SLICE_CAPTURED: tag_id:" << header.tag_id
                       << "slice:" << header.slice_id;
            _handleDetectorCaptured(header, true);
        }
        _rotationProgress.computeProgress(header.slice_id, header.tag_id, computePayload->stage,
                                          computePayload->done, computePayload->total);
        return;
    }

    if (messageType == MessageType::CycleComplete) {
        bool accepted = false;
        bool sliceComplete = false;
        uint32_t completedSliceId = 0;
        uint32_t retiredEarlier = 0;
        {
            std::lock_guard<std::mutex> lock(_rotationMutex);
            // Analysis runs behind capture, so this may complete a held (last) slice, not the reported one.
            const bool wasCollecting = _collectionCoordinator.state() == CollectionCoordinator::State::CollectingSlice;
            completedSliceId = _collectionCoordinator.sliceId();
            const auto result = _collectionCoordinator.detectorAnalysed(
                header.collection_id, header.slice_id, header.tag_id, &retiredEarlier);
            accepted = result == CollectionCoordinator::Result::Accepted;
            sliceComplete = accepted && wasCollecting
                && _collectionCoordinator.state() == CollectionCoordinator::State::Ready;
            logDebug() << "Detector CYCLE_COMPLETE: tag_id:" << header.tag_id << "slice:" << header.slice_id
                       << "result:" << CollectionCoordinator::resultName(result)
                       << "analysis pending:" << (_collectionCoordinator.analysisPending() ? "yes" : "no");
            if (retiredEarlier > 0) {
                logDebug() << "Detector CYCLE_COMPLETE: tag_id:" << header.tag_id << "retired" << retiredEarlier
                           << "earlier analyses whose CYCLE_COMPLETE was lost";
            }
        }
        if (accepted) {
            for (uint32_t i = 0; i <= retiredEarlier; ++i) {
                _rotationProgress.analysisDone(header.tag_id);
            }
        }
        if (sliceComplete) {
            _rotationProgress.sliceComplete(completedSliceId);
            _sendCollectionStatus(header.collection_id, completedSliceId,
                                  COLLECTION_STATUS_SLICE_COMPLETE);
        }
        return;
    }

    if (messageType == MessageType::Failed) {
        logError() << "Python detector reported failure, collection:"
                   << header.collection_id << "slice:" << header.slice_id
                   << "tag:" << header.tag_id << _tagNameSuffix(header.tag_id) << " error:" << errorCode;
        {
            std::lock_guard<std::mutex> lock(_rotationMutex);
            // A background analysis can fail after its slice was captured.
            if (!_collectionCoordinator.isLiveSlice(header.collection_id, header.slice_id)) {
                logDebug() << "Ignoring stale Python detector failure, collection:"
                          << header.collection_id << "slice:" << header.slice_id
                          << "tag:" << header.tag_id;
                return;
            }
        }
        _rotationProgress.finish(false, formatString("Detector %u failed (error %u)", header.tag_id, errorCode));
        _sendCollectionStatus(header.collection_id, header.slice_id,
                              COLLECTION_STATUS_FAILED, errorCode);
        return;
    }

    if (messageType != MessageType::Pulse && messageType != MessageType::NoDetection) {
        // validateHeader() already rejected unknown types; a known type not
        // handled above means this switch is out of step with the protocol.
        logError() << "Unhandled Python detector message type:" << header.message_type
                   << "collection:" << header.collection_id << "slice:" << header.slice_id
                   << "tag:" << header.tag_id;
        return;
    }

    {
        std::lock_guard<std::mutex> lock(_rotationMutex);
        // Standalone START_DETECTION (no collection) reports with ids (0, 0);
        // only collection traffic is subject to the stale-slice check.
        const bool standalone = !_inRotation
            && header.collection_id == 0 && header.slice_id == 0;
        // After a lock the detector re-measures its buffered pre-lock cycles
        // and reports them under their original slice ids, and every slice is
        // analysed behind its capture, so any armed slice of the current
        // collection is acceptable, between slices too.
        const bool knownSlice = _rotationSliceHeadings.count(header.slice_id) != 0;
        const auto collectionState = _collectionCoordinator.state();
        const bool collecting = collectionState == CollectionCoordinator::State::CollectingSlice
            || collectionState == CollectionCoordinator::State::Ready;
        if (!standalone
            && (!collecting
                || _collectionCoordinator.collectionId() != header.collection_id
                || !knownSlice)) {
            logDebug() << "Ignoring stale Python detector result, collection:"
                      << header.collection_id << "slice:" << header.slice_id
                      << "tag:" << header.tag_id;
            return;
        }
    }

    if (pulsePayload == nullptr) {
        logError() << "Python detector pulse message missing payload";
        return;
    }

    _handlePythonPulse(header, *pulsePayload);
}

void CommandHandler::_handleDetectorProcessFailure(uint32_t tagId, int exitCode)
{
    uint32_t collectionId = 0;
    uint32_t sliceId = 0;
    uint32_t expectedDetectors = 0;
    uint32_t completedDetectors = 0;
    bool notifyStartup = false;
    {
        std::lock_guard<std::mutex> lock(_rotationMutex);
        const auto state = _collectionCoordinator.state();
        if (state == CollectionCoordinator::State::Inactive) {
            return;
        }
        collectionId = _collectionCoordinator.collectionId();
        sliceId = _collectionCoordinator.sliceId();
        // Snapshot before cancel(): it resets the counts the status reports.
        expectedDetectors = static_cast<uint32_t>(_collectionCoordinator.expectedDetectorCount());
        completedDetectors = static_cast<uint32_t>(_collectionCoordinator.completedDetectorCount());
        if (state == CollectionCoordinator::State::Starting) {
            _collectionCoordinator.cancel(collectionId);
            notifyStartup = true;
        }
    }

    if (notifyStartup) {
        _collectionReady.notify_all();
    }

    logError() << "Python detector process failed, tag:" << tagId
               << "exit code:" << exitCode << "collection:" << collectionId
               << "slice:" << sliceId;
    _rotationProgress.finish(false, formatString("Detector %u exited (code %d)", tagId, exitCode));
    _sendCollectionStatus(
        collectionId,
        sliceId,
        COLLECTION_STATUS_FAILED,
        static_cast<uint32_t>(TagTrackerDetectorProtocol::ErrorCode::ProcessFailed),
        expectedDetectors,
        completedDetectors);
}

std::string CommandHandler::startCollection(const mavlink_tunnel_t& tunnel)
{
    if (tunnel.payload_length != sizeof(StartCollection_t)) {
        return "Payload length incorrect";
    }

    StartCollection_t collectionInfo {};
    memcpy(&collectionInfo, tunnel.payload, sizeof(collectionInfo));
    // These reach the detector CLI verbatim; inf/nan would silently disable detection.
    if (!std::isfinite(collectionInfo.detection_margin)
        || !std::isfinite(collectionInfo.confidence_ratio)) {
        return "Detection thresholds must be finite";
    }
    if (!AntennaPatterns::isKnown(collectionInfo.antenna_id)) {
        return formatString("Unknown antenna_id %u", collectionInfo.antenna_id);
    }
    if (collectionInfo.n_slices == 0) {
        return "n_slices must be > 0";
    }

    std::vector<uint32_t> tagIds;
    for (const TagInfo_t& tagInfo : _tagDatabase) {
        tagIds.push_back(tagInfo.id);
    }

    bool startPipeline = false;
    {
        std::lock_guard<std::mutex> lock(_rotationMutex);
        const auto result = _collectionCoordinator.start(collectionInfo.collection_id, tagIds, collectionInfo.n_slices);
        if (result == CollectionCoordinator::Result::Conflict) {
            return "Another collection is active";
        }
        if (result == CollectionCoordinator::Result::Duplicate && collectionInfo.antenna_id != _antennaId) {
            // A retry re-sends the same payload; a different antenna is a new
            // configuration the running collection would silently ignore.
            return formatString("Collection already active with antenna_id %u", _antennaId);
        }
        if (result != CollectionCoordinator::Result::Duplicate) {
            if (_dispatcher.detection().state() != DetectionCoordinator::State::HasTags) {
                _collectionCoordinator.cancel(collectionInfo.collection_id);
                return "Controller in incorrect state";
            }
            _detectorControlPorts.clear();
            for (size_t index = 0; index < tagIds.size(); ++index) {
                _detectorControlPorts[tagIds[index]] = kDetectorControlPortBase + static_cast<int>(index);
            }
            _inRotation = true;
            _antennaId = collectionInfo.antenna_id;
            _collectionNSlices = collectionInfo.n_slices;
            _revisitRequested = false;
            _pendingRevisitHeadingDeg.reset();
            _currentHeadingDeg = 0;
            _rotationSliceHeadings.clear();
            _rotationSliceArmedSeconds.clear();
            _rotationSlicePose.clear();
            _rotationSlices.clear();
            _liveCandidate.clear();   // a stopped (unfinished) rotation must not carry its live pick over
            startPipeline = true;
        }
    }

    if (startPipeline) {
        // Claim the reporter for the whole rotation before the pipeline start
        // would otherwise claim it for START_DETECTION. A refusal is another
        // long-running operation (log save, analysis) still in progress.
        {
            // Estimate mirrors pulse_detector's segment length: K+1 pulses at the
            // longest PRI. SLICE_PROGRESS reports replace it.
            double dwellSeconds = 0.0;
            for (const TagInfo_t& tagInfo : _tagDatabase) {
                const double tipS = std::max(tagInfo.intra_pulse1_msecs, tagInfo.intra_pulse2_msecs) / 1000.0;
                dwellSeconds = std::max(dwellSeconds, (tagInfo.k + 1) * tipS);
            }
            const uint32_t startupProcessEstimate = 2 + static_cast<uint32_t>(tagIds.size());
            if (!_rotationProgress.begin(collectionInfo.header.request_id, collectionInfo.n_slices,
                                         static_cast<uint32_t>(tagIds.size()), startupProcessEstimate, dwellSeconds)) {
                const std::string busy = _progress.busyMessage();
                logError() << "START_COLLECTION refused:" << busy;
                std::lock_guard<std::mutex> lock(_rotationMutex);
                _collectionCoordinator.cancel(collectionInfo.collection_id);
                _detectorControlPorts.clear();
                _inRotation = false;
                return busy;
            }
        }

        _mavlink->setVehicleTimeFrozen(true);
        auto logFileManager = LogFileManager::instance();
        logFileManager->rotationStarted();

        StartDetectionInfo_t startDetection {};
        startDetection.header.command = COMMAND_ID_START_DETECTION;
        startDetection.radio_center_frequency_hz = collectionInfo.radio_center_frequency_hz;
        startDetection.detection_mode = DETECTION_MODE_PYTHON;
        startDetection.detection_margin = collectionInfo.detection_margin;
        startDetection.confidence_ratio = collectionInfo.confidence_ratio;
        startDetection.debug_detector = collectionInfo.debug_detector;
        startDetection.dump_spectrogram = collectionInfo.dump_spectrogram;

        const std::string startError = _dispatcher.startDetection(startDetection, false /* rotation owns the reporter */);
        if (!startError.empty()) {
            std::lock_guard<std::mutex> lock(_rotationMutex);
            _collectionCoordinator.cancel(collectionInfo.collection_id);
            _detectorControlPorts.clear();
            _inRotation = false;
            logFileManager->rotationStopped();
            _mavlink->setVehicleTimeFrozen(false);
            _rotationProgress.finish(false, startError);
            return startError;
        }
    }

    // A retried START_COLLECTION may arrive mid-slice; any established state
    // (Ready or CollectingSlice) means the collection is up. Only Starting
    // still needs the detectors' READY.
    auto isEstablished = [this]() {
        const auto state = _collectionCoordinator.state();
        return state == CollectionCoordinator::State::Ready
            || state == CollectionCoordinator::State::CollectingSlice;
    };
    std::unique_lock<std::mutex> lock(_rotationMutex);
    const bool ready = _collectionReady.wait_for(
        lock, std::chrono::seconds(30), [this, &isEstablished, collectionId = collectionInfo.collection_id]() {
            return _collectionCoordinator.collectionId() != collectionId || isEstablished();
        });
    if (!ready || !isEstablished()) {
        _collectionCoordinator.cancel(collectionInfo.collection_id);
        _detectorControlPorts.clear();
        lock.unlock();
        logError() << "Collection startup timed out waiting for detector READY messages";
        // The start worker cannot be cancelled and normally ends in startFinished();
        // leaving before it does would let it publish Detecting with no collection.
        // This runs on the command thread, so the wait is bounded: a start that
        // never settles is reported and left for the operator.
        bool startSettled = false;
        for (int attempt = 0; attempt < 4 && !startSettled; ++attempt) {
            startSettled = _dispatcher.detection().waitWhile(DetectionCoordinator::State::Starting, std::chrono::seconds(15));
            if (!startSettled) {
                logDebug() << "Collection cleanup waiting for detection start to settle";
            }
        }
        if (!startSettled) {
            logError() << "Collection cleanup: detection start did not settle; SDR stays reserved until controller restart";
            _mavlink->sendStatusText("#Detection start hung; restart controller", MAV_SEVERITY_ALERT);
        } else if (_dispatcher.detection().state() == DetectionCoordinator::State::Detecting
                   || _dispatcher.detection().state() == DetectionCoordinator::State::Stopping) {
            _stopDetectionAndWait();
        }
        {
            std::lock_guard<std::mutex> cleanupLock(_rotationMutex);
            _inRotation = false;
        }
        LogFileManager::instance()->rotationStopped();
        // A start that never settled may have launched the SDR; keep clock steps blocked until restart.
        if (startSettled) {
            _mavlink->setVehicleTimeFrozen(false);
        }
        _rotationProgress.finish(false, "Detector startup timed out");
        return "Detector startup timed out";
    }

    logDebug() << "START_COLLECTION ready: collection_id:" << collectionInfo.collection_id
              << "detectors:" << tagIds.size() << "n_slices:" << collectionInfo.n_slices
              << "antenna:" << AntennaPatterns::byId(collectionInfo.antenna_id).name;
    return "";
}

bool CommandHandler::_sendDetectorControl(
    uint32_t tagId, const TagTrackerDetectorProtocol::ArmMessage& message)
{
    int controlPort = 0;
    {
        std::lock_guard<std::mutex> lock(_rotationMutex);
        const auto it = _detectorControlPorts.find(tagId);
        if (it == _detectorControlPorts.end()) {
            return false;
        }
        controlPort = it->second;
    }

    const int socketFd = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (socketFd < 0) {
        logError() << "Failed to create detector control socket:" << strerror(errno);
        return false;
    }
    sockaddr_in address {};
    address.sin_family = AF_INET;
    address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    address.sin_port = htons(controlPort);
    const auto sent = sendto(socketFd, &message, sizeof(message), 0,
                             reinterpret_cast<sockaddr*>(&address), sizeof(address));
    close(socketFd);
    if (sent != sizeof(message)) {
        logError() << "Failed to send detector ARM for tag:" << tagId
                   << "port:" << controlPort << "error:" << strerror(errno);
        return false;
    }
    return true;
}

CollectionStatus_t CommandHandler::_collectionStatusMessage(
    uint32_t collectionId, uint32_t sliceId, uint32_t status, uint32_t errorCode,
    std::optional<uint32_t> expectedDetectors, std::optional<uint32_t> completedDetectors,
    float revisitHeadingDeg)
{
    CollectionStatus_t message {};
    message.header.command = COMMAND_ID_COLLECTION_STATUS;
    message.collection_id = collectionId;
    message.slice_id = sliceId;
    message.status = status;
    message.error_code = errorCode;
    message.revisit_heading_deg = revisitHeadingDeg;
    {
        std::lock_guard<std::mutex> lock(_rotationMutex);
        message.expected_detectors = expectedDetectors.value_or(
            static_cast<uint32_t>(_collectionCoordinator.expectedDetectorCount()));
        message.completed_detectors = completedDetectors.value_or(
            static_cast<uint32_t>(_collectionCoordinator.completedDetectorCount()));
    }
    return message;
}

void CommandHandler::_sendCollectionStatus(
    uint32_t collectionId, uint32_t sliceId, uint32_t status, uint32_t errorCode,
    std::optional<uint32_t> expectedDetectors, std::optional<uint32_t> completedDetectors,
    float revisitHeadingDeg)
{
    CollectionStatus_t message = _collectionStatusMessage(collectionId, sliceId, status, errorCode,
                                                          expectedDetectors, completedDetectors, revisitHeadingDeg);
    _mavlink->sendTunnelMessage(&message, sizeof(message));
}

std::string CommandHandler::startCollectionSlice(const mavlink_tunnel_t& tunnel)
{
    if (tunnel.payload_length != sizeof(StartCollectionSlice_t)) {
        return "Payload length incorrect";
    }

    StartCollectionSlice_t sliceInfo {};
    memcpy(&sliceInfo, tunnel.payload, sizeof(sliceInfo));
    // Reject before touching state: NaN would never match as a duplicate and
    // later indexes the antenna pattern table in BearingCalculator.
    if (!std::isfinite(sliceInfo.heading_deg)) {
        return "Heading is not a finite number";
    }
    bool replayComplete = false;
    {
        std::lock_guard<std::mutex> lock(_rotationMutex);
        const auto result = _collectionCoordinator.armSlice(
            sliceInfo.collection_id, sliceInfo.slice_id, sliceInfo.heading_deg);
        replayComplete = result == CollectionCoordinator::Result::AlreadyComplete;
        // Duplicate falls through: ARM/ARMED are single UDP datagrams, so a GCS
        // retry must resend ARM or a lost one leaves the slice stuck forever.
        if (!replayComplete
            && result != CollectionCoordinator::Result::Accepted
            && result != CollectionCoordinator::Result::Duplicate) {
            return result == CollectionCoordinator::Result::Busy
                ? "Previous slice is still active" : "Invalid collection or slice id";
        }
        if (!replayComplete) {
            _currentHeadingDeg = sliceInfo.heading_deg;
            _rotationSliceHeadings[sliceInfo.slice_id] = sliceInfo.heading_deg;
            // Only a slice flown at the requested heading is the confirmation
            // dwell; any other slice leaves the revisit outstanding so the
            // next FINISH asks again instead of finalizing unconfirmed.
            if (_pendingRevisitHeadingDeg) {
                const float delta = std::fabs(std::remainder(sliceInfo.heading_deg - *_pendingRevisitHeadingDeg, 360.0f));
                if (delta <= kRevisitHeadingToleranceDeg) {
                    _pendingRevisitHeadingDeg.reset();
                } else {
                    logDebug() << formatString("Collection %u: slice %u armed at %.1f deg while revisit at %.1f deg is outstanding; revisit still pending",
                                              sliceInfo.collection_id, sliceInfo.slice_id, sliceInfo.heading_deg, *_pendingRevisitHeadingDeg);
                }
            }
        }
    }
    if (replayComplete) {
        // The GCS missed our SLICE_COMPLETE; replay it without re-arming.
        _sendCollectionStatus(sliceInfo.collection_id, sliceInfo.slice_id,
                              COLLECTION_STATUS_SLICE_COMPLETE);
        return "";
    }

    for (const TagInfo_t& tagInfo : _tagDatabase) {
        TagTrackerDetectorProtocol::ArmMessage arm {};
        arm.header.magic = TagTrackerDetectorProtocol::kMagic;
        arm.header.message_type = static_cast<uint16_t>(TagTrackerDetectorProtocol::MessageType::Arm);
        arm.header.payload_length = sizeof(arm.payload);
        arm.header.collection_id = sliceInfo.collection_id;
        arm.header.slice_id = sliceInfo.slice_id;
        arm.header.tag_id = tagInfo.id;
        arm.payload.heading_deg = sliceInfo.heading_deg;
        const double sentSeconds = secondsSinceEpoch();
        if (!_sendDetectorControl(tagInfo.id, arm)) {
            // The NACK carries the reason; a FAILED status here would pre-empt it with error 0
            return "Failed to arm detector";
        }
        // First successful send wins across GCS retries: a retry's ARMED reply must not shorten the dwell window.
        std::lock_guard<std::mutex> lock(_rotationMutex);
        _rotationSliceArmedSeconds.try_emplace({sliceInfo.slice_id, tagInfo.id}, sentSeconds);
    }

    logDebug() << "START_COLLECTION_SLICE: ARM sent to" << _tagDatabase.size()
              << "detectors collection_id:" << sliceInfo.collection_id
              << "slice_id:" << sliceInfo.slice_id << "heading_deg:" << sliceInfo.heading_deg;
    return "";
}

std::string CommandHandler::finishCollection(const mavlink_tunnel_t& tunnel)
{
    if (tunnel.payload_length != sizeof(FinishCollection_t)) {
        return "Payload length incorrect";
    }

    FinishCollection_t finishInfo {};
    memcpy(&finishInfo, tunnel.payload, sizeof(finishInfo));
    const bool finalize = finishInfo.disposition == COLLECTION_FINISH_FINALIZE;
    if (!finalize && finishInfo.disposition != COLLECTION_FINISH_CANCEL) {
        return "Invalid finish disposition";
    }

    // Before tearing the detectors down (their locks and buffered slices
    // live in the detector processes), see whether the rotation needs one
    // confirmation dwell. If so the collection stays open and the GCS flies
    // that heading as an extra slice, then finishes again. A FINISH retry
    // (lost ack or status) before that slice is armed gets the same request
    // again rather than finalizing without the confirmation.
    if (finalize) {
        // A revisit asks the GCS to fly another slice, which needs live
        // detectors. While they are starting or being torn down the answer
        // would be wrong either way, so let the retry decide; if they are
        // simply not running (operator STOP, raw capture) there is nothing to
        // fly the slice with, so finalize on the slices already collected.
        const auto detState = _dispatcher.detection().state();
        bool collectionReady;
        {
            std::lock_guard<std::mutex> lock(_rotationMutex);
            collectionReady = _collectionCoordinator.collectionId() == finishInfo.collection_id
                           && _collectionCoordinator.state() == CollectionCoordinator::State::Ready
                           && !_collectionCoordinator.analysisPending();
        }
        if (collectionReady && (detState == DetectionCoordinator::State::Starting || detState == DetectionCoordinator::State::Stopping)) {
            return "Detection start/stop in progress; retry";
        }
        const bool canRevisit = collectionReady && detState == DetectionCoordinator::State::Detecting;
        if (collectionReady && !canRevisit) {
            logDebug() << formatString("Collection %u: detection not running (state %d); finalizing without a revisit",
                                      finishInfo.collection_id, static_cast<int>(detState));
        }
        std::optional<float> revisitHeading;
        bool replayed = false;
        if (canRevisit) {
            std::lock_guard<std::mutex> lock(_rotationMutex);
            if (_collectionCoordinator.collectionId() == finishInfo.collection_id
                && _collectionCoordinator.state() == CollectionCoordinator::State::Ready) {
                if (_pendingRevisitHeadingDeg) {
                    revisitHeading = _pendingRevisitHeadingDeg;
                    replayed = true;
                } else if (!_revisitRequested) {
                    revisitHeading = BearingCalculator::revisitHeadingFor(_bearingCalculatorFor(_rotationSlices).solve());
                    if (revisitHeading) {
                        _revisitRequested = true;
                        _pendingRevisitHeadingDeg = revisitHeading;
                    }
                }
            }
        }
        if (revisitHeading) {
            if (replayed) {
                logDebug() << formatString("Collection %u: FINISH retried before the revisit slice was armed; re-sending revisit at %.1f deg",
                                          finishInfo.collection_id, *revisitHeading);
            } else {
                logDebug() << formatString("Collection %u: winning lock sighted on one heading only; requesting revisit at %.1f deg",
                                          finishInfo.collection_id, *revisitHeading);
            }
            // Kept like the final outcome so a same-id FINISH retry replays it.
            FinishOutcome outcome;
            outcome.collectionId = finishInfo.collection_id;
            if (!replayed) {
                _rotationProgress.revisitRequested(*revisitHeading);
            }
            CollectionStatus_t revisit = _collectionStatusMessage(finishInfo.collection_id, 0, COLLECTION_STATUS_REVISIT_REQUESTED, 0,
                                                                  std::nullopt, std::nullopt, *revisitHeading);
            _sendFinishFrame(outcome, &revisit, sizeof(revisit));
            std::lock_guard<std::mutex> lock(_rotationMutex);
            _lastFinishOutcome = std::move(outcome);
            return "";
        }
    }

    // Settle the start before finalize(): a NACK here must leave the
    // collection active so the retry can run this path again.
    _dispatcher.detection().waitWhile(DetectionCoordinator::State::Starting, std::chrono::seconds(15));
    if (_dispatcher.detection().state() == DetectionCoordinator::State::Starting) {
        return "Detection start still in progress; retry";
    }

    // Likewise tear detection down before finalize()/cancel(), but only where
    // the command is going to be accepted — finalize of the live collection
    // between slices, cancel of the live collection in any state — so a FINISH
    // for an unknown id or a finalize mid-slice has no side effects. A child
    // that outlives the teardown deadline keeps the collection open for retry.
    {
        bool willAccept;
        {
            std::lock_guard<std::mutex> lock(_rotationMutex);
            const bool live = _collectionCoordinator.collectionId() == finishInfo.collection_id
                           && _collectionCoordinator.state() != CollectionCoordinator::State::Inactive;
            willAccept = live && (!finalize || (_collectionCoordinator.state() == CollectionCoordinator::State::Ready
                                                && !_collectionCoordinator.analysisPending()));
        }
        const auto detState = _dispatcher.detection().state();
        if (willAccept && (detState == DetectionCoordinator::State::Detecting || detState == DetectionCoordinator::State::Stopping)) {
            _rotationProgress.finalizeStage(0, finalize ? "Stopping" : "Cancelling");
            if (!_stopDetectionAndWait()) {
                logError() << "FINISH_COLLECTION: detection teardown did not complete; collection stays open";
                return "Detection teardown in progress; retry";
            }
        }
    }

    {
        std::lock_guard<std::mutex> lock(_rotationMutex);
        const auto result = finalize
            ? _collectionCoordinator.finalize(finishInfo.collection_id)
            : _collectionCoordinator.cancel(finishInfo.collection_id);
        if (result == CollectionCoordinator::Result::Duplicate) {
            _replayFinishOutcome(finishInfo.collection_id);
            return "";
        }
        if (result != CollectionCoordinator::Result::Accepted) {
            if (result == CollectionCoordinator::Result::Busy) {
                return _collectionCoordinator.analysisPending() ? "Detector analysis still running" : "Collection slice is still active";
            }
            return "Collection id is not active";
        }
    }

    std::vector<RotationSlice> slicesCopy;
    std::map<uint32_t, uint8_t> liveCandidates;
    {
        std::lock_guard<std::mutex> lock(_rotationMutex);
        slicesCopy = std::move(_rotationSlices);
        liveCandidates = std::move(_liveCandidate);
        _rotationSlices.clear();
        _liveCandidate.clear();
        _rotationSliceHeadings.clear();
        _rotationSliceArmedSeconds.clear();
        _rotationSlicePose.clear();
        _detectorControlPorts.clear();
        _pendingRevisitHeadingDeg.reset();
        _inRotation = false;
    }
    _mavlink->setVehicleTimeFrozen(false);

    FinishOutcome outcome;
    outcome.collectionId = finishInfo.collection_id;

    auto logFileManager = LogFileManager::instance();
    if (!finalize) {
        logFileManager->rotationStopped();
        _rotationProgress.finish(false, "Cancelled");
        CollectionStatus_t stopped = _collectionStatusMessage(finishInfo.collection_id, 0, COLLECTION_STATUS_STOPPED);
        _sendFinishFrame(outcome, &stopped, sizeof(stopped));
        std::lock_guard<std::mutex> lock(_rotationMutex);
        _lastFinishOutcome = std::move(outcome);
        return "";
    }

    logDebug() << "FINISH_COLLECTION finalizing collection_id:" << finishInfo.collection_id
              << "with" << slicesCopy.size() << "detection results";
    _rotationProgress.finalizeStage(1, "Bearing fit");

    // Compute bearing per tag: every detector lock candidate is fitted, the
    // best-fitting one is reported, or none if it falls below the floor.
    BearingCalculator calculator = _bearingCalculatorFor(slicesCopy);
    logDebug() << "Bearing fit antenna:" << calculator.antenna().name
              << "confidence floor:" << calculator.confidenceFloor();

    const auto candidateResults = calculator.solveCandidates();
    auto results = calculator.solve();
    _rotationProgress.finalizeStage(2, "Sending");

    // Send bearing results to GCS and log
    std::ofstream bearingLog;
    std::ofstream candidateLog;
    if (logFileManager->rotationActive()) {
        std::string logPath = logFileManager->filename(LogFileManager::ROTATION, "bearing_result", "log");
        bearingLog.open(logPath);
        if (bearingLog.is_open()) {
            bearingLog << "tag_id,bearing_deg,r_squared,n_valid_slices,best_snr,latitude,longitude,n_sighted_slices,confirmed,heard\n";
        }
        std::string candidatePath = logFileManager->filename(LogFileManager::ROTATION, "bearing_candidates", "log");
        candidateLog.open(candidatePath);
        if (candidateLog.is_open()) {
            candidateLog << "tag_id,candidate_id,bearing_deg,confidence,n_valid_slices,best_snr,selected,rejected,n_sighted_slices,residuals\n";
        }
    }

    for (const auto& candidate : candidateResults) {
        if (candidate.n_valid_slices == 0) {
            continue;   // placeholder for a tag that never locked, not a real candidate
        }
        const auto selectedIt = std::find_if(results.begin(), results.end(),
            [&candidate](const BearingCalculator::Result& r) {
                return r.tag_id == candidate.tag_id && r.candidate_id == candidate.candidate_id;
            });
        const bool selected = selectedIt != results.end();
        const bool rejected = selected && selectedIt->rejected;
        logDebug() << formatString("Bearing candidate: tag_id: %u  candidate: %u/%u  bearing: %.1f  confidence: %.3f  slices: %u  sighted: %u  best_snr: %.1f%s%s",
                                  candidate.tag_id, candidate.candidate_id, candidate.n_candidates,
                                  candidate.bearing_deg, candidate.r_squared,
                                  candidate.n_valid_slices, candidate.n_sighted_slices, candidate.best_snr,
                                  selected ? "  [selected]" : "",
                                  rejected ? "  [rejected: below confidence floor]" : "");
        if (candidateLog.is_open()) {
            // heading:residual:weight per detected slice, ';' separated
            std::string residuals;
            for (const auto& r : candidate.residuals) {
                residuals += formatString("%s%.1f:%.4e:%.3f", residuals.empty() ? "" : ";",
                                          r.heading_deg, r.residual, r.weight);
            }
            candidateLog << candidate.tag_id << ","
                         << static_cast<unsigned>(candidate.candidate_id) << ","
                         << candidate.bearing_deg << ","
                         << candidate.r_squared << ","
                         << candidate.n_valid_slices << ","
                         << candidate.best_snr << ","
                         << (selected ? 1 : 0) << ","
                         << (rejected ? 1 : 0) << ","
                         << candidate.n_sighted_slices << ","
                         << residuals << "\n";
        }
    }
    candidateLog.close();

    std::vector<CollectionCoordinator::SlicePose> slicePoses;
    slicePoses.reserve(slicesCopy.size());
    for (const auto& slice : slicesCopy) {
        slicePoses.push_back({slice.tag_id, slice.slice_id, slice.latitude, slice.longitude});
    }
    const auto tagPositions = CollectionCoordinator::meanSlicePosition(slicePoses);

    for (const auto& result : results) {
        // The GCS has been following one candidate live; if the final pick
        // differs, replay its per-slice values so the slice markers match the
        // bearing. TagTracker replaces a slice's value per tag on receipt.
        const auto liveIt = liveCandidates.find(result.tag_id);
        const uint8_t liveCandidate = liveIt == liveCandidates.end() ? 0 : liveIt->second;
        if (result.candidate_id != liveCandidate) {
            unsigned replayed = 0;
            for (const auto& slice : slicesCopy) {
                if (slice.tag_id == result.tag_id && slice.candidate_id == result.candidate_id
                    && CollectionCoordinator::shownOnGcs(slice.pulse_info.detection_status)) {
                    PythonPulseInfo_t replay = slice.pulse_info;
                    _sendFinishFrame(outcome, &replay, sizeof(replay));
                    ++replayed;
                }
            }
            logDebug() << "Replayed" << replayed << "slice measurements of candidate"
                      << static_cast<unsigned>(result.candidate_id) << "to GCS for tag" << result.tag_id;
        }

        BearingResult_t bearingResult;
        memset(&bearingResult, 0, sizeof(bearingResult));
        bearingResult.header.command    = COMMAND_ID_BEARING_RESULT;
        bearingResult.collection_id     = finishInfo.collection_id;
        bearingResult.tag_id            = result.tag_id;

        // Three outcomes on the wire. Bearing: finite bearing_deg. Heard, no
        // bearing: NaN with n_valid_slices > 0 (a lock that fell below the
        // confidence floor, or no lock but frequency-consistent acquisition
        // hits). Nothing heard: NaN with n_valid_slices = 0.
        bool heard = result.n_valid_slices > 0;
        bool noBearing = result.rejected;
        const char* noBearingReason = result.rejected ? "below confidence floor" : "";
        if (result.n_sighted_slices == 0 && result.n_valid_slices > 0) {
            std::vector<double> hitFreqs;
            for (const auto& slice : slicesCopy) {
                if (slice.tag_id == result.tag_id && slice.detected) {
                    hitFreqs.push_back(slice.pulse_info.frequency_hz);
                }
            }
            const uint32_t agreeing = BearingCalculator::largestFrequencyCluster(hitFreqs, kHeardFrequencyToleranceHz);
            heard = agreeing >= kHeardMinAgreeingHits;
            noBearing = true;
            noBearingReason = heard ? "no lock; acquisition hits agree in frequency"
                                    : "no lock; acquisition hits do not agree in frequency";
            logDebug() << formatString("Bearing withheld: tag_id: %u  no lock; %u of %zu acquisition hits within %.0f Hz of one another",
                                      result.tag_id, agreeing, hitFreqs.size(), kHeardFrequencyToleranceHz);
        }
        const float reportedBearing = noBearing ? std::numeric_limits<float>::quiet_NaN() : result.bearing_deg;
        const float reportedConfidence = noBearing ? 0.0f : result.r_squared;
        const uint32_t reportedSlices = heard ? result.n_valid_slices : 0;
        const float reportedSnr = heard ? result.best_snr : 0.0f;

        bearingResult.bearing_deg       = reportedBearing;
        bearingResult.r_squared         = reportedConfidence;
        bearingResult.n_valid_slices    = reportedSlices;
        bearingResult.best_snr          = reportedSnr;
        const bool confirmed = !noBearing && result.n_sighted_slices >= kConfirmedSightings;
        bearingResult.confirmed         = confirmed ? 1 : 0;

        _sendFinishFrame(outcome, &bearingResult, sizeof(bearingResult));

        logDebug() << formatString("Bearing result: tag_id: %u  bearing: %.1f  R²: %.3f  slices: %u  sighted: %u  confirmed: %u  heard: %u  best_snr: %.1f  candidate: %u/%u%s%s",
                                  result.tag_id, reportedBearing, reportedConfidence,
                                  reportedSlices, result.n_sighted_slices, confirmed ? 1u : 0u, heard ? 1u : 0u, reportedSnr,
                                  result.candidate_id, result.n_candidates,
                                  noBearing ? "  NO BEARING: " : "", noBearingReason);

        if (bearingLog.is_open()) {
            double lat = 0.0, lon = 0.0;
            const auto it = tagPositions.find(result.tag_id);
            if (it != tagPositions.end()) {
                lat = it->second.first;
                lon = it->second.second;
            }
            bearingLog << result.tag_id << ","
                       << reportedBearing << ","
                       << reportedConfidence << ","
                       << reportedSlices << ","
                       << reportedSnr << ","
                       << std::fixed << std::setprecision(8)
                       << lat << "," << lon << ","
                       << std::defaultfloat
                       << result.n_sighted_slices << ","
                       << (confirmed ? 1 : 0) << ","
                       << (heard ? 1 : 0) << "\n";
        }
    }

    // Capture rotation log dir before rotationStopped() clears it
    std::string rotLogDir = logFileManager->logDir(LogFileManager::ROTATION);

    // Flush the CSV before the analyzer reads it.
    bearingLog.close();

    logFileManager->rotationStopped();

    CollectionStatus_t stopped = _collectionStatusMessage(finishInfo.collection_id, 0, COLLECTION_STATUS_STOPPED);
    _sendFinishFrame(outcome, &stopped, sizeof(stopped));
    {
        std::lock_guard<std::mutex> lock(_rotationMutex);
        _lastFinishOutcome = std::move(outcome);
    }

    // STOPPED precedes COMPLETE (COLLECTION_FLOW.md); release the reporter before the analysis claims it.
    _rotationProgress.finish(true, "Complete");

    // Run post-flight analysis on the rotation log directory
    if (!rotLogDir.empty()) {
        _runPostFlightAnalysis(rotLogDir);
    }

    return "";
}

void CommandHandler::_sendFinishFrame(FinishOutcome& outcome, const void* payload, size_t size)
{
    const auto* bytes = static_cast<const uint8_t*>(payload);
    auto& frame = outcome.frames.emplace_back(bytes, bytes + size);
    _mavlink->sendTunnelMessage(frame.data(), frame.size());
}

// Caller holds _rotationMutex.
void CommandHandler::_replayFinishOutcome(uint32_t collectionId)
{
    if (_lastFinishOutcome.collectionId != collectionId || _lastFinishOutcome.frames.empty()) {
        logDebug() << "FINISH_COLLECTION retried for collection_id:" << collectionId << "; no stored outcome to replay";
        return;
    }
    logDebug() << "FINISH_COLLECTION retried for collection_id:" << collectionId << "; replaying"
              << _lastFinishOutcome.frames.size() << "outcome frames to GCS";
    for (const auto& frame : _lastFinishOutcome.frames) {
        std::vector<uint8_t> copy = frame;
        _mavlink->sendTunnelMessage(copy.data(), copy.size());
    }
}

void CommandHandler::replayFinishOutcome(uint32_t collectionId)
{
    std::lock_guard<std::mutex> lock(_rotationMutex);
    _replayFinishOutcome(collectionId);
}

std::string CommandHandler::rawCapture(const mavlink_tunnel_t& tunnel)
{
    logDebug() << "RAW_CAPTURE heartbeatStatus" << _mavlink->heartbeatStatus();

    if (tunnel.payload_length != sizeof(RawCaptureInfo_t)) {
        logError() << "RAW_CAPTURE - ERROR: Payload length incorrect expected:actual" << sizeof(RawCaptureInfo_t) << tunnel.payload_length;
        return "Payload length incorrect";
    }

    // Claim the SDR before answering so a START_DETECTION arriving next is refused.
    if (_dispatcher.detection().requestCapture() != DetectionCoordinator::Result::Accepted) {
        logError() << "RAW_CAPTURE - ERROR: Controller in incorrect state, detection state" << static_cast<int>(_dispatcher.detection().state());
        _mavlink->sendStatusText("Command failed. Controller in incorrect state", MAV_SEVERITY_ALERT);
        return "Controller in incorrect state";
    }

    std::string airspyError;
    auto deviceType = _simulatorMode ? AirSpyDeviceType::SIMULATOR : _connectedAirSpyType(&airspyError);
    if (deviceType == AirSpyDeviceType::NONE) {
        logError() << "RAW_CAPTURE - ERROR: AirSpy device detection failed: " << airspyError;
        _dispatcher.detection().captureFinished();
        return airspyError;
    }

    if (deviceType == AirSpyDeviceType::SIMULATOR) {
        logError() << "RAW_CAPTURE - ERROR: Raw capture is not supported in simulator mode";
        _dispatcher.detection().captureFinished();
        return "Raw capture not supported in simulator mode";
    }

    RawCaptureInfo_t rawCaptureCmd;
    memcpy(&rawCaptureCmd, tunnel.payload, sizeof(rawCaptureCmd));

    if (rawCaptureCmd.frequency_hz == 0 && _tagDatabase.size() == 0) {
        logError() << "RAW_CAPTURE - ERROR: No frequency specified and no tags configured";
        _dispatcher.detection().captureFinished();
        return "No frequency specified and no tags configured";
    }

    // constexpr: usable in the lambda without a capture (clang -Wunused-lambda-capture).
    constexpr int sampleDurationSeconds = 13;
    if (!_progress.begin(COMMAND_ID_RAW_CAPTURE, rawCaptureCmd.header.request_id, "Raw capture", sampleDurationSeconds)) {
        const std::string busy = _progress.busyMessage();
        logError() << "RAW_CAPTURE refused:" << busy;
        _dispatcher.detection().captureFinished();
        return busy;
    }

    std::thread([this, rawCaptureCmd, deviceType]() {
        RawCaptureInfo_t    rawCapture = rawCaptureCmd;
        double              frequencyMhz = rawCapture.frequency_hz != 0
                                            ? (double)rawCapture.frequency_hz / 1000000.0
                                            : (double)_tagDatabase[0].frequency_hz / 1000000.0;
        auto                logFileManager = LogFileManager::instance();

        logFileManager->rawCaptureStarted();
        const std::string clockSync = _mavlink->logClockSyncSessionStart();
        auto logDir = logFileManager->logDir(LogFileManager::RAW_CAPTURE);

        ++_rawCaptureCount;

        std::string commandStr;
        std::string captureLogPath;
        std::string captureDataPath;
        std::string sdrPathStatus;
        std::string processName;
        std::string sdrType;
        int         sampleRate = 0;
        int         gain = 0;
        double      tuneFreqMhz = 0;
        double      dcOffsetHz = 0;

        if (deviceType == AirSpyDeviceType::HF) {
            // AGC off, LNA on
            sampleRate = 768000; // 768 ksps is the default sample rate for AirSpy HF
            const int numSamples = sampleRate * sampleDurationSeconds;
            dcOffsetHz = static_cast<double>(kAirSpyHfFrequencyOffsetHz);
            tuneFreqMhz = frequencyMhz + (dcOffsetHz / 1000000.0);
            // Match start-detection tuning: capture 10 kHz above requested center to avoid the DC spike at baseband.
            // Post-processing can account for the same +10 kHz offset when interpreting frequency bins.
            captureDataPath = formatString("%s/airspy-hf.%d.dat", logDir.c_str(), _rawCaptureCount);
            commandStr = formatString("%s/repos/MavlinkTagController2/build/airspyhf_zeromq/tools/src/airspyhf_zeromq_rx -r %s -f %f -a 768000 -g off -m on -n %d",
                                      _homePath,
                                      captureDataPath.c_str(),
                                      tuneFreqMhz,
                                      numSamples);
            captureLogPath = formatString("%s/airspy-hf.%d.log", logDir.c_str(), _rawCaptureCount);
            sdrPathStatus = _sdrPathStatusText(deviceType, frequencyMhz);
            processName = "airspy-hf-capture";
            sdrType = "airspy_hf";
            logDebug() << "RAW_CAPTURE - using AirSpy HF ZeroMQ capture command";
        } else {
            sampleRate = 3000000; // 3 Msps
            const int numSamples = sampleRate * sampleDurationSeconds;
            tuneFreqMhz = frequencyMhz;
            gain = rawCapture.gain;

            captureDataPath = formatString("%s/airspy-mini.%d.dat", logDir.c_str(), _rawCaptureCount);
            commandStr = formatString("%sairspy_rx -r %s -f %f -a 3000000 -h %d -t 0 -n %d",
                                      _airspyPath.c_str(),
                                      captureDataPath.c_str(),
                                      tuneFreqMhz,
                                      gain,
                                      numSamples);
            captureLogPath = formatString("%s/airspy-mini.%d.log", logDir.c_str(), _rawCaptureCount);
            sdrPathStatus = _sdrPathStatusText(deviceType, frequencyMhz);
            processName = "airspy-mini-capture";
            sdrType = "airspy_mini";
            logDebug() << "RAW_CAPTURE - using AirSpy Mini capture command";
        }

        // Write capture metadata JSON
        {
            auto now = std::chrono::system_clock::now();
            auto epoch_s = std::chrono::duration_cast<std::chrono::seconds>(now.time_since_epoch()).count();
            std::time_t tt = std::chrono::system_clock::to_time_t(now);
            char timeBuf[64];
            std::strftime(timeBuf, sizeof(timeBuf), "%Y-%m-%dT%H:%M:%SZ", std::gmtime(&tt));

            std::string metaPath = captureDataPath.substr(0, captureDataPath.size() - 4) + ".json";
            const auto pose = _telemetryCache->telemetryForTime(secondsSinceEpoch());
            std::string vehicle = "null";
            if (pose) {
                vehicle = formatString("{ \"latitude_deg\": %s, \"longitude_deg\": %s, \"relative_altitude_m\": %s, "
                                       "\"heading_deg\": %s, \"roll_deg\": %s, \"pitch_deg\": %s }",
                                       jsonNumber(pose->position.latitude, "%.7f").c_str(),
                                       jsonNumber(pose->position.longitude, "%.7f").c_str(),
                                       jsonNumber(pose->position.relativeAltitude, "%.1f").c_str(),
                                       jsonNumber(std::fmod(pose->attitudeEuler.yawDegrees + 360.0, 360.0), "%.1f").c_str(),
                                       jsonNumber(pose->attitudeEuler.rollDegrees, "%.1f").c_str(),
                                       jsonNumber(pose->attitudeEuler.pitchDegrees, "%.1f").c_str());
            } else {
                logError() << "RAW_CAPTURE - no vehicle telemetry within 1 s of capture start; metadata vehicle is null";
            }
            std::ofstream metaFile(metaPath);
            if (metaFile.is_open()) {
                metaFile << "{\n";
                metaFile << formatString("  \"sdr\": \"%s\",\n", sdrType.c_str());
                metaFile << formatString("  \"requested_freq_mhz\": %.6f,\n", frequencyMhz);
                metaFile << formatString("  \"tune_freq_mhz\": %.6f,\n", tuneFreqMhz);
                metaFile << formatString("  \"dc_offset_hz\": %.0f,\n", dcOffsetHz);
                metaFile << formatString("  \"sample_rate_hz\": %d,\n", sampleRate);
                metaFile << formatString("  \"bandwidth_hz\": %d,\n", sampleRate);
                metaFile << formatString("  \"duration_seconds\": %d,\n", sampleDurationSeconds);
                metaFile << formatString("  \"gain\": %d,\n", gain);
                metaFile << "  \"format\": \"complex_float32\",\n";
                metaFile << formatString("  \"capture_utc\": \"%s\",\n", timeBuf);
                metaFile << formatString("  \"capture_epoch\": %lld,\n", (long long)epoch_s);
                metaFile << formatString("  \"clock_sync\": \"%s\",\n", jsonEscape(clockSync).c_str());
                metaFile << formatString("  \"vehicle\": %s,\n", vehicle.c_str());
                metaFile << formatString("  \"data_file\": \"%s\"\n", jsonEscape(captureDataPath).c_str());
                metaFile << "}\n";
                metaFile.close();
                logDebug() << "RAW_CAPTURE - metadata written to" << metaPath;
            } else {
                logError() << "RAW_CAPTURE - failed to write metadata to" << metaPath;
            }
        }

        _mavlink->sendStatusText(sdrPathStatus.c_str(), MAV_SEVERITY_INFO);

        auto airspyProcess = std::make_shared<MonitoredProcess>(
                                                    _mavlink,
                                                    processName.c_str(),
                                                    commandStr.c_str(),
                                                    captureLogPath.c_str(),
                                                    MonitoredProcess::NoPipe,
                                                    nullptr,
                                                    true /* rawCaptureProcess */);
        airspyProcess->start();

        // Capture is 13 s; the margin covers a slow device open. The SDR is
        // released only once the process is known to be gone; a child that
        // survives SIGTERM still owns the device, so stay Capturing.
        const auto captureStart = std::chrono::steady_clock::now();
        const auto captureDeadline = captureStart + std::chrono::seconds(60);
        bool exited = false;
        while (!exited && std::chrono::steady_clock::now() < captureDeadline) {
            exited = airspyProcess->waitForExit(std::chrono::seconds(1), true /* quiet */);
            const auto elapsedS = std::chrono::duration_cast<std::chrono::seconds>(std::chrono::steady_clock::now() - captureStart).count();
            _progress.update(static_cast<uint32_t>(std::min<long>(elapsedS, sampleDurationSeconds)), "Capturing");
        }
        if (!exited) {
            airspyProcess->stop();
        }
        if (airspyProcess->waitForExit(std::chrono::seconds(0))) {
            const int exitCode = airspyProcess->exitCode();
            _progress.finish(exitCode == 0, exitCode == 0 ? "Capture complete" : formatString("Capture failed (exit %d)", exitCode));
            _dispatcher.detection().captureFinished();
        } else {
            logError() << "RAW_CAPTURE - ERROR: capture process did not exit; SDR stays reserved until controller restart";
            _progress.finish(false, "Capture process hung");
            _mavlink->sendStatusText("#Capture process hung; restart controller", MAV_SEVERITY_ALERT);
        }
    }).detach();

    return ""; // Return empty string to indicate success
}

std::string CommandHandler::saveLogs(uint32_t requestId)
{
    logDebug() << "SAVE_LOGS";

    if (_mavlink->heartbeatStatus() != HEARTBEAT_STATUS_IDLE && _mavlink->heartbeatStatus() != HEARTBEAT_STATUS_HAS_TAGS) {
        logError() << "SAVE_LOGS called when not idle";
        _mavlink->sendStatusText("Command failed. Controller is not idle", MAV_SEVERITY_ALERT);
        return "Controller in incorrect state";
    }

    if (!_progress.begin(COMMAND_ID_SAVE_LOGS, requestId, "Saving logs")) {
        const std::string busy = _progress.busyMessage();
        logError() << "SAVE_LOGS refused:" << busy;
        return busy;
    }

    std::thread([this]() {
        auto logFileManager = LogFileManager::instance();
        const auto result = logFileManager->saveLogsToSDCard([this](uint32_t done, uint32_t total, const std::string& item) {
            _progress.update(done, total, item);
        });
        switch (result) {
        case LogFileManager::LogOpResult::Done:        _progress.finish(true,  "Logs saved");      break;
        case LogFileManager::LogOpResult::NothingToDo: _progress.finish(true,  "No logs to save"); break;
        case LogFileManager::LogOpResult::Failed:      _progress.finish(false, "Log save failed"); break;
        }
    }).detach();

    return "";
}

std::string CommandHandler::cleanLogs(uint32_t requestId)
{
    logDebug() << "CLEAN_LOGS";

    if (_mavlink->heartbeatStatus() != HEARTBEAT_STATUS_IDLE && _mavlink->heartbeatStatus() != HEARTBEAT_STATUS_HAS_TAGS) {
        logError() << "CLEAN_LOGS called when not idle";
        _mavlink->sendStatusText("Command failed. Controller is not idle", MAV_SEVERITY_ALERT);
        return "Controller in incorrect state";
    }

    if (!_progress.begin(COMMAND_ID_CLEAN_LOGS, requestId, "Deleting logs")) {
        const std::string busy = _progress.busyMessage();
        logError() << "CLEAN_LOGS refused:" << busy;
        return busy;
    }

    std::thread([this]() {
        auto logFileManager = LogFileManager::instance();
        const auto result = logFileManager->cleanLocalLogs([this](uint32_t done, uint32_t total, const std::string& item) {
            _progress.update(done, total, item);
        });
        switch (result) {
        case LogFileManager::LogOpResult::Done:
            _progress.finish(true, "Logs deleted");
            MavlinkSystem::instance()->sendStatusText("#Logs deleted", MAV_SEVERITY_INFO);
            break;
        case LogFileManager::LogOpResult::NothingToDo: _progress.finish(true,  "No logs to delete"); break;
        case LogFileManager::LogOpResult::Failed:      _progress.finish(false, "Log delete failed"); break;
        }
    }).detach();

    return "";
}

void CommandHandler::_handleTunnelMessage(const mavlink_message_t& message)
{
    mavlink_tunnel_t tunnel;

    mavlink_msg_tunnel_decode(&message, &tunnel);

    if (tunnel.payload_length < sizeof(HeaderInfo_t)) {
        // No request id to answer; the GCS will retry.
        logError() << "UNKNOWN received: payload too small:" << tunnel.payload_length;
        return;
    }

    logDebug() << TunnelProtocolLog::describe("received", tunnel.payload, std::min<size_t>(tunnel.payload_length, sizeof(tunnel.payload)));

    HeaderInfo_t header {};
    memcpy(&header, tunnel.payload, sizeof(header));

    size_t   ahead        = 0;
    uint32_t totalDropped = 0;
    {
        std::lock_guard<std::mutex> lock(_commandQueueMutex);
        if (_commandQueue.size() >= kCommandQueueSize) {
            totalDropped = ++_droppedCommandCount;
        } else {
            ahead = _commandQueue.size() + (_commandRunning ? 1 : 0);
            _commandQueue.push_back(tunnel);
        }
    }
    if (totalDropped) {
        // No ACK: the GCS retries, and a NACK could fail a request that is already queued.
        logError() << formatString("Command queue full (%zu): dropped %s request_id:%u (total dropped %u)",
                                   kCommandQueueSize, TunnelProtocolLog::commandName(header.command).c_str(),
                                   header.request_id, totalDropped);
        return;
    }
    _commandQueueCv.notify_one();
    if (ahead > 0) {
        logDebug() << formatString("%s request_id:%u queued behind %zu command(s)",
                                   TunnelProtocolLog::commandName(header.command).c_str(), header.request_id, ahead);
    }
}

void CommandHandler::_commandThreadMain()
{
    while (true) {
        mavlink_tunnel_t tunnel;
        {
            std::unique_lock<std::mutex> lock(_commandQueueMutex);
            _commandRunning = false;
            _commandQueueCv.wait(lock, [this]() { return _commandThreadExit || !_commandQueue.empty(); });
            if (_commandThreadExit) {
                return;
            }
            tunnel = _commandQueue.front();
            _commandQueue.pop_front();
            _commandRunning = true;
        }
        _sendCommandAck(_dispatcher.handle(tunnel));
        _closeSessionLogIfDone();
    }
}

std::string CommandHandler::_checkForAirSpy(void)
{
    std::string errorMessage;
    auto deviceType = _connectedAirSpyType(&errorMessage);

    if (deviceType == AirSpyDeviceType::MINI) {
        logDebug() << "Detected AirSpy Mini";
        return "";
    }

    if (deviceType == AirSpyDeviceType::HF) {
        logDebug() << "Detected AirSpy HF";
        return "";
    }

    return errorMessage;
}

std::string CommandHandler::_sdrPathStatusText(AirSpyDeviceType deviceType, double frequencyMhz) const
{
    if (deviceType == AirSpyDeviceType::SIMULATOR) {
        return formatString("SDR path selected: IQ Simulator @ %.3f MHz", frequencyMhz);
    }

    if (deviceType == AirSpyDeviceType::HF) {
        return formatString("SDR path selected: AirSpy HF @ %.3f MHz", frequencyMhz);
    }

    if (deviceType == AirSpyDeviceType::MINI) {
        return formatString("SDR path selected: AirSpy Mini @ %.3f MHz", frequencyMhz);
    }

    return formatString("SDR path selected: Unknown AirSpy @ %.3f MHz", frequencyMhz);
}

std::string CommandHandler::_simulatorCommand(uint32_t radioCenterFrequencyHz)
{
    // Build the iq_simulator.py command line.
    // The simulator is a drop-in replacement for airspyhf_zeromq_rx, publishing
    // IQ data at 768 kHz over ZMQ PUB on port 5555.
    //
    // We derive per-tag simulator parameters from the TagDatabase entries:
    //   --freq-offset-hz : tag frequency relative to radio center
    //   --tp             : pulse width (pulse_width_msecs / 1000)
    //   --tip            : inter-pulse interval (intra_pulse1_msecs / 1000)
    //   --snr            : --simulator level (strong=20 dB, moderate=-8 dB, marginal=-27 dB, below-marginal=-33 dB at 768 kHz)
    //   silent           : no tag arguments at all; the noise-only preset is run instead
    //
    // The venv Python is preferred so numpy/pyzmq are available.

    std::string repoDir = formatString("%s/repos/MavlinkTagController2", _homePath);
    std::string venvPython = formatString("%s/.venv/bin/python3", repoDir.c_str());
    std::string simScript  = formatString("%s/simulator/iq_simulator.py", repoDir.c_str());

    // Check if venv python exists; fall back to system python3
    std::string pythonCmd = venvPython;
    if (access(venvPython.c_str(), X_OK) != 0) {
        logDebug() << "_simulatorCommand: venv python not found, using system python3";
        pythonCmd = "python3";
    }

    const double txBearingRad = _simulatorTxBearingDeg * M_PI / 180.0;
    std::string txArgs = formatString(" --tx-offset-north-m %f --tx-offset-east-m %f --antenna %s --pri-ppm %f",
                                      kSimulatorTxRangeM * std::cos(txBearingRad),
                                      kSimulatorTxRangeM * std::sin(txBearingRad),
                                      _simulatorAntenna.c_str(),
                                      _simulatorPriPpm);
    if (_simulatorNoiseSource.db > 0.0) {
        txArgs += formatString(" --noise-source-db %f --noise-source-bearing-deg %f%s",
                               _simulatorNoiseSource.db, _simulatorNoiseSource.bearingDeg,
                               _simulatorNoiseSource.impulsive ? " --noise-source-impulsive" : "");
    }

    if (_simulatorRateSwitch.atSeconds > 0.0
        && (_simulatorPreset == "silent"
            || std::none_of(_tagDatabase.begin(), _tagDatabase.end(),
                            [](const auto& tag) { return tag.intra_pulse2_msecs != 0; }))) {
        logError() << "--sim-rate-switch ignored: no dual-rate tag configured";
    }

    // Noise only, whatever tags are configured: the "nothing heard" case.
    if (_simulatorPreset == "silent") {
        return formatString("%s -u %s --preset noise-only -P 5555%s",
                            pythonCmd.c_str(), simScript.c_str(), txArgs.c_str());
    }

    // If no tags configured, use the preset
    if (_tagDatabase.size() == 0) {
        // Signal-level names are not iq_simulator presets; fall back to a real one.
        const bool isLevelName = _simulatorPreset == "moderate" || _simulatorPreset == "marginal"
                                 || _simulatorPreset == "below-marginal" || _simulatorPreset == "competing"
                                 || _simulatorPreset == "power-line";
        return formatString("%s -u %s --preset %s -P 5555%s",
                            pythonCmd.c_str(),
                            simScript.c_str(),
                            isLevelName ? "strong" : _simulatorPreset.c_str(),
                            txArgs.c_str());
    }

    // Build per-tag arguments.
    //
    // For dual-rate tags (intra_pulse2_msecs != 0), the controller cycles
    // through a 4-phase pattern across successive pie slices so the detector
    // sees every combination:
    //
    //   Phase 0 (clean A):  --tip tipA                                     → rate_state A
    //   Phase 1 (A→B):      --tip tipA --tip-secondary tipB --switch-time T → rate_state A_TO_B
    //   Phase 2 (clean B):  --tip tipB                                     → rate_state B
    //   Phase 3 (B→A):      --tip tipB --tip-secondary tipA --switch-time T → rate_state B_TO_A
    //
    // switch_time places the rate change at the midpoint of the K-group.
    // The detector discards the first warmupSeconds of IQ data before
    // detection starts, so switch_time must land after warmup plus
    // enough lead-in pulses at the initial rate.  We use:
    //   T = warmup + (K + K/2) * tip
    // which gives K full pulses at the old rate (one complete segment)
    // then K/2 more before switching, so the transition falls mid-group
    // in the second detection cycle.
    static constexpr double warmupSeconds = 5.0;  // must match --warmup-seconds default

    uint32_t phase = _simPhase;
    _simPhase = (_simPhase + 1) % 4;

    // iq_simulator pairs each repeated per-tag flag with the tags by position,
    // so every tag passes all of them (0 = off) to keep them aligned.
    std::string tagArgs;
    for (const auto& tagInfo : _tagDatabase) {
        int32_t freqOffsetHz = static_cast<int32_t>(tagInfo.frequency_hz) - static_cast<int32_t>(radioCenterFrequencyHz);
        double tp  = tagInfo.pulse_width_msecs / 1000.0;
        double tip = tagInfo.intra_pulse1_msecs / 1000.0;
        double tipSecondary   = 0.0;
        double switchTime     = 0.0;
        double switchBackTime = 0.0;

        if (tagInfo.intra_pulse2_msecs != 0) {
            const double tipA = tip;
            const double tipB = tagInfo.intra_pulse2_msecs / 1000.0;
            const uint32_t k = tagInfo.k;   // validated in _handleTag

            if (_simulatorRateSwitch.atSeconds > 0.0) {
                // A rotation is one START_DETECTION, so the 4-phase pattern
                // below never switches inside one; this puts the switch (and
                // optional switch back) at a chosen time in the rotation.
                tipSecondary = tipB;
                switchTime   = _simulatorRateSwitch.atSeconds;
                if (_simulatorRateSwitch.burstSeconds > 0.0) {
                    switchBackTime = switchTime + _simulatorRateSwitch.burstSeconds;
                }
            } else {
                switch (phase) {
                case 0: // Clean A
                    break;
                case 1: // A → B transition
                    tipSecondary = tipB;
                    switchTime   = warmupSeconds + (k + k / 2) * tipA;
                    break;
                case 2: // Clean B
                    tip = tipB;
                    break;
                case 3: // B → A transition
                    tip          = tipB;
                    tipSecondary = tipA;
                    switchTime   = warmupSeconds + (k + k / 2) * tipB;
                    break;
                }
            }
        }
        tagArgs += formatString(" --freq-offset-hz %d --snr %f --tp %f --tip %f --phase-offset 0"
                                " --tip-secondary %f --switch-time %f --switch-back-time %f",
                                freqOffsetHz, _simulatorSnrDb, tp, tip, tipSecondary, switchTime, switchBackTime);
    }

    logDebug() << "_simulatorCommand: simPhase=" << phase
              << " (" << (phase == 0 ? "clean A" : phase == 1 ? "A->B" : phase == 2 ? "clean B" : "B->A") << ")"
              << " rate switch at:" << _simulatorRateSwitch.atSeconds << "s burst:" << _simulatorRateSwitch.burstSeconds << "s";

    // Only the first simulator tag gets the antenna pattern and path loss.
    // An interferer is therefore heading-independent: exactly the shape of
    // a false lock, which the finish-time candidate selection must reject.
    if (std::isfinite(_simulatorInterfererSnrDb) && !_tagDatabase.empty()) {
        const auto& tagInfo = _tagDatabase.front();
        int32_t freqOffsetHz = static_cast<int32_t>(tagInfo.frequency_hz) - static_cast<int32_t>(radioCenterFrequencyHz)
                               + kSimulatorInterfererOffsetHz;
        tagArgs += formatString(" --freq-offset-hz %d --snr %f --tp %f --tip %f --phase-offset 0.9"
                                " --tip-secondary 0 --switch-time 0 --switch-back-time 0",
                                freqOffsetHz, _simulatorInterfererSnrDb,
                                tagInfo.pulse_width_msecs / 1000.0, tagInfo.intra_pulse1_msecs / 1000.0);
    }

    return formatString("%s -u %s -P 5555%s%s",
                        pythonCmd.c_str(),
                        simScript.c_str(),
                        tagArgs.c_str(),
                        txArgs.c_str());
}

CommandHandler::AirSpyDeviceType CommandHandler::_connectedAirSpyType(std::string* errorMessage)
{
    logDebug() << "Checking for AirSpy devices";

    // Collect any exception messages so callers can see root cause details
    std::string exceptionDetails;

    // Startup probe found no tools; a bare name would fail the same way under cron's PATH
    // with an opaque execve error, so give the operator the fix instead.
    if (isRunningOnRPi() && _airspyPath.empty()) {
        logError() << "AirSpy tools not installed";
        if (errorMessage) {
            *errorMessage = "AirSpy tools not installed - run: sudo apt install airspy airspyhf";
        }
        return AirSpyDeviceType::NONE;
    }

    // Try airspy_info for Mini detection
    try {
        bp::ipstream pipe_stream;
        bp::ipstream error_stream;

        std::string command = _airspyPath + "airspy_info";
        bp::child child_process(command, bp::std_out > pipe_stream, bp::std_err > error_stream);

        std::string output;
        std::string errorOutput;
        std::string line;

        while (pipe_stream && std::getline(pipe_stream, line)) {
            output += line + "\n";
        }

        while (error_stream && std::getline(error_stream, line)) {
            errorOutput += line + "\n";
        }

        child_process.wait();

        // Check if Mini device is found
        if (errorOutput.find("AIRSPY_ERROR_NOT_FOUND") == std::string::npos &&
            child_process.exit_code() == 0) {
            logDebug() << "Detected AirSpy Mini";
            return AirSpyDeviceType::MINI;
        }

    } catch (const std::exception& e) {
        logError() << "Exception running airspy_info:" << e.what();
        exceptionDetails += std::string("airspy_info exception: ") + e.what() + "\n";
    }

    // Try airspyhf_info for HF detection
    try {
        bp::ipstream pipe_stream;
        bp::ipstream error_stream;

        std::string command = _airspyPath + "airspyhf_info";
        bp::child child_process(command, bp::std_out > pipe_stream, bp::std_err > error_stream);

        std::string output;
        std::string errorOutput;
        std::string line;

        while (pipe_stream && std::getline(pipe_stream, line)) {
            output += line + "\n";
        }

        while (error_stream && std::getline(error_stream, line)) {
            errorOutput += line + "\n";
        }

        child_process.wait();

        // Check if HF device is NOT found
        std::string combinedOutput = output + errorOutput;
        if (combinedOutput.find("No devices attached") == std::string::npos &&
            child_process.exit_code() == 0) {
            logDebug() << "Detected AirSpy HF";
            return AirSpyDeviceType::HF;
        }

    } catch (const std::exception& e) {
        logError() << "Exception running airspyhf_info:" << e.what();
        exceptionDetails += std::string("airspyhf_info exception: ") + e.what() + "\n";
    }

    // No device found - surface any collected exception details when available
    if (errorMessage) {
        if (!exceptionDetails.empty()) {
            *errorMessage = exceptionDetails;
        } else {
            *errorMessage = "No AirSpy device found";
        }
    }
    return AirSpyDeviceType::NONE;
}
