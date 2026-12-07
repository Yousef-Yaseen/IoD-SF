/*
 * Framework: IoD-SF
 * Case Study: Aqaba Maritime Logistics and Autonomous UAV Operations
 * Version: 1.0
 * Author: Yousef A. Yaseen
 * Email: y.yaseen@ju.edu.jo
 *
 * Component: ns-3 Wireless Network Simulation
 *
 * Description:
 * Real-time IEEE 802.11g ad hoc network simulation with
 * TapBridge integration, dynamic UAV mobility, and RSSI
 * measurement for communication-aware mission coordination.
 */

#include "ns3/core-module.h"
#include "ns3/internet-module.h"
#include "ns3/mobility-module.h"
#include "ns3/network-module.h"
#include "ns3/propagation-module.h"
#include "ns3/tap-bridge-module.h"
#include "ns3/wifi-module.h"

#include <cstdint>
#include <array>
#include <chrono>
#include <cerrno>
#include <cstring>
#include <sstream>
#include <sys/socket.h>
#include <arpa/inet.h>
#include <fcntl.h>
#include <unistd.h>
#include <fstream>
#include <iomanip>
#include <string>
#include <vector>

using namespace ns3;

NS_LOG_COMPONENT_DEFINE("UavAqaba80211gV23Experimental");

struct EndpointConfig
{
    std::string role;
    std::string tapName;
    std::string externalIp;
    Vector position;
};

static void
AssignIpv4Address(Ptr<Node> node,
                  Ptr<NetDevice> device,
                  const std::string& address)
{
    Ptr<Ipv4> ipv4 = node->GetObject<Ipv4>();

    NS_ABORT_MSG_IF(ipv4 == nullptr,
                    "Node has no IPv4 stack while assigning " << address);

    const uint32_t interfaceIndex = ipv4->AddInterface(device);

    ipv4->AddAddress(
        interfaceIndex,
        Ipv4InterfaceAddress(Ipv4Address(address.c_str()),
                             Ipv4Mask("255.255.255.0")));

    ipv4->SetMetric(interfaceIndex, 1);
    ipv4->SetUp(interfaceIndex);
}

static std::ofstream g_rssiCsv;
static std::vector<std::string> g_roles;
static NodeContainer* g_nodes = nullptr;
static int g_positionSocket = -1;
static int g_rssiSocket = -1;
static sockaddr_in g_measurementRssiAddress{};
static std::array<double, 6> g_rssiSum{};
static std::array<uint32_t, 6> g_rssiCount{};

static uint64_t
WallUnixNs()
{
    return static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::system_clock::now().time_since_epoch()).count());
}

static int
CandidateFromIp(const Ipv4Address& src)
{
    const std::string ip = src.ToString();
    if (ip == "10.0.0.12") return 2;
    if (ip == "10.0.0.13") return 3;
    if (ip == "10.0.0.14") return 4;
    if (ip == "10.0.0.15") return 5;
    return -1;
}

static void
MonitorSnifferRx(uint32_t receiverIndex,
                 Ptr<const Packet> packet,
                 uint16_t channelFreqMhz,
                 WifiTxVector txVector,
                 MpduInfo mpduInfo,
                 SignalNoiseDbm signalNoise,
                 uint16_t staId)
{
    // Operational RSSI is specifically Candidate UAV -> Leader UAV1 traffic.
    if (receiverIndex != 1)
    {
        return;
    }

    Ptr<Packet> copy = packet->Copy();
    WifiMacHeader wifiHeader;
    if (copy->RemoveHeader(wifiHeader) == 0 || !wifiHeader.IsData())
    {
        return;
    }

    LlcSnapHeader llc;
    if (copy->RemoveHeader(llc) == 0 || llc.GetType() != 0x0800)
    {
        return;
    }

    Ipv4Header ip;
    if (copy->RemoveHeader(ip) == 0 || ip.GetDestination() != Ipv4Address("10.0.0.11"))
    {
        return;
    }

    const int uid = CandidateFromIp(ip.GetSource());
    if (uid < 2 || uid > 5)
    {
        return;
    }

    g_rssiSum[uid] += signalNoise.signal;
    g_rssiCount[uid] += 1;

    if (g_rssiCsv.is_open())
    {
        g_rssiCsv << WallUnixNs() << ","
                  << std::fixed << std::setprecision(9) << Simulator::Now().GetSeconds() << ","
                  << uid << "," << ip.GetSource() << "," << ip.GetDestination() << ","
                  << std::setprecision(3) << signalNoise.signal << "," << signalNoise.noise << ","
                  << channelFreqMhz << "," << packet->GetSize() << "\n";
    }
}

static void
PollPositionUpdates()
{
    if (g_positionSocket >= 0 && g_nodes != nullptr)
    {
        char buffer[1024];
        while (true)
        {
            sockaddr_in src{};
            socklen_t slen = sizeof(src);
            const ssize_t n = recvfrom(g_positionSocket, buffer, sizeof(buffer)-1, 0,
                                       reinterpret_cast<sockaddr*>(&src), &slen);
            if (n < 0)
            {
                if (errno == EAGAIN || errno == EWOULDBLOCK) break;
                break;
            }
            buffer[n] = '\0';
            int uid = 0;
            unsigned long long sourceNs = 0, measurementNs = 0;
            double x=0.0, y=0.0, z=0.0;
            if (std::sscanf(buffer, "POS,%d,%llu,%llu,%lf,%lf,%lf",
                            &uid, &sourceNs, &measurementNs, &x, &y, &z) == 6 && uid >= 1 && uid <= 5)
            {
                // Endpoint ordering is Measurement=0, UAV1=1, ..., UAV5=5.
                Ptr<ConstantPositionMobilityModel> m = g_nodes->Get(static_cast<uint32_t>(uid))->GetObject<ConstantPositionMobilityModel>();
                if (m)
                {
                    m->SetPosition(Vector(x,y,z));
                }
            }
        }
    }
    Simulator::Schedule(MilliSeconds(20), &PollPositionUpdates);
}

static void
SendRssiFeedback()
{
    if (g_rssiSocket >= 0)
    {
        for (int uid=2; uid<=5; ++uid)
        {
            if (g_rssiCount[uid] == 0) continue;
            const double mean = g_rssiSum[uid] / static_cast<double>(g_rssiCount[uid]);
            std::ostringstream os;
            os << "RSSI," << uid << "," << WallUnixNs() << ","
               << std::fixed << std::setprecision(6) << Simulator::Now().GetSeconds() << ","
               << std::setprecision(3) << mean << "," << g_rssiCount[uid];
            const std::string msg = os.str();
            sendto(g_rssiSocket, msg.data(), msg.size(), 0,
                   reinterpret_cast<sockaddr*>(&g_measurementRssiAddress), sizeof(g_measurementRssiAddress));
            g_rssiSum[uid] = 0.0;
            g_rssiCount[uid] = 0;
        }
    }
    Simulator::Schedule(Seconds(1.0), &SendRssiFeedback);
}

int
main(int argc, char* argv[])
{
    GlobalValue::Bind("SimulatorImplementationType",
                      StringValue("ns3::RealtimeSimulatorImpl"));

    GlobalValue::Bind("ChecksumEnabled",
                      BooleanValue(true));

    // Runtime controls.
    double simTimeSeconds = 3600.0;
    bool enablePcap = false;
    bool enableRtsCts = false;
    bool enableNakagami = true;
    bool enableRssiLog = true;
    std::string rssiCsvPath = "aqaba_rssi_v23_experimental.csv";
    std::string oobBindIp = "192.168.0.128";
    std::string measurementOobIp = "192.168.0.129";
    uint16_t positionOobPort = 5702;
    uint16_t rssiOobPort = 5703;

    // NEW in v13: real-time synchronization behavior.
    // "BestEffort" lets the simulator run behind wall-clock and catch up
    // instead of aborting the run when a scheduled event misses its
    // deadline. "HardLimit" aborts on overrun past hardLimitNs.
    std::string syncMode = "BestEffort";
    uint64_t hardLimitNs = 1000000000; // 1s, only used if syncMode=HardLimit

    // Radio baseline settings.
    std::string dataRate = "ErpOfdmRate24Mbps";
    std::string controlRate = "ErpOfdmRate12Mbps";

    // Wi-Fi MAC queue settings (carried over from v12) to mitigate
    // backpressure/drops inside the simulated MAC queue on burst traffic.
    uint32_t wifiQueuePackets = 200;
    double wifiQueueDelayMs = 200.0;

    // Propagation and PHY baseline.
    double pathLossExponent = 2.0;
    double referenceLossDb = 40.046;
    double txPowerDbm = 20.0;
    double rxGainDb = 0.0;
    double ccaEdThresholdDbm = -82.0;
    double rxSensitivityDbm = -92.0;

    // Topology controls.
    double nodeSpacingMeters = 5.0;
    double gcsOffsetYMeters = -5.0;
    double attackerOffsetYMeters = 5.0;

    std::string pcapPrefix = "uav-aqaba-80211g-v23-experimental";

    CommandLine cmd(__FILE__);

    cmd.AddValue("simTime",
                 "Real-time simulation duration in seconds",
                 simTimeSeconds);

    cmd.AddValue("enablePcap",
                 "Enable per-device IEEE 802.11 radiotap PCAP capture",
                 enablePcap);

    cmd.AddValue("pcapPrefix",
                 "Prefix for optional PCAP output files",
                 pcapPrefix);

    cmd.AddValue("enableRtsCts",
                 "Force RTS/CTS for eligible unicast frames",
                 enableRtsCts);

    cmd.AddValue("enableNakagami",
                 "Add Nakagami fading after log-distance path loss",
                 enableNakagami);

    cmd.AddValue("enableRssiLog", "Enable operational Candidate-to-Leader RSSI CSV", enableRssiLog);
    cmd.AddValue("rssiCsv", "Operational RSSI CSV path", rssiCsvPath);
    cmd.AddValue("oobBindIp", "ns-3 host OOB IP used for position input", oobBindIp);
    cmd.AddValue("measurementOobIp", "Measurement VM OOB IP used for RSSI feedback", measurementOobIp);
    cmd.AddValue("positionOobPort", "OOB UDP port for position input", positionOobPort);
    cmd.AddValue("rssiOobPort", "OOB UDP port for RSSI feedback", rssiOobPort);

    cmd.AddValue("syncMode",
                 "RealtimeSimulatorImpl synchronization mode: "
                 "BestEffort or HardLimit",
                 syncMode);

    cmd.AddValue("hardLimitNs",
                 "Max lateness in ns before abort, only used if "
                 "syncMode=HardLimit",
                 hardLimitNs);

    cmd.AddValue("dataRate",
                 "Constant 802.11g unicast data mode",
                 dataRate);

    cmd.AddValue("controlRate",
                 "802.11g control and non-unicast mode",
                 controlRate);

    cmd.AddValue("wifiQueuePackets",
                 "Maximum Wi-Fi MAC queue size in packets",
                 wifiQueuePackets);

    cmd.AddValue("wifiQueueDelayMs",
                 "Maximum Wi-Fi MAC queue residence time in milliseconds",
                 wifiQueueDelayMs);

    cmd.AddValue("pathLossExponent",
                 "Log-distance propagation exponent",
                 pathLossExponent);

    cmd.AddValue("referenceLossDb",
                 "Reference path loss at one metre in dB",
                 referenceLossDb);

    cmd.AddValue("txPowerDbm",
                 "Wi-Fi PHY transmit power in dBm",
                 txPowerDbm);

    cmd.AddValue("rxGainDb",
                 "Wi-Fi PHY receive gain in dB",
                 rxGainDb);

    cmd.AddValue("ccaEdThresholdDbm",
                 "Wi-Fi PHY CCA energy-detection threshold in dBm",
                 ccaEdThresholdDbm);

    cmd.AddValue("rxSensitivityDbm",
                 "Wi-Fi PHY receive sensitivity in dBm",
                 rxSensitivityDbm);

    cmd.AddValue("nodeSpacing",
                 "Horizontal spacing between adjacent UAVs in metres",
                 nodeSpacingMeters);

    cmd.AddValue("gcsOffsetY",
                 "GCS Y-axis offset in metres",
                 gcsOffsetYMeters);

    cmd.AddValue("attackerOffsetY",
                 "Attacker Y-axis offset in metres",
                 attackerOffsetYMeters);

    cmd.Parse(argc, argv);

    NS_ABORT_MSG_IF(simTimeSeconds <= 0.0,
                    "simTime must be greater than zero");

    NS_ABORT_MSG_IF(wifiQueuePackets == 0,
                    "wifiQueuePackets must be greater than zero");

    NS_ABORT_MSG_IF(wifiQueueDelayMs <= 0.0,
                    "wifiQueueDelayMs must be greater than zero");

    NS_ABORT_MSG_IF(pathLossExponent <= 0.0,
                    "pathLossExponent must be greater than zero");

    NS_ABORT_MSG_IF(nodeSpacingMeters <= 0.0,
                    "nodeSpacing must be greater than zero");

    NS_ABORT_MSG_IF(syncMode != "BestEffort" && syncMode != "HardLimit",
                    "syncMode must be BestEffort or HardLimit");

    /*
     * NEW in v13: configure real-time synchronization behavior explicitly
     * rather than relying on the (stricter) library default.
     */
    Config::SetDefault(
        "ns3::RealtimeSimulatorImpl::SynchronizationMode",
        StringValue(syncMode));

    if (syncMode == "HardLimit")
    {
        Config::SetDefault(
            "ns3::RealtimeSimulatorImpl::HardLimit",
            TimeValue(NanoSeconds(hardLimitNs)));
    }

    /*
     * Explicitly constrain the ns-3 Wi-Fi MAC queue.
     */
    Config::SetDefault(
        "ns3::WifiMacQueue::MaxSize",
        QueueSizeValue(
            QueueSize(std::to_string(wifiQueuePackets) + "p")));

    Config::SetDefault(
        "ns3::WifiMacQueue::MaxDelay",
        TimeValue(MilliSeconds(wifiQueueDelayMs)));

    Config::SetDefault(
        "ns3::WifiRemoteStationManager::NonUnicastMode",
        StringValue(controlRate));

    Config::SetDefault(
        "ns3::WifiRemoteStationManager::RtsCtsThreshold",
        UintegerValue(enableRtsCts ? 0 : 2347));

    Config::SetDefault(
        "ns3::WifiRemoteStationManager::FragmentationThreshold",
        UintegerValue(2346));

    const std::vector<EndpointConfig> endpoints = {
        {"Measurement",
         "tap-measurement",
         "10.0.0.1",
         Vector(2.0 * nodeSpacingMeters, 2.0 * gcsOffsetYMeters, 0.0)},

        {"UAV1",
         "tap-uav1",
         "10.0.0.11",
         Vector(0.0 * nodeSpacingMeters, 0.0, 0.0)},

        {"UAV2",
         "tap-uav2",
         "10.0.0.12",
         Vector(1.0 * nodeSpacingMeters, 0.0, 0.0)},

        {"UAV3",
         "tap-uav3",
         "10.0.0.13",
         Vector(2.0 * nodeSpacingMeters, 0.0, 0.0)},

        {"UAV4",
         "tap-uav4",
         "10.0.0.14",
         Vector(3.0 * nodeSpacingMeters, 0.0, 0.0)},

        {"UAV5",
         "tap-uav5",
         "10.0.0.15",
         Vector(4.0 * nodeSpacingMeters, 0.0, 0.0)},

        {"GCS",
         "tap-gcs",
         "10.0.0.100",
         Vector(2.0 * nodeSpacingMeters, gcsOffsetYMeters, 0.0)},

        {"Attacker",
         "tap-attacker",
         "10.0.0.10",
         Vector(2.0 * nodeSpacingMeters, attackerOffsetYMeters, 0.0)}
    };

    NodeContainer nodes;
    nodes.Create(static_cast<uint32_t>(endpoints.size()));

    WifiHelper wifi;
    wifi.SetStandard(WIFI_STANDARD_80211g);

    wifi.SetRemoteStationManager(
        "ns3::ConstantRateWifiManager",
        "DataMode",
        StringValue(dataRate),
        "ControlMode",
        StringValue(controlRate));

    YansWifiChannelHelper channel;

    channel.SetPropagationDelay(
        "ns3::ConstantSpeedPropagationDelayModel");

    channel.AddPropagationLoss(
        "ns3::LogDistancePropagationLossModel",
        "Exponent",
        DoubleValue(pathLossExponent),
        "ReferenceDistance",
        DoubleValue(1.0),
        "ReferenceLoss",
        DoubleValue(referenceLossDb));

    if (enableNakagami)
    {
        channel.AddPropagationLoss(
            "ns3::NakagamiPropagationLossModel");
    }

    YansWifiPhyHelper phy;
    phy.SetChannel(channel.Create());

    phy.Set("TxPowerStart", DoubleValue(txPowerDbm));
    phy.Set("TxPowerEnd", DoubleValue(txPowerDbm));
    phy.Set("RxGain", DoubleValue(rxGainDb));
    phy.Set("CcaEdThreshold", DoubleValue(ccaEdThresholdDbm));
    phy.Set("RxSensitivity", DoubleValue(rxSensitivityDbm));

    phy.SetPcapDataLinkType(
        WifiPhyHelper::DLT_IEEE802_11_RADIO);

    WifiMacHelper mac;
    mac.SetType("ns3::AdhocWifiMac");

    NetDeviceContainer wifiDevices =
        wifi.Install(phy, mac, nodes);

    if (enableRssiLog)
    {
        g_rssiCsv.open(rssiCsvPath, std::ios::out | std::ios::trunc);
        NS_ABORT_MSG_IF(!g_rssiCsv.is_open(), "Could not open RSSI CSV: " << rssiCsvPath);
        g_rssiCsv << "wall_unix_ns,sim_time_s,uav_id,source_ip,destination_ip,rssi_dbm,noise_dbm,channel_freq_mhz,packet_bytes\n";
        g_roles.clear();
        for (const auto& endpoint : endpoints)
        {
            g_roles.push_back(endpoint.role);
        }
        for (uint32_t i = 0; i < wifiDevices.GetN(); ++i)
        {
            Ptr<WifiNetDevice> dev = DynamicCast<WifiNetDevice>(wifiDevices.Get(i));
            NS_ABORT_MSG_IF(dev == nullptr, "RSSI trace device is not WifiNetDevice");
            dev->GetPhy()->TraceConnectWithoutContext(
                "MonitorSnifferRx", MakeBoundCallback(&MonitorSnifferRx, i));
        }
    }

    MobilityHelper mobility;

    Ptr<ListPositionAllocator> positions =
        CreateObject<ListPositionAllocator>();

    for (const auto& endpoint : endpoints)
    {
        positions->Add(endpoint.position);
    }

    mobility.SetPositionAllocator(positions);

    mobility.SetMobilityModel(
        "ns3::ConstantPositionMobilityModel");

    mobility.Install(nodes);

    // Operational OOB control/feedback sockets. These use the ns-3 host OS network,
    // not the simulated 10.0.0.0/24 Wi-Fi data plane.
    g_nodes = &nodes;
    g_positionSocket = socket(AF_INET, SOCK_DGRAM, 0);
    NS_ABORT_MSG_IF(g_positionSocket < 0, "Could not create OOB position socket");
    int flags = fcntl(g_positionSocket, F_GETFL, 0);
    fcntl(g_positionSocket, F_SETFL, flags | O_NONBLOCK);
    sockaddr_in posAddr{};
    posAddr.sin_family = AF_INET;
    posAddr.sin_port = htons(positionOobPort);
    NS_ABORT_MSG_IF(inet_pton(AF_INET, oobBindIp.c_str(), &posAddr.sin_addr) != 1, "Invalid oobBindIp");
    NS_ABORT_MSG_IF(bind(g_positionSocket, reinterpret_cast<sockaddr*>(&posAddr), sizeof(posAddr)) < 0,
                    "Could not bind OOB position socket " << oobBindIp << ":" << positionOobPort << " errno=" << errno);

    g_rssiSocket = socket(AF_INET, SOCK_DGRAM, 0);
    NS_ABORT_MSG_IF(g_rssiSocket < 0, "Could not create OOB RSSI socket");
    g_measurementRssiAddress.sin_family = AF_INET;
    g_measurementRssiAddress.sin_port = htons(rssiOobPort);
    NS_ABORT_MSG_IF(inet_pton(AF_INET, measurementOobIp.c_str(), &g_measurementRssiAddress.sin_addr) != 1,
                    "Invalid measurementOobIp");

    Simulator::Schedule(MilliSeconds(20), &PollPositionUpdates);
    Simulator::Schedule(Seconds(1.0), &SendRssiFeedback);

    InternetStackHelper internetStack;
    internetStack.Install(nodes);

    for (uint32_t i = 0;
         i < static_cast<uint32_t>(endpoints.size());
         ++i)
    {
        AssignIpv4Address(nodes.Get(i),
                          wifiDevices.Get(i),
                          endpoints.at(i).externalIp);
    }

    TapBridgeHelper tapBridge;
    tapBridge.SetAttribute("Mode", StringValue("UseLocal"));

    for (uint32_t i = 0;
         i < static_cast<uint32_t>(endpoints.size());
         ++i)
    {
        tapBridge.SetAttribute(
            "DeviceName",
            StringValue(endpoints.at(i).tapName));

        tapBridge.Install(nodes.Get(i),
                          wifiDevices.Get(i));
    }

    if (enablePcap)
    {
        phy.EnablePcapAll(pcapPrefix, true);
    }

    NS_LOG_UNCOND("============================================================");
    NS_LOG_UNCOND("ns-3 v23_experimental real-time 802.11g scenario started");
    NS_LOG_UNCOND("Simulator              : RealtimeSimulatorImpl");
    NS_LOG_UNCOND("Sync mode              : " << syncMode);
    if (syncMode == "HardLimit")
    {
        NS_LOG_UNCOND("Hard limit             : " << hardLimitNs << " ns");
    }
    NS_LOG_UNCOND("Topology               : Measurement + UAV1-UAV5 + GCS + attacker");
    NS_LOG_UNCOND("TapBridge mode         : UseLocal");
    NS_LOG_UNCOND("External/ns-3 subnet   : 10.0.0.0/24");
    NS_LOG_UNCOND("Wi-Fi mode             : IEEE 802.11g ad hoc");
    NS_LOG_UNCOND("Rate manager           : ConstantRateWifiManager");
    NS_LOG_UNCOND("Data rate              : " << dataRate);
    NS_LOG_UNCOND("Control/non-unicast    : " << controlRate);
    NS_LOG_UNCOND("Wi-Fi queue size       : "
                  << wifiQueuePackets << " packets");
    NS_LOG_UNCOND("Wi-Fi queue max delay  : "
                  << wifiQueueDelayMs << " ms");
    NS_LOG_UNCOND("RTS/CTS forced         : "
                  << (enableRtsCts ? "yes" : "no"));
    NS_LOG_UNCOND("Fragmentation threshold: 2346 bytes");
    NS_LOG_UNCOND("Path-loss exponent     : " << pathLossExponent);
    NS_LOG_UNCOND("Reference loss         : "
                  << referenceLossDb << " dB");
    NS_LOG_UNCOND("TX power               : "
                  << txPowerDbm << " dBm");
    NS_LOG_UNCOND("RX gain                : "
                  << rxGainDb << " dB");
    NS_LOG_UNCOND("CCA ED threshold       : "
                  << ccaEdThresholdDbm << " dBm");
    NS_LOG_UNCOND("RX sensitivity         : "
                  << rxSensitivityDbm << " dBm");
    NS_LOG_UNCOND("Nakagami fading        : "
                  << (enableNakagami ? "enabled" : "disabled"));
    NS_LOG_UNCOND("PCAP capture           : "
                  << (enablePcap ? "enabled" : "disabled"));
    NS_LOG_UNCOND("RSSI CSV logging       : "
                  << (enableRssiLog ? rssiCsvPath : "disabled"));
    NS_LOG_UNCOND("Simulation duration    : "
                  << simTimeSeconds << " seconds");
    NS_LOG_UNCOND("============================================================");

    for (uint32_t i = 0;
         i < static_cast<uint32_t>(endpoints.size());
         ++i)
    {
        const auto& endpoint = endpoints.at(i);

        Ptr<WifiNetDevice> wifiDevice =
            DynamicCast<WifiNetDevice>(wifiDevices.Get(i));

        NS_ABORT_MSG_IF(
            wifiDevice == nullptr,
            "Device at index " << i << " is not a WifiNetDevice");

        NS_LOG_UNCOND(
            "Node " << i
            << " | role=" << endpoint.role
            << " | ip=" << endpoint.externalIp
            << " | tap=" << endpoint.tapName
            << " | wifiMac=" << wifiDevice->GetAddress()
            << " | position=("
            << endpoint.position.x << ", "
            << endpoint.position.y << ", "
            << endpoint.position.z << ")");
    }

    NS_LOG_UNCOND("============================================================");
    NS_LOG_UNCOND(
        "Validation: communication must stop when this ns-3 process stops.");

    Simulator::Stop(Seconds(simTimeSeconds));
    Simulator::Run();
    Simulator::Destroy();

    if (g_rssiCsv.is_open())
    {
        g_rssiCsv.flush();
        g_rssiCsv.close();
    }

    NS_LOG_UNCOND(
        "ns-3 v23_experimental simulation stopped cleanly.");

    return 0;
}
