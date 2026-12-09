/* -*- Mode:C++; c-file-style:"gnu"; indent-tabs-mode:nil; -*- */
/*
 * Heterogeneous Wireless (LoRaWAN + BLE/LR-WPAN) Group-based IoT Simulation
 */

#include "ns3/const.h"
#include "ns3/util.h"
#include "ns3/tracer.h"
#include "ns3/node_payload.h"
#include "ns3/logger.h"
#include "ns3/garbage_station.h"
#include "ns3/group_node.h"

#include "ns3/simulator.h"
#include "ns3/constant-position-mobility-model.h"
#include "ns3/node-container.h"
#include "ns3/position-allocator.h"
#include "ns3/command-line.h"
#include "ns3/names.h"
#include "ns3/config.h"
#include "ns3/string.h"
#include "ns3/core-module.h"

#include "ns3/lora-helper.h"
#include "ns3/mobility-helper.h"
#include "ns3/basic-energy-source-helper.h"
#include "ns3/lora-radio-energy-model-helper.h"
#include "ns3/file-helper.h"
#include "ns3/trace-helper.h"
#include "ns3/forwarder-helper.h"
#include "ns3/network-server-helper.h"

#include <ns3/lr-wpan-net-device.h>
#include <ns3/propagation-loss-model.h>
#include <ns3/propagation-delay-model.h>
#include <ns3/single-model-spectrum-channel.h>
#include "ns3/lr-wpan-helper.h"
#include "ns3/lr-wpan-mac-header.h"

#include <algorithm>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <unordered_map>
#include <vector>

using namespace ns3;
using namespace lorawan;

NS_LOG_COMPONENT_DEFINE ("HeterogeneousWirelessNetworkModel");

namespace {

struct SimConfig {
    bool enable_grouping = tarako::TarakoConst::EnableGrouping;
    bool enable_pairing_group = tarako::TarakoConst::EnablePairingGroup;
    bool enable_equalization = tarako::TarakoConst::EnableEqualization;
    double sim_hours = 4.0;
    std::string map_file = "./scratch/test_copy.csv";
    std::string pair_file = "./scratch/grouping.csv";
    std::string output_dir = "./scratch/heterogeneous_wireless";
};

std::string FormatBleShortAddress(uint32_t index)
{
    std::stringstream ss;
    ss << std::hex << std::setw(4) << std::setfill('0') << (index + 1);
    std::string s = ss.str();
    s.insert(2, 1, ':');
    return s;
}

std::vector<tarako::TarakoNodeData> BuildInitialNodes(
    const std::string& map_file,
    Ptr<ListPositionAllocator> ed_allocator
)
{
    const auto garbage_boxes = tarako::TarakoUtil::GetGarbageBox(map_file);
    std::vector<tarako::TarakoNodeData> nodes;
    int cnt_node = 0;

    auto add_node = [&](const std::string& box_id, const Vector3D& pos) {
        ed_allocator->Add(pos);
        tarako::TarakoNodeData node;
        node.id = cnt_node++;
        node.position = pos;
        node.belong_to = box_id;
        nodes.push_back(node);
    };

    for (const auto& g_box : garbage_boxes) {
        if (g_box.burnable) {
            add_node(g_box.id, Vector(g_box.latitude, g_box.longitude, 1));
        }
        if (g_box.incombustible) {
            add_node(g_box.id, Vector(g_box.latitude + 0.003, g_box.longitude, 1));
        }
        if (g_box.resource) {
            add_node(g_box.id, Vector(g_box.latitude - 0.003, g_box.longitude, 1));
        }
    }
    return nodes;
}

void AssignGroupRole(
    tarako::TarakoNodeData& node_data,
    const std::vector<tarako::TarakoNodeData>& all_nodes,
    const NetDeviceContainer& ed_net_devices,
    const SimConfig& cfg
)
{
    node_data.EnableGrouping = cfg.enable_grouping;
    node_data.EnableEqualization = cfg.enable_equalization;

    if (!cfg.enable_grouping) {
        node_data.current_status = tarako::TarakoNodeStatus::only_lorawan;
        return;
    }

    std::vector<std::string> pair_organizes;
    if (cfg.enable_pairing_group) {
        pair_organizes = tarako::TarakoUtil::GetPairGarbageBox(cfg.pair_file, node_data.belong_to);
    }

    for (const auto& t_node : all_nodes) {
        if (t_node.id == node_data.id) {
            continue;
        }
        bool same_group = (t_node.belong_to == node_data.belong_to);
        if (!same_group && cfg.enable_pairing_group) {
            for (const auto& org : pair_organizes) {
                if (t_node.belong_to == org) {
                    same_group = true;
                    break;
                }
            }
        }
        if (same_group) {
            auto peer_lora = ed_net_devices.Get(t_node.id)
                ->GetObject<LoraNetDevice>()->GetMac()->GetObject<EndDeviceLorawanMac>()
                ->GetDeviceAddress().GetNwkAddr();
            node_data.group_node_addrs.emplace_back(static_cast<int>(peer_lora), t_node.ble_network_addr);
        }
    }

    if (node_data.group_node_addrs.empty()) {
        node_data.current_status = tarako::TarakoNodeStatus::only_lorawan;
        return;
    }

    node_data.leader_node_addr = tarako::TarakoUtil::GetFirstLeader(
        node_data.group_node_addrs,
        node_data.lora_network_addr,
        node_data.ble_network_addr
    );
    if (node_data.ble_network_addr == node_data.leader_node_addr) {
        node_data.current_status = tarako::TarakoNodeStatus::group_leader;
    } else {
        node_data.current_status = tarako::TarakoNodeStatus::group_member;
    }
}

void WriteSimulationLogs(
    std::unordered_map<int, tarako::TarakoNodeData>& node_map,
    const SimConfig& cfg
)
{
    std::string file_prefix = tarako::TarakoUtil::GetCurrentTimeStamp();
    std::string base_file_name = "_lorawan_log.csv";
    if (cfg.enable_grouping && cfg.enable_equalization) {
        base_file_name = "_group_with_eq_log.csv";
    } else if (cfg.enable_grouping) {
        base_file_name = "_group_without_eq_log.csv";
    }

    const std::string log_file_path = cfg.output_dir + "/" + file_prefix + base_file_name;
    const std::string ec_log_file_name = cfg.output_dir + "/" + file_prefix + "_ec_log.csv";

    AsciiTraceHelper ascii;
    Ptr<OutputStreamWrapper> log_stream = ascii.CreateFileStream(log_file_path);
    Ptr<OutputStreamWrapper> ec_stream = ascii.CreateFileStream(ec_log_file_name);

    *log_stream->GetStream()
        << "id,pos_x,pos_y,pos_z,lora_network_addr,ble_network_addr,"
        << "activation_time,connection_interval,"
        << "total_energy_consumption,lora_energy_consumption,ble_energy_consumption"
        << std::endl;

    for (auto& kv : node_map) {
        auto& node = kv.second;
        if (cfg.enable_grouping) {
            node.ble_energy_consumption = tarako::CalcBleEnergy(
                node.sent_packets_by_ble.size(),
                node.received_packets_by_ble.size()
            );
        } else {
            node.ble_energy_consumption = 0.0;
        }
        node.total_energy_consumption = node.lora_energy_consumption + node.ble_energy_consumption;

        *log_stream->GetStream()
            << node.id << ","
            << node.position.x << "," << node.position.y << "," << node.position.z << ","
            << node.lora_network_addr << "," << node.ble_network_addr << ","
            << std::fixed << node.activate_time.GetSeconds() << ","
            << std::fixed << node.conn_interval.GetSeconds() << ","
            << node.total_energy_consumption << ","
            << node.lora_energy_consumption << ","
            << node.ble_energy_consumption << std::endl;

        for (double ec : node.stack_lora_ec) {
            *ec_stream->GetStream() << std::fixed << node.id << "," << ec << std::endl;
        }
    }

    if (cfg.enable_grouping) {
        const std::string pair_file_path = cfg.output_dir + "/" + file_prefix + "_group_pair.csv";
        Ptr<OutputStreamWrapper> pair_stream = ascii.CreateFileStream(pair_file_path);
        for (const auto& kv : node_map) {
            const auto& node = kv.second;
            for (const auto& pair : node.group_node_addrs) {
                *pair_stream->GetStream()
                    << node.id << "," << node.lora_network_addr << "," << std::get<0>(pair) << std::endl;
            }
        }
    }

    const std::string event_file_path = cfg.output_dir + "/" + file_prefix + "_events.csv";
    Ptr<OutputStreamWrapper> ev_stream = ascii.CreateFileStream(event_file_path);
    *ev_stream->GetStream() << "time_s,type,node_id,src_ble,dst_ble,detail" << std::endl;
    for (const auto& ev : tarako::GetSimEvents()) {
        *ev_stream->GetStream()
            << std::fixed << std::setprecision(6) << ev.time_s << ","
            << ev.type << "," << ev.node_id << ","
            << ev.src_ble << "," << ev.dst_ble << "," << ev.detail << std::endl;
    }

    std::cout << "[INFO] Wrote log: " << log_file_path << std::endl;
    std::cout << "[INFO] Wrote events: " << event_file_path << std::endl;
}

} // namespace

int main (int argc, char *argv[])
{
    SimConfig cfg;
    CommandLine cmd;
    cmd.AddValue("grouping", "Enable heterogeneous wireless grouping", cfg.enable_grouping);
    cmd.AddValue("pairing", "Enable pairing across adjacent stations", cfg.enable_pairing_group);
    cmd.AddValue("equalization", "Enable GL rotation equalization", cfg.enable_equalization);
    cmd.AddValue("hours", "Simulation duration in hours", cfg.sim_hours);
    cmd.AddValue("mapFile", "Path to garbage box map CSV", cfg.map_file);
    cmd.AddValue("pairFile", "Path to group pairing CSV", cfg.pair_file);
    cmd.AddValue("outputDir", "Directory for output CSV logs", cfg.output_dir);
    cmd.Parse(argc, argv);

    tarako::ClearSimEvents();
    LogComponentEnableAll(LOG_PREFIX_FUNC);
    LogComponentEnableAll(LOG_PREFIX_NODE);
    LogComponentEnableAll(LOG_PREFIX_TIME);
    Config::SetDefault("ns3::EndDeviceLorawanMac::DRControl", BooleanValue(true));

    // 1. Build End Devices from CSV
    Ptr<ListPositionAllocator> ed_allocator = CreateObject<ListPositionAllocator>();
    std::vector<tarako::TarakoNodeData> tarako_nodes = BuildInitialNodes(cfg.map_file, ed_allocator);

    NodeContainer end_devices;
    end_devices.Create(tarako_nodes.size());
    MobilityHelper mobility_ed;
    mobility_ed.SetMobilityModel("ns3::ConstantPositionMobilityModel");
    mobility_ed.SetPositionAllocator(ed_allocator);
    mobility_ed.Install(end_devices);

    // 2. LoRaWAN Gateway
    NodeContainer gateways;
    gateways.Create(1);
    Ptr<ListPositionAllocator> gw_allocator = CreateObject<ListPositionAllocator>();
    gw_allocator->Add(Vector(34.984811, 136.962978, 15.0)); // 東浦町立北部中学校
    MobilityHelper mobility_gw;
    mobility_gw.SetMobilityModel("ns3::ConstantPositionMobilityModel");
    mobility_gw.SetPositionAllocator(gw_allocator);
    mobility_gw.Install(gateways);

    // 3. LoRaWAN Channel & Helpers
    Ptr<LogDistancePropagationLossModel> loss = CreateObject<LogDistancePropagationLossModel>();
    loss->SetPathLossExponent(3.76);
    loss->SetReference(1, 7.7);
    Ptr<PropagationDelayModel> delay = CreateObject<ConstantSpeedPropagationDelayModel>();
    Ptr<LoraChannel> channel = CreateObject<LoraChannel>(loss, delay);

    LoraPhyHelper lora_phy_helper;
    LorawanMacHelper lora_mac_helper;
    LoraHelper lora_helper;
    lora_phy_helper.SetChannel(channel);
    lora_helper.EnablePacketTracking();

    Ptr<LoraDeviceAddressGenerator> addr_gen = CreateObject<LoraDeviceAddressGenerator>(54, 1864);
    lora_phy_helper.SetDeviceType(LoraPhyHelper::ED);
    lora_mac_helper.SetDeviceType(LorawanMacHelper::ED_A);
    lora_mac_helper.SetAddressGenerator(addr_gen);
    lora_mac_helper.SetRegion(LorawanMacHelper::EU);
    NetDeviceContainer ed_net_devices = lora_helper.Install(lora_phy_helper, lora_mac_helper, end_devices);

    lora_phy_helper.SetDeviceType(LoraPhyHelper::GW);
    lora_mac_helper.SetDeviceType(LorawanMacHelper::GW);
    lora_helper.Install(lora_phy_helper, lora_mac_helper, gateways);
    lora_mac_helper.SetSpreadingFactorsUp(end_devices, gateways, channel);

    // 4. Energy Model
    BasicEnergySourceHelper basic_src_helper;
    basic_src_helper.Set("BasicEnergySourceInitialEnergyJ", DoubleValue(10000));
    basic_src_helper.Set("BasicEnergySupplyVoltageV", DoubleValue(3.3));
    LoraRadioEnergyModelHelper radio_energy_helper;
    radio_energy_helper.Set("StandbyCurrentA", DoubleValue(0.0014));
    radio_energy_helper.Set("TxCurrentA", DoubleValue(0.028));
    radio_energy_helper.Set("SleepCurrentA", DoubleValue(0.0000015));
    radio_energy_helper.Set("RxCurrentA", DoubleValue(0.0112));
    radio_energy_helper.SetTxCurrentModel("ns3::ConstantLoraTxCurrentModel", "TxCurrent", DoubleValue(0.028));
    EnergySourceContainer lora_energy_sources = basic_src_helper.Install(end_devices);
    Names::Add("/Names/EnergySource", lora_energy_sources.Get(0));
    DeviceEnergyModelContainer device_energy_models = radio_energy_helper.Install(ed_net_devices, lora_energy_sources);

    // 5. Network Server & Forwarder
    NodeContainer network_servers;
    network_servers.Create(1);
    NetworkServerHelper network_server_helper;
    network_server_helper.SetGateways(gateways);
    network_server_helper.SetEndDevices(end_devices);
    network_server_helper.EnableAdr(true);
    network_server_helper.SetAdr("ns3::AdrComponent");
    ApplicationContainer lora_network_apps = network_server_helper.Install(network_servers);
    ForwarderHelper forwarder_helper;
    forwarder_helper.Install(gateways);

    // 6. Short-range (LR-WPAN / BLE-modeled) Channel & Node State Map
    for (uint32_t i = 0; i < end_devices.GetN(); ++i) {
        tarako_nodes[i].ble_network_addr = FormatBleShortAddress(i);
    }

    Ptr<SingleModelSpectrumChannel> lr_wpan_channel = CreateObject<SingleModelSpectrumChannel>();
    lr_wpan_channel->AddPropagationLossModel(CreateObject<LogDistancePropagationLossModel>());
    lr_wpan_channel->SetPropagationDelayModel(CreateObject<ConstantSpeedPropagationDelayModel>());

    std::unordered_map<int, tarako::TarakoNodeData> trace_node_data_map;
    trace_node_data_map.reserve(ed_net_devices.GetN());

    for (uint32_t i = 0; i < ed_net_devices.GetN(); ++i) {
        tarako::TarakoNodeData node_data = tarako_nodes[i];
        node_data.activate_time = Minutes(1);
        node_data.conn_interval = Minutes(10);

        node_data.lora_net_device = ed_net_devices.Get(i)->GetObject<LoraNetDevice>();
        node_data.lora_network_addr = node_data.lora_net_device->GetMac()
            ->GetObject<EndDeviceLorawanMac>()->GetDeviceAddress().GetNwkAddr();
        node_data.lora_net_device->GetMac()->GetObject<EndDeviceLorawanMac>()->SetDataRate(5);

        Ptr<LrWpanNetDevice> lr_wpan_net_device = CreateObject<LrWpanNetDevice>();
        lr_wpan_net_device->SetAddress(Mac16Address(node_data.ble_network_addr.c_str()));
        lr_wpan_net_device->SetChannel(lr_wpan_channel);
        end_devices.Get(i)->AddDevice(lr_wpan_net_device);
        node_data.lr_wpan_net_device = lr_wpan_net_device;
        node_data.lr_wpan_net_device->GetMac()->SetMcpsDataConfirmCallback(
            MakeCallback(&tarako::DataConfirm)
        );

        AssignGroupRole(node_data, tarako_nodes, ed_net_devices, cfg);
        std::string init_role = (node_data.current_status == tarako::TarakoNodeStatus::group_leader)
            ? "INIT_GL"
            : (node_data.current_status == tarako::TarakoNodeStatus::group_member ? "INIT_GM" : "INIT_LORA");
        tarako::RecordSimEvent(init_role, node_data.id, node_data.ble_network_addr,
                               node_data.leader_node_addr, node_data.belong_to);
        trace_node_data_map[node_data.lora_network_addr] = node_data;
    }

    // 7. Connect Traces & Schedule Events
    Ptr<NetworkServer> ns = lora_network_apps.Get(0)->GetObject<NetworkServer>();
    ns->TraceConnectWithoutContext(
        "ReceivedPacket",
        MakeBoundCallback(&tarako::OnPacketRecievedAtNetworkServerForGroup, &trace_node_data_map)
    );
    ns->SetStartTime(Seconds(0));

    for (auto& kv : trace_node_data_map) {
        auto& node = kv.second;
        device_energy_models.Get(node.id)->TraceConnectWithoutContext(
            "TotalEnergyConsumption",
            MakeBoundCallback(&tarako::OnLoRaWANEnergyConsumptionChangeForGroup, &node)
        );
        node.lr_wpan_net_device->GetMac()->SetMcpsDataIndicationCallback(
            MakeBoundCallback(&tarako::DataIndication, &node)
        );
        Simulator::Schedule(node.activate_time, &tarako::OnActivateNodeForGroup, &node);
    }

    // 8. Run Simulation & Write Logs
    Simulator::Stop(Hours(cfg.sim_hours));
    Simulator::Run();
    Simulator::Destroy();

    WriteSimulationLogs(trace_node_data_map, cfg);
    return 0;
}
