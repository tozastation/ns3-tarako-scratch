/* -*- Mode:C++; c-file-style:"gnu"; indent-tabs-mode:nil; -*- */
/*
 * Baseline LoRaWAN-only IoT Simulation (no BLE grouping)
 */

#include "ns3/const.h"
#include "ns3/garbage_station.h"
#include "ns3/logger.h"
#include "ns3/node_info.h"
#include "ns3/payload.h"
#include "ns3/tarako-application.h"
#include "ns3/tarako-helper.h"
#include "ns3/tracer.h"
#include "ns3/util.h"

#include "ns3/assert.h"
#include "ns3/basic-energy-source-helper.h"
#include "ns3/boolean.h"
#include "ns3/command-line.h"
#include "ns3/config.h"
#include "ns3/constant-position-mobility-model.h"
#include "ns3/core-module.h"
#include "ns3/file-helper.h"
#include "ns3/forwarder-helper.h"
#include "ns3/lora-helper.h"
#include "ns3/lora-radio-energy-model-helper.h"
#include "ns3/mobility-helper.h"
#include "ns3/names.h"
#include "ns3/network-server-helper.h"
#include "ns3/node-container.h"
#include "ns3/position-allocator.h"
#include "ns3/propagation-delay-model.h"
#include "ns3/propagation-loss-model.h"
#include "ns3/random-variable-stream.h"
#include "ns3/rng-seed-manager.h"
#include "ns3/simulator.h"
#include "ns3/trace-helper.h"

#include <cstdint>
#include <iostream>
#include <string>
#include <unordered_map>
#include <vector>

using namespace ns3;
using namespace lorawan;

NS_LOG_COMPONENT_DEFINE ("OnlyLoRaWANNetworkModel");

int
main (int argc, char* argv[])
{
  double sim_hours = 24.0;
  uint32_t run_number = 1;
  std::string map_file = "./scratch/test_copy.csv";
  std::string output_dir = "./scratch/only_lorawan/";

  CommandLine cmd;
  cmd.AddValue ("hours", "Simulation duration in hours", sim_hours);
  cmd.AddValue ("run", "ns-3 RngSeedManager run number for reproducibility", run_number);
  cmd.AddValue ("mapFile", "Path to garbage box map CSV", map_file);
  cmd.AddValue ("outputDir", "Output directory prefix (trailing slash)", output_dir);
  cmd.Parse (argc, argv);

  // [ns-3のお作法] 乱数シードと Run 番号を明示設定して再現性を保証する。
  RngSeedManager::SetSeed (1);
  RngSeedManager::SetRun (run_number);

  LogComponentEnableAll (LOG_PREFIX_FUNC);
  LogComponentEnableAll (LOG_PREFIX_NODE);
  LogComponentEnableAll (LOG_PREFIX_TIME);
  Config::SetDefault ("ns3::EndDeviceLorawanMac::DRControl", BooleanValue (true));

  // 1. Read Garbage Stations via TarakoUtil::GetGarbageBox
  // [C++のお作法] 旧コードでは独自に CSV を読み、LATITUDE/LONGITUDE 列番号の逆転や
  // 先頭行スキップのバグがあった。共通ユーティリティを使うことで仕様を一元化する。
  const std::vector<tarako::GarbageBox> g_stations = tarako::TarakoUtil::GetGarbageBox (map_file);

  Ptr<ListPositionAllocator> allocator = CreateObject<ListPositionAllocator> ();
  std::vector<Vector> geo_positions;
  std::vector<std::string> station_ids;

  auto add_station_node = [&] (const std::string& id,
                               double lat,
                               double lon,
                               double offset_m) {
    Vector cartesian = tarako::TarakoUtil::GeographicToCartesian (lat, lon, 1.0);
    cartesian.x += offset_m;
    allocator->Add (cartesian);
    geo_positions.emplace_back (lat, lon, 1.0);
    station_ids.push_back (id);
  };

  for (const auto& g_station : g_stations)
    {
      if (g_station.burnable)
        {
          add_station_node (g_station.id, g_station.latitude, g_station.longitude, 0.0);
        }
      if (g_station.incombustible)
        {
          add_station_node (g_station.id,
                            g_station.latitude,
                            g_station.longitude,
                            tarako::TarakoConst::CO_LOCATED_NODE_OFFSET_M);
        }
      if (g_station.resource)
        {
          add_station_node (g_station.id,
                            g_station.latitude,
                            g_station.longitude,
                            -tarako::TarakoConst::CO_LOCATED_NODE_OFFSET_M);
        }
    }

  // 2. End Devices & Mobility
  NodeContainer end_devices;
  end_devices.Create (station_ids.size ());
  MobilityHelper mobility_ed;
  mobility_ed.SetMobilityModel ("ns3::ConstantPositionMobilityModel");
  mobility_ed.SetPositionAllocator (allocator);
  mobility_ed.Install (end_devices);

  // 3. Channel
  Ptr<LogDistancePropagationLossModel> loss = CreateObject<LogDistancePropagationLossModel> ();
  loss->SetPathLossExponent (3.76);
  loss->SetReference (1, 7.7);
  Ptr<UniformRandomVariable> x = CreateObject<UniformRandomVariable> ();
  x->SetAttribute ("Min", DoubleValue (0.0));
  x->SetAttribute ("Max", DoubleValue (10.0));
  Ptr<RandomPropagationLossModel> random_loss = CreateObject<RandomPropagationLossModel> ();
  random_loss->SetAttribute ("Variable", PointerValue (x));
  loss->SetNext (random_loss);
  Ptr<PropagationDelayModel> delay = CreateObject<ConstantSpeedPropagationDelayModel> ();
  Ptr<LoraChannel> channel = CreateObject<LoraChannel> (loss, delay);

  LoraPhyHelper phy_helper;
  phy_helper.SetChannel (channel);
  LorawanMacHelper mac_helper;
  LoraHelper helper;
  helper.EnablePacketTracking ();

  // 4. Gateways
  NodeContainer gateways;
  gateways.Create (3);
  Ptr<ListPositionAllocator> gw_allocator = CreateObject<ListPositionAllocator> ();
  gw_allocator->Add (tarako::TarakoUtil::GeographicToCartesian (34.969392, 136.924615, 15.0));
  gw_allocator->Add (tarako::TarakoUtil::GeographicToCartesian (34.953981, 136.962864, 15.0));
  gw_allocator->Add (tarako::TarakoUtil::GeographicToCartesian (34.973183, 136.967018, 15.0));
  MobilityHelper mobility_gw;
  mobility_gw.SetMobilityModel ("ns3::ConstantPositionMobilityModel");
  mobility_gw.SetPositionAllocator (gw_allocator);
  mobility_gw.Install (gateways);

  phy_helper.SetDeviceType (LoraPhyHelper::GW);
  mac_helper.SetDeviceType (LorawanMacHelper::GW);
  mac_helper.SetRegion (LorawanMacHelper::EU);
  helper.Install (phy_helper, mac_helper, gateways);

  // 5. End Device LoRaWAN Stack
  Ptr<LoraDeviceAddressGenerator> addr_gen = CreateObject<LoraDeviceAddressGenerator> (54, 1864);
  phy_helper.SetDeviceType (LoraPhyHelper::ED);
  mac_helper.SetDeviceType (LorawanMacHelper::ED_A);
  mac_helper.SetAddressGenerator (addr_gen);
  mac_helper.SetRegion (LorawanMacHelper::EU);
  NetDeviceContainer ed_net_devices = helper.Install (phy_helper, mac_helper, end_devices);
  mac_helper.SetSpreadingFactorsUp (end_devices, gateways, channel);

  // 6. Energy Model
  BasicEnergySourceHelper basic_source_helper;
  basic_source_helper.Set ("BasicEnergySourceInitialEnergyJ", DoubleValue (10000));
  basic_source_helper.Set ("BasicEnergySupplyVoltageV", DoubleValue (3.3));
  LoraRadioEnergyModelHelper radio_energy_helper;
  radio_energy_helper.Set ("StandbyCurrentA", DoubleValue (0.0014));
  radio_energy_helper.Set ("TxCurrentA", DoubleValue (0.028));
  radio_energy_helper.Set ("SleepCurrentA", DoubleValue (0.0000015));
  radio_energy_helper.Set ("RxCurrentA", DoubleValue (0.0112));
  radio_energy_helper.SetTxCurrentModel ("ns3::ConstantLoraTxCurrentModel", "TxCurrent", DoubleValue (0.028));
  EnergySourceContainer sources = basic_source_helper.Install (end_devices);
  Names::Add ("/Names/EnergySource", sources.Get (0));
  DeviceEnergyModelContainer device_models = radio_energy_helper.Install (ed_net_devices, sources);

  // 7. Network Server & Forwarder
  NodeContainer network_servers;
  network_servers.Create (1);
  NetworkServerHelper network_server_helper;
  network_server_helper.SetGateways (gateways);
  network_server_helper.SetEndDevices (end_devices);
  network_server_helper.EnableAdr (true);
  network_server_helper.SetAdr ("ns3::AdrComponent");
  ApplicationContainer ns_apps = network_server_helper.Install (network_servers);
  ForwarderHelper forwarder_helper;
  forwarder_helper.Install (gateways);

  // 8. Install TarakoApplication in OnlyLoRaWAN mode
  // [ns-3のお作法] 旧コードの生ポインタ・手動 new uint8_t[] リーク・std::random_device を
  // 廃止し、TarakoHelper + TarakoApplication に統一する。
  tarako::TarakoHelper tarako_helper;
  tarako_helper.SetAttribute ("ConnectionInterval", TimeValue (Minutes (10)));
  tarako_helper.SetAttribute ("EnableGrouping", BooleanValue (false));
  tarako_helper.SetAttribute ("EnableEqualization", BooleanValue (false));
  ApplicationContainer tarako_apps = tarako_helper.Install (end_devices);
  tarako_helper.AssignStreams (tarako_apps, 200);

  std::unordered_map<uint32_t, tarako::NodeInfo> node_map;
  node_map.reserve (ed_net_devices.GetN ());

  for (uint32_t i = 0; i < ed_net_devices.GetN (); ++i)
    {
      Ptr<LoraNetDevice> lora_dev = ed_net_devices.Get (i)->GetObject<LoraNetDevice> ();
      NS_ASSERT_MSG (lora_dev != nullptr, "Expected LoraNetDevice");
      const uint32_t nwk_addr =
          lora_dev->GetMac ()->GetObject<EndDeviceLorawanMac> ()->GetDeviceAddress ().GetNwkAddr ();

      tarako::NodeInfo node_info;
      // [C++のお作法] 旧コードの `node_info.id = i;` は std::string::operator=(char) を
      // 呼び出し ASCII 制御文字が入るバグだったため、std::to_string(i) で文字列化する。
      node_info.id = std::to_string (i);
      auto inserted = node_map.emplace (nwk_addr, std::move (node_info));

      Ptr<tarako::TarakoApplication> app = tarako_apps.Get (i)->GetObject<tarako::TarakoApplication> ();
      NS_ASSERT_MSG (app != nullptr, "Expected TarakoApplication");
      app->SetNodeIndex (i);
      app->SetBelongTo (station_ids[i]);
      app->SetGeoPosition (geo_positions[i]);
      app->SetLoraNetDevice (lora_dev);
      app->SetLoraNetworkAddress (nwk_addr);
      app->SetCurrentStatus (tarako::TarakoNodeStatus::OnlyLoRaWAN);
      app->SetActivationTime (Seconds (60.0 * static_cast<double> (i) + 1.0));

      device_models.Get (i)->TraceConnectWithoutContext (
          "TotalEnergyConsumption",
          MakeBoundCallback (&tarako::OnLoRaWANEnergyConsumptionChange, &inserted.first->second));
    }

  Ptr<NetworkServer> ns = ns_apps.Get (0)->GetObject<NetworkServer> ();
  NS_ASSERT_MSG (ns != nullptr, "Expected NetworkServer");
  ns->TraceConnectWithoutContext (
      "ReceivedPacket",
      MakeBoundCallback (&tarako::OnPacketReceivedAtNetworkServer, &node_map));
  ns->SetStartTime (Seconds (0));

  const Time simulation_time = Hours (sim_hours);
  tarako_apps.Start (Seconds (0));
  tarako_apps.Stop (simulation_time);

  Simulator::Stop (simulation_time);
  Simulator::Run ();

  tarako::TarakoLogger::WriteLog (node_map, output_dir);
  LoraPacketTracker& tracker = helper.GetPacketTracker ();
  std::cout << tracker.CountMacPacketsGlobally (Seconds (0), simulation_time + Minutes (1))
            << std::endl;

  Simulator::Destroy ();
  return 0;
}
