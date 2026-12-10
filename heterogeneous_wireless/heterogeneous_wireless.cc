/* -*- Mode:C++; c-file-style:"gnu"; indent-tabs-mode:nil; -*- */
/*
 * Heterogeneous Wireless (LoRaWAN + BLE/LR-WPAN) Group-based IoT Simulation
 */

#include "ns3/const.h"
#include "ns3/csv.h"
#include "ns3/garbage_station.h"
#include "ns3/group_node.h"
#include "ns3/tarako-application.h"
#include "ns3/tarako-helper.h"
#include "ns3/tracer.h"
#include "ns3/util.h"

#include "ns3/assert.h"
#include "ns3/basic-energy-source-helper.h"
#include "ns3/boolean.h"
#include "ns3/building-penetration-loss.h"
#include "ns3/buildings-helper.h"
#include "ns3/buildings-module.h"
#include "ns3/command-line.h"
#include "ns3/config.h"
#include "ns3/constant-position-mobility-model.h"
#include "ns3/core-module.h"
#include "ns3/correlated-shadowing-propagation-loss-model.h"
#include "ns3/file-helper.h"
#include "ns3/forwarder-helper.h"
#include "ns3/lora-helper.h"
#include "ns3/lora-radio-energy-model-helper.h"
#include "ns3/lr-wpan-helper.h"
#include "ns3/lr-wpan-mac-header.h"
#include "ns3/lr-wpan-net-device.h"
#include "ns3/mobility-helper.h"
#include "ns3/names.h"
#include "ns3/network-server-helper.h"
#include "ns3/node-container.h"
#include "ns3/position-allocator.h"
#include "ns3/propagation-delay-model.h"
#include "ns3/propagation-loss-model.h"
#include "ns3/rng-seed-manager.h"
#include "ns3/simulator.h"
#include "ns3/single-model-spectrum-channel.h"
#include "ns3/string.h"
#include "ns3/trace-helper.h"

#include <algorithm>
#include <cstdint>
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

// ENU 局所平面直交座標の基準点（東浦町立北部中学校 GW1）
constexpr double kOriginLat = 34.984811;
constexpr double kOriginLon = 136.962978;

struct SimConfig
{
  bool enable_grouping = tarako::TarakoConst::EnableGrouping;
  bool enable_pairing_group = tarako::TarakoConst::EnablePairingGroup;
  bool enable_equalization = tarako::TarakoConst::EnableEqualization;
  bool multi_gw = false;
  bool realistic_channel = false;  // true で空間相関シャドウイング＋実建物透過損失を有効化
  double auto_pair_radius_m = 0.0; // > 0 で距離ベースの自動ペアリング（grouping.csv の代替）
  double jitter_sec = 0.0;         // > 0 で各ノードの初期起動時刻に [0, jitter_sec] のジッタを付与
  double sim_hours = 4.0;
  uint32_t run_number = 1;
  std::string map_file = "./scratch/test_copy.csv";
  std::string pair_file = "./scratch/grouping.csv";
  std::string buildings_file = "./scratch/higashiura_buildings.csv";
  std::string output_dir = "./scratch/heterogeneous_wireless";
};

struct InitialNodeSpec
{
  uint32_t id = 0;
  std::string belong_to;
  Vector geo_position;
  Vector cartesian_position;
  std::string ble_network_addr;
  uint32_t lora_network_addr = 0;
};

std::string
FormatBleShortAddress (uint32_t index)
{
  std::ostringstream ss;
  ss << std::hex << std::setw (4) << std::setfill ('0') << (index + 1);
  std::string s = ss.str ();
  s.insert (2, 1, ':');
  return s;
}

// [ns-3のお作法] TracedCallback ("SimEvent") の購読関数。
// モジュール内のグローバル変数を使わず、シナリオ側のローカル vector へ安全に記録する。
void
OnSimEvent (std::vector<tarako::TarakoSimEvent>* events, const tarako::TarakoSimEvent& ev)
{
  if (events != nullptr)
    {
      events->push_back (ev);
    }
}

std::vector<InitialNodeSpec>
BuildInitialNodeSpecs (const std::string& map_file, Ptr<ListPositionAllocator> ed_allocator)
{
  const auto garbage_boxes = tarako::TarakoUtil::GetGarbageBox (map_file);
  std::vector<InitialNodeSpec> specs;
  uint32_t cnt_node = 0;

  // [ns-3のお作法] 緯度・経度（度）をそのまま MobilityModel に渡すと、1度=1m として
  // 電波減衰が計算されてしまう。GeographicToEnu() で基準点からのメートル平面座標 (ENU) に変換し、
  // 同一ステーション内のゴミ箱はメートル単位 (1.0m) でオフセットする。
  // 元の緯度・経度は可視化ログ互換のため geo_position に保持する。
  auto add_node = [&] (const std::string& box_id,
                       double lat,
                       double lon,
                       double cartesian_offset_m) {
    Vector enu = tarako::TarakoUtil::GeographicToEnu (lat, lon, 1.0, kOriginLat, kOriginLon);
    enu.x += cartesian_offset_m;
    ed_allocator->Add (enu);

    InitialNodeSpec spec;
    spec.id = cnt_node;
    spec.belong_to = box_id;
    spec.geo_position = Vector (lat, lon, 1.0);
    spec.cartesian_position = enu;
    spec.ble_network_addr = FormatBleShortAddress (cnt_node);
    specs.push_back (std::move (spec));
    ++cnt_node;
  };

  for (const auto& g_box : garbage_boxes)
    {
      if (g_box.burnable)
        {
          add_node (g_box.id, g_box.latitude, g_box.longitude, 0.0);
        }
      if (g_box.incombustible)
        {
          add_node (g_box.id,
                    g_box.latitude,
                    g_box.longitude,
                    tarako::TarakoConst::CO_LOCATED_NODE_OFFSET_M);
        }
      if (g_box.resource)
        {
          add_node (g_box.id,
                    g_box.latitude,
                    g_box.longitude,
                    -tarako::TarakoConst::CO_LOCATED_NODE_OFFSET_M);
        }
    }
  return specs;
}

// [自治体スケール対応] 実距離（メートル）に基づき、半径 radius_m 以内の別ステーション同士を
// 自動ペアリングするマップを構築する（381 ステーション等でも手動 grouping.csv 不要）。
// [ns-3のお作法] 国土地理院ベクトルタイルから抽出した実建物 CSV を読み込み、
// ENU 平面座標の ns3::Building オブジェクト群として登録する。
BuildingContainer
LoadBuildingsFromCsv (const std::string& buildings_file)
{
  BuildingContainer container;
  std::vector<std::vector<std::string>> rows;
  tarako::Csv csv (buildings_file);
  if (!csv.GetCsv (rows))
    {
      NS_LOG_WARN ("Buildings CSV not found: " << buildings_file << " (skipping building placement)");
      return container;
    }

  // [ns-3 BuildingsHelperのお作法] ns3::Building は軸平行直方体 (AABB) のため、
  // 斜めに隣接する実建物ポリゴンを AABB 化すると角同士が重なり、
  // MakeMobilityModelConsistent() が "already inside another building!" で停止する。
  // 既に登録した Box と 2D 重複する建物はスキップし、非重複 (disjoint) な集合にする。
  std::vector<Box> placed_boxes;
  placed_boxes.reserve (rows.size ());

  for (size_t i = 1; i < rows.size (); ++i)
    {
      const auto& r = rows[i];
      if (r.size () < 6)
        {
          continue;
        }
      const double min_lat = std::stod (r[0]);
      const double max_lat = std::stod (r[1]);
      const double min_lon = std::stod (r[2]);
      const double max_lon = std::stod (r[3]);
      const double height_m = std::stod (r[4]);
      const std::string& btype = r[5];

      const Vector sw = tarako::TarakoUtil::GeographicToEnu (min_lat, min_lon, 0.0, kOriginLat, kOriginLon);
      const Vector ne = tarako::TarakoUtil::GeographicToEnu (max_lat, max_lon, height_m, kOriginLat, kOriginLon);
      if (ne.x <= sw.x || ne.y <= sw.y || height_m <= 0.0)
        {
          continue;
        }

      const Box candidate (sw.x, ne.x, sw.y, ne.y, 0.0, height_m);
      bool overlaps = false;
      for (const auto& existing : placed_boxes)
        {
          if (!(candidate.xMax <= existing.xMin || existing.xMax <= candidate.xMin
                || candidate.yMax <= existing.yMin || existing.yMax <= candidate.yMin))
            {
              overlaps = true;
              break;
            }
        }
      if (overlaps)
        {
          continue;
        }
      placed_boxes.push_back (candidate);

      Ptr<Building> b = CreateObject<Building> ();
      b->SetBoundaries (candidate);
      b->SetBuildingType (btype == "commercial" ? Building::Commercial : Building::Residential);
      b->SetExtWallsType (Building::ConcreteWithWindows);
      b->SetNFloors (btype == "commercial" ? 4 : 2);
      b->SetNRoomsX (2);
      b->SetNRoomsY (2);
      container.Add (b);
    }
  std::cout << "[INFO] Loaded " << container.GetN () << " non-overlapping real buildings from "
            << buildings_file << std::endl;
  return container;
}

std::unordered_map<std::string, std::vector<std::string>>
BuildAutoPairMap (const std::vector<InitialNodeSpec>& specs, double radius_m)
{
  // ステーションごとの代表座標（最初のノード座標）を抽出
  std::vector<std::pair<std::string, Vector>> stations;
  std::unordered_map<std::string, size_t> seen;
  for (const auto& s : specs)
    {
      if (seen.find (s.belong_to) == seen.end ())
        {
          seen[s.belong_to] = stations.size ();
          stations.emplace_back (s.belong_to, s.cartesian_position);
        }
    }

  std::unordered_map<std::string, std::vector<std::string>> pair_map;
  pair_map.reserve (stations.size ());
  for (size_t i = 0; i < stations.size (); ++i)
    {
      for (size_t j = i + 1; j < stations.size (); ++j)
        {
          if (CalculateDistance (stations[i].second, stations[j].second) <= radius_m)
            {
              pair_map[stations[i].first].push_back (stations[j].first);
              pair_map[stations[j].first].push_back (stations[i].first);
            }
        }
    }
  return pair_map;
}

void
AssignGroupRole (Ptr<tarako::TarakoApplication> app,
                 const InitialNodeSpec& self_spec,
                 const std::vector<InitialNodeSpec>& all_specs,
                 const std::unordered_map<std::string, std::vector<std::string>>& pair_map,
                 const SimConfig& cfg)
{
  app->SetEnableGrouping (cfg.enable_grouping);
  app->SetEnableEqualization (cfg.enable_equalization);

  if (!cfg.enable_grouping)
    {
      app->SetCurrentStatus (tarako::TarakoNodeStatus::OnlyLoRaWAN);
      return;
    }

  const std::vector<std::string>* pair_orgs = nullptr;
  if (cfg.enable_pairing_group)
    {
      const auto it = pair_map.find (self_spec.belong_to);
      if (it != pair_map.end ())
        {
          pair_orgs = &it->second;
        }
    }

  std::vector<tarako::GroupPeer> peers;
  for (const auto& other : all_specs)
    {
      if (other.id == self_spec.id)
        {
          continue;
        }
      bool same_group = (other.belong_to == self_spec.belong_to);
      if (!same_group && pair_orgs != nullptr)
        {
          same_group = (std::find (pair_orgs->begin (), pair_orgs->end (), other.belong_to)
                        != pair_orgs->end ());
        }
      if (same_group)
        {
          peers.push_back (tarako::GroupPeer{other.lora_network_addr, other.ble_network_addr});
        }
    }

  app->SetGroupPeers (peers);
  if (peers.empty ())
    {
      app->SetCurrentStatus (tarako::TarakoNodeStatus::OnlyLoRaWAN);
      return;
    }

  const std::string leader_addr = tarako::TarakoUtil::GetFirstLeader (
      peers, self_spec.lora_network_addr, self_spec.ble_network_addr);
  app->SetLeaderNodeAddress (leader_addr);
  if (self_spec.ble_network_addr == leader_addr)
    {
      app->SetCurrentStatus (tarako::TarakoNodeStatus::GroupLeader);
    }
  else
    {
      app->SetCurrentStatus (tarako::TarakoNodeStatus::GroupMember);
    }
}

void
WriteSimulationLogs (const std::vector<Ptr<tarako::TarakoApplication>>& apps,
                     const std::vector<tarako::TarakoSimEvent>& sim_events,
                     const SimConfig& cfg)
{
  const std::string file_prefix = tarako::TarakoUtil::GetCurrentTimeStamp ();
  std::string base_file_name = "_lorawan_log.csv";
  if (cfg.enable_grouping && cfg.enable_equalization)
    {
      base_file_name = "_group_with_eq_log.csv";
    }
  else if (cfg.enable_grouping)
    {
      base_file_name = "_group_without_eq_log.csv";
    }

  const std::string log_file_path = cfg.output_dir + "/" + file_prefix + base_file_name;
  const std::string ec_log_file_name = cfg.output_dir + "/" + file_prefix + "_ec_log.csv";

  AsciiTraceHelper ascii;
  Ptr<OutputStreamWrapper> log_stream = ascii.CreateFileStream (log_file_path);
  Ptr<OutputStreamWrapper> ec_stream = ascii.CreateFileStream (ec_log_file_name);

  *log_stream->GetStream ()
      << "id,pos_x,pos_y,pos_z,lora_network_addr,ble_network_addr,"
      << "activation_time,connection_interval,"
      << "total_energy_consumption,lora_energy_consumption,ble_energy_consumption"
      << std::endl;

  for (const auto& app : apps)
    {
      const Vector geo = app->GetGeoPosition ();
      *log_stream->GetStream ()
          << app->GetNodeIndex () << ","
          << geo.x << "," << geo.y << "," << geo.z << ","
          << app->GetLoraNetworkAddress () << "," << app->GetBleNetworkAddress () << ","
          << std::fixed << app->GetActivationTime ().GetSeconds () << ","
          << std::fixed << app->GetConnectionInterval ().GetSeconds () << ","
          << app->GetTotalEnergyConsumption () << ","
          << app->GetLoraEnergyConsumption () << ","
          << app->GetBleEnergyConsumption () << std::endl;

      for (double ec : app->GetLoraEnergyHistory ())
        {
          *ec_stream->GetStream () << std::fixed << app->GetNodeIndex () << "," << ec << std::endl;
        }
    }

  if (cfg.enable_grouping)
    {
      const std::string pair_file_path = cfg.output_dir + "/" + file_prefix + "_group_pair.csv";
      Ptr<OutputStreamWrapper> pair_stream = ascii.CreateFileStream (pair_file_path);
      for (const auto& app : apps)
        {
          for (const auto& peer : app->GetGroupPeers ())
            {
              *pair_stream->GetStream ()
                  << app->GetNodeIndex () << ","
                  << app->GetLoraNetworkAddress () << ","
                  << peer.lora_addr << std::endl;
            }
        }
    }

  const std::string event_file_path = cfg.output_dir + "/" + file_prefix + "_events.csv";
  Ptr<OutputStreamWrapper> ev_stream = ascii.CreateFileStream (event_file_path);
  *ev_stream->GetStream () << "time_s,type,node_id,src_ble,dst_ble,detail" << std::endl;
  for (const auto& ev : sim_events)
    {
      *ev_stream->GetStream ()
          << std::fixed << std::setprecision (6) << ev.time_s << ","
          << ev.type << "," << ev.node_id << ","
          << ev.src_ble << "," << ev.dst_ble << "," << ev.detail << std::endl;
    }

  std::cout << "[INFO] Wrote log: " << log_file_path << std::endl;
  std::cout << "[INFO] Wrote events: " << event_file_path << std::endl;
}

} // namespace

int
main (int argc, char* argv[])
{
  SimConfig cfg;
  CommandLine cmd;
  cmd.AddValue ("grouping", "Enable heterogeneous wireless grouping", cfg.enable_grouping);
  cmd.AddValue ("pairing", "Enable pairing across adjacent stations", cfg.enable_pairing_group);
  cmd.AddValue ("equalization", "Enable GL rotation equalization", cfg.enable_equalization);
  cmd.AddValue ("multiGw", "Deploy 4 gateways covering all of Higashiura Town", cfg.multi_gw);
  cmd.AddValue ("realisticChannel", "Enable CorrelatedShadowing + GSI BuildingPenetrationLoss", cfg.realistic_channel);
  cmd.AddValue ("buildingsFile", "Path to GSI extracted buildings CSV", cfg.buildings_file);
  cmd.AddValue ("autoPairRadius", "Auto-pair adjacent stations within radius in meters (0=use pairFile)", cfg.auto_pair_radius_m);
  cmd.AddValue ("jitter", "Random initial activation jitter in seconds (0=disabled)", cfg.jitter_sec);
  cmd.AddValue ("hours", "Simulation duration in hours", cfg.sim_hours);
  cmd.AddValue ("run", "ns-3 RngSeedManager run number for reproducibility", cfg.run_number);
  cmd.AddValue ("mapFile", "Path to garbage box map CSV", cfg.map_file);
  cmd.AddValue ("pairFile", "Path to group pairing CSV", cfg.pair_file);
  cmd.AddValue ("outputDir", "Directory for output CSV logs", cfg.output_dir);
  cmd.Parse (argc, argv);

  // [ns-3のお作法] RngSeedManager::SetRun() を CLI から設定可能にすることで、
  // 同一 run 番号での完全な再現性と、異なる run 番号での統計的試行を両立できる。
  RngSeedManager::SetSeed (1);
  RngSeedManager::SetRun (cfg.run_number);

  LogComponentEnableAll (LOG_PREFIX_FUNC);
  LogComponentEnableAll (LOG_PREFIX_NODE);
  LogComponentEnableAll (LOG_PREFIX_TIME);
  Config::SetDefault ("ns3::EndDeviceLorawanMac::DRControl", BooleanValue (true));

  // 1. Build End Devices from CSV (converted to Cartesian meters for propagation)
  Ptr<ListPositionAllocator> ed_allocator = CreateObject<ListPositionAllocator> ();
  std::vector<InitialNodeSpec> node_specs = BuildInitialNodeSpecs (cfg.map_file, ed_allocator);

  NodeContainer end_devices;
  end_devices.Create (node_specs.size ());
  MobilityHelper mobility_ed;
  mobility_ed.SetMobilityModel ("ns3::ConstantPositionMobilityModel");
  mobility_ed.SetPositionAllocator (ed_allocator);
  mobility_ed.Install (end_devices);

  // 2. LoRaWAN Gateway(s)
  NodeContainer gateways;
  Ptr<ListPositionAllocator> gw_allocator = CreateObject<ListPositionAllocator> ();
  // 東浦町立北部中学校（デフォルト 1 基、ENU 原点）
  gw_allocator->Add (tarako::TarakoUtil::GeographicToEnu (34.984811, 136.962978, 15.0, kOriginLat, kOriginLon));
  if (cfg.multi_gw)
    {
      // 東浦町全域（5.7km x 6.8km）をカバーする追加 3 基
      gw_allocator->Add (tarako::TarakoUtil::GeographicToEnu (34.969392, 136.924615, 15.0, kOriginLat, kOriginLon));
      gw_allocator->Add (tarako::TarakoUtil::GeographicToEnu (34.953981, 136.962864, 15.0, kOriginLat, kOriginLon));
      gw_allocator->Add (tarako::TarakoUtil::GeographicToEnu (34.973183, 136.967018, 15.0, kOriginLat, kOriginLon));
      gateways.Create (4);
    }
  else
    {
      gateways.Create (1);
    }
  MobilityHelper mobility_gw;
  mobility_gw.SetMobilityModel ("ns3::ConstantPositionMobilityModel");
  mobility_gw.SetPositionAllocator (gw_allocator);
  mobility_gw.Install (gateways);

  // 2.5 Optional Real Buildings (GSI) & BuildingsHelper
  BuildingContainer buildings;
  if (cfg.realistic_channel)
    {
      buildings = LoadBuildingsFromCsv (cfg.buildings_file);
      BuildingsHelper::Install (end_devices);
      BuildingsHelper::Install (gateways);
      BuildingsHelper::MakeMobilityModelConsistent ();
    }

  // 3. LoRaWAN Channel & Helpers
  Ptr<LogDistancePropagationLossModel> loss = CreateObject<LogDistancePropagationLossModel> ();
  loss->SetPathLossExponent (3.76);
  loss->SetReference (1, 7.7);
  if (cfg.realistic_channel)
    {
      // [ns-3 lorawanのお作法] 距離減衰 → 空間相関シャドウイング → 建物透過損失を
      // SetNext() でチェーン接続する（lorawan complete-network-example.cc 準拠）。
      Ptr<CorrelatedShadowingPropagationLossModel> shadowing =
          CreateObject<CorrelatedShadowingPropagationLossModel> ();
      loss->SetNext (shadowing);
      Ptr<BuildingPenetrationLoss> building_loss = CreateObject<BuildingPenetrationLoss> ();
      shadowing->SetNext (building_loss);
    }
  Ptr<PropagationDelayModel> delay = CreateObject<ConstantSpeedPropagationDelayModel> ();
  Ptr<LoraChannel> channel = CreateObject<LoraChannel> (loss, delay);

  LoraPhyHelper lora_phy_helper;
  LorawanMacHelper lora_mac_helper;
  LoraHelper lora_helper;
  lora_phy_helper.SetChannel (channel);
  lora_helper.EnablePacketTracking ();

  Ptr<LoraDeviceAddressGenerator> addr_gen = CreateObject<LoraDeviceAddressGenerator> (54, 1864);
  lora_phy_helper.SetDeviceType (LoraPhyHelper::ED);
  lora_mac_helper.SetDeviceType (LorawanMacHelper::ED_A);
  lora_mac_helper.SetAddressGenerator (addr_gen);
  lora_mac_helper.SetRegion (LorawanMacHelper::EU);
  NetDeviceContainer ed_net_devices = lora_helper.Install (lora_phy_helper, lora_mac_helper, end_devices);

  lora_phy_helper.SetDeviceType (LoraPhyHelper::GW);
  lora_mac_helper.SetDeviceType (LorawanMacHelper::GW);
  lora_helper.Install (lora_phy_helper, lora_mac_helper, gateways);
  lora_mac_helper.SetSpreadingFactorsUp (end_devices, gateways, channel);

  // 4. Energy Model
  BasicEnergySourceHelper basic_src_helper;
  basic_src_helper.Set ("BasicEnergySourceInitialEnergyJ", DoubleValue (10000));
  basic_src_helper.Set ("BasicEnergySupplyVoltageV", DoubleValue (3.3));
  LoraRadioEnergyModelHelper radio_energy_helper;
  radio_energy_helper.Set ("StandbyCurrentA", DoubleValue (0.0014));
  radio_energy_helper.Set ("TxCurrentA", DoubleValue (0.028));
  radio_energy_helper.Set ("SleepCurrentA", DoubleValue (0.0000015));
  radio_energy_helper.Set ("RxCurrentA", DoubleValue (0.0112));
  radio_energy_helper.SetTxCurrentModel ("ns3::ConstantLoraTxCurrentModel", "TxCurrent", DoubleValue (0.028));
  EnergySourceContainer lora_energy_sources = basic_src_helper.Install (end_devices);
  Names::Add ("/Names/EnergySource", lora_energy_sources.Get (0));
  DeviceEnergyModelContainer device_energy_models = radio_energy_helper.Install (ed_net_devices, lora_energy_sources);

  // 5. Network Server & Forwarder
  NodeContainer network_servers;
  network_servers.Create (1);
  NetworkServerHelper network_server_helper;
  network_server_helper.SetGateways (gateways);
  network_server_helper.SetEndDevices (end_devices);
  network_server_helper.EnableAdr (true);
  network_server_helper.SetAdr ("ns3::AdrComponent");
  ApplicationContainer lora_network_apps = network_server_helper.Install (network_servers);
  ForwarderHelper forwarder_helper;
  forwarder_helper.Install (gateways);

  // 6. Short-range (LR-WPAN / BLE-modeled) Channel & TarakoApplication via TarakoHelper
  Ptr<SingleModelSpectrumChannel> lr_wpan_channel = CreateObject<SingleModelSpectrumChannel> ();
  Ptr<LogDistancePropagationLossModel> ble_loss = CreateObject<LogDistancePropagationLossModel> ();
  if (cfg.realistic_channel)
    {
      // 住宅街の建物遮蔽を想定し、経路損失指数 3.2 + 空間相関シャドウイングを適用
      ble_loss->SetPathLossExponent (3.2);
      ble_loss->SetNext (CreateObject<CorrelatedShadowingPropagationLossModel> ());
    }
  lr_wpan_channel->AddPropagationLossModel (ble_loss);
  lr_wpan_channel->SetPropagationDelayModel (CreateObject<ConstantSpeedPropagationDelayModel> ());

  // 事前に全ノードの LoRaWAN アドレスを確定させておく
  for (uint32_t i = 0; i < ed_net_devices.GetN (); ++i)
    {
      Ptr<LoraNetDevice> lora_dev = ed_net_devices.Get (i)->GetObject<LoraNetDevice> ();
      NS_ASSERT_MSG (lora_dev != nullptr, "Expected LoraNetDevice on end device");
      Ptr<EndDeviceLorawanMac> ed_mac = lora_dev->GetMac ()->GetObject<EndDeviceLorawanMac> ();
      NS_ASSERT_MSG (ed_mac != nullptr, "Expected EndDeviceLorawanMac on end device");
      ed_mac->SetDataRate (5);
      node_specs[i].lora_network_addr = ed_mac->GetDeviceAddress ().GetNwkAddr ();
    }

  // [C++のお作法] ペア定義はループ外で 1 回だけ構築する（距離自動ペアリング or CSV）。
  std::unordered_map<std::string, std::vector<std::string>> pair_map;
  if (cfg.enable_grouping && cfg.enable_pairing_group)
    {
      if (cfg.auto_pair_radius_m > 0.0)
        {
          pair_map = BuildAutoPairMap (node_specs, cfg.auto_pair_radius_m);
        }
      else
        {
          pair_map = tarako::TarakoUtil::LoadPairMap (cfg.pair_file);
        }
    }

  Ptr<UniformRandomVariable> jitter_rng = CreateObject<UniformRandomVariable> ();
  jitter_rng->SetStream (50);

  tarako::TarakoHelper tarako_helper;
  tarako_helper.SetAttribute ("ActivationTime", TimeValue (Minutes (1)));
  tarako_helper.SetAttribute ("ConnectionInterval", TimeValue (Minutes (10)));
  tarako_helper.SetAttribute ("EnableGrouping", BooleanValue (cfg.enable_grouping));
  tarako_helper.SetAttribute ("EnableEqualization", BooleanValue (cfg.enable_equalization));
  ApplicationContainer tarako_apps = tarako_helper.Install (end_devices);
  tarako_helper.AssignStreams (tarako_apps, 100);

  std::vector<Ptr<tarako::TarakoApplication>> app_list;
  app_list.reserve (ed_net_devices.GetN ());
  std::unordered_map<uint32_t, Ptr<tarako::TarakoApplication>> app_by_lora_addr;
  app_by_lora_addr.reserve (ed_net_devices.GetN ());
  std::vector<tarako::TarakoSimEvent> sim_events;

  for (uint32_t i = 0; i < ed_net_devices.GetN (); ++i)
    {
      Ptr<tarako::TarakoApplication> app = tarako_apps.Get (i)->GetObject<tarako::TarakoApplication> ();
      NS_ASSERT_MSG (app != nullptr, "Expected TarakoApplication on end device");

      Ptr<LoraNetDevice> lora_dev = ed_net_devices.Get (i)->GetObject<LoraNetDevice> ();
      Ptr<LrWpanNetDevice> lr_wpan_dev = CreateObject<LrWpanNetDevice> ();
      lr_wpan_dev->SetAddress (Mac16Address (node_specs[i].ble_network_addr.c_str ()));
      lr_wpan_dev->SetChannel (lr_wpan_channel);
      end_devices.Get (i)->AddDevice (lr_wpan_dev);

      app->SetNodeIndex (node_specs[i].id);
      app->SetBelongTo (node_specs[i].belong_to);
      app->SetGeoPosition (node_specs[i].geo_position);
      app->SetLoraNetDevice (lora_dev);
      app->SetLrWpanNetDevice (lr_wpan_dev);
      app->SetLoraNetworkAddress (node_specs[i].lora_network_addr);
      app->SetBleNetworkAddress (node_specs[i].ble_network_addr);
      if (cfg.jitter_sec > 0.0)
        {
          const double offset_s = jitter_rng->GetValue (0.0, cfg.jitter_sec);
          app->SetActivationTime (Minutes (1) + Seconds (offset_s));
        }

      AssignGroupRole (app, node_specs[i], node_specs, pair_map, cfg);

      // [ns-3のお作法] 生ポインタ (&node) ではなく Ptr<TarakoApplication> のメンバコールバック
      // で接続することで、オブジェクト寿命が参照カウントにより安全に保護される。
      device_energy_models.Get (i)->TraceConnectWithoutContext (
          "TotalEnergyConsumption",
          MakeCallback (&tarako::TarakoApplication::OnLoRaWANEnergyConsumptionChange, app));
      app->TraceConnectWithoutContext (
          "SimEvent",
          MakeBoundCallback (&OnSimEvent, &sim_events));

      app_list.push_back (app);
      app_by_lora_addr[node_specs[i].lora_network_addr] = app;
    }

  // 7. Start Applications & Connect Network Server Trace
  Ptr<NetworkServer> ns = lora_network_apps.Get (0)->GetObject<NetworkServer> ();
  NS_ASSERT_MSG (ns != nullptr, "Expected NetworkServer application");
  ns->TraceConnectWithoutContext (
      "ReceivedPacket",
      MakeBoundCallback (&tarako::OnPacketReceivedAtNetworkServerForGroup, &app_by_lora_addr));
  ns->SetStartTime (Seconds (0));

  tarako_apps.Start (Seconds (0));
  tarako_apps.Stop (Hours (cfg.sim_hours));

  // 8. Run Simulation & Write Logs
  Simulator::Stop (Hours (cfg.sim_hours));
  Simulator::Run ();

  // [ns-3のお作法] Simulator::Destroy() を呼ぶ前に Application から集計値を書き出す
  // （Destroy() は各 Object の DoDispose() を実行して内部リソースを解放するため）。
  WriteSimulationLogs (app_list, sim_events, cfg);

  Simulator::Destroy ();
  return 0;
}
