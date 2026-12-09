# ns3-tarako-scratch

**ns-3 上で従来方式（LoRaWAN 単独）と提案方式（異種無線 LoRaWAN + BLE グループ化）を比較評価するシミュレーション実行シナリオ＆ログ**のリポジトリです。

> 親リポジトリ（全4リポジトリまとめ）：[research-lorawan-heterogeneous-wireless](https://github.com/tozastation/research-lorawan-heterogeneous-wireless)

## 概要

[`ns3-tarako-module`](https://github.com/tozastation/ns3-tarako-module) を利用して、愛知県東浦町のゴミステーション配置データ（`test_copy.csv`, `grouping.csv`）を ns-3 に読み込み、以下のシナリオを実行・出力します。

1. **`only_lorawan/only_lorawan.cc`**：従来方式（全ノードが LoRaWAN で直接ゲートウェイへ送信）
2. **`heterogeneous_wireless/heterogeneous_wireless.cc`**：提案方式（異種無線グループ化：単純グループ化／平準化つきグループ化）

## シミュレーション処理フロー

```mermaid
flowchart LR
    CSV["入力データ<br/>test_copy.csv (座標)<br/>grouping.csv (グループ)"] --> INIT["ノード・GW 配置<br/>MobilityHelper / ADR有効化"]
    INIT --> CASE1["only_lorawan.cc<br/>LoRaWAN 単独通信"]
    INIT --> CASE2["heterogeneous_wireless.cc<br/>BLE(近距離) + LoRaWAN(長距離)"]
    CASE1 --> LOG["CSV ログ出力<br/>消費電力・パケット到達率"]
    CASE2 --> LOG
    LOG --> VIS["simulate-lorawan<br/>Jupyter Notebook で集計・可視化"]
```

## 出力グラフの例

| ノード配置図 | LoRaWAN 単独の消費電力 | 異種無線グループ化の消費電力 |
|---|---|---|
| ![ノード配置](node_position.png) | ![LoRaWAN単独](only_lorawan/energy_consumption.png) | ![異種無線グループ化](heterogeneous_wireless/energy_consumption.png) |

## ディレクトリ・主要ファイル構成

| パス | 内容 |
|---|---|
| `only_lorawan/only_lorawan.cc` | 従来方式（LoRaWAN 単独）のシミュレーション実行コード |
| `heterogeneous_wireless/heterogeneous_wireless.cc` | 提案方式（異種無線グループ化・GL 交代平準化）の実行コード |
| `heterogeneous_wireless/*_log.csv` | 各条件でのシミュレーション出力ログ |
| `garbage_station.csv`, `test_copy.csv` | 愛知県東浦町のゴミステーション位置データ |
| `grouping.csv` | ゴミステーション単位のグループ構成定義 |
| `csv_parse.py` | CSV 前処理用スクリプト |

## 実行方法（ns-3.30 環境）

ns-3.30 の `src/tarako/` に [`ns3-tarako-module`](https://github.com/tozastation/ns3-tarako-module) を配置した上で、本リポジトリを `scratch/` に配置して `waf` から実行します。

```bash
# 従来方式（LoRaWAN 単独）
./waf --run scratch/only_lorawan/only_lorawan

# 提案方式（異種無線グループ化）
./waf --run scratch/heterogeneous_wireless/heterogeneous_wireless
```

> ※ コード内の CSV パスは Vagrant 環境（`/home/vagrant/workspace/...`）を前提にしているため、別環境で実行する場合はソース内のファイルパスを環境に合わせて変更してください。
