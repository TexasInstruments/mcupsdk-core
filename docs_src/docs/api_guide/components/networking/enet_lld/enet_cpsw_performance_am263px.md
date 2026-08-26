# Ethernet Performance on AM263Px {#enetlld_performance}
[TOC]
# Introduction
This section provides the performance numbers of Ethernet drivers using CPSW peripheral in MCU+ SDK

# Setup Details
SOC Details           | Values          |
----------------------|-----------------|
Core                  | R5F             |
Core Operating Speed  | 400 MHz         |
Memory Type           | MSRAM             |
Cache status          | Enabled         |

# Layer 2 Performance
  \imageStyle{CPSW_latency_measurement_diagram.bmp,width:30%}
  \image html CPSW_latency_measurement_diagram.bmp Latency defination

## Configuration Details
Configuration          | Value                    |
--------------------------------|--------------------------|
Processing Core                 | Main R5F0 Core 0         |
Core Frequency                  | 400 MHz                  |
Ethernet Interface Type         | RGMII at 1 Gbps           |
Packet buffer memory      | MSRAM (un-cached)                      |
Scatter-gather TX         | Yes                      |
Scatter-gather RX         | Yes                      |
CPDMA interrupt pacing    | Yes                      |
RTOS                            | FreeRTOS                 |
RTOS application                | Modified \ref EXAMPLES_ENET_CPSW_LOOPBACK \n example   |
Host PC tool version            | nload                   |
Rx packet length     | 200 B                       |
Tx packet length     | 200 B                       |
\n

## Layer 2 Latency
<table>
    <tr>
        <td style="text-align: center;"><b>Parameter</b></td>
        <td style="text-align: center;"><b>CPU<->CPSW \n Latency Value (ns)</b></td>
        <td style="text-align: center;"><b>PHY (DP83869HM)Latency\n (from datasheet) in ns</b></td>
        <td style="text-align: center;"><b>Total Latency \n (ns)</b></td>
    </tr>
    <tr>
        <td>RX Latency</td>
        <td>4756</td>
        <td>193</td>
        <td>4949</td>
    </tr>
    <tr>
        <td>TX Latency</td>
        <td>13225</td>
        <td>384</td>
        <td>13609</td>
    </tr>
</table>

# TCP/IP Performance

## Configuration Details
Configuration          | Value                    |
--------------------------------|--------------------------|
Processing Core                 | Main R5F0 Core 0         |
Core Frequency                  | 400 MHz                  |
Ethernet Interface Type         | RGMII at 1 Gbps           |
Packet buffer memory      | MSRAM (cached)                      |
Hardware checksum offload | Enabled on Tx side \n Enabled on Rx Side |
Scatter-gather TX         | Yes                      |
Scatter-gather RX         | Yes                      |
CPDMA interrupt pacing    | Yes                      |
RTOS                            | FreeRTOS                 |
RTOS application                | \ref EXAMPLES_ENET_LWIP_CPSW example   |
TCP/IP stack                    | LwIP version @VAR_LWIP_VERSION               |
Host PC tool version            | iperf v2.0.10            |
Number of Rx packet buffers     | 32                       |
Number of Tx packet buffers     | 16                       |
\n
### TCP Throughput
<table>
    <tr>
        <td style="text-align: left;"><b>Test</b></td>
        <td style="text-align: center;"><b>Bandwidth \n (Mbps)</b></td>
        <td style="text-align: center;"><b>CPU Load \n (%) </b></td>
    </tr>
    <tr>
        <td>TCP RX</td><td>195</td><td>98</td>
    </tr>
    <tr>
        <td>TCP TX</td><td>158</td><td>100</td>
    </tr>
    <tr>
        <td>TCP Bidirectional</td><td>RX=73 \n TX=87</td><td>100</td>
    </tr>
</table>

<b>Host PC commands:</b>
- TCP Rx and Tx (Sequential):\n
    $```iperf -c <evm_ip> -r```\n
- TCP Rx and Tx (Bidirectional):\n
    $```iperf -c <evm_ip> -d```\n

### UDP Throughput
<table>
    <tr>
        <td rowspan="2" style="text-align: left;"><b>Test</b></td>
        <td colspan="3" style="text-align: center;"><b>Datagram Length = 64B </b></td>
        <td colspan="3" style="text-align: center;"><b>Datagram Length = 256B</b></td>
        <td colspan="3" style="text-align: center;"><b>Datagram Length = 512B</b></td>
        <td colspan="3" style="text-align: center;"><b>Datagram Length = 1470B</b></td>
    </tr>
    <tr>
        <td><b>Bandwidth (Mbps)</b></td><td><b>CPU Load (%)</b></td><td><b>Packet Loss (%)</b></td>
        <td><b>Bandwidth (Mbps)</b></td><td><b>CPU Load (%)</b></td><td><b>Packet Loss (%)</b></td>
        <td><b>Bandwidth (Mbps)</b></td><td><b>CPU Load (%)</b></td><td><b>Packet Loss (%)</b></td>
        <td><b>Bandwidth (Mbps)</b></td><td><b>CPU Load (%)</b></td><td><b>Packet Loss (%)</b></td>
    </tr>
    <tr>
        <td rowspan="3">UDP RX</td>
        <td>5</td><td>41</td><td>0.0</td>
        <td>5</td><td>20</td><td>0.0</td>
        <td>25</td><td>48</td><td>0.0</td>
        <td>50</td><td>42</td><td>0.0</td>
    </tr>
    <tr>
        <td>10</td><td>72</td><td>0.0</td>
        <td>15</td><td>53</td><td>0.0</td>
        <td>50</td><td>85</td><td>0.7</td>
        <td>60</td><td>48</td><td>0.0</td>
    </tr>
    <tr>
        <td>15</td><td>91</td><td>7.3</td>
        <td>25</td><td>81</td><td>0.15</td>
        <td>55</td><td>95</td><td>0.4</td>
        <td>95</td><td>72</td><td>0.0</td>
    </tr>
    <tr>
        <td>UDP RX (Max)</td>
        <td>13</td><td>91</td><td>1.3</td>
        <td>30</td><td>96</td><td>3.4</td>
        <td>58</td><td>97</td><td>1.1</td>
        <td>130.8</td><td>97</td><td>1.4</td>
    </tr>
    <tr>
        <td>UDP TX (Max)</td>
        <td>23.7</td><td>100</td><td>0.0</td>
        <td>54.1</td><td>100</td><td>0.0</td>
        <td>108</td><td>100</td><td>0.0</td>
        <td>311</td><td>100</td><td>0.0</td>
    </tr>
</table>

<b>Host PC commands:</b>
- Test with datagram length of 64B:\n
     $```iperf -c <evm_ip> -u -l64 -b <bw> -r```\n
where \<bw\> is 5M, 10M, 15M, etc\n

- Test with datagram length of 256B:\n
     $```iperf -c <evm_ip> -u -l256 -b <bw> -r```\n
where \<bw\> is 25M, 50M, 100M, etc\n

- Test with datagram length of 512B:\n
     $```iperf -c <evm_ip> -u -l512 -b <bw> -r```\n
where \<bw\> is 25M, 50M, 100M, etc\n

- Test with datagram length of 1470B (max):\n
     $```iperf -c <evm_ip> -u -b <bw> -r```\n
where \<bw\> is 25M, 50M, 100M, etc\n

# Ether-Ring Performance

Traffic Type | Average Latency(us) | Max Latency(us)
--------|------------ |------------
Profile-A(Transmit-Heavy) |  44 | 94
Profile-B(Receive-Heavy) |  40 | 96
Profile-C(Symmetric Traffic) |  27 | 80

# Ether-Ring Round Trip Latency with CAN(Vehicle) traffic
Packet Rate(per sec) | Average Latency(us) | Max Latency(us)
--------|------------ |------------
2000 |  561 | 569

# Daisy Chain KPI performance with TSN Features(EST,Gptp)

## Test Setup

A line (daisy-chain) topology with 1 talker and N listeners, each board
connecting its MAC port 2 to the next node's MAC port 1. An external PC
is connected to the talker's MAC port 1 to inject the saturating bulk
background load.

\image html tsn_demo_talker_listener_setup.png Talker,Listener EVM Connections width=60%

- Talker (CPSW_TSN_DEMO_TALKER): gPTP grandmaster, generates the express probe
  stream, computes/reports round-trip latency statistics.
- Listener 1, Listener 2 (CPSW_TSN_DEMO_LISTENER):
  gPTP slaves; each echoes its own express probe back to the talker.
- PC -> Talker MAC port 1: bulk background load only.
- Talker MAC port 2 -> Listener 1 MAC port 1; Listener 1 MAC port 2 ->
  Listener 2 MAC port 1.

## Test Configuration
Configuration                   | Value                    |
---------------------------------|--------------------------|
Boards                           | 1x AM263Px-LP(talker) + 2x AM263Px-LP (listener) |
Chain length                     | 3 nodes (1 talker + 2 listeners) |
RTOS                             | FreeRTOS                 |
RTOS application                 | CPSW_TSN_DEMO_TALKER, CPSW_TSN_DEMO_LISTENER |
Ethernet Interface Type          | RGMII at 1 Gbps           |
Express probe stream             | 256 B payload, 125 µs period, VLAN 100, PCP 5 |
Background bulk load             | External PC on talker's MAC port 1, ~900 Mbit/s, PC-driven |
TSN features under test          | gPTP (802.1AS), EST (802.1Qbv) |
Latency measurement              | Round-trip calculated by Tsn Talker |
Sample size                      | 10,000 samples/run |
\n

## Round Trip Latencies with 3 nodes(1 talker, 2listener)
<table>
    <tr>
        <td rowspan="2" style="text-align: left;"><b>Feature Configuration</b></td>
        <td colspan="3" style="text-align: center;"><b>Listener 1 Round Trip Latency (us)</b></td>
        <td colspan="3" style="text-align: center;"><b>Listener 2 Round Trip Latency (us)</b></td>
    </tr>
    <tr>
        <td><b>Min</b></td><td><b>Max</b></td><td><b>Avg</b></td>
        <td><b>Min</b></td><td><b>Max</b></td><td><b>Avg</b></td>
    </tr>
    <tr>
        <td><b>Baseline (TSN off)</b></td>
        <td>29.10</td><td>61.93</td><td>43.01</td>
        <td>37.14</td><td>97.46</td><td>67.70</td>
    </tr>
    <tr>
        <td><b>EST only</b></td>
        <td>29.37</td><td>59.21</td><td>39.05</td>
        <td>39.81</td><td>91.92</td><td>72.00</td>
    </tr>
</table>

## KPI Summary
KPI                               | Value                    |
----------------------------------|--------------------------|
Round trip latency (EST only)     | Listener 1: Min 29.37 us / Max 59.21 us / Avg 39.05 us \n Listener 2: Min 39.81 us / Max 91.92 us / Avg 72.00 us |
gPTP sync accuracy                | < 100 ns                 |
CPU load - Talker                 | 45%                      |
CPU load - Listener                | 32%                      |

# XIP Performance{#networking_xip_performance}

Lwip Application size: 796KB

FLASH: 201KB
<table>
    <tr>
        <td style="text-align: center;"><b>Region</b></td>
        <td style="text-align: center;"><b>Memory</b></td>
    </tr>
    <tr>
        <td>.text</td>
        <td>159KB</td>
    </tr>
    <tr>
        <td>.rodata </td>
        <td>42KB</td>
    </tr>
</table>

OCRAM: 595KB
<table>
    <tr>
        <td style="text-align: center;"><b>Region</b></td>
        <td style="text-align: center;"><b>Memory</b></td>
    </tr>
    <tr>
        <td>.bss</td>
        <td>471KB</td>
    </tr>
    <tr>
        <td>.sysmem</td>
        <td>34KB</td>
    </tr>
    <tr>
        <td>.data</td>
        <td>23KB</td>
    </tr>
    <tr>
        <td>.stack</td>
        <td>8KB</td>
    </tr>
    <tr>
        <td>misc</td>
        <td>59KB</td>
    </tr>
</table>


<table>
    <tr>
        <td style="text-align: center;"><b>Board POV</b></td>
        <td style="text-align: center;"><b>MSRAM - OOB</b></td>
        <td style="text-align: center;"><b>XIP : text and ro data in flash</b></td>
        <td style="text-align: center;"><b>Opti-flash: RL2 8KB</b></td>
        <td style="text-align: center;"><b>Opti-flash: RL2 16KB</b></td>
        <td style="text-align: center;"><b>Opti-flash: RL2 32KB</b></td>
        <td style="text-align: center;"><b>Opti-flash: RL2 64KB</b></td>
        <td style="text-align: center;"><b>Opti-flash: RL2 128KB</b></td>
    </tr>
    <tr>
        <td>UDP Tx </td>
        <td>262Mbps at 100% CPU load</td>
        <td>114Mbps at 100% CPU load</td>
        <td>212Mbps at 100% CPU load</td>
        <td>249Mbps at 100% CPU load</td>
        <td>258Mbps at 100% CPU load</td>
        <td>262Mbps at 100% CPU load</td>
        <td>262Mbps at 100% CPU load</td>
    </tr>
    <tr>
        <td>UDP Rx</td>
        <td>116Mbps ~1% pkt drop 92% CPU load</td>
        <td>39Mbps  ~1% pkt drop 97% CPU load</td>
        <td>53Mbps  ~1% pkt drop 98% CPU load</td>
        <td>82Mbps  ~1% pkt drop 99% CPU load</td>
        <td>110Mbps ~1% pkt drop 90% CPU load</td>
        <td>110Mbps ~1% pkt drop 88% CPU load</td>
        <td>116Mbps ~1% pkt drop 92% CPU load</td>
    </tr>
</table>

# See Also
\ref NETWORKING
\ref EXAMPLES_ENET_LWIP_CPSW
\ref EXAMPLES_ENET_CPSW_ETHERRING_CAN
\ref EXAMPLES_ENET_CPSW_ETHERRING_TRAFFICGEN
\ref EXAMPLES_ENET_CPSW_ETHERRING
