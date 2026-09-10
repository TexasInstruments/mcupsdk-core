# Ethernet Performance on AM263Px {#enetlld_performance}
[TOC]
# Introduction
This section provides the performance numbers and memory footprint of Ethernet drivers using CPSW peripheral in MCU+ SDK

# Setup Details
SOC Details           | Values          |
----------------------|-----------------|
Core                  | R5F             |
Core Operating Speed  | 400 MHz         |
Memory Type           | MSRAM             |
Cache status          | Enabled         |

# Library Memory Footprint - Cpsw, Lwip, Gptp

The two tables below capture:
- **Library Sizes - Feature-rich** is the raw, as-built size of each `.lib`
this ethernet driver ships (`enet-cpsw`, `lwip`, `tsn`), before it is ever linked into an
application. This is a **superset** library size: every function and object in the
library.
- **Library Sizes - Per usecase**, by contrast, comes from the linker's `.map` file for a
 fully linked application image - which reflects actual library content used by application/usecase.
 Enabling LTO would shrink the `code`/`.text`
figures in the Example Sizes table further by removing unused/inlined
functions across translation units at link time.

## Library Sizes - Feature-rich(Without LTO)
Each row is one prebuilt static ethernet library; the columns
are the standard linker output sections contributed by that library on its
own (i.e. before it is linked into any particular application).

- **.text** - executable code.
- **.data** - initialized global/static variables (occupies both flash and RAM).
- **.bss** - zero-initialized global/static variables (RAM only, not stored in the binary).
- **Total** - `.text + .data + .bss`, i.e. the library's full static footprint.

<table>
<thead>
<tr>
  <th rowspan="2">Library</th>
  <th colspan="4">Section Sizes (KB)</th>
</tr>
<tr>
  <th>.text</th><th>.data</th><th>.bss</th><th>Total</th>
</tr>
</thead>
<tbody>
<tr><td>enet-cpsw.freertos</td><td class="num">147.97</td><td class="num">14.32</td><td class="num">5.38</td><td class="num">167.67</td></tr>
<tr><td>lwip (freertos)</td><td class="num">158.64</td><td class="num">3.38</td><td class="num">9.01</td><td class="num">171.03</td></tr>
<tr><td>tsn (freertos)</td><td class="num">291.40</td><td class="num">4.35</td><td class="num">160.97</td><td class="num">456.72</td></tr>
</tbody>
</table>

## Library Sizes - Per usecase (Without LTO)

Each row is a complete, linked application image, so
 unused library code has already been stripped by the compiler

- **code** - linked `.text`, i.e. actual code retained in this image (a subset
  of the library's full `.text` from the table above, since the linker drops
  unreferenced functions).
- **ro_data** - read-only data (`.rodata`), e.g. string literals and const tables.
- **rw_data** - `.data` + `.bss` combined for that library's contribution to this image.
- **Total** - sum of every non-`---` cell in the row, i.e. the whole image's
  static footprint attributable to these libraries (excludes application
  code/OS/driver layers not listed here).

<table>
<thead>
<tr>
  <th rowspan="2">Use Case</th>
  <th colspan="3">enet-cpsw</th>
  <th colspan="3">lwip (freertos)</th>
  <th colspan="3">tsn (freertos)</th>
  <th rowspan="2">Total (KB)</th>
</tr>
<tr>
  <th>code</th><th>ro_data</th><th>rw_data</th>
  <th>code</th><th>ro_data</th><th>rw_data</th>
  <th>code</th><th>ro_data</th><th>rw_data</th>
</tr>
</thead>
<tbody>
<tr><td>Basic Layer2 TX/RX</td><td class="num">65.57</td><td class="num">16.06</td><td class="num">3.86</td><td class="na">---</td><td class="na">---</td><td class="na">---</td><td class="na">---</td><td class="na">---</td><td class="na">---</td><td class="num">85.49</td></tr>
<tr><td>LwIP - TCP Server</td><td class="num">65.76</td><td class="num">15.29</td><td class="num">5.16</td><td class="num">63.30</td><td class="num">17.49</td><td class="num">140.15</td><td class="na">---</td><td class="na">---</td><td class="na">---</td><td class="num">306.96</td></tr>
<tr><td>LwIP - UDP/IGMP Multicast</td><td class="num">65.97</td><td class="num">15.39</td><td class="num">5.16</td><td class="num">67.63</td><td class="num">18.07</td><td class="num">140.43</td><td class="na">---</td><td class="na">---</td><td class="na">---</td><td class="num">312.15</td></tr>
<tr><td>Basic TSN (talker/listener)</td><td class="num">77.15</td><td class="num">14.96</td><td class="num">3.86</td><td class="na">---</td><td class="na">---</td><td class="na">---</td><td class="num">160.19</td><td class="num">43.81</td><td class="num">162.27</td><td class="num">462.24</td></tr>
</tbody>
</table>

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
RX/TX Latency here is one-way, wire-to-application (or application-to-wire)
latency, split into where it's spent: **CPU<->CPSW** is time inside the SoC
(CPSW switch + CPDMA + interrupt/ISR handling up to/from the application
buffer), and **PHY** is the fixed latency contributed by the DP83869HM PHY
itself (from its datasheet, not measured on this setup). **Total Latency**
is the sum of Phy delay and time taken by packet to/from CPU DMA Trigger to Mac.
<table>
    <tr>
        <td style="text-align: center;"><b>Parameter</b></td>
        <td style="text-align: center;"><b>CPU<->CPSW \n Latency Value (ns)</b></td>
        <td style="text-align: center;"><b>PHY (DP83869HM)Latency\n (from datasheet) in ns</b></td>
        <td style="text-align: center;"><b>Total Latency \n (ns)</b></td>
    </tr>
    <tr>
        <td>RX Latency</td>
        <td>9265</td>
        <td>193</td>
        <td>9458</td>
    </tr>
    <tr>
        <td>TX Latency</td>
        <td>13225</td>
        <td>384</td>
        <td>13609</td>
    </tr>
</table>

## Layer 2 Throughput
Raw Layer-2 (no TCP/IP) transmit throughput achievable at the given packet
size, and the CPU load needed to sustain it - useful as a "best case" upper
bound before any protocol-stack (TCP/IP) overhead is added.
<table>
    <tr>
        <td style="text-align: left;"><b>Test</b></td>
        <td style="text-align: center;"><b>Bandwidth \n (Mbps)</b></td>
        <td style="text-align: center;"><b>CPU Load \n (%) </b></td>
        <td style="text-align: center;"><b>Packet Size \n (bytes)</b></td>
    </tr>
    <tr>
        <td>Layer 2 Transmission</td><td>938</td><td>21</td><td>1500</td>
    </tr>
</table>
**Analysis:** 938 Mbps at 1500-byte packets is ~94% of the 1 Gbps link's raw
capacity, achieved at only 21% CPU load - CPDMA scatter-gather
and interrupt pacing keep the R5F largely free for other work even at
near-line-rate Layer-2 transmission.

## Forwarding Latency
Packet Length(Bytes) | 100M Link Store and Forward(us) | 1G Link Store and Forward(us)
--------|------------ |------------
64 | 8.5 | 1.8
256 | 19 | 2.7
1024 | 83 | 9.9
1470 | 125 | 13.5

> Forwarding latency is calculated as MAC-to-MAC switching latency + PHY delay + wire (path) latency/delay.

# gPTP Performance
This table measures how quickly and how precisely a slave synchronizes to a gPTP
grandmaster over a single hop - see the TSN demo's daisy-chain KPI data
(\ref EXAMPLES_ENET_CPSW_TSN_DEMO_TALKER) for multi-hop accuracy under load.
gPTP Parameter | Value | Notes
--------|------------ |------------
Initial time to sync | ~500 ms | Measured from link up with Quick sync enabled.
Sync accuracy | < 100 ns | Tested with Intel I210, I229, and I350 NICs and TI EVM-to-EVM setups.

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
Maximum sustained TCP throughput as measured by iperf, and the R5F CPU load
required to sustain it. **TCP RX**/**TX** are single-direction tests; **TCP
Bidirectional** runs both directions simultaneously, so its Bandwidth column
reports the RX and TX rates achieved concurrently.
<table>
    <tr>
        <td style="text-align: left;"><b>Test</b></td>
        <td style="text-align: center;"><b>Bandwidth \n (Mbps)</b></td>
        <td style="text-align: center;"><b>CPU Load \n (%) </b></td>
    </tr>
    <tr>
        <td>TCP RX</td><td>172</td><td>96</td>
    </tr>
    <tr>
        <td>TCP TX</td><td>112</td><td>100</td>
    </tr>
    <tr>
        <td>TCP Bidirectional</td><td>RX=73 \n TX=87</td><td>100</td>
    </tr>
</table>
**Analysis:** Single-direction TCP TX (172 Mbps) outperforms RX (112 Mbps)
since RX contains LwIP's receive-side buffer copy/ACK processing; both
directions run near 100% CPU load.
further.

<b>Host PC commands:</b>
- TCP Rx and Tx (Sequential):\n
    $```iperf -c <evm_ip> -r```\n
- TCP Rx and Tx (Bidirectional):\n
    $```iperf -c <evm_ip> -d```\n

### UDP Throughput
Unlike the TCP table above, the **Bandwidth** column in the **UDP RX** rows
is the *offered* load requested on the host PC (via iperf's `-b <bw>`, see
the commands below) - not necessarily what the EVM actually received. Each
of the 3 UDP RX rows is one offered-load step (5/10/15 Mbps for 64B
datagrams, scaling up for larger datagrams); **Packet Loss (%)** at that row
shows how much of that offered load the EVM failed to receive.
 **UDP RX (Max)** and **UDP TX (Max)** are the highest
offered load (RX) or transmit rate (TX) the EVM could sustain at that
datagram size while keeping packet loss low.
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
        <td>5</td><td>81</td><td>3.3</td>
        <td>5</td><td>23</td><td>0.0</td>
        <td>25</td><td>57</td><td>0.0</td>
        <td>50</td><td>43</td><td>0.0</td>
    </tr>
    <tr>
        <td>10</td><td>95</td><td>44</td>
        <td>15</td><td>65</td><td>0.0</td>
        <td>45</td><td>93</td><td>2.7</td>
        <td>60</td><td>57</td><td>0.0</td>
    </tr>
    <tr>
        <td>15</td><td>91</td><td>7.3</td>
        <td>25</td><td>90</td><td>11</td>
        <td>50</td><td>99</td><td>7.9</td>
        <td>95</td><td>78</td><td>0.0</td>
    </tr>
    <tr>
        <td>UDP RX (Max)</td>
        <td>6</td><td>68</td><td>0.0</td>
        <td>19</td><td>81</td><td>0.7</td>
        <td>40</td><td>85</td><td>0.3</td>
        <td>125</td><td>98</td><td>0.4</td>
    </tr>
    <tr>
        <td>UDP TX (Max)</td>
        <td>11</td><td>100</td><td>0.0</td>
        <td>44.5</td><td>100</td><td>0.0</td>
        <td>88.9</td><td>100</td><td>0.0</td>
        <td>258</td><td>100</td><td>0.0</td>
    </tr>
</table>

**Analysis:** Small datagrams (64B) are the worst case by far - sustainable
throughput tops out around 5 Mbps with 81% CPU load, because per-packet
software overhead (not link bandwidth) dominates at high packet rates for
tiny payloads. Throughput scales up sharply with datagram size: max-size
1470B datagrams sustain 125 Mbps RX / 258 Mbps TX, since the same per-packet
overhead is amortized over far more payload bytes. TX consistently
out-sustains RX at every datagram size (e.g. 258 vs 125 Mbps at 1470B)
for the same reason as TCP above - the receive path pays extra for
buffer/queue management that the transmit path doesn't.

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


# Ether-Ring Performance
Redundancy-traffic latency in an Ether-Ring topology, measured for the three
traffic profiles defined by \ref EXAMPLES_ENET_CPSW_ETHERRING_TRAFFICGEN (background
LwIP traffic running concurrently in all three): **Profile-A** sends more
than it receives (simulating a Zonal controller streaming to a central
compute node), **Profile-B** is the inverse, and **Profile-C** sends/receives
at the same rate.

Traffic Type | Average Latency(us) | Max Latency(us)
--------|------------ |------------
Profile-A(Transmit-Heavy) |  44 | 94
Profile-B(Receive-Heavy) |  40 | 96
Profile-C(Symmetric Traffic) |  27 | 80

# Ether-Ring Round Trip Latency with CAN(Vehicle) traffic
Round-trip latency for CAN traffic tunneled over the Ether-Ring redundant
Ethernet path (vehicle in-cabin/backbone use case), at a fixed, sustained
packet rate.

\image html etherring_can_latency_measurement.png Round Trip Latency Measurement width=60%
Packet Rate(per sec) | Average Latency(us) | Max Latency(us)
--------|------------ |------------
2000 |  561 | 569

# See Also
\ref NETWORKING
\ref EXAMPLES_ENET_LWIP_CPSW
\ref EXAMPLES_ENET_CPSW_ETHERRING_CAN
\ref EXAMPLES_ENET_CPSW_ETHERRING_TRAFFICGEN
\ref EXAMPLES_ENET_CPSW_ETHERRING
