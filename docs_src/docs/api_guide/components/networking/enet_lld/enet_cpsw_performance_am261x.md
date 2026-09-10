# Ethernet Performance on AM261x {#enetlld_performance}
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

## Library Sizes - Feature-rich (Without LTO)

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
<tr><td>enet-cpsw.freertos</td><td class="num">150.50</td><td class="num">8.26</td><td class="num">2.63</td><td class="num">161.39</td></tr>
<tr><td>lwip (freertos)</td><td class="num">139.85</td><td class="num">3.77</td><td class="num">8.64</td><td class="num">152.26</td></tr>
<tr><td>tsn (freertos)</td><td class="num">290.42</td><td class="num">4.38</td><td class="num">158.94</td><td class="num">453.74</td></tr>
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
<tr><td>Basic Layer2 TX/RX</td><td class="num">67.65</td><td class="num">16.78</td><td class="num">4.91</td><td class="na">---</td><td class="na">---</td><td class="na">---</td><td class="na">---</td><td class="na">---</td><td class="na">---</td><td class="na">89.34</td></tr>
<tr><td>LwIP - TCP Server</td><td class="num">66.39</td><td class="num">15.21</td><td class="num">5.17</td><td class="num">56.55</td><td class="num">17.56</td><td class="num">140.16</td><td class="na">---</td><td class="na">---</td><td class="na">---</td><td class="na">301.04</td></tr>
<tr><td>LwIP - UDP/IGMP Multicast</td><td class="num">66.60</td><td class="num">15.31</td><td class="num">5.17</td><td class="num">60.60</td><td class="num">18.18</td><td class="num">140.44</td><td class="na">---</td><td class="na">---</td><td class="na">---</td><td class="na">306.10</td></tr>
<tr><td>Basic TSN (talker/listener)</td><td class="num">80.51</td><td class="num">16.08</td><td class="num">4.91</td><td class="na">---</td><td class="na">---</td><td class="na">---</td><td class="num">158.34</td><td class="num">39.33</td><td class="num">154.25</td><td class="na">453.41</td></tr>
</tbody>
</table>

**Analysis:** Adding `lwip` to a bare Layer2 example costs roughly +215 to
+220 KB, almost entirely `rw_data` (~140 KB) for socket/PCB state and packet
buffer pools. The Gptp use case is the largest at ~454 KB total.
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

### Layer-2 Hardware Switching Latency for CPSW

Configuration                   | Value                    |
--------------------------------|--------------------------|
EVM Type                        | AM261x-SOM               |
CPSW CPPI Frequency             | 320 MHz                  |
Ethernet Interface Type         | RGMII                    |
PHY model number                | DP83869                  |
Ethernet Cable Spec             | CAT-6                    |
Sample size                     | 10 Million Packets       |
RTOS application                | Modified \ref EXAMPLES_ENET_LAYER2_CPSW_SWITCH \n example   |
\n

### Test Setup

\imageStyle{CPSW_Latency_measurement.png,width:15==20%}
\image html CPSW_Latency_measurement.png "Connections for Latency Measurement"

### CPSW Latency for RGMII
<table>
    <tr>
        <td rowspan="2" style="text-align: left;"><b>Datagram Length</b></td>
        <td colspan="2" style="text-align: center;"><b>Latency @ 1Gbps link (in us)</b></td>
        <td colspan="2" style="text-align: center;"><b>Latency @ 100Mbps link (in us)</b></td>
        <td colspan="2" style="text-align: center;"><b>Latency @ 10Mbps link (in us)</b></td>
    </tr>
    <tr>
        <td><b>Without Cut-Through</b></td><td><b>With Cut-Through</b></td>
        <td><b>Without Cut-Through</b></td><td><b>With Cut-Through</b></td>
        <td><b>Without Cut-Through</b></td><td><b>With Cut-Through</b></td>
    </tr>
    <tr>
        <td><b>64 Bytes</b></td>
        <td>1.8</td><td>1.7</td>
        <td>7.9</td><td>7.8</td>
        <td>73.4</td><td>71.9</td>
    </tr>
    <tr>
        <td><b>256 Bytes</b></td>
        <td>3.1</td><td>2.0</td>
        <td>23.0</td><td>13.8</td>
        <td>227.3</td><td>135.6</td>
    </tr>
    <tr>
        <td><b>512 Bytes</b></td>
        <td>5.2</td><td>2.0</td>
        <td>43.5</td><td>13.8</td>
        <td>432.0</td><td>135.6</td>
    </tr>
    <tr>
        <td><b>1518 Bytes</b></td>
        <td>13.2</td><td>2.0</td>
        <td>124.0</td><td>13.8</td>
        <td>1237.0</td><td>135.6</td>
    </tr>
</table>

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
        <td>TCP RX</td><td>195</td><td>98</td>
    </tr>
    <tr>
        <td>TCP TX</td><td>158</td><td>100</td>
    </tr>
    <tr>
        <td>TCP Bidirectional</td><td>RX=73 \n TX=87</td><td>100</td>
    </tr>
</table>

**Analysis:** Single-direction TCP TX (183 Mbps) outperforms RX (150 Mbps)
since RX contains LwIP's receive-side buffer copy/ACK processing; both
directions run near 100% CPU load.

<b>Host PC commands:</b>
- TCP Rx and Tx (Sequential):\n
    $```iperf -c <evm_ip> -r```\n
- TCP Rx and Tx (Bidirectional):\n
    $```iperf -c <evm_ip> -d```\n

### UDP Throughput
Unlike the TCP table above, the **Bandwidth** column in the **UDP RX** rows
is the *offered* load requested on the host PC (via iperf's `-b <bw>`, see
the commands below) - not necessarily what the EVM actually received. Each
of the 3 UDP RX rows is one offered-load step (4/5/10 Mbps for 64B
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
        <td>4</td><td>52</td><td>0.0</td>
        <td>5</td><td>18</td><td>0.0</td>
        <td>25</td><td>45</td><td>0.0</td>
        <td>50</td><td>32</td><td>0.0</td>
    </tr>
    <tr>
        <td>5</td><td>63</td><td>4.0</td>
        <td>15</td><td>51</td><td>0.0</td>
        <td>50</td><td>79</td><td>5.0</td>
        <td>60</td><td>38</td><td>0.0</td>
    </tr>
    <tr>
        <td>10</td><td>99</td><td>21</td>
        <td>25</td><td>77</td><td>0.8</td>
        <td>55</td><td>84</td><td>5.0</td>
        <td>95</td><td>60</td><td>0.0</td>
    </tr>
    <tr>
        <td>UDP RX (Max)</td>
        <td>4</td><td>52</td><td>0.0</td>
        <td>30</td><td>88</td><td>4.1</td>
        <td>40</td><td>71</td><td>0.9</td>
        <td>111</td><td>97</td><td>0.5</td>
    </tr>
    <tr>
        <td>UDP TX (Max)</td>
        <td>15.2</td><td>100</td><td>0.0</td>
        <td>60.7</td><td>100</td><td>0.0</td>
        <td>121</td><td>100</td><td>0.0</td>
        <td>349</td><td>100</td><td>0.0</td>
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

# XIP Performance{#networking_xip_performance}

Lwip Application size: 793KB

FLASH: 198KB
<table>
    <tr>
        <td style="text-align: center;"><b>Region</b></td>
        <td style="text-align: center;"><b>Memory</b></td>
    </tr>
    <tr>
        <td>.text</td>
        <td>156KB</td>
    </tr>
    <tr>
        <td>.rodata </td>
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
        <td>UDP Tx </td>
        <td>273Mbps at 100% CPU load</td>
        <td>145Mbps at 100% CPU load</td>
        <td>224Mbps at 100% CPU load</td>
        <td>252Mbps at 100% CPU load</td>
        <td>270Mbps at 100% CPU load</td>
        <td>273Mbps at 100% CPU load</td>
        <td>273Mbps at 100% CPU load</td>
    </tr>
    <tr>
        <td>UDP Rx</td>
        <td>116Mbps ~1% pkt drop 86% CPU load</td>
        <td>45Mbps  ~1% pkt drop 98% CPU load</td>
        <td>64Mbps  ~1% pkt drop 99% CPU load</td>
        <td>92Mbps  ~1% pkt drop 97% CPU load</td>
        <td>108Mbps ~1% pkt drop 89% CPU load</td>
        <td>110Mbps ~1% pkt drop 86% CPU load</td>
        <td>115Mbps ~1% pkt drop 89% CPU load</td>
    </tr>
</table>

# See Also
\ref NETWORKING
\ref EXAMPLES_ENET_LWIP_CPSW
