# Ethernet Performance{#enetlld_performance}
[TOC]
# Introduction
This section provides the performance numbers of Ethernet drivers using CPSW peripheral in MCU+ SDK

# Setup Details

\cond SOC_AM64X
SOC Details           | Values          |
----------------------|-----------------|
Core                  | R5F             |
Core Operating Speed  | 800 MHz         |
Memory Type           | MSRAM           |
Cache status          | Enabled         |
EVM Type              | AM64X-EVM    |
\n

SOC Details           | Values          |
----------------------|-----------------|
Core                  | A53             |
Core Operating Speed  | 1 GHz           |
Memory Type           | DDR             |
Cache status          | Enabled         |
EVM Type              | AM64X-EVM       |


\endcond

\cond SOC_AM243X
SOC Details           | Values          |
----------------------|-----------------|
Core                  | R5F             |
Core Operating Speed  | 800 MHz         |
Memory Type           | MSRAM           |
Cache status          | Enabled         |
EVM Type              | AM243x-LP/AM243x-EVM   |
\endcond

# Layer 2 Performance
  \imageStyle{CPSW_latency_measurement_diagram.bmp,width:30%}
  \image html CPSW_latency_measurement_diagram.bmp Latency defination

## Configuration Details
### For R5F
Configuration                   | Value                    |
--------------------------------|--------------------------|
Processing Core                 | Main R5F0 Core 0         |
Core Frequency                  | 800 MHz                  |
Ethernet Interface Type         | RGMII at 1 Gbps          |
Packet buffer memory            | MSRAM                    |
Scatter-gather TX               | Yes                      |
Scatter-gather RX               | Yes                      |
UDMA interrupt pacing           | NO                       |
RTOS                            | FreeRTOS                 |
RTOS application                | Modified \ref EXAMPLES_ENET_CPSW_LOOPBACK \n example   |
Host PC tool version            | nload                    |
Rx packet length                | 200 B                    |
Tx packet length                | 200 B                    |
\n

### Layer 2 Latency
<table>
    <tr>
        <td style="text-align: center;"><b>Parameter</b></td>
        <td style="text-align: center;"><b>CPU<->CPSW \n Latency Value (ns)</b></td>
        <td style="text-align: center;"><b>PHY Latency\n (from datasheet) in ns</b></td>
        <td style="text-align: center;"><b>Total Latency \n (ns)</b></td>
    </tr>
    <tr>
        <td>RX Latency</td>
        <td>14000</td>
        <td>193</td>
        <td>14193</td>
    </tr>
    <tr>
        <td>TX Latency</td>
        <td>7000</td>
        <td>384</td>
        <td>7384</td>
    </tr>
</table>

\cond SOC_AM64X

### For A53

Configuration                   | Value                    |
--------------------------------|--------------------------|
Processing Core                 | Main A53S0 Core 0        |
Core Frequency                  | 1 GHz                    |
Ethernet Interface Type         | RGMII at 1 Gbps          |
Packet buffer memory            | DDR (uncached)           |
Scatter-gather TX               | Yes                      |
Scatter-gather RX               | Yes                      |
UDMA interrupt pacing           | NO   (UDMA is polled)    |
RTOS                            | FreeRTOS                 |
RTOS application                | Modified \ref EXAMPLES_ENET_CPSW_LOOPBACK \n example   |
Host PC tool version            | nload                    |
Rx packet length                | 200 B                    |
Tx packet length                | 200 B                    |
\n

### Layer 2 Latency
<table>
    <tr>
        <td style="text-align: center;"><b>Parameter</b></td>
        <td style="text-align: center;"><b>CPU<->CPSW \n Latency Value (ns)</b></td>
        <td style="text-align: center;"><b>PHY Latency\n (from datasheet) in ns</b></td>
        <td style="text-align: center;"><b>Total Latency \n (ns)</b></td>
    </tr>
    <tr>
        <td>RX Latency</td>
        <td>16000</td>
        <td>193</td>
        <td>16193</td>
    </tr>
    <tr>
        <td>TX Latency</td>
        <td>8000</td>
        <td>384</td>
        <td>8384</td>
    </tr>
</table>

\endcond

# Layer-2 Hardware Switching Latency for CPSW

Configuration                   | Value                    |
--------------------------------|--------------------------|
EVM Type                        | AM243x-LP E3             |
CPSW CPPI Frequency             | 320 MHz                  |
Ethernet Interface Type         | RGMII                    |
PHY model number                | DP83869                  |
Ethernet Cable Spec             | CAT-6                    |
Sample size                     | 10 Million Packets       |
RTOS application                | Modified \ref EXAMPLES_ENET_LAYER2_CPSW_SWITCH \n example   |
\n

## Test Setup

\imageStyle{CPSW_Latency_measurement.png,width:15==20%}
\image html CPSW_Latency_measurement.png "Connections for Latency Measurement"

## CPSW Latency for RGMII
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
        <td>13.3</td><td>2.0</td>
        <td>124.0</td><td>13.8</td>
        <td>1237.0</td><td>135.6</td>
    </tr>
</table>

# TCP/IP Performance

## Configuration Details
Configuration          | Value                    |
--------------------------------|--------------------------|
Processing Core                 | Main R5F0 Core 0         |
Core Frequency                  | 800 MHz                  |
Ethernet Interface Type         | RGMII at 1 Gbps           |
Packet buffer memory      | MSRAM (cached)                      |
Hardware checksum offload | Enabled on both Tx and Rx Side |
Scatter-gather TX         | Yes                      |
Scatter-gather RX         | Yes                      |
UDMA interrupt pacing     | Yes (realized with timer based interrupt pacing) |
RTOS                            | FreeRTOS                 |
RTOS application                | \ref EXAMPLES_ENET_LWIP_CPSW in examples   |
TCP/IP stack                    | LwIP version @VAR_LWIP_VERSION               |
Host PC tool version            | iperf v2.0.5             |
Number of Rx packet buffers     | 32                       |
Number of Tx packet buffers     | 16                       |
\n


\cond SOC_AM64X
Configuration                   | Value                    |
--------------------------------|--------------------------|
Processing Core                 | Main A53S0 Core 0        |
Core Frequency                  | 1 GHz                    |
Ethernet Interface Type         | RGMII at 1 Gbps          |
Packet buffer memory            | DDR                      |
Hardware checksum offload       | Enabled on both Tx and Rx Side |
Scatter-gather TX               | Yes                      |
Scatter-gather RX               | Yes                      |
UDMA interrupt pacing           | Yes (realized with timer based interrupt pacing) |
RTOS                            | FreeRTOS                 |
RTOS application                | \ref EXAMPLES_ENET_LWIP_CPSW in examples   |
TCP/IP stack                    | LwIP version @VAR_LWIP_VERSION               |
Host PC tool version            | iperf v2.0.5             |
Number of Rx packet buffers     | 32                       |
Number of Tx packet buffers     | 16                       |
\n

\endcond
### TCP Throughput

\cond SOC_AM243X
<b>AM243-LP</b>
<table>
    <tr>
        <td style="text-align: left;"><b>Test</b></td>
        <td style="text-align: center;"><b>Bandwidth \n (Mbps)</b></td>
        <td style="text-align: center;"><b>CPU Load \n (%) </b></td>
    </tr>
    <tr>
        <td>TCP RX</td><td>93.4</td><td>29.82</td>
    </tr>
    <tr>
        <td>TCP TX</td><td>93.3</td><td>29.82</td>
    </tr>
    <tr>
        <td>TCP Bidirectional</td><td>RX=93.2 \n TX=93.3</td><td>59.2</td>
    </tr>
</table>
\n
<b>AM243-EVM</b>
<table>
    <tr>
        <td style="text-align: left;"><b>Test</b></td>
        <td style="text-align: center;"><b>Bandwidth \n (Mbps)</b></td>
        <td style="text-align: center;"><b>CPU Load \n (%) </b></td>
    </tr>
    <tr>
        <td>TCP RX</td><td>93.2</td><td>49.62</td>
    </tr>
    <tr>
        <td>TCP TX</td><td>93.1</td><td>49.62</td>
    </tr>
    <tr>
        <td>TCP Bidirectional</td><td>RX=81.0 \n TX=83.0</td><td>92.72</td>
    </tr>
</table>
\endcond

\cond SOC_AM64X
<b>R5F core as host </b>
<table>
    <tr>
        <td style="text-align: left;"><b>Test</b></td>
        <td style="text-align: center;"><b>Bandwidth \n (Mbps)</b></td>
        <td style="text-align: center;"><b>CPU Load \n (%) </b></td>
    </tr>
    <tr>
        <td>TCP RX</td><td>93.1</td><td>44.09</td>
    </tr>
    <tr>
        <td>TCP TX</td><td>93.3</td><td>44.09</td>
    </tr>
    <tr>
        <td>TCP Bidirectional</td><td>RX=92.3 \n TX=93.0</td><td>90.64</td>
    </tr>
</table>


<b>A53 core as host </b>
<table>
    <tr>
        <td style="text-align: left;"><b>Test</b></td>
        <td style="text-align: center;"><b>Bandwidth \n (Mbps)</b></td>
        <td style="text-align: center;"><b>CPU Load \n (%) </b></td>
    </tr>
    <tr>
        <td>TCP RX</td><td>93.5</td><td>17</td>
    </tr>
    <tr>
        <td>TCP TX</td><td>93</td><td>23</td>
    </tr>
    <tr>
        <td>TCP Bidirectional</td><td>RX=93 \n TX=93</td><td>40</td>
    </tr>
</table>
\endcond

<b>Host PC commands:</b>
- TCP Rx and Tx (Sequential):\n
    $```iperf -c <evm_ip> -r```\n
- TCP Rx and Tx (Bidirectional):\n
    $```iperf -c <evm_ip> -d```\n

### UDP Throughput

\cond SOC_AM64X
<b>R5F core as host </b>
<table>
    <tr>
        <td rowspan="2" style="text-align: left;"><b>Test</b></td>
        <td colspan="3" style="text-align: center;"><b>Datagram Length = 64B</b></td>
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
        <td>5</td><td>35.4</td><td>0.1</td>
        <td>5</td><td>12.7</td><td>0</td>
        <td>25</td><td>26.8</td><td>0.1</td>
        <td>50</td><td>24.4</td><td>0.1</td>
    </tr>
    <tr>
        <td>10</td><td>55</td><td>19</td>
        <td>15</td><td>29.3</td><td>0.1</td>
        <td>50</td><td>49.7</td><td>0.2</td>
        <td>75</td><td>34.5</td><td>0.1</td>
    </tr>
    <tr>
        <td>15</td><td>55.2</td><td>46</td>
        <td>25</td><td>46</td><td>0.2</td>
        <td>75</td><td>63.4</td><td>14</td>
        <td>100</td><td>44.9</td><td>0.1</td>
    </tr>
    <tr>
        <td>UDP RX (Max)</td>
        <td>7.2</td><td>49.5</td><td>0</td>
        <td>30.9</td><td>55.7</td><td>0</td>
        <td>63</td><td>61</td><td>0</td>
        <td>180.9</td><td>79</td><td>0.2</td>
    </tr>
    <tr>
        <td>UDP TX (Max)</td>
        <td>16.1</td><td>24.2</td><td>0</td>
        <td>64.3</td><td>58.6</td><td>0</td>
        <td>128</td><td>63.5</td><td>0</td>
        <td>368</td><td>44.9</td><td>0</td>
    </tr>
</table>

<b>A53 core as host </b>
<table>
    <tr>
        <td rowspan="2" style="text-align: left;"><b>Test</b></td>
        <td colspan="3" style="text-align: center;"><b>Datagram Length = 256B</b></td>
        <td colspan="3" style="text-align: center;"><b>Datagram Length = 512B</b></td>
        <td colspan="3" style="text-align: center;"><b>Datagram Length = 1470B</b></td>
    </tr>
    <tr>
        <td><b>Bandwidth (Mbps)</b></td><td><b>CPU Load (%)</b></td><td><b>Packet Loss (%)</b></td>
        <td><b>Bandwidth (Mbps)</b></td><td><b>CPU Load (%)</b></td><td><b>Packet Loss (%)</b></td>
        <td><b>Bandwidth (Mbps)</b></td><td><b>CPU Load (%)</b></td><td><b>Packet Loss (%)</b></td>
    </tr>
    <tr>
        <td rowspan="3">UDP RX</td>
        <td>5</td><td>6</td><td>0.0</td>
        <td>25</td><td>13</td><td>0.08</td>
        <td>50</td><td>10</td><td>0.02</td>
    </tr>
    <tr>
        <td>10</td><td>10</td><td>0.04</td>
        <td>50</td><td>25</td><td>0.19</td>
        <td>65</td><td>12</td><td>0.06</td>
    </tr>
    <tr>
        <td>25</td><td>25</td><td>0.19</td>
        <td>65</td><td>42</td><td>4.6</td>
        <td>95</td><td>68</td><td>0.0</td>
    </tr>
    <tr>
        <td>UDP RX (Max)</td>
        <td>30</td><td>29</td><td>1</td>
        <td>60</td><td>30</td><td>0.6</td>
        <td>170</td><td>31</td><td>0.2</td>
    </tr>
    <tr>
        <td>UDP RX (Max) \n With 128 Rx pkt bufs</td>
        <td>94</td><td>91.5</td><td>0.29</td>
        <td>199</td><td>97.4</td><td>0.6</td>
        <td>557</td><td>99.9</td><td>2</td>
    </tr>
    <tr>
        <td>UDP TX (Max)</td>
        <td>114</td><td>100</td><td>0.0</td>
        <td>227</td><td>100</td><td>0.0</td>
        <td>652</td><td>100</td><td>0.0</td>
    </tr>
</table>
\endcond

\cond SOC_AM243X

<b>AM243-LP </b>
<table>
    <tr>
        <td rowspan="2" style="text-align: left;"><b>Test</b></td>
        <td colspan="3" style="text-align: center;"><b>Datagram Length = 64B</b></td>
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
        <td>5</td><td>30.1</td><td>0</td>
        <td>5</td><td>10.4</td><td>0</td>
        <td>25</td><td>21.4</td><td>0</td>
        <td>50</td><td>17.7</td><td>0</td>
    </tr>
    <tr>
        <td>10</td><td>46.9</td><td>18</td>
        <td>15</td><td>24.1</td><td>0</td>
        <td>50</td><td>39.5</td><td>0</td>
        <td>75</td><td>24.9</td><td>0</td>
    </tr>
    <tr>
        <td>15</td><td>46.9</td><td>46</td>
        <td>25</td><td>38</td><td>0</td>
        <td>75</td><td>50.1</td><td>14</td>
        <td>100</td><td>32.1</td><td>0</td>
    </tr>
    <tr>
        <td>UDP RX (Max)</td>
        <td>8</td><td>45.7</td><td>0.3</td>
        <td>31.7</td><td>47.1</td><td>0.3</td>
        <td>64</td><td>48.9</td><td>0.5</td>
        <td>182.8</td><td>55.8</td><td>0.7</td>
    </tr>
    <tr>
        <td>UDP TX (Max)</td>
        <td>19.1</td><td>23.1</td><td>0</td>
        <td>76.3</td><td>48.3</td><td>0</td>
        <td>152</td><td>50.2</td><td>0</td>
        <td>437</td><td>32.1</td><td>0</td>
    </tr>
</table>

<b>AM243-EVM </b>
<table>
    <tr>
        <td rowspan="2" style="text-align: left;"><b>Test</b></td>
        <td colspan="3" style="text-align: center;"><b>Datagram Length = 64B</b></td>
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
        <td>5</td><td>36.6</td><td>0.1</td>
        <td>5</td><td>13.7</td><td>0</td>
        <td>25</td><td>28.2</td><td>0.1</td>
        <td>50</td><td>25.7</td><td>0.1</td>
    </tr>
    <tr>
        <td>10</td><td>56.3</td><td>19</td>
        <td>15</td><td>30.4</td><td>0.1</td>
        <td>50</td><td>51</td><td>0.2</td>
        <td>75</td><td>36.1</td><td>0.1</td>
    </tr>
    <tr>
        <td>15</td><td>56.3</td><td>46</td>
        <td>25</td><td>47.4</td><td>0.1</td>
        <td>75</td><td>64.6</td><td>14</td>
        <td>100</td><td>46.3</td><td>0.1</td>
    </tr>
    <tr>
        <td>UDP RX (Max)</td>
        <td>7.2</td><td>50.8</td><td>0.2</td>
        <td>30.9</td><td>57</td><td>0.2</td>
        <td>63</td><td>62.1</td><td>0</td>
        <td>180.9</td><td>79.9</td><td>0.3</td>
    </tr>
    <tr>
        <td>UDP TX (Max)</td>
        <td>15.8</td><td>25.7</td><td>0</td>
        <td>63</td><td>60</td><td>0</td>
        <td>126</td><td>64.6</td><td>0</td>
        <td>359</td><td>46.4</td><td>0</td>
    </tr>
</table>
\endcond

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

# See Also
\ref NETWORKING
\ref EXAMPLES_ENET_LWIP_CPSW