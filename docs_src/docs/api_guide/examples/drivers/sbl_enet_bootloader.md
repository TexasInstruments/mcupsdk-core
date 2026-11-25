# SBL Ethernet {#EXAMPLES_DRIVERS_SBL_ENET_BOOTLOADER}

[TOC]

## Introduction

This bootloader does SOC initializations and attempts to boot a multicore application image received from network using **CPSW**. This ENET SBL application implements **TFTP** (Trivial File Transfer Protocol) to receive mcelf appimage from Host PC. It stores the application image in a temporary **buffer in volatile memory** and proceeds to boot from memory. If signature check is successful by the bootloader, each core is initialized, application image is loaded, entry points are set and the core is released from reset, and received appimage starts executing. Appimages are **never stored in flash** by this Bootloader. For more on bootflow/bootloaders, please refer \ref BOOTFLOW_GUIDE

## Supported Combinations

\cond SOC_AM64X

 Parameter      | Value
 ---------------|-----------
 CPU + OS       | r5fss0-0 nortos
 Toolchain      | ti-arm-clang
 Board          | @VAR_BOARD_NAME_LOWER
 Example folder | examples/drivers/boot/sbl_enet

\endcond

\cond SOC_AM243X

 Parameter      | Value
 ---------------|-----------
 CPU + OS       | r5fss0-0 nortos
 Toolchain      | ti-arm-clang
 Boards         | @VAR_BOARD_NAME_LOWER, @VAR_LP_BOARD_NAME_LOWER
 Example folder | examples/drivers/boot/sbl_enet

\endcond

## Appimage Reception Process over Ethernet

This SBL example uses **DHCP** to get IP address from network. It also implements an ARP module for MAC address and IP address discovery. After it gets an IP using DHCP it will communicate to the TFTP server. In this example the DHCP server is set up to provide the TFTP server IP address and bootfile name; details of this configuration will be described in later sections. This Bootloader then sends a **TFTP read request** to the TFTP server IP for the specified appimage file and the TFTP transfer starts. During TFTP transfer the SBL will receive the appimage and store it in a local buffer. After file transfer completes it will deinitialize the network stack, start checking the appimage certificates, parse the mcelf files for every core, and finally boot every core on success. **In case of failure at any level it will discard the received appimage and report an error to the UART terminal**. Following sequence diagram describes the flow.

\imageStyle{enet_sbl_reception.png,width:45%}
\image html enet_sbl_reception.png Application reception over Ethernet

## Hardware Requirements

**One Ethernet Cable** connecting MAC Port1 of the SoC to a LAN with a DHCP and TFTP server

## TFTP Server Setup

The TFTP server hosts the appimage file that the SBL will download during boot. Install and configure `tftpd-hpa` on a Linux host PC connected to the same network as the board.

**Install tftpd-hpa:**

```bash
sudo apt install tftpd-hpa
```

**Configure the TFTP server** by editing `/etc/default/tftpd-hpa`:

```
TFTP_USERNAME="tftp"
TFTP_DIRECTORY="<tftp-root-directory>"
TFTP_ADDRESS="0.0.0.0:69"
TFTP_OPTIONS="--secure"
```

**Create the TFTP root directory and copy the appimage:**

```bash
sudo mkdir -p <tftp-root-directory>
sudo chmod 777 <tftp-root-directory>
sudo cp <path_to_appimage>.mcelf.hs_fs <tftp-root-directory>
```

**Start the TFTP server:**

```bash
sudo systemctl restart tftpd-hpa
sudo systemctl enable tftpd-hpa
```

**Verify the server is running:**

```bash
sudo systemctl status tftpd-hpa
```

\note The bootfile name placed in `<tftp-root-directory>` must match the filename configured in the DHCP server's `filename` option (described below).

## DHCP Server Setup

The DHCP server provides the board with an IP address and communicates the TFTP server's IP address (`tftp-server-name` / `siaddr`) and the boot filename. Install and configure `isc-dhcp-server` on the Linux host PC.

**Install isc-dhcp-server:**

```bash
sudo apt install isc-dhcp-server
```

**Configure the DHCP server network interface** by editing `/etc/default/isc-dhcp-server`:

```
INTERFACESv4="<host_ethernet_interface>"
```

Replace `<host_ethernet_interface>` with the name of the network interface connected to the board (e.g., `eth0`, `enp3s0`).

**Configure the DHCP subnet** by editing `/etc/dhcp/dhcpd.conf`:

```
default-lease-time 600;
max-lease-time 7200;

subnet <subnet_address> netmask <subnet_mask> {
    range <ip_range_start> <ip_range_end>;
    option routers <gateway_ip>;
    option tftp-server-name "<host_pc_ip>";
    option bootfile-name "<bootfile_name>";
}
```

A concrete example for a direct connection between host and board:

```
default-lease-time 600;
max-lease-time 7200;

subnet 192.168.1.0 netmask 255.255.255.0 {
    range 192.168.1.10 192.168.1.20;
    option routers 192.168.1.1;
    option tftp-server-name "192.168.1.1";
    option bootfile-name "ipc_rpmsg_echo_system.release.mcelf.hs_fs";
}
```

- `tftp-server-name` — IP address (as a string) of the host PC running the TFTP server.
- `bootfile-name` — name of the appimage file available in the TFTP root directory.

**Start the DHCP server:**

```bash
sudo systemctl restart isc-dhcp-server
sudo systemctl enable isc-dhcp-server
```

**Verify the server is running:**

```bash
sudo systemctl status isc-dhcp-server
```

## Steps to Run the Example

Currently on AM64x-evm, AM243x-evm and AM243x-lp boards the ROM bootloader does not support Ethernet boot. Therefore the Ethernet SBL needs to be flashed to the SoC once using the UART uniflash tool. After that the **boot mode** needs to be changed to **OSPI** and after **power on this SBL will start executing**. After it gets an IP from DHCP and the TFTP transfer completes, it will boot all the other cores and finally the R5F-0_0 core will also jump to the application. **A power cycle will cause the Ethernet SBL to run again.**

## Sample Output

\code
DMSC Firmware Version 12.2.2--v12.02.02 (Clever Cat)
DMSC Firmware revision 0xc
DMSC ABI revision 4.0

==========================================
      Ethernet SBL APPLICATION            
==========================================
[ ENET-SBL ] : Openning Enet Driver ...
Open MAC port 1
Mdio_normal_ioctl_handler_ENET_MDIO_IOCTL_C22_READ:230 
EnetPhyMdioDflt_readC22:262 
EnetPhy_readReg:737 
[ ENET-SBL ] : Enet Driver Open completed 
Waiting for Link-up .....
EnetPhy_bindDriver:1943 
Waiting for Link-up .....
Waiting for Link-up .....
Waiting for Link-up .....
Cpsw_handleLinkUp:1423 
Cpsw_handleLinkDown:1449 
Waiting for Link-up .....
Waiting for Link-up .....
Waiting for Link-up .....
Cpsw_handleLinkUp:1423 
[ ENET-SBL ] : Link Up done 
[ARP] init
[DHCP] init: MAC=1C:63:49:1A:D8:97  XID=0x491AD897
[ ENET-SBL ] : Starting File Reception
[DHCP] DISCOVER sent (XID=0x491AD897)
[DHCP] opt serverID=192.168.1.1
[DHCP] opt subnet=255.255.255.0
[DHCP] opt gateway=192.168.1.1
[DHCP] opt tftpServer=192.168.1.1
[DHCP] opt bootfile='ipc_rpmsg_echo_system.release.mcelf.hs_fs'
[DHCP] OFFER: IP=192.168.1.21  server=192.168.1.1
[DHCP] REQUEST sent
[DHCP] opt serverID=192.168.1.1
[DHCP] opt subnet=255.255.255.0
[DHCP] opt gateway=192.168.1.1
[DHCP] opt tftpServer=192.168.1.1
[DHCP] opt bootfile='ipc_rpmsg_echo_system.release.mcelf.hs_fs'
[DHCP] BOUND: IP=192.168.1.21  mask=255.255.255.0  GW=192.168.1.1
[TFTP] init: server=192.168.1.1  file='ipc_rpmsg_echo_system.release.mcelf.hs_fs' 
[ARP] resolving 192.168.1.1
[ARP] REQUEST sent for 192.168.1.1
[TFTP] DHCP bound, waiting for ARP of server
[ARP] REQUEST from 192.168.1.1 (F8:ED:FC:59:8B:36) for our IP
[ARP] REPLY sent to 192.168.1.1
[ARP] REPLY: 192.168.1.1 → F8:ED:FC:59:8B:36
[TFTP] server MAC resolved, sending RRQ
[TFTP] RRQ sent: file='ipc_rpmsg_echo_system.release.mcelf.hs_fs'
[TFTP] server TID=34092
[TFTP] transfer complete: 274982 bytes received
[ ENET-SBL ] : Closing Enet Driver ...
Cpsw_handleLinkDown:1449 
Cpsw_handleLinkDown:1449 
[ ENET-SBL ] : Enet Driver Closed
KPI_DATA: [BOOTLOADER_PROFILE] CPU Clock        : 800.000 MHz 
KPI_DATA: [BOOTLOADER_PROFILE] Boot Media       : undefined 
KPI_DATA: [BOOTLOADER_PROFILE] Boot Image Size  : 265 KB 
KPI_DATA: [BOOTLOADER_PROFILE] Cores present    : 
r5f0-0
r5f0-1
r5f1-0
r5f1-1
m4f0-0
a530-0
KPI_DATA: [BOOTLOADER PROFILE] SYSFW init                       :      10761us 
KPI_DATA: [BOOTLOADER PROFILE] System_init                      :      16763us 
KPI_DATA: [BOOTLOADER PROFILE] Drivers_open                     :       1445us 
KPI_DATA: [BOOTLOADER PROFILE] Board_driversOpen                :          1us 
KPI_DATA: [BOOTLOADER PROFILE] Sciclient Get Version            :       9936us 
KPI_DATA: [BOOTLOADER PROFILE] CPU Load                         :    2587893us 
KPI_DATA: [BOOTLOADER PROFILE] SBL End                          :       1438us 
KPI_DATA: [BOOTLOADER_PROFILE] SBL Total Time Taken             :    2628240us 

Image loading done, switching to application ...
[m4f0-0]     0.094116s : [IPC RPMSG ECHO] Remote Core waiting for messages from main core ... !!!
[r5f0-1]     0.002133s : [IPC RPMSG ECHO] Remote Core waiting for messages from main core ... !!!
[r5f1-0]     0.093191s : [IPC RPMSG ECHO] Remote Core waiting for messages from main core ... !!!
[r5f1-1]     0.093200s : [IPC RPMSG ECHO] Remote Core waiting for messages from main core ... !!!
[a530-0]     0.072060s : [IPC RPMSG ECHO] Remote Core waiting for messages from main core ... !!!
[IPC RPMSG ECHO] Message exchange started by main core !!!
[IPC RPMSG ECHO] All echoed messages received by main core from 5 remote cores !!!
[IPC RPMSG ECHO] Messages sent to each core = 100000 
[IPC RPMSG ECHO] Number of remote cores = 5 
[IPC RPMSG ECHO] Total execution time = 3485452 usecs
[IPC RPMSG ECHO] One way message latency = 3485 nsec
All tests have passed!!

\endcode

## See Also

\ref DRIVERS_BOOTLOADER_PAGE