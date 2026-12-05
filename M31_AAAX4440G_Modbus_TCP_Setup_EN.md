# M31-AAAX4440G Configuration via Modbus TCP

Practical guide for the initial commissioning and network configuration of the **Ebyte M31-AAAX4440G-L** module, including IP address modification via Modbus TCP.

The following procedure was verified on Ubuntu with:

- M31-AAAX4440G-L
- GAAAX4440 expansion module
- Ethernet connection to a switch
- separate power supply
- `mbpoll`
- office network `192.168.0.0/24`

---

## 1. Module factory settings

| Parameter | Value |
|---|---:|
| Local IP | `192.168.3.7` |
| Subnet mask | `255.255.255.0` |
| Gateway | `192.168.3.1` |
| Modbus TCP port | `502` |
| Slave address | `1` |
| DHCP | disabled |
| Network mode | TCP Server |

---

## 2. Preparing the Ubuntu PC

The PC can keep its normal IP address on the main LAN and simultaneously receive a second IP address on the M31 factory subnet.

Example:

```text
Office LAN:          192.168.0.27/24
Initial M31 network: 192.168.3.100/24
```

Add the second IP address to the Ethernet interface:

```bash
sudo ip addr add 192.168.3.100/24 dev eno1
```

> Replace `eno1` with the actual name of your Ethernet interface.

Useful checks:

```bash
ip addr show dev eno1
ip route get 192.168.3.7
```

Expected route output:

```text
192.168.3.7 dev eno1 src 192.168.3.100
```

---

## 3. Connection test

Ping:

```bash
ping -c 4 192.168.3.7
```

Modbus TCP port:

```bash
nc -vz 192.168.3.7 502
```

---

## 4. Installing mbpoll

```bash
sudo apt update
sudo apt install mbpoll
```

Verification:

```bash
mbpoll -h
```

---

## 5. mbpoll parameters used

In the commands below:

```text
-m tcp    Modbus TCP protocol
-a 1      slave address 1
-t 4      16-bit holding register
-t 3      16-bit input register
-t 0      coil
-0        base-0 addressing
-1        single poll only
-r        starting register
-c        number of registers to read
```

The `-0` option is important because it allows the register addresses from the documentation to be used directly.

---

## 6. Verified I/O map

### 6.1 Digital outputs

The digital outputs are controlled as coils.

#### Base module

| Output | Coil |
|---|---:|
| DO1 | `0` |
| DO2 | `1` |
| DO3 | `2` |
| DO4 | `3` |

#### GAAAX4440 expansion module

| Output | Coil |
|---|---:|
| Expansion DO1 | `4` |
| Expansion DO2 | `5` |
| Expansion DO3 | `6` |
| Expansion DO4 | `7` |

Example, enable DO1:

```bash
mbpoll -1 -m tcp -a 1 -t 0 -0 -r 0 192.168.3.7 1
```

Disable DO1:

```bash
mbpoll -1 -m tcp -a 1 -t 0 -0 -r 0 192.168.3.7 0
```

### 6.2 Analog inputs

The analog inputs can be read as Input Registers.

| Input | Register |
|---|---:|
| AI1 | `0` |
| AI2 | `1` |
| AI3 | `2` |
| AI4 | `3` |

Read all four inputs:

```bash
mbpoll -1 -m tcp -a 1 -t 3 -0 -r 0 -c 4 192.168.3.7
```

Verified scale:

```text
0 ... 20000
=
0 ... 20 mA
```

Example:

```text
8472 = 8.472 mA
```

Formula:

```text
current_mA = register_value / 1000
```

### 6.3 Floating-point analog values

Floating-point values are also available.

For AI2:

```text
1002
1003
```

Correct interpretation may require selecting the proper word order and byte order in the Modbus software being used.

---

## 7. Ethernet configuration registers

The Ethernet parameters are stored in Holding Registers.

| Parameter | Hex | Decimal | Length |
|---|---:|---:|---:|
| Network mode | `0x7532` | `30002` | 1 |
| DHCP | `0x7533` | `30003` | 1 |
| MAC address | `0x7534` | `30004` | 3 |
| Local IP | `0x7537` | `30007` | 2 |
| Subnet mask | `0x7539` | `30009` | 2 |
| Gateway | `0x753B` | `30011` | 2 |
| DNS | `0x753D` | `30013` | 2 |
| Local port | `0x7541` | `30017` | 1 |
| Target IP / domain | `0x7542` | `30018` | 64 |
| Target port | `0x7582` | `30082` | 1 |
| Modbus network protocol | `0x7583` | `30083` | 1 |

Network mode:

| Value | Mode |
|---:|---|
| `0` | TCP Server |
| `1` | TCP Client |
| `2` | UDP Server |
| `3` | UDP Client |

DHCP:

| Value | State |
|---:|---|
| `0` | disabled |
| `1` | enabled |

---

## 8. Reading the Ethernet configuration

```bash
mbpoll -1 -m tcp -a 1 -t 4 -0 \
  -r 30002 -c 16 192.168.3.7
```

Factory configuration read from the module:

```text
[30002]: 0
[30003]: 0
[30004]: 15531
[30005]: 29224
[30006]: 14719
[30007]: 49320
[30008]: 775
[30009]: 65535
[30010]: 65280
[30011]: 49320
[30012]: 769
[30013]: 29298
[30014]: 29298
[30015]: 0
[30016]: 0
[30017]: 502
```

Decoded values:

```text
30002 = 0
TCP Server

30003 = 0
DHCP disabled

30007-30008:
49320 = 0xC0A8 = 192.168
775   = 0x0307 = 3.7

IP:
192.168.3.7

30009-30010:
65535 = 0xFFFF = 255.255
65280 = 0xFF00 = 255.0

Subnet:
255.255.255.0

30011-30012:
49320 = 0xC0A8 = 192.168
769   = 0x0301 = 3.1

Gateway:
192.168.3.1

30013-30014:
29298 = 0x7272 = 114.114

DNS:
114.114.114.114

30017:
502
```

> `mbpoll` may also display the signed equivalent in parentheses, for example `49320 (-16216)`. This is normal: the binary content of the register is still correct.

---

## 9. IPv4 address encoding

Each IPv4 address occupies two 16-bit registers.

```text
Register 1:
octet_1 << 8 | octet_2

Register 2:
octet_3 << 8 | octet_4
```

Example:

```text
192.168.3.7

C0 A8 03 07

Register 1:
0xC0A8 = 49320

Register 2:
0x0307 = 775
```

New IP address:

```text
192.168.0.90

C0 A8 00 5A

Register 1:
0xC0A8 = 49320

Register 2:
0x005A = 90
```

---

## 10. NERD network layout

| Device | IP |
|---|---:|
| ESP32-P4 | `192.168.0.80` |
| Valve S3 | `192.168.0.81` |
| Sensor S3 | `192.168.0.82` |
| AUX S3 | `192.168.0.83` |
| M31 | `192.168.0.90` |
| Gateway | `192.168.0.1` |
| Subnet | `255.255.255.0` |

---

## 11. Changing the gateway

New gateway:

```text
192.168.0.1
=
49320
1
```

Write command:

```bash
mbpoll -1 -m tcp -a 1 -t 4 -0 \
  -r 30011 192.168.3.7 49320 1
```

Expected output:

```text
Written 2 references.
```

Verification:

```bash
mbpoll -1 -m tcp -a 1 -t 4 -0 \
  -r 30011 -c 2 192.168.3.7
```

Expected output:

```text
[30011]: 49320
[30012]: 1
```

---

## 12. Changing the IP address

New IP address:

```text
192.168.0.90
=
49320
90
```

Write command:

```bash
mbpoll -1 -m tcp -a 1 -t 4 -0 \
  -r 30007 192.168.3.7 49320 90
```

Expected output:

```text
Written 2 references.
```

After the write operation, the module may:

- stop responding immediately on the old IP;
- keep the old IP temporarily until reboot;
- interrupt the Modbus TCP session.

All of these are possible behaviors.

---

## 13. Rebooting the module

After changing the IP address:

1. remove power from the module;
2. wait at least 5 seconds;
3. restore power;
4. wait 15-20 seconds.

> Do not use `Reload` to apply the new IP address.

Holding `Reload` for approximately 5-10 seconds restores the factory settings.

---

## 14. Verification on the new IP address

Ping:

```bash
ping -c 4 192.168.0.90
```

Modbus TCP port:

```bash
nc -vz 192.168.0.90 502
```

Final register read:

```bash
mbpoll -1 -m tcp -a 1 -t 4 -0 \
  -r 30002 -c 16 192.168.0.90
```

Verified output:

```text
[30002]: 0
[30003]: 0
[30007]: 49320
[30008]: 90
[30009]: 65535
[30010]: 65280
[30011]: 49320
[30012]: 1
[30017]: 502
```

Final configuration:

```text
Mode: TCP Server
DHCP: disabled
IP: 192.168.0.90
Subnet: 255.255.255.0
Gateway: 192.168.0.1
Modbus TCP port: 502
```

---

## 15. Verification from Windows

PowerShell:

```powershell
ping 192.168.0.90
```

```powershell
Test-NetConnection 192.168.0.90 -Port 502
```

Expected output:

```text
TcpTestSucceeded : True
```

---

## 16. Keeping the second IP address on Ubuntu

It is useful to keep:

```text
192.168.3.100/24
```

on the same Ethernet interface because future M31 modules will still arrive with the factory address:

```text
192.168.3.7
```

This allows them to be configured immediately without changing the main LAN configuration.

Command:

```bash
sudo ip addr add 192.168.3.100/24 dev eno1
```

> This command is not persistent after a reboot. To make it permanent, use NetworkManager, Netplan, or the network manager used by the distribution.

---

## 17. Factory reset

Use only when necessary.

1. power the module;
2. hold `Reload` for approximately 5-10 seconds;
3. wait for the module to reboot.

Expected factory configuration:

```text
IP: 192.168.3.7
Subnet: 255.255.255.0
Gateway: 192.168.3.1
DHCP: off
Port: 502
Slave address: 1
```

---

## 18. Commissioning result

Completed validations:

- Ethernet communication working;
- Modbus TCP working;
- TCP port `502` reachable;
- slave address `1` correct;
- base-module DO channels working;
- expansion-module DO channels working;
- analog inputs working;
- AI scale `0...20000 = 0...20 mA` verified;
- floating-point registers identified;
- Ethernet configuration registers identified;
- gateway changed via Modbus;
- IP address changed via Modbus;
- configuration retained after power cycle;
- access verified from both Ubuntu and Windows.

---

## 19. Essential commands

### Initial access

```bash
sudo ip addr add 192.168.3.100/24 dev eno1
ping -c 4 192.168.3.7
nc -vz 192.168.3.7 502
```

### Read configuration

```bash
mbpoll -1 -m tcp -a 1 -t 4 -0 \
  -r 30002 -c 16 192.168.3.7
```

### Gateway `192.168.0.1`

```bash
mbpoll -1 -m tcp -a 1 -t 4 -0 \
  -r 30011 192.168.3.7 49320 1
```

### IP address `192.168.0.90`

```bash
mbpoll -1 -m tcp -a 1 -t 4 -0 \
  -r 30007 192.168.3.7 49320 90
```

### Final verification

```bash
ping -c 4 192.168.0.90
nc -vz 192.168.0.90 502

mbpoll -1 -m tcp -a 1 -t 4 -0 \
  -r 30002 -c 16 192.168.0.90
```

---

## Notes

This guide documents a configuration verified in practice.

Before using different addresses:

- correctly convert the IPv4 octets into the two 16-bit registers;
- verify that the selected IP address is free;
- verify the gateway and subnet of the destination network;
- write the IP address last.
