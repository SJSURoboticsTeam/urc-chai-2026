# Network switch: Netgear GS308EPP (Robot 1)

Last verified 2026-12-02. Credentials are NOT stored here; see the team doc.

| | |
|---|---|
| Model / firmware | GS308EPP v1 ("Smart Managed Plus"), V2.0.0.11 |
| Name | `Robot 1-841299` |
| Management IP | `192.168.1.30` (team IP table: Robot POE Switch 1) |
| MAC | `28:94:01:84:12:99` |
| Web UI | `http://192.168.1.30` (login is hashed client-side, `login.cgi`) |
| PoE | 8 ports, PoE+; Pis draw a few W each, well under budget |

## Profiles

### A. Autonomy testing profile (original) - Basic 802.1Q
| Port | Mode | VLAN |
|---|---|---|
| 1 | Access | 10 |
| 2 | Access | 50 |
| 3-8 | Trunk (uplink) | tagged |

Port 1/2 are the radio uplinks (VLAN 10 = 900 MHz, VLAN 50 = 5 GHz) per the team
IP table. Backup file (binary, may contain the admin password hash, so it is NOT
in git): `~/switch-backups/GS308EPP-robot1-192.168.1.30-2026-12-02.cfg`
(sha256 `a2bfd33f...ffba9b`, 6143 bytes). Restore: Maintenance -> Restore Configuration.

### B. Plug-and-play profile - NO VLANS (set 2026-12-02)
VLAN menu -> NO VLANS -> ACTIVATE MODE, then **Save Configuration**.
All ports are one plain L2 network; tagged frames pass through unchanged.
Camera modules, laptops and the Jetson can be plugged into any port 3-8.
Keep ports 1 and 2 (radios) EMPTY in this profile: two radios bridged into one
L2 domain can loop.
Multicast page: IGMP Snooping off, "Block Unknown Multicast" off (mDNS is multicast).

Current bench layout: Mac on port 8, camera Pis (scout, feet, module2) on 3, 4, 5,
ports 1, 2, 6, 7 empty.

## Gotchas learned
- **Unsaved changes revert on power cycle.** Activating NO VLANS without
  "Save Configuration" put the switch back in Basic 802.1Q after a power cycle.
  Re-verify after any power cycle.
- **The web UI drops ("communication error") while the mode changes.** Wait ~10 s
  and reload; the management address stays `192.168.1.30`.
- **Trunk ports are tagged; most laptop NICs drop tags.** On a trunk port a Mac
  sees nothing from tagged devices. Use an access port (1 or 2) or NO VLANS.
- **Finding the switch:** it sits on VLAN 10 only in profile A. From a laptop add
  an alias in that subnet (`sudo ifconfig <if> alias 192.168.1.2/24`) and plug into
  port 1. The Netgear discovery tool found nothing from a trunk port.
- Factory default (reset pinhole ~5 s) is flat/unmanaged-like: `192.168.0.239` or DHCP.

## Restore / switch profiles
1. A -> B: unplug ports 1 and 2, VLAN -> NO VLANS -> Activate, Save, Multicast off.
2. B -> A: VLAN -> Basic 802.1Q (ports 1=10 access, 2=50 access, 3-8 trunk), or
   restore the `.cfg`. Then replug radios.
