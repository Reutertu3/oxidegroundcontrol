# OpenIPC video link

This file tells how Oxide receives an OpenIPC camera. It is for developers who change the receive path and for
users who must find a link problem. The text follows ASD-STE100 (Simplified Technical English).

Oxide does the work of `wfb_rx` of WFB-ng and of a video player. It does not need wfb-ng, Aviateur or a separate
ground station program.

## 1. Overview

The camera sends the video and the telemetry as Wi-Fi frames in WFB-ng format. A Wi-Fi adapter in monitor mode
receives all frames on the channel. Oxide does these steps:

1. It gets the frames from the adapter (built-in USB driver or kernel driver).
2. It opens the session key of the camera.
3. It decrypts each data packet and puts lost packets back with forward error correction (FEC).
4. It sends the video (RTP) to the decoder and the MAVLink telemetry to UDP port 14550.
5. It shows the picture in the video panel and the link values below it.

```mermaid
flowchart LR
    subgraph Air["Camera (OpenIPC)"]
        majestic["majestic<br/>H.264 / H.265 RTP"] --> wfbtx0["wfb_tx<br/>radio port 0"]
        fc["Flight controller<br/>UART"] --> router["mavfwd or msposd"] --> wfbtx16["wfb_tx<br/>radio port 16"]
    end
    wfbtx0 -- "Wi-Fi, monitor mode" --> adapter
    wfbtx16 -- "Wi-Fi, monitor mode" --> adapter
    subgraph Ground["Oxide"]
        adapter["Wi-Fi adapter"] --> source{"Adapter path"}
        source -- "usb:" --> usb["Built-in driver<br/>src/rtl8812au"]
        source -- "wlan1 (Linux)" --> helper["Root helper<br/>pkexec --wfb-rx"]
        usb --> route["wfb::receive<br/>route by channel ID"]
        helper -- "UDP on localhost" --> route
        route -- "port 0" --> video["Aggregator<br/>session, decrypt, FEC"]
        route -- "port 16" --> telem["Aggregator<br/>session, decrypt, FEC"]
        video -- RTP --> depay["Depacketizer<br/>src/rtp.rs"] --> decode["GStreamer or openh264"] --> panel["Video panel"]
        telem -- "MAVLink only" --> udp["UDP 127.0.0.1:14550"] --> conn["Connections<br/>UDP port 14550"]
    end
```

## 2. Source files

| File | Content |
| --- | --- |
| [src/wfb.rs](src/wfb.rs) | Radiotap, session packets, decryption, FEC, routing, kernel helper (`mod linux`) |
| [src/rtl8812au/mod.rs](src/rtl8812au/mod.rs) | Built-in RTL8812AU driver: setup, receive, signal, dynamic gain |
| [src/rtl8812au/tables.rs](src/rtl8812au/tables.rs) | MAC, BB, AGC and RF tables of rtw88 (made by `gen_tables.py`) |
| [src/rtp.rs](src/rtp.rs) | RTP depacketizer for H.264 and H.265, codec detection |
| [src/video.rs](src/video.rs) | Video start and stop, decoders, the values of the info line |
| [src/ui/fly.rs](src/ui/fly.rs) | Video panel, maximized view, detached window, info line |
| [src/ui/settings.rs](src/ui/settings.rs) | Settings, Video |
| [assets/openipc_gs.key](assets/openipc_gs.key) | The default `gs.key` of OpenIPC |
| [assets/rtw8812a_fw.bin](assets/rtw8812a_fw.bin) | Firmware of the RTL8812A (linux-firmware) |

## 3. Adapter paths

Oxide has two paths to the frames. The interface name in Settings selects the path.

| Path | Interface name | Systems | Administrator rights |
| --- | --- | --- | --- |
| Built-in driver | `usb:` and the USB port, for example `usb:003-2.4.1` | Linux, Windows | Once on Linux, for the udev rule. Windows needs the WinUSB driver (Zadig). |
| Kernel driver | Network interface, for example `wlan1` | Linux | Each start: `pkexec` asks for the password. |

### 3.1 Built-in driver (RTL8812AU on USB)

The driver is a port of the `rtw88` driver of Linux (BSD-3-Clause). It uses the `nusb` crate: vendor control
transfers (request 0x05) for the registers and bulk in transfers for the frames. On Linux, Oxide disconnects the
kernel driver from the adapter while the video runs. The kernel driver gets the adapter back after Stop.

Setup sequence (`Receiver::open`):

```mermaid
flowchart TD
    A["Find the adapter by USB port<br/>(34 USB IDs of rtw88)"] --> B["Claim interface 0<br/>(50 tries if busy)"]
    B --> C["Power on, read efuse,<br/>LLT, firmware download"]
    C --> D["MAC, BB, AGC, RF tables<br/>(with the condition parser)"]
    D --> E["Switch band, set channel<br/>(20 MHz or 40 MHz above)"]
    E --> F["RX aggregation,<br/>RCR: monitor mode, phy status"]
    F --> G["Gain index 0x1C,<br/>clear false alarm counters"]
    G --> H["Submit 8 bulk in transfers<br/>of 32 KiB"]
```

Each bulk in transfer holds one or more frames. Each frame has a 24-byte receive descriptor:

```text
| RX descriptor (24) | phy status (drv_info × 8) | shift | 802.11 frame | FCS (4) |
  w0 bits 0-13: length          bytes 0, 1: gain of path A and B (bits 0-6)
  w0 bit 14: CRC error
  w0 bits 16-19: drv_info size
  w0 bits 24-25: shift
  w0 bit 26: phy status present
  w3 bits 0-6: rate
```

- The driver drops frames with a CRC error and C2H reports.
- Signal in dBm = max(gain A, gain B) − 110. This is for OFDM rates only: the CCK report has a different format.
- Dynamic initial gain (DIG): every 2 s the driver reads the false alarm counters and sets the gain index (IGI)
  of the two paths (0x0C50, 0x0E50). In monitor mode, rtw88 is never linked. Thus the limits are the coverage
  limits of rtw88: 0x1C to 0x2A.

| False alarms in 2 s | IGI change |
| --- | --- |
| More than 5000 | +2 |
| 4001 to 5000 | +1 |
| 2001 to 4000 | 0 |
| 2000 or less | −2 |

A lower IGI makes the receiver more sensitive. A higher IGI decreases false alarms in a noisy area.

On Linux, the user must have access to the USB device. "Allow USB access…" in Settings, Video, writes
`/etc/udev/rules.d/70-oxide-rtl8812au.rules` through `pkexec oxide-gcs --install-usb-rule`. The rule gives the
user of the local session access (`TAG+="uaccess"`, systemd-logind or elogind).

### 3.2 Kernel driver (Linux)

Monitor mode and a raw socket need root. Oxide starts itself again as root. The root process does only these
steps, then it forwards the frames:

```mermaid
sequenceDiagram
    participant App as Oxide (user)
    participant Pk as pkexec (polkit)
    participant Root as oxide-gcs --wfb-rx (root)
    participant Nic as wlan1
    App->>App: Bind UDP socket on 127.0.0.1, random port
    App->>Pk: pkexec oxide-gcs --wfb-rx wlan1 161 HT20 PORT
    Pk->>App: Password dialog (polkit agent)
    Pk->>Root: Start (exit 126 or 127: authentication not done)
    Root->>Nic: nmcli managed no, monitor mode, channel (only what differs)
    loop Each frame
        Nic->>Root: Radiotap + 802.11 frame (raw socket)
        Root->>App: UDP: signal byte + 802.11 frame (WFB-ng data and RTS frames only)
    end
    App->>Root: Close stdin (Stop)
    Root->>Root: Exit
```

- The first byte of each UDP packet is the signal in dBm (signed). −128 tells that the radiotap header had no
  signal.
- The root process stops when its standard input closes. Thus Oxide can stop it without root.
- In an AppImage, Oxide gives the AppImage path to `pkexec`, because root cannot open the FUSE mount.

## 4. WFB-ng format

### 4.1 Frame

```text
| radiotap | 802.11 header (24)                              | WFB-ng packet |
             bytes 10-11: 0x57 0x42 ("WB")
             bytes 12-15: channel ID = link ID << 8 | radio port
```

| Radio port | Content | Direction |
| --- | --- | --- |
| 0 (0x00) | Video (RTP) | Camera to ground |
| 16 (0x10) | Telemetry (mavfwd: MAVLink, msposd: MSP) | Camera to ground |
| 32 (0x20) | IP tunnel | Camera to ground |
| 144 (0x90) | Telemetry uplink | Ground to camera (not done in Oxide) |

The default link ID of OpenIPC is 7669206. Oxide uses only this link ID.

### 4.2 Packets

```text
Session packet:  | 0x02 | nonce (24) | crypto_box (camera public key, ground secret key) |
                   plain text: | epoch (8) | channel ID (4) | FEC type (1) | k (1) | n (1) | session key (32) |

Data packet:     | 0x01 | block index << 8 | fragment index (8) | ChaCha20-Poly1305 (session key) |
                   plain text: | flags (1) | size (2) | payload |
```

- The `gs.key` file has 64 bytes: the ground secret key, then the camera public key.
- A session packet that the key cannot open increases `bad_sessions`. Then the panel tells to select the
  correct `gs.key`.
- Data packets use the original ChaCha20-Poly1305 of libsodium (8-byte nonce). The packet header (9 bytes) is the
  additional data.
- Flag bit 0 (`FEC_ONLY`) tells that the fragment only closes a block. It has no payload.

### 4.3 Forward error correction

Each block has k data fragments and n − k FEC fragments (Reed-Solomon, Vandermonde matrix, GF(2⁸) with the
polynomial 0x11D, as zfex). Oxide keeps a ring of 40 blocks (`RX_RING_SIZE` of wfb-ng).

```mermaid
flowchart TD
    P["Data packet: block i, fragment f"] --> Q{"Block in ring?"}
    Q -- "No, older than the last block" --> X["Drop"]
    Q -- "No, newer" --> N["Add block i (and empty blocks for skipped indexes).<br/>Ring full: send the oldest block, count its gaps as lost"]
    Q -- Yes --> S["Keep the fragment"]
    N --> S
    S --> T{"Oldest block, no gap before f?"}
    T -- Yes --> U["Send the data fragments in sequence"]
    T -- No --> V{"k fragments received?"}
    V -- Yes --> W["Send the older blocks.<br/>Recover the missing data fragments (count as recovered).<br/>Send the rest of the block"]
    V -- No --> Y["Wait"]
```

## 5. Telemetry

Oxide decrypts radio port 16 with its own session. It forwards a packet to UDP port 14550 on localhost only if the
packet starts with a MAVLink start byte (0xFD or 0xFE). The "UDP port 14550" link of Connections receives it. The
link is receive only.

Settings, Video shows the state of the telemetry:

| Text | Cause |
| --- | --- |
| No telemetry from the camera | No frames on radio port 16 |
| Telemetry from the camera is not MAVLink | Frames on port 16, but no MAVLink (msposd sends MSP) |
| *n* packets | MAVLink packets forwarded |

The camera sends MAVLink only with this setup:

1. On the camera, in `/etc/wfb.yaml`, set `router: mavfwd`. Without `router`, OpenIPC uses msposd.
2. Set `serial:` to the UART that connects to the flight controller, for example `ttyS2`.
3. On the flight controller, set that serial port to MAVLink 2 at the baud rate of the camera. ArduPilot:
   `SERIALn_PROTOCOL` = 2, `SERIALn_BAUD` = 115.

## 6. Video and the info line

The video aggregator gives RTP packets to the depacketizer. The depacketizer finds the codec (H.264 or H.265) and
gives access units to the decoder:

```text
VA-API available:  appsrc ! h265parse ! vah265dec ! queue (2, leaky) ! vapostproc ! capsfilter ! appsink (RGBA)
Other systems:     appsrc ! decodebin ! queue (2, leaky) ! videoconvertscale ! capsfilter ! appsink (RGBA)
```

- Each frame, the UI gives the width in pixels at which it draws the video. The appsink thread sets this width
  (a multiple of 64, not above the decoded width) on the capsfilter. Thus the GPU (or `videoconvertscale`) scales
  the picture, and the copy to the CPU is small: 448 × 252 for the video panel in place of 1920 × 1080.
- When no frame draws the video (panel minimized, other view), the picture is 64 pixels wide, the appsink does not
  copy it, and the UI gets no repaint for it.
- A decoder that gives no picture for 2 s while it gets access units is made again. The VA decoder failed on each
  picture after a change from 4:2:0 to 4:4:4 and only gave warnings.

- With VA-API, the GPU converts the picture to RGBA. A conversion on the CPU must read each picture back from
  video memory. For 1080p60 H.265 this took 1.8 CPU cores, against 0.05 cores with `vapostproc`.
- `vapostproc` does not accept the output of the software decoders. Thus the decodebin path keeps `videoconvert`.
- In decodebin, a hardware decoder (VA-API, NVIDIA, Direct3D, VideoToolbox) gets a higher rank than the software
  decoders.
- The Windows package uses openh264 (H.264 only).
- The threads have names: `video-receive` (adapter, WFB-ng, RTP) and `video-decode` (access units to GStreamer).

Measured with 1080p60 H.265 at 4 Mbit/s, release build, VA-API, video panel visible: 22 % of one CPU core in total.
The UI takes 8.6 %, the GPU scale and the copy 8.1 %, the decoder 3.2 %. Without a stream, with the adapter open:
about 3 %.

The info line below the video shows the values of the last second:

| Value | Source | Colour |
| --- | --- | --- |
| Codec and picture size | Depacketizer, texture | `muted` |
| fps | Decoded pictures | `muted` |
| Mbit/s | RTP payload bytes (without the RTP and WFB-ng headers) | `muted` |
| dBm | Mean signal of the frames of link 7669206 | Band of `Scale::Dbm`: good −77 dBm or more, weak −87 to −77 dBm, bad below −87 dBm |
| Loss | Lost data fragments ÷ (lost + received RTP packets) | `Quality::of_loss`: good 2 % or less, weak 2 to 10 %, bad more than 10 % |
| FEC | Data fragments that FEC recovered | `muted` |

Settings, Video, Information turns the line off.

## 7. Errors and their causes

| Message | Cause | Action |
| --- | --- | --- |
| No access to the adapter on USB … | No udev rule (Linux) or no WinUSB driver (Windows) | Push "Allow USB access…" (Linux). Install WinUSB with Zadig (Windows). |
| The OpenIPC link needs administrator rights … The authentication was not done. | The password dialog was cancelled | Push Play again. |
| The key does not open the session of the camera … | Wrong `gs.key` | Select the `gs.key` that pairs with the `drone.key` of the camera. |
| No OpenIPC frames on …, channel … | Wrong channel or bandwidth, camera off | Set the channel and the bandwidth of the camera. |
| The adapter stopped: … | USB disconnect | Connect the adapter. Push Play. |

An error stops the video. Play starts it again.

## 8. Tests

| Test | What it examines |
| --- | --- |
| `wfb::tests` | Session, decryption, FEC, radiotap, signal (recorded frames in `src/testdata`) |
| `rtl8812au::tests` | Receive descriptor, signal, efuse, RFE option, DIG steps, udev rule |
| `wfb::tests::receive_on_hardware` (ignored) | 30 s reception from a real camera. Refer to [testing/README.md](testing/README.md). |

`testing/debug.sh video` shows the counters of a running debug build: frames, `other` (frames of other channels),
`last_other` (the channel ID of the last one), `bad_sessions`, `recovered`, `lost`, `telemetry_frames`,
`telemetry` and `signal`.

## 9. Limits

- Oxide only receives. The uplink (radio port 144) needs the transmit path of the adapter.
- The built-in driver has no IQ calibration and no power save of rtw88.
- Only the RTL8812AU has a built-in driver. Other adapters (RTL8812EU, RTL8731BU) need the kernel path.
- Oxide uses only the default link ID 7669206.
- The SNR is not shown.

Refer to [TODO.md](TODO.md) for the open work.
