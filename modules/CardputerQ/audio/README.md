# CardputerZeroQ Audio

Complete audio solution for the Arduino UNO Q (QRB2210 / qcm2290 + PM4125) on the
CardputerZeroQ carrier board: automatic switching between the onboard speaker and
headphones, and between the onboard DMIC and headset mic.

| Port | Direction | ALSA | Hardware |
|---|---|---|---|
| Speaker | Playback | `hw:0,0` | PM4125 LOUT → AW8737A (`AMP_EN`) |
| Headphones | Playback | `hw:0,0` | PM4125 HPHL/HPHR |
| DMIC | Capture | `hw:0,2` | LMD4020 PDM → VA macro DMIC1 |
| Headset Mic | Capture | `hw:0,2` | Headset MIC → U22 → PM4125 AMIC2 → ADC2 → TX macro |

Switching chain:

```
HS_DET → PM4125 MBHC → Headphone Jack / Mic Jack → PipeWire ACP → WirePlumber → UCM
```

## Directory Layout

| Path | Purpose |
|---|---|
| `kernel/pm4125.c`, `pm4125.h` | PM4125 codec with MBHC plug detection added (replaces the in-tree `snd-soc-pm4125.ko`) |
| `kernel/wcd-mbhc-v2.c`, `.h`, `wcd-common.h` | WCD MBHC core, with inverted PM4125 HS_DET polarity (replaces `snd-soc-wcd-mbhc.ko`) |
| `kernel/Makefile` | Out-of-tree module build, installed to `/lib/modules/<kver>/updates/cardputerzeroq-audio/` |
| `ucm/Arduino-Imola-1.0.conf` | UCM entry → `/usr/share/alsa/ucm2/conf.d/qcm2290/` |
| `ucm/Arduino-Imola-HiFi.conf` | HiFi verb, 4 ports and their `JackControl` → `/usr/share/alsa/ucm2/Qualcomm/qcm2290/` |
| `system/50-cpq-s16.conf` | WirePlumber rule: force S16LE on the onboard card (S24 clips / is silent under PipeWire) |
| `system/cpq-audio-recover.sh`, `.service` | Boot-time recovery: restarts WirePlumber if the ACP UCM profile probe left only `Dummy Output` |
| `install.sh` | One-shot build + install on the device |

The device tree parts (DMIC DAI link, DMIC01 pins, VA macro enable) live in the
parent directory's `cardputerq-overlay.dts` (`fragment@4/12/13`), not here.

## Kernel Patch Notes

Source is based on `linux-qcom` `122c2c22d838` (matches device kernel `7.0.0-g122c2c22d838`).

### pm4125

The original driver only registers two MBHC callbacks, `mbhc_bias` and `set_btn_thr`,
and has no `.clk_setup`. Without the MBHC RCO clock, HS_DET changes never raise
`mbhc sw intr` and the jack is never reported.

From the upstream series `[PATCH 0/4] ASoC: codecs: pm4125: Enable MBHC jack detection`
(Mohammad Rafi Shaik, 2026-10-15, <https://lkml.iu.edu/2610.1/18486.html>):

- patch 2: button threshold `vth << 2` → `vth`;
- patch 3: balance micbias / global mbias reference counting;
- patch 4: MBHC callbacks for micbias, ramp, threshold mic, ground-detect, HPH pulldown, etc.

Local adaptations (not upstream):

1. `.clk_setup` writes `MBHC_CTL_1.RCO_EN` through the TX SoundWire regmap and holds
   runtime PM references on both the codec and TX SoundWire while MBHC is enabled
   (otherwise autosuspend drops the RCO);
2. Re-write RCO_EN once after `wcd_mbhc_start()` returns (later read-modify-writes of
   `CTL_1` during init clear it);
3. `pm4125_get_micb_vout_ctl_val` → `wcd_get_micb_vout_ctl_val`,
   `micb2_mv` → `common.micb_mv[1]`;
4. optional speaker-amplifier gating: `spk-amp-gpios` drives the AW8737A from the
   `LO_AMP` DAPM widget, and `IN1_HPHL`/`IN2_HPHR` are PGAs instead of `DAPM_INPUT`
   endpoints so the RX path follows the active playback stream (see
   [Speaker amplifier DAPM gating](#speaker-amplifier-dapm-gating)).

Cost: once MBHC is enabled, the codec never runtime-suspends, so idle power draw is
slightly higher.

### wcd-mbhc-v2

The CardputerQ carrier's HS_DET circuit (R88 pull-up to AU_1V8, the jack's mechanical
switch and the HPH_R/Q7 network) leaves the PM4125 MBHC comparator polarity opposite
to the generic WCD MBHC sequence, so the switch-IRQ phase bit
(`MECH_DETECTION_TYPE`) no longer maps reliably to insertion/removal and its boot
phase is arbitrary. `cardputerq-overlay.dts` marks the codec with
`qcom,hs-det-inverted`; for that property `mbhc_plug_detect_fn()` ignores the phase
bit, decides insertion vs removal from `SWCH_LEVEL_REMOVE` (reads 1 while a plug is
present, 0 when the jack is empty), and arms `MECH_DETECTION_TYPE` for the opposite
edge. Nodes without the property keep the legacy behaviour, including the final
HP / MIC / LINEOUT / MECHANICAL inversion in `wcd_mbhc_jack_report()`. Do not use
`0x305A`/`0x305F` to tell whether the jack is physically plugged in when the legacy
inversion path is active. Inline buttons are not inverted and are unverified.

The carrier's HS_DET/HPH_R network also makes the MBHC ADC read several hundred mV on
both HPHL and HPHR whenever a plug is present. The generic cross-connection
(ground/mic swap) detector would therefore classify every plug as
`MBHC_PLUG_TYPE_GND_MIC_SWAP` and drop the insertion report again after the 3 s
correction loop. Because `MIC_SW` selects CTIA/OMTP statically in hardware, the
carrier marks the codec with `qcom,mbhc-no-cross-conn` and `wcd_correct_swch_plug()`
skips the cross-connection checks when that property is set.

## Power / GPIO control

The audio power lines are handled by the device tree and the sound stack; no userspace
GPIO writes are needed:

| Line | Name | Function | Controlled by |
|---|---|---|---|
| 7 | `MIC_EN` | U49 EN → AU_1V8: U21 DMIC, U22 analog switch, HS_DET pull-up | output-high gpio-hog in `cardputerq-overlay.dts` (always on) |
| 11 | `AMP_EN` | AW8737A amplifier enable | PM4125 codec driver (`spk-amp-gpios`) from the LOUT PA (`LO PGA`) DAPM events; high only while the LOUT playback path is powered, and only after the PA has settled |
| 15 | `MIC_SW` | U22 CTIA/OMTP select | output-high gpio-hog in `cardputerq-overlay.dts` (CTIA) |

Without `MIC_EN`, the DMIC is silent and the HS_DET pull-up does not work; it must be
high before PipeWire/ACP probes the jack. Because the same rail feeds the
jack-detection pull-up it stays always on (like the CardputerZero microphone rail) and
is not gated by the capture stream. The hog is applied when `m5io-hub-gpio` registers.
The PM4125 driver requests `spk-amp-gpios` in its platform probe before registering the
codec/MBHC, so an unregistered gpiochip makes the probe defer; the sound card and jack
detection therefore cannot come up before the hogs are applied, without a userspace
ordering service. If dmesg shows
`m5io-hub-gpio ... failed to register gpiochip: -110`, a full power cycle is required.

### Speaker amplifier DAPM gating

`cardputerq-overlay.dts` passes `spk-amp-gpios = <&m5io_hub_gpio 11 ...>` to the PM4125
codec node. The out-of-tree `pm4125.c` claims the line with `GPIOD_OUT_LOW` and switches
it from the LOUT PA widget (`LO PGA`, `pm4125_codec_enable_lo_pa`): `PRE_PMU` forces it
off, `POST_PMU` enables it only after the PA ramp and its 5 ms settle, and `PRE_PMD`
disables it before the PA powers down. The `LO_AMP` widget stays in the path as a plain
PGA: it sits downstream of the PA, so switching the GPIO from `LO_AMP`'s own `POST_PMU`
would turn the amplifier on before the PA has stabilized (and amplify the PA's power-up
transient). The RX inputs
`IN1_HPHL`/`IN2_HPHR` are modelled as PGAs instead of `DAPM_INPUT` endpoints: this card
is not `fully_routed`, and an INPUT endpoint would make DAPM keep the whole RX path (and
the amplifier on LOUT) powered whenever the UCM profile connects it, independent of
streams. With the non-endpoint inputs the RX path follows the active playback DAI, so
the amplifier is enabled when a speaker stream starts and disabled when it stops;
selecting the Headphones profile turns `LO_RDAC` off and the amplifier stays off.

While APPLaunch is on screen it keeps the system-sound miniaudio engine warm (a
playback stream stays open so short key beeps do not miss their first frames), so the
amplifier stays enabled while the home screen is awake. Once the UI suspends system
sounds (screen off / lock) and the engine closes its stream, PipeWire suspends the
sink (about 10 s) and DAPM powers the RX path and the amplifier down. Stopping
APPLaunch or having no active playback stream has the same effect.

### Boot-time ACP probing and speaker clicks

ACP probes every card profile by setting only the UCM verb and then opening and
preparing the playback PCM. `prepare` reaches `soc_pcm_prepare()`, which sends the DAPM
stream-start event and powers whatever output path is currently connected. `alsa-restore`
restores the state saved at the previous shutdown (with the Speaker profile active this
has `LO_RDAC Switch = 1`), so without any protection each of the 4 HiFi probes plus the
pro-audio probe briefly powered LOUT and toggled the AW8737A — five clicks at boot.

The HiFi verb's `EnableSequence` therefore resets the output switches to 0
(`LO_RDAC`, `HPHL_RDAC`, `HPHR_RDAC`, `EAR_RDAC`) before the probe's `prepare`; the
active `Speaker` / `Headphones` device `EnableSequence` then connects the proper path
when the profile is applied. With this, probes power no output stage and the amplifier
stays off; only the first real playback stream (e.g. APPLaunch's warm system-sound
engine) turns it on, once, after the LOUT PA has settled.

### Speaker gain staging and LPASS compander

There is no speaker volume kcontrol: the PM4125 LOUT PA is only switched on/off, and
the AW8737A voltage gain is fixed by the board. The adjustable stages are the LPASS RX
digital volumes and the PipeWire sink volume:

- UCM sets `RX_RX0/RX_RX1/RX_RX2 Digital Volume` and their Mix volumes to 84. The ALSA
  control range is 0..124, `dBscale-min=-84.00dB`, step 1 dB, so 84 is **0 dB**.
- The AW8737A input resistors are R77/R78 = 100K (schematic page 6, AUDIO). With the
  internal R_ini = 16.6K, its voltage gain is `319.5K / (100K + 16.6K)` = 2.74 V/V
  (8.76 dB). A single rising edge on AMP_EN selects Mode 1 (1.2 W NCN threshold into
  8 ohm); the driver does not send mode pulses.
- The PipeWire/launcher sink volume is cubic: `wpctl` volume 0.20 stores the raw linear
  `channelVolumes`/`softVolumes` = 0.008 (-41.9 dB). APPLaunch's own stream volume is
  1.0, so the sink volume is the only software attenuation.

Keep the LPASS RX compander disabled on the speaker path. With `RX_COMP1 Switch = 1`,
a 1 kHz loopback through the onboard DMIC (speaker -> DMIC, 20% sink volume) was
heavily compressed: -20/-6/0 dBFS test tones all produced roughly the same output,
with 34-40% THD and 32-37% third harmonic; the software volume no longer controlled
the level. Disabling it in the Speaker `EnableSequence` makes the volume linear.
Measured with the DMIC (1 kHz, 0 dBFS test tone, `approx.` DMIC ADC dBFS, not calibrated
SPL):

| Sink volume | Fundamental at DMIC | THD |
|---|---|---|
| 15% | -62.2 dBFS | 3.0% |
| 20% | -54.1 dBFS | 5.7% (5.7-9.1% across boots) |
| 25% | -50.1 dBFS | 16.1% |
| 30% | -47.5 dBFS | 26.5% |
| 20%, -6 dBFS tone | -59.5 dBFS | 2.2% |

20% (linear 0.008) is the recommended default: it is the knee before the speaker/amp
starts distorting hard; 25% already gives ~16% THD. The Headphones profile still
enables `RX_COMP1`/`RX_COMP2` and `HPHL_COMP`/`HPHR_COMP`; the headphone path was not
measured.

### ACP capture probing on newer kernels

The HiFi verb's `EnableSequence` also enables the DMIC capture backend
(`MultiMedia3 Mixer VA_CODEC_DMA_TX_0`). ACP probes every profile by setting only the
verb and opening the card's PCMs; on kernels that enforce the ASoC "backend DAI
enabled" check, `MultiMedia3` (`hw:0,2`) otherwise fails to open, all four HiFi
profiles are marked unsupported and WirePlumber falls back to `Dummy Output`. The
active capture device's `EnableSequence` then selects the final DMIC / Headset Mic
routing.

### Boot-time recovery

WirePlumber's initial ACP UCM profile probe can occasionally fail at boot (the card
keeps only the `off` profile and PipeWire exposes just the `auto_null` `Dummy Output`
sink); a WirePlumber restart re-probes the card and is enough to recover. On a normal
boot the platform-sound nodes appear right away, so this is rare.

`cpq-audio-recover.service` runs once at boot as root (`Type=simple`, so it never
delays `multi-user.target`). The helper waits for the user session/PipeWire, checks
whether any
`alsa_{output,input}.platform-sound` node exists, and restarts WirePlumber (up to
three times) only when none appeared. A manual recovery is still
`systemctl --user restart wireplumber`.

## Installation

On the device (requires `linux-headers-$(uname -r)`):

```sh
sudo ./install.sh
sudo reboot
```

UCM / WirePlumber / recovery service only, without touching kernel modules:
`sudo ./install.sh --no-kernel`.

Cross-compiling (the kernel tree version must match the device, otherwise vermagic
mismatches):

```sh
make -C kernel KERNELDIR=/path/to/linux ARCH=arm64 CROSS_COMPILE=aarch64-linux-gnu-
```

## Verification

```sh
amixer -c0 cget iface=CARD,name='Headphone Jack'   # on when plugged / off when unplugged
amixer -c0 cget iface=CARD,name='Mic Jack'         # on when a 4-pole headset is plugged
grep 'mbhc sw intr' /proc/interrupts               # count increases on plug/unplug
wpctl status                                       # see table below
```

| State | Sink | Source | Profile |
|---|---|---|---|
| Unplugged | Speaker | DMIC | `HiFi (DMIC, Speaker)` |
| 3-pole headphones | Headphones | DMIC | `HiFi (DMIC, Headphones)` |
| 4-pole headset | Headphones | Headset Mic | `HiFi (Headphones, Headset Mic)` |

With `qcom,hs-det-inverted` + `qcom,mbhc-no-cross-conn`: a 3-pole headphone reports
`Headphone Jack=on`, `Mic Jack=off` (`SW_HEADPHONE_INSERT=1`,
`SW_JACK_PHYSICAL_INSERT=1`); a 4-pole CTIA headset reports both jacks on; unplugging
reports both off. Boot with a plug already inserted is detected through the initial
switch IRQ.

Direct recording (bypassing PipeWire):

```sh
arecord -D hw:0,2 -f S16_LE -c 1 -r 48000 -d 3 /tmp/x.wav
```

## Rollback

```sh
sudo rm -r /lib/modules/$(uname -r)/updates/cardputerzeroq-audio
sudo depmod -a
sudo systemctl disable cpq-audio-recover.service
sudo rm -f /usr/local/bin/cpq-audio-recover.sh \
           /etc/systemd/system/cpq-audio-recover.service
sudo rm /usr/share/alsa/ucm2/conf.d/qcm2290/Arduino-Imola-1.0.conf \
        /usr/share/alsa/ucm2/Qualcomm/qcm2290/Arduino-Imola-HiFi.conf \
        /etc/wireplumber/wireplumber.conf.d/50-cpq-s16.conf
sudo reboot
```

## Known Limitations

1. Single capture FE: DMIC and headset mic share `MultiMedia3` (`hw:0,2`), so switching
   profile reopens the PCM.
2. The speaker is hardware mono; UCM uses `PlaybackChannels 2` so that playback streams
   can migrate between Speaker and Headphones.
3. `/usr/share/alsa/ucm2` is owned by the `alsa-ucm-conf` package, so UCM files must be
   reinstalled after a package upgrade; kernel modules must be rebuilt after a kernel
   upgrade.
4. WirePlumber's initial ACP UCM profile probe can occasionally fail at boot and leave
   only `Dummy Output`; `cpq-audio-recover.service` restarts WirePlumber automatically
   when it detects the missing platform-sound nodes. If it still happens, check that
   the HiFi verb routes the DMIC capture backend as above so ACP can open `hw:0,2`
   while probing, and `systemctl --user restart wireplumber` recovers a stuck session.
5. OMTP headsets and inline buttons are unverified.
