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
| `system/cpq-audio-gpio.sh`, `.service` | At boot, drive `MIC_EN=1`, `AMP_EN=1`, `MIC_SW=1` |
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
   `micb2_mv` → `common.micb_mv[1]`.

Cost: once MBHC is enabled, the codec never runtime-suspends, so idle power draw is
slightly higher.

### wcd-mbhc-v2

On the carrier board HS_DET reads 1.8 V when plugged and 0 V when unplugged, i.e. the
opposite of the WCD MBHC default polarity. For `qcom,pm4125-codec`,
`wcd_mbhc_jack_report()` inverts the final reported HP / MIC / LINEOUT / MECHANICAL
bits. The MBHC internal ADC and `current_plug` still operate with the inverted
polarity, so only look at the kcontrol / input events — do not use `0x305A`/`0x305F`
to tell whether the jack is physically plugged in. Inline buttons are not inverted and
are unverified.

Long term this should become a DT property (e.g. `qcom,hs-det-inverted`) or be inverted
in hardware.

## GPIO

UCM can only write mixer controls, so the following m5io-hub lines are set at boot by
`cpq-audio-gpio.service`:

| Line | Name | Function | Value |
|---|---|---|---|
| 7 | `MIC_EN` | U49 EN → AU_1V8: U21 DMIC, U22 analog switch, HS_DET pull-up | 1 |
| 11 | `AMP_EN` | AW8737A amplifier enable | 1 |
| 15 | `MIC_SW` | U22 CTIA/OMTP select | 1 (CTIA; set 0 for OMTP) |

Without `MIC_EN`, the DMIC is silent and the HS_DET pull-up does not work. The script
looks up the gpiochip by line name (numbering may change across boots) and waits up to
20 s. If dmesg shows `m5io-hub-gpio ... failed to register gpiochip: -110`, a full power
cycle is required.

## Installation

On the device (requires `linux-headers-$(uname -r)`):

```sh
sudo ./install.sh
sudo reboot
```

UCM / GPIO only, without touching kernel modules: `sudo ./install.sh --no-kernel`.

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

Direct recording (bypassing PipeWire):

```sh
arecord -D hw:0,2 -f S16_LE -c 1 -r 48000 -d 3 /tmp/x.wav
```

## Rollback

```sh
sudo rm -r /lib/modules/$(uname -r)/updates/cardputerzeroq-audio
sudo depmod -a
sudo systemctl disable cpq-audio-gpio.service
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
4. After a reboot, WirePlumber occasionally shows only `Dummy Output`;
   `systemctl --user restart wireplumber` recovers it.
5. OMTP headsets and inline buttons are unverified.
