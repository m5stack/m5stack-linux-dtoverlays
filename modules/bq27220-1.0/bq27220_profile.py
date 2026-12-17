#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 M5Stack Technology CO LTD
#
# SPDX-License-Identifier: MIT
"""BQ27220 complete parameter list and directly executable writer.

All addresses come from the RAM section (0x91xx / 0x92xx) of TRM SLUUBD4A
**Table 3-2**.  Both write examples in the TRM (§6.1 p65 for Design Capacity,
§4.6 p51 for Hibernate I) use RAM-section addresses, so this file always uses
RAM-section addresses.

Both this file and bqcontrol.py use the active RAM-section addresses (for
example Chg Inhibit Temp Low = 0x91F5), not the Present OTP mirror addresses.

Usage (run from the modules/bq27220-1.0/ directory):

    python3 bq27220_profile.py                    # print v5 recommended values (default, no write)
    python3 bq27220_profile.py --profile v3       # print v3 values
    python3 bq27220_profile.py --read             # read back current device values
    python3 bq27220_profile.py --write            # write (unseal -> full access -> CFGUPDATE -> write -> seal)
    python3 bq27220_profile.py --write --seed-fcc # new device/first setup: seed FCC = min(1350, design capacity)
    python3 bq27220_profile.py --write --edv fixed  # disable CEDV compensation and use fixed EDV

Do not write 0x92A1 ("Design Energy"): this parameter does not exist in
SLUUBD4A.
"""

from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import bqcontrol as bc  # noqa: E402

# ---------------------------------------------------------------------------
# 1. Address table: name -> (address, kind, unit, offset)
#    kind: u1/i1/u2/i2/h2 (h2 is unsigned big-endian 2 bytes like u2; H1 uses u1)
# ---------------------------------------------------------------------------
DATA_FIELDS: dict[str, tuple[int, str, str, int]] = {
    # ---- Gas Gauging / CEDV Configuration (Table 3-2, p29) ----
    "Battery Low %":                  (0x9251, "u2", "0.01%", 0),
    "Learning Low Temp":              (0x925B, "u1", "0.1C", 0),
    "Overload Current":               (0x9264, "i2", "mA", 0),
    "Self Discharge Rate":            (0x9268, "u1", "0.0025%/day", 0),
    "Electronics Load":               (0x9269, "i2", "3uA", 0),
    "Near Full":                      (0x926B, "i2", "mAh", 0),
    "Reserve Capacity":               (0x926D, "i2", "mAh", 0),
    "Chg Eff":                        (0x926F, "u1", "%", 0),
    "Dsg Eff":                        (0x9270, "u1", "%", 0),
    # ---- CEDV Smoothing Config ----
    "Smoothing Config":               (0x9271, "u1", "hex", 0),
    "Smoothing Start Voltage":        (0x9272, "i2", "mV", 0),
    "Smoothing Delta Voltage":        (0x9274, "i2", "mV", 0),
    "Max Smoothing Current":          (0x9276, "i2", "raw", 0),
    "EOC Smooth Current":             (0x927B, "u1", "0.1%", 0),
    "EOC Smooth Current Time":        (0x927C, "u1", "s", 0),
    # ---- Cycle / SOC flags / Battery ID ----
    "Cycle Count %":                  (0x927D, "u1", "%", 0),
    "Flag Config A":                  (0x927F, "h2", "hex", 0),
    "Flag Config B":                  (0x9281, "u1", "hex", 0),
    "Battery ID":                     (0x929A, "u1", "hex", 0),
    # ---- CEDV Profile 1 ----
    "Gauging Configuration":          (0x929B, "h2", "hex", 0),
    "Full Charge Capacity":           (0x929D, "i2", "mAh", 0),
    "Design Capacity":                (0x929F, "i2", "mAh", 0),
    "Design Voltage":                 (0x92A3, "i2", "mV", 0),
    "Charge Termination Voltage":     (0x92A5, "i2", "mV", 0),
    "EMF":                            (0x92A7, "u2", "raw", 0),
    "C0":                             (0x92A9, "u2", "raw", 0),
    "R0":                             (0x92AB, "u2", "raw", 0),
    "T0":                             (0x92AD, "u2", "raw", 0),
    "R1":                             (0x92AF, "u2", "raw", 0),
    "TC":                             (0x92B1, "u1", "raw", 0),
    "C1":                             (0x92B2, "u1", "raw", 0),
    "Age Factor":                     (0x92B3, "u1", "raw", 0),
    "Fixed EDV 0":                    (0x92B4, "i2", "mV", 0),
    "EDV 0 Hold Time":                (0x92B6, "u1", "s", 0),
    "Fixed EDV 1":                    (0x92B7, "i2", "mV", 0),
    "EDV 1 Hold Time":                (0x92B9, "u1", "s", 0),
    "Fixed EDV 2":                    (0x92BA, "i2", "mV", 0),
    "EDV 2 Hold Time":                (0x92BC, "u1", "s", 0),
    "Voltage 0% DOD":                 (0x92BD, "i2", "mV", 0),
    "Voltage 10% DOD":                (0x92BF, "i2", "mV", 0),
    "Voltage 20% DOD":                (0x92C1, "i2", "mV", 0),
    "Voltage 30% DOD":                (0x92C3, "i2", "mV", 0),
    "Voltage 40% DOD":                (0x92C5, "i2", "mV", 0),
    "Voltage 50% DOD":                (0x92C7, "i2", "mV", 0),
    "Voltage 60% DOD":                (0x92C9, "i2", "mV", 0),
    "Voltage 70% DOD":                (0x92CB, "i2", "mV", 0),
    "Voltage 80% DOD":                (0x92CD, "i2", "mV", 0),
    "Voltage 90% DOD":                (0x92CF, "i2", "mV", 0),
    "Voltage 100% DOD":               (0x92D1, "i2", "mV", 0),
    # ---- Configuration / Registers ----
    "Operation Config A":             (0x9206, "h2", "hex", 0),
    "Operation Config B":             (0x9208, "h2", "hex", 0),
    "SOC Delta":                      (0x920B, "u1", "%", 0),
    "Clk Ctl Reg":                    (0x920C, "u1", "hex", 0),
    "Sleep Current":                  (0x9217, "i2", "mA", 0),
    # BQ27220 has no HIBERNATE mode; TRM 4.6 recommends clearing this field.
    "Hibernate I":                    (0x9221, "u1", "mA", 0),
    "Bus Low Time":                   (0x9219, "u1", "s", 0),
    "Offset Cal Inhibit Temp Low":    (0x921A, "i2", "0.1C", 0),
    "Offset Cal Inhibit Temp High":   (0x921C, "i2", "0.1C", 0),
    "Sleep Voltage Time":             (0x921E, "u1", "s", 0),
    "Sleep Current Time":             (0x921F, "u1", "s", 0),
    # ---- Current thresholds ----
    "Discharge Detection Threshold":  (0x9228, "i2", "mA", 0),
    "Charge Detection Threshold":     (0x922A, "i2", "mA", 0),
    "Quit Current":                   (0x922C, "i2", "mA", 0),
    "Discharge Relax Time":           (0x922E, "u2", "s", 0),
    "Charge Relax Time":              (0x9230, "u1", "s", 0),
    "Quit Relax Time":                (0x9231, "u1", "s", 0),
    "Initial Standby":                (0x923C, "i1", "mA", 0),
    # ---- System down ----
    "SysDown Set Volt Threshold":     (0x9240, "i2", "mV", 0),
    "SysDown Set Volt Time":          (0x9242, "u1", "s", 0),
    "SysDown Clear Volt Threshold":   (0x9243, "i2", "mV", 0),
    # ---- Charge inhibit / charge (RAM section, not 0x40xx) ----
    "Chg Inhibit Temp Low":           (0x91F5, "i2", "0.1C", 0),
    "Chg Inhibit Temp High":          (0x91F7, "i2", "0.1C", 0),
    "Temp Hys":                       (0x91F9, "i2", "0.1C", 0),
    "Charging Current":               (0x91FB, "i2", "mA", 0),
    "Charging Voltage":               (0x91FD, "i2", "mV", 0),
    "Taper Current":                  (0x9201, "i2", "mA", 0),
    # ---- Safety ----
    "OT Chg":                         (0x9232, "i2", "0.1C", 0),
    "OT Chg Time":                    (0x9234, "u1", "s", 0),
    "OT Chg Recovery":                (0x9235, "i2", "0.1C", 0),
    "OT Dsg":                         (0x9237, "i2", "0.1C", 0),
    "OT Dsg Time":                    (0x9239, "u1", "s", 0),
    "OT Dsg Recovery":                (0x923A, "i2", "0.1C", 0),
    # ---- Calibration (measured values; default 0) ----
    "CC Offset":                      (0x9180, "i2", "counts", 0),
    "Board Offset":                   (0x91B4, "i1", "counts", 0),
    "Int Temp Offset":                (0x91B5, "i1", "0.1C", 0),
    "Ext Temp Offset":                (0x91B6, "i1", "0.1C", 0),
    "Pack V Offset":                  (0x91B7, "i1", "mV", 0),
    "Filter":                         (0x91DD, "u1", "raw", 0),
    "Deadband":                       (0x91DE, "u1", "mA", 0),
    "CC Deadband":                    (0x91DF, "u1", "294nV", 0),
}

# ---------------------------------------------------------------------------
# 2. GPCCEDV report output (rev=61 cedv_input-report)
#    EMF/C0/R0/T0/R1/TC/C1 + VOC25/VOC50/VOC75 + OCV11
#    This group is the "voltage model", independent of cell capacity and shared by v3/v5.
# ---------------------------------------------------------------------------
CEDV: dict[str, int] = {
    "EMF": 3526,
    "C0": 36,
    "C1": 0,
    "R0": 1224,
    "R1": 2420,
    "T0": 2624,
    "TC": 11,
    "Age Factor": 0,
}

# OCV11.txt: SOC 100% -> 0% (i.e. DOD 0% -> 100%)
DOD_TABLE: dict[str, int] = {
    "Voltage 0% DOD": 4120,
    "Voltage 10% DOD": 3951,
    "Voltage 20% DOD": 3841,
    "Voltage 30% DOD": 3741,
    "Voltage 40% DOD": 3653,
    "Voltage 50% DOD": 3594,
    "Voltage 60% DOD": 3554,
    "Voltage 70% DOD": 3516,
    "Voltage 80% DOD": 3466,
    "Voltage 90% DOD": 3391,
    "Voltage 100% DOD": 3010,
}

# Common part: capacity-independent configuration (TRM defaults unless noted otherwise)
COMMON: dict[str, int] = {
    "Battery Low %": 700,                 # 7.00%
    "Learning Low Temp": 119,             # 11.9 °C
    "Overload Current": 1500,             # mA
    "Self Discharge Rate": 20,            # 0.05%/day
    "Electronics Load": 0,
    "Reserve Capacity": 0,
    "Chg Eff": 100,
    "Dsg Eff": 100,
    # Bit 0 enables discharge smoothing and bit 3 keeps end-of-charge
    # smoothing enabled (the TRM default).  0x08 alone is not SMEN.
    "Smoothing Config": 0x09,             # SMEN=1 + SMOOTHEOC_EN=1
    "Smoothing Start Voltage": 3700,
    "Smoothing Delta Voltage": 100,
    "Max Smoothing Current": 8000,
    "EOC Smooth Current": 2,
    "EOC Smooth Current Time": 60,
    "Cycle Count %": 90,
    "Flag Config A": 0x0C8C,
    "Flag Config B": 0x8C,
    "Battery ID": 0x00,                   # keep at 0 unless OTP is programmed
    "Design Voltage": 3700,
    "Charge Termination Voltage": 100,
    "EDV 0 Hold Time": 1,
    "EDV 1 Hold Time": 1,
    "EDV 2 Hold Time": 1,
    "Operation Config B": 0x1000,
    "SOC Delta": 1,
    "Clk Ctl Reg": 0x09,
    "Sleep Current": 10,                  # mA
    "Hibernate I": 0,                      # BQ27220 has no HIBERNATE mode
    "Bus Low Time": 5,
    "Offset Cal Inhibit Temp Low": 50,
    "Offset Cal Inhibit Temp High": 450,
    "Sleep Voltage Time": 20,
    "Sleep Current Time": 20,
    "Discharge Detection Threshold": 60,
    "Charge Detection Threshold": 75,
    "Quit Current": 40,
    "Discharge Relax Time": 60,
    "Charge Relax Time": 60,
    "Quit Relax Time": 1,
    "Initial Standby": -10,
    "SysDown Set Volt Threshold": 3150,
    "SysDown Set Volt Time": 2,
    "SysDown Clear Volt Threshold": 3250,
    "Chg Inhibit Temp Low": 0,            # 0.0 °C
    # This is the battery temperature; allow charging up to 55 °C.
    "Chg Inhibit Temp High": 550,         # 55.0 °C
    "Temp Hys": 50,
    "Charging Current": 200,
    "Charging Voltage": 4200,
    "Taper Current": 100,
    "OT Chg": 550,
    "OT Chg Time": 2,
    "OT Chg Recovery": 500,
    "OT Dsg": 600,
    "OT Dsg Time": 2,
    "OT Dsg Recovery": 550,
    "CC Offset": 0,
    "Board Offset": 0,
    "Int Temp Offset": 0,
    "Ext Temp Offset": 0,
    "Pack V Offset": 0,
    "Filter": 239,
    "Deadband": 5,
    "CC Deadband": 17,
}

# ---------------------------------------------------------------------------
# 3. Per hardware version (from bq27220_v3.dts / bq27220_v5.dts)
# ---------------------------------------------------------------------------
PROFILES: dict[str, dict[str, int]] = {
    "v5": {
        "Design Capacity": 1750,          # mAh; keep in sync with bq27220_v5.dts
        "Near Full": 175,                 # 0.1 × DC
        # TEMPS + BIEnable + BI_PUP_EN; both V3 and V5 use the pack NTC on BIN.
        "Operation Config A": 0x84A4,
    },
    "v3": {
        "Design Capacity": 1200,          # mAh
        "Near Full": 120,                 # 0.1 × DC
        # TEMPS + BIEnable + BI_PUP_EN; BAT_NTC is present on the V0.3 board.
        "Operation Config A": 0x84A4,
    },
}

# Keep in sync with kernel driver BQ27220_FCC_INIT_USE_RECOMMENDED: factory
# FCC lower bound.  --seed-fcc writes min(value, design capacity): v5 (1750)
# seeds 1350, v3 (1200) seeds 1200, avoiding FCC above design capacity.  The
# kernel driver uses the same min() for seeding and display mapping.
FCC_INIT_RECOMMENDED_MAH = 1350

# Two EDV threshold options
EDV_MODEL = {  # Recommended: CEDV compensation computes EDV1/EDV2 from EMF/C0/R0/T0/R1/TC/C1
    # Keep this in sync with the kernel profile. It enables EDV compensation,
    # charge-termination sync, independent-charger learning, FCC limiting,
    # and the cycle-count threshold based on FCC. IGNORE_SD is also set so
    # self-discharge does not look like a load discharge to the counter.
    "Gauging Configuration": 0x093B,      # FCC_LIMIT + IGNORE_SD + FIXED_EDV0 + SC + EDV_CMP + CSYNC + CCT
    "Fixed EDV 0": 3000,                  # GPCCEDV CellTermV
    "Fixed EDV 1": 3385,                  # ignored when EDV_CMP=1
    "Fixed EDV 2": 3501,                  # ignored when EDV_CMP=1
}
EDV_FIXED = {  # Conservative: CEDV compensation off; fixed EDV thresholds
    "Gauging Configuration": 0x0D31,      # EDV_CMP=0
    "Fixed EDV 0": 3010,                  # OCV11 @ 0% SOC
    "Fixed EDV 1": 3120,                  # OCV11 @ 3% SOC
    "Fixed EDV 2": 3280,                  # OCV11 @ 7% SOC (= Battery Low %)
}


# Calibration offsets are measured from the device's MAC commands (BOARD_OFFSET 0x0009 / CC_OFFSET 0x000A /
# CC_OFFSET_SAVE 0x000B); not overwritten by default so already-calibrated values are not cleared to 0.
CALIB_OFFSETS = {
    "CC Offset", "Board Offset", "Int Temp Offset", "Ext Temp Offset", "Pack V Offset",
}


def build_values(profile: str, edv: str = "model", seed_fcc: bool = False,
                 with_calib: bool = False) -> dict[str, int]:
    """Assemble a complete write list (order is the write order)."""
    if profile not in PROFILES:
        raise SystemExit(f"unknown profile {profile!r}, choose from {sorted(PROFILES)}")
    if edv not in ("model", "fixed"):
        raise SystemExit("--edv must be 'model' or 'fixed'")

    values: dict[str, int] = {}
    values.update(EDV_MODEL if edv == "model" else EDV_FIXED)
    values.update(CEDV)
    values.update(DOD_TABLE)
    values.update(COMMON)
    values.update(PROFILES[profile])
    if seed_fcc:
        # The device programming procedure requires FCC before Design
        # Capacity. Insert it at the front rather than appending it after the
        # profile fields assembled above.  Seed the factory lower bound
        # (min with design capacity) to match the kernel driver.
        fcc_seed = min(FCC_INIT_RECOMMENDED_MAH, values["Design Capacity"])
        values = {"Full Charge Capacity": fcc_seed, **values}
    if not with_calib:
        for name in CALIB_OFFSETS:
            values.pop(name, None)
    return values


def dump(values: dict[str, int]) -> None:
    print(f"{'name':<32} {'addr':>6} {'value':>8}  unit")
    print("-" * 62)
    for name, value in values.items():
        addr, kind, unit, _ = DATA_FIELDS[name]
        shown = f"0x{value:04X}" if (kind == "h2" or unit == "hex") else str(value)
        print(f"{name:<32} 0x{addr:04X} {shown:>8}  {unit}")


def program(dev: bc.BQ27220, values: dict[str, int], seal: bool = True,
            bat_insert: bool = True) -> None:
    """unseal -> FULL ACCESS -> CFGUPDATE -> write all -> exit -> seal."""
    try:
        dev.unseal_default()
        dev.full_access()
        cfgupdate_active = False
        try:
            dev.enter_cfg_update()
            cfgupdate_active = True
            for name, value in values.items():
                dev.write_field(name, value)
                print(f"  wrote {name} = {value}")
        finally:
            # Do not hide a write failure with a cleanup failure.  Always try
            # to leave CFGUPDATE because entering it may have succeeded before
            # a later command reported an error.
            if not cfgupdate_active:
                try:
                    cfgupdate_active = dev.is_cfg_update_active()
                except Exception as exc:  # noqa: BLE001
                    if sys.exc_info()[0] is not None:
                        print(f"  warn: cannot determine CFGUPDATE state: {exc}",
                              file=sys.stderr)
                    else:
                        raise
            if cfgupdate_active:
                had_error = sys.exc_info()[0] is not None
                try:
                    dev.exit_cfg_update(reinit=True)
                except Exception as exc:  # noqa: BLE001
                    if had_error:
                        print(f"  warn: exit CFGUPDATE failed: {exc}", file=sys.stderr)
                    else:
                        raise

        # BAT_INSERT is only required when Operation Config A[BIEnable] is
        # clear.  The v3/v5 profiles use the gauge's automatic BIN detection.
        op_cfg_a = values.get("Operation Config A")
        if bat_insert and op_cfg_a is not None and not (op_cfg_a & (1 << 7)):
            try:
                dev.control(bc.MAC_BAT_INSERT, wait=0.05)
            except Exception as exc:  # noqa: BLE001
                print(f"  warn: BAT_INSERT failed: {exc}", file=sys.stderr)
                raise
    finally:
        # Preserve an earlier operation error if sealing itself fails, but do
        # not silently ignore a seal failure on an otherwise successful write.
        had_error = sys.exc_info()[0] is not None
        if seal:
            try:
                dev.seal()
            except Exception as exc:  # noqa: BLE001
                if had_error:
                    print(f"  warn: SEALED failed: {exc}", file=sys.stderr)
                else:
                    raise
        time.sleep(0.2)


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--profile", choices=sorted(PROFILES), default="v5")
    ap.add_argument("--edv", choices=["model", "fixed"], default="model",
                    help="model=CEDV compensation on (recommended); fixed=compensation off, fixed EDV thresholds")
    ap.add_argument("--seed-fcc", action="store_true",
                    help="write Learned FCC as min(1350, design capacity) (matches the kernel driver)")
    ap.add_argument("--with-calib", action="store_true",
                    help="also write calibration offsets (skipped by default to preserve calibrated values)")
    ap.add_argument("--write", action="store_true", help="actually write to the device")
    ap.add_argument("--read", action="store_true", help="read back current device values")
    ap.add_argument("--no-seal", action="store_true", help="do not execute SEALED after writing")
    ap.add_argument("--bus", type=bc.parse_int_auto, default=bc.DEFAULT_BUS)
    ap.add_argument("--addr", type=bc.parse_int_auto, default=bc.DEFAULT_ADDR)
    ap.add_argument("--force", action="store_true")
    args = ap.parse_args(argv)

    values = build_values(args.profile, args.edv, args.seed_fcc, args.with_calib)

    if not (args.write or args.read):
        print(f"# profile={args.profile} edv={args.edv} seed_fcc={args.seed_fcc}")
        dump(values)
        print("\n# pass --write to write to the device; pass --read to read back current values")
        return 0

    bc.DATA_FIELDS = dict(DATA_FIELDS)   # override bqcontrol with this file's RAM-section table
    bc.INIT_VALUES = dict(values)

    try:
        dev = bc.BQ27220(args.bus, args.addr, force=args.force)
    except Exception as exc:  # noqa: BLE001
        print(f"error: cannot open /dev/i2c-{args.bus} addr 0x{args.addr:02X}: {exc}",
              file=sys.stderr)
        return 2

    try:
        if args.read:
            bc.show_registers(dev)
            # Data Memory is inaccessible while SEALED. Temporarily unlock
            # reads and restore the original security state afterwards.
            bc.show_config_with_access(dev, DATA_FIELDS)
        if args.write:
            program(dev, values, seal=not args.no_seal)
            print("\n[read back]")
            bc.show_config_with_access(dev, DATA_FIELDS)
    except KeyboardInterrupt:
        return 130
    except Exception as exc:  # noqa: BLE001
        print(f"error: {exc}", file=sys.stderr)
        return 1
    finally:
        dev.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
