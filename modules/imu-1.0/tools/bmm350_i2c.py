#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 M5Stack Technology CO LTD
#
# SPDX-License-Identifier: MIT
"""
Userspace BMM350 reader over /dev/i2c-N (I2C_RDWR ioctl, no extra deps).

Init sequence, OTP layout and compensation follow Bosch BMM350_SensorAPI
v1.10.0 (BSD-3-Clause, https://github.com/boschsensortec/BMM350_SensorAPI).

Every BMM350 I2C read returns 2 dummy bytes before the register data.

Usage:
    sudo ./bmm350_i2c.py [-b 4] [-a 0x14] [-n 0] [-i 0.1] [--odr 100] [--avg 2] [--raw]
"""

import argparse
import ctypes
import fcntl
import math
import os
import sys
import time

I2C_RDWR = 0x0707
I2C_M_RD = 0x0001

REG_CHIP_ID = 0x00
REG_PMU_CMD_AGGR_SET = 0x04
REG_PMU_CMD_AXIS_EN = 0x05
REG_PMU_CMD = 0x06
REG_PMU_CMD_STATUS_0 = 0x07
REG_INT_STATUS = 0x30
REG_MAG_X_XLSB = 0x31
REG_OTP_CMD = 0x50
REG_OTP_DATA_MSB = 0x52
REG_OTP_DATA_LSB = 0x53
REG_OTP_STATUS = 0x55
REG_CMD = 0x7E

CHIP_ID = 0x33
CMD_SOFTRESET = 0xB6

PMU_CMD_SUS = 0x00
PMU_CMD_NM = 0x01
PMU_CMD_UPD_OAE = 0x02
PMU_CMD_FGR = 0x05
PMU_CMD_BR = 0x07

OTP_CMD_DIR_READ = 0x20
OTP_CMD_PWR_OFF = 0x80
OTP_STATUS_CMD_DONE = 0x01
OTP_STATUS_ERR_MSK = 0xE0

ODR_TABLE = {400: 0x2, 200: 0x3, 100: 0x4, 50: 0x5, 25: 0x6,
             12.5: 0x7, 6.25: 0x8, 3.125: 0x9, 1.5625: 0xA}
AVG_TABLE = {1: 0x0, 2: 0x1, 4: 0x2, 8: 0x3}

DUMMY = 2


class I2cMsg(ctypes.Structure):
    _fields_ = [("addr", ctypes.c_uint16), ("flags", ctypes.c_uint16),
                ("len", ctypes.c_uint16), ("buf", ctypes.POINTER(ctypes.c_uint8))]


class I2cRdwr(ctypes.Structure):
    _fields_ = [("msgs", ctypes.POINTER(I2cMsg)), ("nmsgs", ctypes.c_uint32)]


def fix_sign(v, bits):
    if v >= 1 << (bits - 1):
        v -= 1 << bits
    return v


class BMM350:
    def __init__(self, bus, addr):
        self.addr = addr
        self.fd = os.open(f"/dev/i2c-{bus}", os.O_RDWR)
        self.comp = {}

    def close(self):
        os.close(self.fd)

    def _xfer(self, msgs):
        arr = (I2cMsg * len(msgs))(*msgs)
        fcntl.ioctl(self.fd, I2C_RDWR, I2cRdwr(arr, len(msgs)))

    def write(self, reg, val):
        buf = (ctypes.c_uint8 * 2)(reg, val)
        self._xfer([I2cMsg(self.addr, 0, 2, buf)])

    def read(self, reg, n):
        wbuf = (ctypes.c_uint8 * 1)(reg)
        rbuf = (ctypes.c_uint8 * (n + DUMMY))()
        self._xfer([I2cMsg(self.addr, 0, 1, wbuf),
                    I2cMsg(self.addr, I2C_M_RD, n + DUMMY, rbuf)])
        return bytes(rbuf[DUMMY:])

    def read8(self, reg):
        return self.read(reg, 1)[0]

    def read_otp_word(self, idx):
        self.write(REG_OTP_CMD, OTP_CMD_DIR_READ | (idx & 0x1F))
        for _ in range(50):
            time.sleep(0.0003)
            st = self.read8(REG_OTP_STATUS)
            if st & OTP_STATUS_ERR_MSK:
                raise IOError(f"OTP read error status 0x{st:02x} at word {idx}")
            if st & OTP_STATUS_CMD_DONE:
                break
        else:
            raise TimeoutError(f"OTP word {idx} timeout")
        msb = self.read8(REG_OTP_DATA_MSB)
        lsb = self.read8(REG_OTP_DATA_LSB)
        return (msb << 8) | lsb

    def parse_otp(self, otp):
        c = {}
        off_x = otp[0x0E] & 0x0FFF
        off_y = ((otp[0x0E] & 0xF000) >> 4) + (otp[0x0F] & 0xFF)
        off_z = (otp[0x0F] & 0x0F00) + (otp[0x10] & 0xFF)
        c["off"] = [fix_sign(off_x, 12), fix_sign(off_y, 12), fix_sign(off_z, 12)]
        c["t_off"] = fix_sign(otp[0x0D] & 0xFF, 8) / 5.0
        c["sens"] = [fix_sign((otp[0x10] >> 8) & 0xFF, 8) / 256.0,
                     fix_sign(otp[0x11] & 0xFF, 8) / 256.0,
                     fix_sign((otp[0x11] >> 8) & 0xFF, 8) / 256.0]
        c["t_sens"] = fix_sign((otp[0x0D] >> 8) & 0xFF, 8) / 512.0
        c["tco"] = [fix_sign(otp[i] & 0xFF, 8) / 32.0 for i in (0x12, 0x13, 0x14)]
        c["tcs"] = [fix_sign((otp[i] >> 8) & 0xFF, 8) / 16384.0 for i in (0x12, 0x13, 0x14)]
        c["t0"] = fix_sign(otp[0x18], 16) / 512.0 + 23.0
        c["cross_xy"] = fix_sign(otp[0x15] & 0xFF, 8) / 800.0
        c["cross_yx"] = fix_sign((otp[0x15] >> 8) & 0xFF, 8) / 800.0
        c["cross_zx"] = fix_sign(otp[0x16] & 0xFF, 8) / 800.0
        c["cross_zy"] = fix_sign((otp[0x16] >> 8) & 0xFF, 8) / 800.0
        c["var_id"] = (otp[30] & 0x7F00) >> 9
        self.comp = c

    def pmu_status(self):
        return self.read8(REG_PMU_CMD_STATUS_0)

    def magnetic_reset(self):
        # BR then FGR, must be issued in suspend mode.
        self.write(REG_PMU_CMD, PMU_CMD_BR)
        time.sleep(0.014)
        st = self.pmu_status()
        if (st >> 5) != PMU_CMD_BR:
            print(f"warning: BR status 0x{st:02x}", file=sys.stderr)
        self.write(REG_PMU_CMD, PMU_CMD_FGR)
        time.sleep(0.018)
        st = self.pmu_status()
        if (st >> 5) != PMU_CMD_FGR:
            print(f"warning: FGR status 0x{st:02x}", file=sys.stderr)

    def init(self, odr=100, avg=2):
        time.sleep(0.003)
        self.write(REG_CMD, CMD_SOFTRESET)
        time.sleep(0.024)
        cid = self.read8(REG_CHIP_ID)
        if cid != CHIP_ID:
            raise IOError(f"unexpected chip id 0x{cid:02x} (want 0x{CHIP_ID:02x})")
        otp = [self.read_otp_word(i) for i in range(32)]
        self.write(REG_OTP_CMD, OTP_CMD_PWR_OFF)
        self.parse_otp(otp)
        self.magnetic_reset()

        # ODR + averaging, then apply with UPD_OAE.
        self.write(REG_PMU_CMD_AGGR_SET, (AVG_TABLE[avg] << 4) | ODR_TABLE[odr])
        self.write(REG_PMU_CMD, PMU_CMD_UPD_OAE)
        time.sleep(0.001)
        self.write(REG_PMU_CMD_AXIS_EN, 0x07)
        self.write(REG_PMU_CMD, PMU_CMD_NM)
        time.sleep(0.038)
        return cid, otp

    def read_raw(self):
        d = self.read(REG_MAG_X_XLSB, 12)
        v = [d[i] | (d[i + 1] << 8) | (d[i + 2] << 16) for i in range(0, 12, 3)]
        return [fix_sign(x, 24) for x in v]

    def read_compensated(self):
        raw = self.read_raw()
        # LSB -> uT / degC (update_default_coefiecents in SensorAPI)
        power = 1000000.0 / 1048576.0
        adc_gain = 1 / 1.5
        lut_gain = 0.714607238769531
        k_xy = power / (14.55 * 19.46 * adc_gain * lut_gain)
        k_z = power / (9.0 * 31.0 * adc_gain * lut_gain)
        k_t = 1 / (0.00204 * adc_gain * lut_gain * 1048576)
        out = [raw[0] * k_xy, raw[1] * k_xy, raw[2] * k_z, raw[3] * k_t - 25.49]

        c = self.comp
        out[3] = (1 + c["t_sens"]) * out[3] + c["t_off"]
        dt = out[3] - c["t0"]
        for i in range(3):
            out[i] *= 1 + c["sens"][i]
            out[i] += c["off"][i]
            out[i] += c["tco"][i] * dt
            out[i] /= 1 + c["tcs"][i] * dt

        xy, yx, zx, zy = c["cross_xy"], c["cross_yx"], c["cross_zx"], c["cross_zy"]
        den = 1 - yx * xy
        x = (out[0] - xy * out[1]) / den
        y = (out[1] - yx * out[0]) / den
        z = out[2] + (out[0] * (yx * zy - zx) - out[1] * (zy - xy * zx)) / den
        return raw, (x, y, z, out[3])


def main():
    p = argparse.ArgumentParser(description="Read Bosch BMM350 via /dev/i2c-N")
    p.add_argument("-b", "--bus", type=int, default=4, help="I2C bus number (default 4)")
    p.add_argument("-a", "--addr", type=lambda s: int(s, 0), default=0x14,
                   help="7-bit address, 0x14 or 0x15 (default 0x14)")
    p.add_argument("-n", "--count", type=int, default=0, help="samples, 0 = forever")
    p.add_argument("-i", "--interval", type=float, default=0.1, help="seconds between samples")
    p.add_argument("--odr", type=float, default=100, choices=sorted(ODR_TABLE))
    p.add_argument("--avg", type=int, default=2, choices=sorted(AVG_TABLE))
    p.add_argument("--raw", action="store_true", help="also print raw 24-bit counts")
    p.add_argument("--otp", action="store_true", help="dump OTP words and coefficients")
    a = p.parse_args()

    odr = int(a.odr) if a.odr == int(a.odr) else a.odr
    dev = BMM350(a.bus, a.addr)
    try:
        cid, otp = dev.init(odr, a.avg)
        print(f"BMM350 chip id 0x{cid:02x} on i2c-{a.bus} @0x{a.addr:02x}, "
              f"ODR {odr} Hz, avg {a.avg}, var_id 0x{dev.comp['var_id']:02x}")
        if a.otp:
            print("OTP:", " ".join(f"{w:04x}" for w in otp))
            for k, v in dev.comp.items():
                print(f"  {k}: {v}")
        n = 0
        while a.count == 0 or n < a.count:
            raw, (x, y, z, t) = dev.read_compensated()
            h = (math.degrees(math.atan2(y, x)) + 360) % 360
            line = (f"X={x:9.3f} uT  Y={y:9.3f} uT  Z={z:9.3f} uT  "
                    f"|B|={math.sqrt(x*x + y*y + z*z):8.3f} uT  T={t:6.2f} C  heading={h:6.1f}")
            if a.raw:
                line += f"  raw={raw}"
            print(line, flush=True)
            n += 1
            time.sleep(a.interval)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            dev.write(REG_PMU_CMD, PMU_CMD_SUS)
        except OSError:
            pass
        dev.close()


if __name__ == "__main__":
    main()
