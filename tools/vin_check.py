#!/usr/bin/env python3
"""Obfuscate a VIN and recompute its check digit (49 CFR 565).

Usage:
  python3 tools/vin_check.py 1FTFW1ET5BFA12345          # check a VIN
  python3 tools/vin_check.py 1FTFW1ET5BFA12345 500234   # replace the serial (12-17)

Keeps positions 1-8 (WMI + VDS) and 10-11 (year, plant), so a scan tool still
decodes make, model, engine and year. Prints the VIN to paste into a profile.
"""
import sys

VAL = {**{str(i): i for i in range(10)},
       **dict(zip("ABCDEFGH", range(1, 9))), **dict(zip("JKLMN", range(1, 6))),
       "P": 7, "R": 9, **dict(zip("STUVWXYZ", range(2, 10)))}
W = [8, 7, 6, 5, 4, 3, 2, 10, 0, 9, 8, 7, 6, 5, 4, 3, 2]


def check_digit(vin):
    r = sum(VAL[c] * W[i] for i, c in enumerate(vin)) % 11
    return "X" if r == 10 else str(r)


def main():
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    vin = sys.argv[1].strip().upper()
    if len(vin) != 17 or any(c not in VAL for c in vin):
        sys.exit("VIN must be 17 characters, no I, O or Q")
    if len(sys.argv) > 2:
        serial = sys.argv[2].upper()
        if len(serial) != 6:
            sys.exit("serial must be 6 characters")
        vin = vin[:11] + serial
    fixed = vin[:8] + check_digit(vin) + vin[9:]
    print("input check digit:", "valid" if fixed == vin else "was " + vin[8] + ", should be " + fixed[8])
    print(fixed)


if __name__ == "__main__":
    main()
