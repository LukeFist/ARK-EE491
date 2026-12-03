#!/usr/bin/env python3
"""
QR codes, encoded here rather than fetched from anywhere.

The bridge in phone_gps.py hands out an address like

    https://192.168.43.101:8443/

which is a miserable thing to type into a phone, and the whole point of that
module is that there is no internet anywhere in the path - so the usual answer
of asking some chart service for a QR image is not available. This builds the
symbol locally instead.

Byte mode only, versions 1 to 10, which holds 213 characters at error
correction level M: several times longer than any URL the bridge can produce,
and enough for anything else worth putting on a screen for a phone to read.
Larger versions would only mean more tables.

Standalone:  python -m mock.sensors.qr "some text"
"""

import ctypes
import os

# Dark on light with a light margin is what a scanner expects. Four modules of
# margin is the quiet zone the standard asks for; with less, a camera can fail
# to pick the symbol out of whatever surrounds it on the screen.
QUIET_ZONE = 4

# Error correction levels, in the two-bit encoding the format information uses.
# Recovery runs L 7%, M 15%, Q 25%, H 30% of codewords. M is the usual default:
# a phone camera reading a screen is not a damaged label, but it does have to
# cope with glare and a bad angle.
_LEVEL_BITS = {"L": 0b01, "M": 0b00, "Q": 0b11, "H": 0b10}

# Per version and level: error correction codewords per block, then the block
# structure as (count, data codewords) for group 1 and group 2. Splitting the
# data into blocks is what lets a burst of damage exceed any single block's
# correction capacity without taking the whole symbol down.
_EC_BLOCKS = {
    1:  {"L": (7, 1, 19, 0, 0),   "M": (10, 1, 16, 0, 0),
         "Q": (13, 1, 13, 0, 0),  "H": (17, 1, 9, 0, 0)},
    2:  {"L": (10, 1, 34, 0, 0),  "M": (16, 1, 28, 0, 0),
         "Q": (22, 1, 22, 0, 0),  "H": (28, 1, 16, 0, 0)},
    3:  {"L": (15, 1, 55, 0, 0),  "M": (26, 1, 44, 0, 0),
         "Q": (18, 2, 17, 0, 0),  "H": (22, 2, 13, 0, 0)},
    4:  {"L": (20, 1, 80, 0, 0),  "M": (18, 2, 32, 0, 0),
         "Q": (26, 2, 24, 0, 0),  "H": (16, 4, 9, 0, 0)},
    5:  {"L": (26, 1, 108, 0, 0), "M": (24, 2, 43, 0, 0),
         "Q": (18, 2, 15, 2, 16), "H": (22, 2, 11, 2, 12)},
    6:  {"L": (18, 2, 68, 0, 0),  "M": (16, 4, 27, 0, 0),
         "Q": (24, 4, 19, 0, 0),  "H": (28, 4, 15, 0, 0)},
    7:  {"L": (20, 2, 78, 0, 0),  "M": (18, 4, 31, 0, 0),
         "Q": (18, 2, 14, 4, 15), "H": (26, 4, 13, 1, 14)},
    8:  {"L": (24, 2, 97, 0, 0),  "M": (22, 2, 38, 2, 39),
         "Q": (22, 4, 18, 2, 19), "H": (26, 4, 14, 2, 15)},
    9:  {"L": (30, 2, 116, 0, 0), "M": (22, 3, 36, 2, 37),
         "Q": (20, 4, 16, 4, 17), "H": (24, 4, 12, 4, 13)},
    10: {"L": (18, 2, 68, 2, 69), "M": (26, 4, 43, 1, 44),
         "Q": (24, 6, 19, 2, 20), "H": (28, 6, 15, 2, 16)},
}

# Row and column centres of the alignment patterns, which give a scanner
# something to lock onto away from the three corners so it can undo the
# perspective of a photograph taken at an angle. Version 1 has none.
_ALIGNMENT = {
    1: [], 2: [6, 18], 3: [6, 22], 4: [6, 26], 5: [6, 30], 6: [6, 34],
    7: [6, 22, 38], 8: [6, 24, 42], 9: [6, 26, 46], 10: [6, 28, 50],
}

# Bits left over once the interleaved codewords have filled the symbol. They
# are placed as zeros and ignored by the reader.
_REMAINDER_BITS = {1: 0, 2: 7, 3: 7, 4: 7, 5: 7, 6: 7,
                   7: 0, 8: 0, 9: 0, 10: 0}


# ------------------------------------------------------------ finite field --

# GF(256) under the QR primitive polynomial x^8 + x^4 + x^3 + x^2 + 1, as log
# and antilog tables, so a Reed-Solomon multiply is two lookups and an addition
# rather than a polynomial multiplication.
_EXP = [0] * 512
_LOG = [0] * 256
_value = 1
for _power in range(255):
    _EXP[_power] = _value
    _LOG[_value] = _power
    _value <<= 1
    if _value & 0x100:
        _value ^= 0x11D
for _power in range(255, 512):
    _EXP[_power] = _EXP[_power - 255]


def _rs_generator(count):
    """Generator polynomial (x - a^0)(x - a^1) ... (x - a^(count-1))."""
    poly = [1]
    for power in range(count):
        poly.append(0)
        for i in range(len(poly) - 1, 0, -1):
            if poly[i - 1]:
                poly[i] ^= _EXP[_LOG[poly[i - 1]] + power]
    return poly


def _rs_remainder(data, count):
    """The error correction codewords for one block of data codewords."""
    remainder = list(data) + [0] * count
    generator = _rs_generator(count)
    for i in range(len(data)):
        lead = remainder[i]
        if not lead:
            continue
        for j, coefficient in enumerate(generator):
            if coefficient:
                remainder[i + j] ^= _EXP[_LOG[coefficient] + _LOG[lead]]
    return remainder[len(data):]


# -------------------------------------------------------------------- data --

def _count_bits(version):
    """Width of the character count field. Byte mode widens it at version 10."""
    return 8 if version < 10 else 16


def capacity(version, level):
    """How many bytes fit in this version at this level."""
    _ec, b1, d1, b2, d2 = _EC_BLOCKS[version][level]
    return ((b1 * d1 + b2 * d2) * 8 - 4 - _count_bits(version)) // 8


def _choose_version(length, level):
    for version in sorted(_EC_BLOCKS):
        if length <= capacity(version, level):
            return version
    raise ValueError(
        "{} bytes is more than the {} this encoder holds at level {}".format(
            length, capacity(max(_EC_BLOCKS), level), level))


def _codewords(data, version, level):
    """Data plus error correction, interleaved into final symbol order."""
    ec_count, b1, d1, b2, d2 = _EC_BLOCKS[version][level]
    total = b1 * d1 + b2 * d2

    bits = []

    def put(value, length):
        for shift in range(length - 1, -1, -1):
            bits.append((value >> shift) & 1)

    put(0b0100, 4)                                  # byte mode
    put(len(data), _count_bits(version))
    for byte in data:
        put(byte, 8)
    put(0, min(4, total * 8 - len(bits)))           # terminator
    bits.extend([0] * (-len(bits) % 8))             # up to a whole codeword

    stream = [int("".join(str(b) for b in bits[i:i + 8]), 2)
              for i in range(0, len(bits), 8)]
    # Fixed filler for the unused capacity. The two values alternate so that
    # the padding cannot itself turn into a long run of identical modules.
    for i in range(total - len(stream)):
        stream.append(0xEC if i % 2 == 0 else 0x11)

    blocks, corrections, position = [], [], 0
    for count, size in ((b1, d1), (b2, d2)):
        for _ in range(count):
            block = stream[position:position + size]
            position += size
            blocks.append(block)
            corrections.append(_rs_remainder(block, ec_count))

    # Interleaving: one codeword from each block in turn, data first and then
    # correction. A scratch across the symbol then damages a little of every
    # block rather than destroying one of them outright.
    out = []
    for i in range(max(len(b) for b in blocks)):
        out.extend(b[i] for b in blocks if i < len(b))
    for i in range(ec_count):
        out.extend(c[i] for c in corrections)
    return out


# ---------------------------------------------------------------- geometry --

def _skeleton(version):
    """Empty grid with every function pattern drawn and marked as fixed.

    Returns the grid and a parallel map of which modules are function
    patterns, since those are the ones data placement steps over and masking
    leaves alone.
    """
    size = version * 4 + 17
    grid = [[0] * size for _ in range(size)]
    fixed = [[False] * size for _ in range(size)]

    def draw(row, col, dark):
        if 0 <= row < size and 0 <= col < size:
            grid[row][col] = dark
            fixed[row][col] = True

    # The three finder patterns, each with the light separator that stops it
    # merging into the data beside it. These are what a scanner hunts for
    # first, and their three corners give it the orientation of the symbol.
    for top, left in ((0, 0), (0, size - 7), (size - 7, 0)):
        for r in range(-1, 8):
            for c in range(-1, 8):
                ring = max(abs(3 - r), abs(3 - c))
                draw(top + r, left + c,
                     1 if (0 <= r < 7 and 0 <= c < 7 and ring != 2) else 0)

    # Timing patterns: one alternating row and column spanning the gap between
    # the finders, giving the reader a module pitch to count against. They
    # stop at the separators - running them the full width would eat into the
    # finder patterns themselves.
    for i in range(8, size - 8):
        draw(6, i, 1 - i % 2)
        draw(i, 6, 1 - i % 2)

    # Every combination of the centres carries a pattern, except the three
    # that would land on a finder. The ones that cross a timing pattern stay:
    # they agree with it module for module where they overlap.
    for row in _ALIGNMENT[version]:
        for col in _ALIGNMENT[version]:
            if ((row < 8 and col < 8)
                    or (row < 8 and col > size - 9)
                    or (row > size - 9 and col < 8)):
                continue
            for r in range(-2, 3):
                for c in range(-2, 3):
                    draw(row + r, col + c,
                         1 if max(abs(r), abs(c)) != 1 else 0)

    # Reserved for the format information, which is written after a mask has
    # been chosen, and for the one module that is always dark. Row 6 and
    # column 6 are left as they are: the timing patterns cross the format
    # strips there, and those two modules belong to the timing.
    for i in range(9):
        if i != 6:
            draw(8, i, 0)
            draw(i, 8, 0)
    for i in range(8):
        draw(8, size - 1 - i, 0)
        draw(size - 1 - i, 8, 0)
    draw(size - 8, 8, 1)

    if version >= 7:
        bits = _version_bits(version)
        for i in range(18):
            dark = (bits >> i) & 1
            draw(size - 11 + i % 3, i // 3, dark)
            draw(i // 3, size - 11 + i % 3, dark)

    return grid, fixed


def _place_data(grid, fixed, codewords, version):
    """Walk the codeword bits into the symbol in the prescribed order.

    Two columns at a time, right to left, up the pair and then down the next.
    The vertical timing column is not a column of the walk at all, so it is
    stepped over rather than skipped module by module.
    """
    size = len(grid)
    bits = [(word >> shift) & 1
            for word in codewords for shift in range(7, -1, -1)]
    bits.extend([0] * _REMAINDER_BITS[version])

    index = 0
    col = size - 1
    upward = True
    while col > 0:
        if col == 6:
            col -= 1
        rows = range(size - 1, -1, -1) if upward else range(size)
        for row in rows:
            for c in (col, col - 1):
                if not fixed[row][c]:
                    grid[row][c] = bits[index] if index < len(bits) else 0
                    index += 1
        col -= 2
        upward = not upward


# ----------------------------------------------------------- mask choosing --

# The eight masks, chosen between by penalty score. Masking exists so that the
# data cannot happen to produce large blank areas or something resembling a
# finder pattern, either of which would confuse a reader.
_MASKS = (
    lambda r, c: (r + c) % 2 == 0,
    lambda r, c: r % 2 == 0,
    lambda r, c: c % 3 == 0,
    lambda r, c: (r + c) % 3 == 0,
    lambda r, c: (r // 2 + c // 3) % 2 == 0,
    lambda r, c: (r * c) % 2 + (r * c) % 3 == 0,
    lambda r, c: ((r * c) % 2 + (r * c) % 3) % 2 == 0,
    lambda r, c: ((r + c) % 2 + (r * c) % 3) % 2 == 0,
)

# The finder-like sequence penalty rule 3 hunts for, in both directions.
_FINDER_RUN = [1, 0, 1, 1, 1, 0, 1, 0, 0, 0, 0]


def _penalty(grid):
    """The standard's four-part score for how hard a symbol is to read."""
    size = len(grid)
    score = 0

    lines = [row[:] for row in grid]
    lines += [[grid[r][c] for r in range(size)] for c in range(size)]
    for line in lines:
        run, previous = 1, line[0]
        for value in line[1:]:
            if value == previous:
                run += 1
            else:
                if run >= 5:
                    score += 3 + run - 5      # long same-coloured runs
                run, previous = 1, value
        if run >= 5:
            score += 3 + run - 5
        for i in range(size - 10):
            window = line[i:i + 11]
            if window == _FINDER_RUN or window == _FINDER_RUN[::-1]:
                score += 40                   # looks like a finder pattern

    for r in range(size - 1):
        for c in range(size - 1):
            if (grid[r][c] == grid[r][c + 1]
                    == grid[r + 1][c] == grid[r + 1][c + 1]):
                score += 3                    # solid 2x2 areas

    # And a symbol that is mostly one colour, which leaves a camera little
    # contrast to threshold against.
    dark = sum(sum(row) for row in grid)
    ratio = dark * 100.0 / (size * size)
    score += 10 * int(abs(ratio - 50) / 5)
    return score


def _format_bits(level, mask):
    """15 bits of BCH-protected format information."""
    data = (_LEVEL_BITS[level] << 3) | mask
    remainder = data << 10
    while remainder.bit_length() > 10:
        remainder ^= 0x537 << (remainder.bit_length() - 11)
    # The final mask keeps an all-zero format from becoming a blank area,
    # which would be indistinguishable from an unreadable one.
    return ((data << 10) | remainder) ^ 0x5412


def _version_bits(version):
    """18 bits of BCH-protected version information, for version 7 and up."""
    remainder = version << 12
    while remainder.bit_length() > 12:
        remainder ^= 0x1F25 << (remainder.bit_length() - 13)
    return (version << 12) | remainder


def _apply(grid, fixed, mask):
    masked = [row[:] for row in grid]
    rule = _MASKS[mask]
    for r in range(len(grid)):
        for c in range(len(grid)):
            if not fixed[r][c] and rule(r, c):
                masked[r][c] ^= 1
    return masked


def _write_format(grid, level, mask):
    """Both copies of the format information, so losing a corner is survivable."""
    size = len(grid)
    bits = _format_bits(level, mask)
    for i in range(15):
        bit = (bits >> (14 - i)) & 1    # most significant module first
        if i < 6:
            grid[8][i] = bit
        elif i < 8:
            grid[8][i + 1] = bit    # stepping over the timing column
        elif i == 8:
            grid[7][8] = bit        # and over the timing row
        else:
            grid[14 - i][8] = bit
        if i < 7:
            grid[size - 1 - i][8] = bit
        else:
            grid[8][size - 15 + i] = bit


# --------------------------------------------------------------------- api --

def encode(text, level="M", version=None):
    """Encode text as a QR matrix: a list of rows of 0 (light) and 1 (dark).

    No quiet zone is included, since how to draw the margin depends on where
    the symbol is going. Raises ValueError if the text will not fit.
    """
    if level not in _LEVEL_BITS:
        raise ValueError("error correction level must be L, M, Q or H")
    data = text.encode("utf-8") if isinstance(text, str) else bytes(text)

    if version is None:
        version = _choose_version(len(data), level)
    elif len(data) > capacity(version, level):
        raise ValueError("{} bytes will not fit in version {} at level {}"
                         .format(len(data), version, level))

    grid, fixed = _skeleton(version)
    _place_data(grid, fixed, _codewords(data, version, level), version)

    # Every mask is tried and scored, because which one comes out best depends
    # entirely on the data, and there are only eight of them.
    best, best_score = None, None
    for mask in range(8):
        candidate = _apply(grid, fixed, mask)
        _write_format(candidate, level, mask)
        score = _penalty(candidate)
        if best_score is None or score < best_score:
            best, best_score = candidate, score
    return best


# ----------------------------------------------------------------- drawing --

def enable_ansi():
    """Turn on escape sequence handling in a Windows console.

    True elsewhere without doing anything, and False when the output is a pipe
    or a file, where colour would only be noise anyway.
    """
    if os.name != "nt":
        return True
    handle = ctypes.windll.kernel32.GetStdHandle(-11)
    mode = ctypes.c_ulong()
    if not ctypes.windll.kernel32.GetConsoleMode(handle, ctypes.byref(mode)):
        return False
    return bool(ctypes.windll.kernel32.SetConsoleMode(handle,
                                                      mode.value | 0x0004))


def to_ansi(matrix, quiet=QUIET_ZONE):
    """The symbol as coloured background blocks for a terminal.

    Two spaces per module, so it comes out square in a monospaced font, and
    explicit black and white backgrounds rather than text characters, so it
    scans the right way round whatever colour the terminal happens to be.
    """
    dark, light, reset = "\x1b[40m  ", "\x1b[47m  ", "\x1b[0m"
    width = len(matrix) + 2 * quiet
    blank = light * width + reset
    lines = [blank] * quiet
    for row in matrix:
        lines.append(light * quiet
                     + "".join(dark if m else light for m in row)
                     + light * quiet + reset)
    lines += [blank] * quiet
    return "\n".join(lines)


def to_text(matrix, quiet=QUIET_ZONE):
    """The symbol as half-block characters: half the height, no colour.

    Light modules on a dark terminal, so this is a reflectance-reversed
    symbol. Phone cameras generally read those, but to_ansi is the one to
    trust when it matters.
    """
    size = len(matrix)
    padded = [[0] * (size + 2 * quiet) for _ in range(quiet)]
    padded += [[0] * quiet + list(row) + [0] * quiet for row in matrix]
    padded += [[0] * (size + 2 * quiet) for _ in range(quiet)]
    if len(padded) % 2:
        padded.append([0] * len(padded[0]))

    glyph = {(0, 0): "█", (0, 1): "▀",
             (1, 0): "▄", (1, 1): " "}
    lines = []
    for r in range(0, len(padded), 2):
        lines.append("".join(glyph[(top, bottom)]
                             for top, bottom in zip(padded[r], padded[r + 1])))
    return "\n".join(lines)


# -------------------------------------------------------------- standalone --

def main():
    import sys
    text = " ".join(sys.argv[1:]) or "https://127.0.0.1:8443/"
    matrix = encode(text)
    enable_ansi()
    print()
    print(to_ansi(matrix))
    print(text)
    print("version {}, level M".format((len(matrix) - 17) // 4))


if __name__ == "__main__":
    main()
