
def float_to_fixed_q16_16(f):
    # Scale by 2^16 (65536) for 16 fractional bits, round, and mask to 32-bit two's complement
    return int(round(f * 65536)) & 0xFFFFFFFF