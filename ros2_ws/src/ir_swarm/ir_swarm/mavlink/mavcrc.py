import binascii

_BITS = bytes(int(format(n, '08b')[::-1], 2) for n in range(256))

def _reflect(value):
    return (_BITS[value & 255] << 8) | _BITS[value >> 8]

class x25crc:
    def __init__(self, buf=None):
        self.crc = 0xffff
        if buf is not None:
            self.accumulate_str(buf)

    def accumulate(self, buf):
        data = bytes(buf).translate(_BITS)
        self.crc = _reflect(binascii.crc_hqx(data, _reflect(self.crc)))

    def accumulate_str(self, buf):
        self.accumulate(buf.encode('utf8') if isinstance(buf, str) else buf)
