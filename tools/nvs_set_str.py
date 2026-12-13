"""Add or check a string key in an ESP-IDF NVS partition image (format v2).
usage: nvs_set_str.py IMAGE NAMESPACE KEY VALUE OUT   -> writes patched image to OUT, prints changed page
       nvs_set_str.py IMAGE --verify                  -> recomputes CRCs of all written entries"""
import sys, struct, zlib

def crc(b, c=0xFFFFFFFF):
    return zlib.crc32(b, c) & 0xFFFFFFFF

def item_crc(e):
    return crc(e[8:32], crc(e[0:4]))

def states(page):
    bm = page[32:64]
    return [(bm[i // 4] >> ((i % 4) * 2)) & 3 for i in range(126)]

def entries(img):
    for p in range(0, len(img), 4096):
        page = img[p:p+4096]
        if struct.unpack_from('<I', page, 0)[0] == 0xFFFFFFFF:
            continue
        st = states(page); i = 0
        while i < 126:
            if st[i] != 2:
                i += 1; continue
            e = page[64 + i*32: 96 + i*32]
            yield p, i, e
            i += max(e[2], 1)

def verify(img):
    bad = 0; n = 0
    for p, i, e in entries(img):
        n += 1
        stored = struct.unpack_from('<I', e, 4)[0]
        if stored != item_crc(e):
            bad += 1; print('header crc mismatch', hex(p), i, e[8:24])
        if e[1] in (0x21, 0x42):
            size, _, dcrc = struct.unpack_from('<HHI', e, 24)
            data = img[p + 96 + i*32: p + 96 + i*32 + size]
            if dcrc != crc(data):
                bad += 1; print('data crc mismatch', hex(p), i, e[8:24])
    print(f'{n} entries, {bad} crc mismatches')
    return bad == 0

def main():
    img = bytearray(open(sys.argv[1], 'rb').read())
    if sys.argv[2] == '--verify':
        sys.exit(0 if verify(img) else 1)
    ns_name, key, value, out = sys.argv[2], sys.argv[3], sys.argv[4], sys.argv[5]
    ns_idx = None
    for p, i, e in entries(img):
        if e[0] == 0 and e[8:24].split(b'\0')[0].decode() == ns_name:
            ns_idx = e[24]
        if ns_idx is not None and e[0] == ns_idx and e[8:24].split(b'\0')[0].decode() == key:
            sys.exit(f'{key} already present on page {p:#x} entry {i}; refusing to add a duplicate')
    assert ns_idx is not None, 'namespace not found'
    data = value.encode() + b'\0'
    assert len(data) <= 32
    # The active page is the one in state ACTIVE (0xFFFFFFFE).
    for p in range(0, len(img), 4096):
        if struct.unpack_from('<I', img, p)[0] == 0xFFFFFFFE:
            break
    else:
        sys.exit('no active page')
    page = img[p:p+4096]
    st = states(page)
    # NVS appends: first free slot is after the last non-empty one.
    last = max(i for i in range(126) if st[i] != 3)
    slot = last + 1
    assert slot + 1 < 126 and st[slot] == 3 and st[slot + 1] == 3, 'page full'
    e = bytearray(b'\xff' * 32)
    e[0] = ns_idx; e[1] = 0x21; e[2] = 2; e[3] = 0xFF
    e[8:24] = key.encode().ljust(16, b'\0')
    struct.pack_into('<HHI', e, 24, len(data), 0xFFFF, crc(data))
    struct.pack_into('<I', e, 4, item_crc(e))
    d = bytearray(b'\xff' * 32); d[:len(data)] = data
    base = p + 64 + slot * 32
    assert img[base:base + 64] == b'\xff' * 64
    img[base:base + 32] = e; img[base + 32:base + 64] = d
    for s in (slot, slot + 1):   # EMPTY 0b11 -> WRITTEN 0b10
        img[p + 32 + s // 4] &= ~(1 << ((s % 4) * 2)) & 0xFF
    open(out, 'wb').write(img)
    print(f'page {p:#x} slots {slot},{slot+1} ns {ns_idx}')
    verify(img)

main()
