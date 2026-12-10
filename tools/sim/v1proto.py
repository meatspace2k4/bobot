#!/usr/bin/env python3
"""LAB: v1 serial frame codec, as md_upgrade 26.11 (/md/bin/md_upgrade) decodes it (packet decoder @0x3cb5e0).
  [0] 0x55 SOF | [1..2] u16 LE: bits0..9 total frame length, bits10..15 header flags | [3] CRC8 over [0..2]
  [4] flags | [5..6] u16 | [7..8] u16 | [9..10] u16 | [11] cmd_set | [12] cmd_id | [13..n-3] payload
  [n-2..n-1] CRC16 LE over [0..n-3]
CRC8: md_upgrade table @0x6e3bb8, crc = T[crc ^ b], state 0xEE after the SOF (seed 0x99), no final xor.
CRC16: md_upgrade table @0x6e4bde, crc = T[(crc ^ b) & 0xff] ^ (crc >> 8), seed 0x4703, no final xor.
The tables are copied byte for byte from the binary, so checksums match it by construction."""
T8 = bytes.fromhex("002f5e71bc93e2cd57780926ebc4b59aae81f0df123d4c63f9d6a788456a1b34735c2d02cfe091be240b7a5598b7c6e9ddf283ac614e3f108aa5d4fb36196847e6c9b8975a75042bb19eefc00d22537c48671639f4dbaa851f30416ea38cfdd295bacbe429067758c2ed9cb37e51200f3b14654a87a8d9f66c43321dd0ff8ea1e3ccbd925f70012eb49beac5082756794d62133cf1deaf801a35446ba689f8d790bfcee12c03725dc7e899b67b54250a3e11604f82addcf369463718d5fa8ba4052a5b74b996e7c8527d0c23eec1b09fab84f5da17384966fcd3a28d406f1e3176592807cae594bb210e7f509db2c3ecd8f786a9644b3a158fa0d1fe331c6d42")
T16 = [int.from_bytes(b, "little") for b in (bytes.fromhex("00002110422063308440a550c660e770088129914aa16bb18cc1add1cee1eff13112100273325222b5529442f772d662399318837bb35aa3bdd39cc3fff3dee36224433420040114e664c774a44485546aa54bb528850995eee5cff5acc58dd55336722611163006d776f6669556b4465bb77aa719973887dff7fee79dd7bcc7c448e5588668a7784008611802282338ccc9edd98ee9aff9488969990aa92bb9f55ad44ab77a966a711a500a333a122afddbdccbbffb9eeb799b588b3bbb1aaba66c877ce44cc55c222c033c600c411caeed8ffdeccdcddd2aad0bbd688d499d977eb66ed55ef44e133e322e511e700e9fffbeefdddffccf1bbf3aaf599f788f8891a981cab1eba10cd12dc14ef16fe18010a100c230e3200450254046706760b9839893fba3dab33dc31cd37fe35ef3b1029012f322d2323542145277625672eab5cba5a89589856ef54fe52cd50dc5e234c324a01481046674476424540544dba7fab79987b8975fe77ef71dc73cd7d326f2369106b01657667676154634564cd96dc90ef92fe9c899e9898ab9aba94458654806782768c018e1088238a3287dcb5cdb3feb1efbf98bd89bbbab9abb754a545a376a167af10ad01ab32a923a2efd0fed6cdd4dcdaabd8bade89dc98d267c076c645c454ca23c832ce01cc10c1fef3eff5dcf7cdf9bafbabfd98ff89f176e367e554e745e932eb23ed10ef01e")[i:i + 2] for i in range(0, 512, 2))]

def crc8(data, crc=0x99):
    for b in data: crc = T8[crc ^ b]
    return crc

def crc16(data, crc=0x4703):
    for b in data: crc = T16[(crc ^ b) & 0xFF] ^ (crc >> 8)
    return crc

def build(cmd_set, cmd_id, payload=b"", f4=0, a=0, b=0, seq=0, hflags=0):
    n = 13 + len(payload) + 2
    assert n < 1024
    h = bytes([0x55, n & 0xFF, ((n >> 8) & 0x03) | ((hflags & 0x3F) << 2)])
    h += bytes([crc8(h)])
    body = h + bytes([f4]) + a.to_bytes(2, "little") + b.to_bytes(2, "little") + seq.to_bytes(2, "little") \
        + bytes([cmd_set, cmd_id]) + payload
    return body + crc16(body).to_bytes(2, "little")

def parse(buf):
    """-> (frame dict, bytes consumed) or (None, bytes to drop). Mirrors the md_upgrade decoder's checks."""
    i = buf.find(0x55)
    if i < 0: return None, len(buf)
    if i: return None, i
    if len(buf) < 15: return None, 0
    n = buf[1] | ((buf[2] & 3) << 8)
    if n < 15 or len(buf) < n:
        return (None, 1) if n < 15 else (None, 0)
    if buf[3] != crc8(buf[:3]): return None, 1
    if int.from_bytes(buf[n - 2:n], "little") != crc16(buf[:n - 2]): return None, 1
    return dict(len=n, hflags=buf[2] >> 2, f4=buf[4], a=int.from_bytes(buf[5:7], "little"),
                b=int.from_bytes(buf[7:9], "little"), seq=int.from_bytes(buf[9:11], "little"),
                cmd_set=buf[11], cmd_id=buf[12], payload=bytes(buf[13:n - 2]), raw=bytes(buf[:n])), n

if __name__ == "__main__":
    f = build(0x00, 0x01, b"\x01\x02", f4=0x40, a=0x0315, b=0x0500, seq=7)
    p, used = parse(f)
    assert p and used == len(f) and p["payload"] == b"\x01\x02" and p["b"] == 0x0500, p
    # decoder's own header check: T8[T8[b1 ^ 0xEE] ^ b2] == b3
    assert T8[T8[f[1] ^ 0xEE] ^ f[2]] == f[3]
    print("v1proto self-test ok:", f.hex(" "))
