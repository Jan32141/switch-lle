# A test BOOT0 for switch-lle's BootROM: a BCT and a small bootloader
# (bl.bin) signed with a fresh RSA-2048 key (RSA-PSS, SHA-256, salt 32).
#   mk.py <be|le> <none|bct|bl> <out>: key and signatures stored big- or
#   little-endian; "bct" / "bl" flips a signed byte afterwards.
import sys, struct
from cryptography.hazmat.primitives.asymmetric import rsa, padding
from cryptography.hazmat.primitives import hashes
order, tamper, out = sys.argv[1], sys.argv[2], sys.argv[3]
key = rsa.generate_private_key(public_exponent=65537, key_size=2048)
n = key.public_key().public_numbers().n
def enc(b):  # stored byte order
    return b if order == 'be' else b[::-1]
def sign(msg):
    s = key.sign(msg, padding.PSS(mgf=padding.MGF1(hashes.SHA256()), salt_length=32), hashes.SHA256())
    return enc(s)
bl = open('bl.bin','rb').read()
bl = bl + b'\0' * (-len(bl) % 16)
bct = bytearray(0x2800)
bct[0x210:0x310] = enc(n.to_bytes(256, 'big'))
struct.pack_into('<IIIII', bct, 0x530, 0x210001, 0xE, 9, 0x1000000, 1)
struct.pack_into('<I', bct, 0x544, 4)
struct.pack_into('<I', bct, 0x232c, 1)
struct.pack_into('<IIIIIII', bct, 0x2330, 1, 0x40, 0, len(bl), 0x40010000, 0x40010000, 0)
bct[0x235c:0x245c] = sign(bl)
bct[0x320:0x420] = sign(bytes(bct[0x510:0x2800]))
if tamper == 'bct':
    bct[0x600] ^= 1
img = bytearray(4 << 20)
img[0:0x2800] = bct
blo = 0x40 * 0x4000
img[blo:blo+len(bl)] = bl
if tamper == 'bl':
    img[blo+4] ^= 1
open(out,'wb').write(img)
