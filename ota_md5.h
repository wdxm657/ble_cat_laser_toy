#ifndef OTA_MD5_H
#define OTA_MD5_H

/* MD5 compression of one 64-byte block, with little-endian words. */
static void ota_md5_block(u32 state[4], const u8 block[64])
{
    static const u32 constants[64] = {
        0xd76aa478, 0xe8c7b756, 0x242070db, 0xc1bdceee, 0xf57c0faf, 0x4787c62a, 0xa8304613, 0xfd469501,
        0x698098d8, 0x8b44f7af, 0xffff5bb1, 0x895cd7be, 0x6b901122, 0xfd987193, 0xa679438e, 0x49b40821,
        0xf61e2562, 0xc040b340, 0x265e5a51, 0xe9b6c7aa, 0xd62f105d, 0x02441453, 0xd8a1e681, 0xe7d3fbc8,
        0x21e1cde6, 0xc33707d6, 0xf4d50d87, 0x455a14ed, 0xa9e3e905, 0xfcefa3f8, 0x676f02d9, 0x8d2a4c8a,
        0xfffa3942, 0x8771f681, 0x6d9d6122, 0xfde5380c, 0xa4beea44, 0x4bdecfa9, 0xf6bb4b60, 0xbebfbc70,
        0x289b7ec6, 0xeaa127fa, 0xd4ef3085, 0x04881d05, 0xd9d4d039, 0xe6db99e5, 0x1fa27cf8, 0xc4ac5665,
        0xf4292244, 0x432aff97, 0xab9423a7, 0xfc93a039, 0x655b59c3, 0x8f0ccc92, 0xffeff47d, 0x85845dd1,
        0x6fa87e4f, 0xfe2ce6e0, 0xa3014314, 0x4e0811a1, 0xf7537e82, 0xbd3af235, 0x2ad7d2bb, 0xeb86d391,
    };
    static const u8 shifts[16] = {7, 12, 17, 22, 5, 9, 14, 20, 4, 11, 16, 23, 6, 10, 15, 21};
    u32 words[16];
    for (unsigned i = 0; i < 16; ++i) {
        const u8 *p = block + 4 * i;
        words[i] = (u32)p[0] | (u32)p[1] << 8 | (u32)p[2] << 16 | (u32)p[3] << 24;
    }

    u32 a = state[0], b = state[1], c = state[2], d = state[3];
    for (unsigned i = 0; i < 64; ++i) {
        unsigned word;
        u32 f;
        if (i < 16) {
            f = (b & c) | (~b & d);
            word = i;
        } else if (i < 32) {
            f = (b & d) | (c & ~d);
            word = (5 * i + 1) & 15;
        } else if (i < 48) {
            f = b ^ c ^ d;
            word = (3 * i + 5) & 15;
        } else {
            f = c ^ (b | ~d);
            word = (7 * i) & 15;
        }
        unsigned shift = shifts[(i >> 4) * 4 + (i & 3)];
        u32 sum = a + f + constants[i] + words[word];
        a = d;
        d = c;
        c = b;
        b += (sum << shift) | (sum >> (32 - shift));
    }
    state[0] += a;
    state[1] += b;
    state[2] += c;
    state[3] += d;
}

static void ota_md5_finish(u32 state[4], u8 block[64], u32 size)
{
    unsigned tail = size & 63;
    block[tail++] = 0x80;
    memset(block + tail, 0, 64 - tail);
    if (tail > 56) {
        ota_md5_block(state, block);
        memset(block, 0, 64);
    }
    u32 bits = size * 8; /* OTA slot size is at most 128 KiB. */
    for (unsigned i = 0; i < 4; ++i) {
        block[56 + i] = (u8)(bits >> (8 * i));
    }
    ota_md5_block(state, block);
}

#endif
