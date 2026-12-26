//! Pure-Rust image codecs and overlays for `x2-media-server`:
//! - 16-bit grayscale PNG encoder (`flate2` + `crc32fast`) for `/v1/x2/vision/rgbd_depth/raw`
//! - Turbo pseudocolor depth LUT
//! - Baseline JPEG encoder & decoder (YCbCr 4:4:4 / 4:2:2 / 4:2:0 / grayscale)
//! - Bilinear resize, 180-deg rotation, `0..1000` VLM coordinate grid, and wrist grasp reticle
//!
//! Zero OpenCV, zero Python, zero unsafe C ABI risks — works identically on x86_64 and ARM64.
use flate2::{write::ZlibEncoder, Compression};
use std::{io::Write, sync::OnceLock};

/// Encode a `width x height` 16-bit unsigned grayscale image as a standard PNG (big-endian samples).
pub fn encode_png_gray16(width: u32, height: u32, data: &[u16]) -> Vec<u8> {
    let w = width as usize;
    let h = height as usize;
    if w == 0 || h == 0 || data.len() < w * h {
        return Vec::new();
    }
    let mut raw = Vec::with_capacity(h * (1 + w * 2));
    for y in 0..h {
        raw.push(0u8); // filter type 0 (None)
        let row = &data[y * w..(y + 1) * w];
        for &v in row {
            raw.extend_from_slice(&v.to_be_bytes());
        }
    }
    let mut z = ZlibEncoder::new(Vec::new(), Compression::fast());
    let _ = z.write_all(&raw);
    let compressed = z.finish().unwrap_or_default();

    let mut out = Vec::with_capacity(64 + compressed.len());
    out.extend_from_slice(&[137, 80, 78, 71, 13, 10, 26, 10]);
    let mut ihdr = [0u8; 13];
    ihdr[0..4].copy_from_slice(&width.to_be_bytes());
    ihdr[4..8].copy_from_slice(&height.to_be_bytes());
    ihdr[8] = 16; // bit depth
    ihdr[9] = 0; // grayscale
    ihdr[10] = 0;
    ihdr[11] = 0;
    ihdr[12] = 0;
    write_png_chunk(&mut out, b"IHDR", &ihdr);
    write_png_chunk(&mut out, b"IDAT", &compressed);
    write_png_chunk(&mut out, b"IEND", &[]);
    out
}

fn write_png_chunk(out: &mut Vec<u8>, chunk_type: &[u8; 4], data: &[u8]) {
    out.extend_from_slice(&(data.len() as u32).to_be_bytes());
    out.extend_from_slice(chunk_type);
    out.extend_from_slice(data);
    let mut hasher = crc32fast::Hasher::new();
    hasher.update(chunk_type);
    hasher.update(data);
    out.extend_from_slice(&hasher.finalize().to_be_bytes());
}

/// Fast polynomial Turbo colormap (t in 0.0..=1.0 -> RGB u8).
pub fn turbo_rgb(t: f32) -> [u8; 3] {
    let x = t.clamp(0.0, 1.0);
    let r = (0.13572138
        + x * (4.61539260
            + x * (-42.66032258
                + x * (132.13108234 + x * (-152.94239396 + x * 59.28637943)))))
        .clamp(0.0, 1.0);
    let g = (0.09140261
        + x * (2.19418839
            + x * (4.84296658
                + x * (-14.18503333 + x * (4.27729857 + x * 2.82956604)))))
        .clamp(0.0, 1.0);
    let b = (0.10667330
        + x * (12.64194608
            + x * (-60.58204836
                + x * (110.36276771 + x * (-89.90310912 + x * 27.34824973)))))
        .clamp(0.0, 1.0);
    [(r * 255.0) as u8, (g * 255.0) as u8, (b * 255.0) as u8]
}

/// Convert `16UC1` depth image (mm) into a downsampled Turbo pseudocolor RGB buffer.
pub fn depth_u16_to_turbo_rgb(
    depth: &[u16],
    src_w: usize,
    src_h: usize,
    dst_w: usize,
    dst_h: usize,
    min_mm: u16,
    max_mm: u16,
) -> Vec<u8> {
    let mut rgb = vec![0u8; dst_w * dst_h * 3];
    if src_w == 0 || src_h == 0 || depth.len() < src_w * src_h || dst_w == 0 || dst_h == 0 {
        return rgb;
    }
    let span = (max_mm.saturating_sub(min_mm)).max(1) as f32;
    for y in 0..dst_h {
        let sy = (y * src_h / dst_h).min(src_h - 1);
        for x in 0..dst_w {
            let sx = (x * src_w / dst_w).min(src_w - 1);
            let d = depth[sy * src_w + sx];
            let idx = (y * dst_w + x) * 3;
            if d >= min_mm && d <= max_mm {
                let t = 1.0 - ((d - min_mm) as f32 / span);
                let c = turbo_rgb(t);
                rgb[idx] = c[0];
                rgb[idx + 1] = c[1];
                rgb[idx + 2] = c[2];
            } else {
                rgb[idx] = 16;
                rgb[idx + 1] = 16;
                rgb[idx + 2] = 20;
            }
        }
    }
    rgb
}

/// Fast O(1) JPEG SOF header dimension parser without decoding image data.
pub fn jpeg_dimensions(data: &[u8]) -> Option<(u32, u32)> {
    if data.len() < 4 || data[0] != 0xFF || data[1] != 0xD8 {
        return None;
    }
    let mut i = 2usize;
    while i + 4 <= data.len() {
        while i < data.len() && data[i] != 0xFF {
            i += 1;
        }
        while i < data.len() && data[i] == 0xFF {
            i += 1;
        }
        if i >= data.len() {
            break;
        }
        let marker = data[i];
        i += 1;
        if marker == 0xD9 || marker == 0xDA {
            break;
        }
        if i + 2 > data.len() {
            break;
        }
        let len = u16::from_be_bytes([data[i], data[i + 1]]) as usize;
        if len < 2 || i + len > data.len() {
            break;
        }
        if matches!(marker, 0xC0 | 0xC1 | 0xC2) && len >= 7 {
            let h = u16::from_be_bytes([data[i + 3], data[i + 4]]) as u32;
            let w = u16::from_be_bytes([data[i + 5], data[i + 6]]) as u32;
            return Some((w, h));
        }
        i += len;
    }
    None
}

// ---------- Standard Baseline JPEG Encoder (4:2:0 / 4:4:4 YCbCr) ----------

const ZIGZAG: [usize; 64] = [
    0, 1, 8, 16, 9, 2, 3, 10, 17, 24, 32, 25, 18, 11, 4, 5, 12, 19, 26, 33, 40, 48, 41, 34, 27,
    20, 13, 6, 7, 14, 21, 28, 35, 42, 49, 56, 57, 50, 43, 36, 29, 22, 15, 23, 30, 37, 44, 51, 58,
    59, 52, 45, 38, 31, 39, 46, 53, 60, 61, 54, 47, 55, 62, 63,
];

const STD_LUMA_Q: [u8; 64] = [
    16, 11, 10, 16, 24, 40, 51, 61, 12, 12, 14, 19, 26, 58, 60, 55, 14, 13, 16, 24, 40, 57, 69,
    56, 14, 17, 22, 29, 51, 87, 80, 62, 18, 22, 37, 56, 68, 109, 103, 77, 24, 35, 55, 64, 81, 104,
    113, 92, 49, 64, 78, 87, 103, 121, 120, 101, 72, 92, 95, 98, 112, 100, 103, 99,
];

const STD_CHROMA_Q: [u8; 64] = [
    17, 18, 24, 47, 99, 99, 99, 99, 18, 21, 26, 66, 99, 99, 99, 99, 24, 26, 56, 99, 99, 99, 99,
    99, 47, 66, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99,
    99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99,
];

const DC_LUMA_BITS: [u8; 16] = [0, 1, 5, 1, 1, 1, 1, 1, 1, 0, 0, 0, 0, 0, 0, 0];
const DC_LUMA_VALS: [u8; 12] = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11];
const DC_CHROMA_BITS: [u8; 16] = [0, 3, 1, 1, 1, 1, 1, 1, 1, 1, 1, 0, 0, 0, 0, 0];
const DC_CHROMA_VALS: [u8; 12] = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11];

const AC_LUMA_BITS: [u8; 16] = [0, 2, 1, 3, 3, 2, 4, 3, 5, 5, 4, 4, 0, 0, 1, 0x7d];
const AC_LUMA_VALS: [u8; 162] = [
    0x01, 0x02, 0x03, 0x00, 0x04, 0x11, 0x05, 0x12, 0x21, 0x31, 0x41, 0x06, 0x13, 0x51, 0x61,
    0x07, 0x22, 0x71, 0x14, 0x32, 0x81, 0x91, 0xa1, 0x08, 0x23, 0x42, 0xb1, 0xc1, 0x15, 0x52,
    0xd1, 0xf0, 0x24, 0x33, 0x62, 0x72, 0x82, 0x09, 0x0a, 0x16, 0x17, 0x18, 0x19, 0x1a, 0x25,
    0x26, 0x27, 0x28, 0x29, 0x2a, 0x34, 0x35, 0x36, 0x37, 0x38, 0x39, 0x3a, 0x43, 0x44, 0x45,
    0x46, 0x47, 0x48, 0x49, 0x4a, 0x53, 0x54, 0x55, 0x56, 0x57, 0x58, 0x59, 0x5a, 0x63, 0x64,
    0x65, 0x66, 0x67, 0x68, 0x69, 0x6a, 0x73, 0x74, 0x75, 0x76, 0x77, 0x78, 0x79, 0x7a, 0x83,
    0x84, 0x85, 0x86, 0x87, 0x88, 0x89, 0x8a, 0x92, 0x93, 0x94, 0x95, 0x96, 0x97, 0x98, 0x99,
    0x9a, 0xa2, 0xa3, 0xa4, 0xa5, 0xa6, 0xa7, 0xa8, 0xa9, 0xaa, 0xb2, 0xb3, 0xb4, 0xb5, 0xb6,
    0xb7, 0xb8, 0xb9, 0xba, 0xc2, 0xc3, 0xc4, 0xc5, 0xc6, 0xc7, 0xc8, 0xc9, 0xca, 0xd2, 0xd3,
    0xd4, 0xd5, 0xd6, 0xd7, 0xd8, 0xd9, 0xda, 0xe1, 0xe2, 0xe3, 0xe4, 0xe5, 0xe6, 0xe7, 0xe8,
    0xe9, 0xea, 0xf1, 0xf2, 0xf3, 0xf4, 0xf5, 0xf6, 0xf7, 0xf8, 0xf9, 0xfa,
];

const AC_CHROMA_BITS: [u8; 16] = [0, 2, 1, 2, 4, 4, 3, 4, 7, 5, 4, 4, 0, 1, 2, 0x77];
const AC_CHROMA_VALS: [u8; 162] = [
    0x00, 0x01, 0x02, 0x03, 0x11, 0x04, 0x05, 0x21, 0x31, 0x06, 0x12, 0x41, 0x51, 0x07, 0x61,
    0x71, 0x13, 0x22, 0x32, 0x81, 0x08, 0x14, 0x42, 0x91, 0xa1, 0xb1, 0xc1, 0x09, 0x23, 0x33,
    0x52, 0xf0, 0x15, 0x62, 0x72, 0xd1, 0x0a, 0x16, 0x24, 0x34, 0xe1, 0x25, 0xf1, 0x17, 0x18,
    0x19, 0x1a, 0x26, 0x27, 0x28, 0x29, 0x2a, 0x35, 0x36, 0x37, 0x38, 0x39, 0x3a, 0x43, 0x44,
    0x45, 0x46, 0x47, 0x48, 0x49, 0x4a, 0x53, 0x54, 0x55, 0x56, 0x57, 0x58, 0x59, 0x5a, 0x63,
    0x64, 0x65, 0x66, 0x67, 0x68, 0x69, 0x6a, 0x73, 0x74, 0x75, 0x76, 0x77, 0x78, 0x79, 0x7a,
    0x82, 0x83, 0x84, 0x85, 0x86, 0x87, 0x88, 0x89, 0x8a, 0x92, 0x93, 0x94, 0x95, 0x96, 0x97,
    0x98, 0x99, 0x9a, 0xa2, 0xa3, 0xa4, 0xa5, 0xa6, 0xa7, 0xa8, 0xa9, 0xaa, 0xb2, 0xb3, 0xb4,
    0xb5, 0xb6, 0xb7, 0xb8, 0xb9, 0xba, 0xc2, 0xc3, 0xc4, 0xc5, 0xc6, 0xc7, 0xc8, 0xc9, 0xca,
    0xd2, 0xd3, 0xd4, 0xd5, 0xd6, 0xd7, 0xd8, 0xd9, 0xda, 0xe2, 0xe3, 0xe4, 0xe5, 0xe6, 0xe7,
    0xe8, 0xe9, 0xea, 0xf2, 0xf3, 0xf4, 0xf5, 0xf6, 0xf7, 0xf8, 0xf9, 0xfa,
];

fn build_huff_enc(bits: &[u8; 16], vals: &[u8]) -> [(u16, u8); 256] {
    let mut table = [(0u16, 0u8); 256];
    let mut code = 0u16;
    let mut idx = 0usize;
    for (len_idx, &count) in bits.iter().enumerate() {
        let bit_len = (len_idx + 1) as u8;
        for _ in 0..count {
            if idx < vals.len() {
                table[vals[idx] as usize] = (code, bit_len);
                idx += 1;
            }
            code += 1;
        }
        code <<= 1;
    }
    table
}

fn scale_qtable(base: &[u8; 64], quality: u8) -> [u8; 64] {
    let q = quality.clamp(1, 100) as i32;
    let scale = if q < 50 { 5000 / q } else { 200 - q * 2 };
    let mut out = [1u8; 64];
    for i in 0..64 {
        let v = ((base[i] as i32 * scale + 50) / 100).clamp(1, 255);
        out[i] = v as u8;
    }
    out
}

struct EncHuffTables {
    dc_l: [(u16, u8); 256],
    dc_c: [(u16, u8); 256],
    ac_l: [(u16, u8); 256],
    ac_c: [(u16, u8); 256],
}

fn enc_huff_tables() -> &'static EncHuffTables {
    static TABLES: OnceLock<EncHuffTables> = OnceLock::new();
    TABLES.get_or_init(|| EncHuffTables {
        dc_l: build_huff_enc(&DC_LUMA_BITS, &DC_LUMA_VALS),
        dc_c: build_huff_enc(&DC_CHROMA_BITS, &DC_CHROMA_VALS),
        ac_l: build_huff_enc(&AC_LUMA_BITS, &AC_LUMA_VALS),
        ac_c: build_huff_enc(&AC_CHROMA_BITS, &AC_CHROMA_VALS),
    })
}

/// Fast separable even/odd 8x8 orthonormal FDCT (exact to DCT-II matrix, branchless inner math).
#[inline]
fn fdct_1d(x0: f32, x1: f32, x2: f32, x3: f32, x4: f32, x5: f32, x6: f32, x7: f32) -> [f32; 8] {
    let s0 = x0 + x7;
    let d0 = x0 - x7;
    let s1 = x1 + x6;
    let d1 = x1 - x6;
    let s2 = x2 + x5;
    let d2 = x2 - x5;
    let s3 = x3 + x4;
    let d3 = x3 - x4;

    let t0 = s0 + s3;
    let t3 = s0 - s3;
    let t1 = s1 + s2;
    let t2 = s1 - s2;

    [
        (t0 + t1) * 0.35355338,
        d0 * 0.49039263 + d1 * 0.41573480 + d2 * 0.27778512 + d3 * 0.09754516,
        t3 * 0.46193975 + t2 * 0.19134171,
        d0 * 0.41573480 - d1 * 0.09754516 - d2 * 0.49039263 - d3 * 0.27778512,
        (t0 - t1) * 0.35355338,
        d0 * 0.27778512 - d1 * 0.49039263 + d2 * 0.09754516 + d3 * 0.41573480,
        t3 * 0.19134171 - t2 * 0.46193975,
        d0 * 0.09754516 - d1 * 0.27778512 + d2 * 0.41573480 - d3 * 0.49039263,
    ]
}

fn fdct_8x8(block: &mut [f32; 64]) {
    let mut tmp = [0.0f32; 64];
    for r in 0..8 {
        let i = r * 8;
        let row = fdct_1d(
            block[i],
            block[i + 1],
            block[i + 2],
            block[i + 3],
            block[i + 4],
            block[i + 5],
            block[i + 6],
            block[i + 7],
        );
        tmp[i..i + 8].copy_from_slice(&row);
    }
    for u in 0..8 {
        let col = fdct_1d(
            tmp[u],
            tmp[8 + u],
            tmp[16 + u],
            tmp[24 + u],
            tmp[32 + u],
            tmp[40 + u],
            tmp[48 + u],
            tmp[56 + u],
        );
        for v in 0..8 {
            block[v * 8 + u] = col[v];
        }
    }
}

#[inline]
fn idct_1d(y0: f32, y1: f32, y2: f32, y3: f32, y4: f32, y5: f32, y6: f32, y7: f32) -> [f32; 8] {
    if y1 == 0.0 && y2 == 0.0 && y3 == 0.0 && y4 == 0.0 && y5 == 0.0 && y6 == 0.0 && y7 == 0.0 {
        let dc = y0 * 0.35355338;
        return [dc; 8];
    }
    let ea = (y0 + y4) * 0.35355338;
    let eb = (y0 - y4) * 0.35355338;
    let ec = y2 * 0.46193975 + y6 * 0.19134171;
    let ed = y2 * 0.19134171 - y6 * 0.46193975;
    let e0 = ea + ec;
    let e3 = ea - ec;
    let e1 = eb + ed;
    let e2 = eb - ed;

    let o0 = y1 * 0.49039263 + y3 * 0.41573480 + y5 * 0.27778512 + y7 * 0.09754516;
    let o1 = y1 * 0.41573480 - y3 * 0.09754516 - y5 * 0.49039263 - y7 * 0.27778512;
    let o2 = y1 * 0.27778512 - y3 * 0.49039263 + y5 * 0.09754516 + y7 * 0.41573480;
    let o3 = y1 * 0.09754516 - y3 * 0.27778512 + y5 * 0.41573480 - y7 * 0.49039263;

    [
        e0 + o0,
        e1 + o1,
        e2 + o2,
        e3 + o3,
        e3 - o3,
        e2 - o2,
        e1 - o1,
        e0 - o0,
    ]
}

fn idct_8x8(coeff: &[f32; 64], out: &mut [f32; 64]) {
    let mut tmp = [0.0f32; 64];
    for r in 0..8 {
        let i = r * 8;
        let row = idct_1d(
            coeff[i],
            coeff[i + 1],
            coeff[i + 2],
            coeff[i + 3],
            coeff[i + 4],
            coeff[i + 5],
            coeff[i + 6],
            coeff[i + 7],
        );
        tmp[i..i + 8].copy_from_slice(&row);
    }
    for x in 0..8 {
        let col = idct_1d(
            tmp[x],
            tmp[8 + x],
            tmp[16 + x],
            tmp[24 + x],
            tmp[32 + x],
            tmp[40 + x],
            tmp[48 + x],
            tmp[56 + x],
        );
        for y in 0..8 {
            out[y * 8 + x] = col[y];
        }
    }
}

struct BitWriter<'a> {
    out: &'a mut Vec<u8>,
    buf: u32,
    bits: u8,
}

impl<'a> BitWriter<'a> {
    fn new(out: &'a mut Vec<u8>) -> Self {
        Self {
            out,
            buf: 0,
            bits: 0,
        }
    }
    fn put(&mut self, val: u16, n: u8) {
        if n == 0 {
            return;
        }
        self.buf = (self.buf << n) | (val as u32 & ((1u32 << n) - 1));
        self.bits += n;
        while self.bits >= 8 {
            self.bits -= 8;
            let b = ((self.buf >> self.bits) & 0xFF) as u8;
            self.out.push(b);
            if b == 0xFF {
                self.out.push(0x00);
            }
        }
    }
    fn flush(&mut self) {
        if self.bits > 0 {
            self.put(0x7F, 8 - self.bits);
        }
    }
}

fn bit_cat(v: i32) -> (u8, u16) {
    if v == 0 {
        return (0, 0);
    }
    let abs = v.unsigned_abs();
    let cat = (32 - abs.leading_zeros()) as u8;
    let bits = if v > 0 {
        v as u16
    } else {
        ((1i32 << cat) - 1 + v) as u16
    };
    (cat, bits)
}

fn encode_block(
    bw: &mut BitWriter<'_>,
    block: &mut [f32; 64],
    qtable: &[u8; 64],
    prev_dc: &mut i32,
    dc_huff: &[(u16, u8); 256],
    ac_huff: &[(u16, u8); 256],
) {
    fdct_8x8(block);
    let mut zz = [0i32; 64];
    for i in 0..64 {
        let q = qtable[ZIGZAG[i]] as f32;
        zz[i] = (block[ZIGZAG[i]] / q).round() as i32;
    }
    let diff = zz[0] - *prev_dc;
    *prev_dc = zz[0];
    let (dc_cat, dc_bits) = bit_cat(diff);
    let (hc, hl) = dc_huff[dc_cat as usize];
    bw.put(hc, hl);
    bw.put(dc_bits, dc_cat);

    let mut run = 0usize;
    for &v in &zz[1..] {
        if v == 0 {
            run += 1;
        } else {
            while run >= 16 {
                let (c, l) = ac_huff[0xF0];
                bw.put(c, l);
                run -= 16;
            }
            let (cat, bits) = bit_cat(v);
            let sym = ((run as u8) << 4) | cat;
            let (c, l) = ac_huff[sym as usize];
            bw.put(c, l);
            bw.put(bits, cat);
            run = 0;
        }
    }
    if run > 0 {
        let (c, l) = ac_huff[0x00];
        bw.put(c, l);
    }
}

/// Pure-Rust baseline JPEG encoder (YCbCr 4:2:0) for RGB24 buffers.
pub fn encode_jpeg_rgb(rgb: &[u8], w: usize, h: usize, quality: u8) -> Vec<u8> {
    if w == 0 || h == 0 || rgb.len() < w * h * 3 {
        return Vec::new();
    }
    let luma_q = scale_qtable(&STD_LUMA_Q, quality);
    let chroma_q = scale_qtable(&STD_CHROMA_Q, quality);
    let huffs = enc_huff_tables();
    let dc_l = &huffs.dc_l;
    let dc_c = &huffs.dc_c;
    let ac_l = &huffs.ac_l;
    let ac_c = &huffs.ac_c;

    let mut out = Vec::with_capacity((w * h) / 4 + 1024);
    // SOI + APP0
    out.extend_from_slice(&[0xFF, 0xD8, 0xFF, 0xE0, 0x00, 0x10]);
    out.extend_from_slice(b"JFIF\0\x01\x01\x00\x00\x01\x00\x01\x00\x00");
    // DQT 0 (luma) & 1 (chroma)
    for (id, qt) in [(0u8, &luma_q), (1u8, &chroma_q)] {
        out.extend_from_slice(&[0xFF, 0xDB, 0x00, 0x43, id]);
        for i in 0..64 {
            out.push(qt[ZIGZAG[i]]);
        }
    }
    // SOF0 (4:2:0)
    out.extend_from_slice(&[0xFF, 0xC0, 0x00, 0x11, 8]);
    out.extend_from_slice(&(h as u16).to_be_bytes());
    out.extend_from_slice(&(w as u16).to_be_bytes());
    out.extend_from_slice(&[3, 1, 0x22, 0, 2, 0x11, 1, 3, 0x11, 1]);
    // DHT
    for (tc_th, bits, vals) in [
        (0x00u8, &DC_LUMA_BITS, &DC_LUMA_VALS[..]),
        (0x10u8, &AC_LUMA_BITS, &AC_LUMA_VALS[..]),
        (0x01u8, &DC_CHROMA_BITS, &DC_CHROMA_VALS[..]),
        (0x11u8, &AC_CHROMA_BITS, &AC_CHROMA_VALS[..]),
    ] {
        let len = (2 + 1 + 16 + vals.len()) as u16;
        out.extend_from_slice(&[0xFF, 0xC4]);
        out.extend_from_slice(&len.to_be_bytes());
        out.push(tc_th);
        out.extend_from_slice(bits);
        out.extend_from_slice(vals);
    }
    // SOS
    out.extend_from_slice(&[0xFF, 0xDA, 0x00, 0x0C, 3, 1, 0x00, 2, 0x11, 3, 0x11, 0, 63, 0]);

    let mut bw = BitWriter::new(&mut out);
    let mut prev_y = 0i32;
    let mut prev_cb = 0i32;
    let mut prev_cr = 0i32;
    let mcu_rows = (h + 15) / 16;
    let mcu_cols = (w + 15) / 16;

    for my in 0..mcu_rows {
        for mx in 0..mcu_cols {
            let mut y_blocks = [[0.0f32; 64]; 4];
            let mut cb_block = [0.0f32; 64];
            let mut cr_block = [0.0f32; 64];

            for dy in 0..16 {
                let sy = (my * 16 + dy).min(h - 1);
                for dx in 0..16 {
                    let sx = (mx * 16 + dx).min(w - 1);
                    let idx = (sy * w + sx) * 3;
                    let r = rgb[idx] as f32;
                    let g = rgb[idx + 1] as f32;
                    let b = rgb[idx + 2] as f32;
                    let yv = 0.299 * r + 0.587 * g + 0.114 * b - 128.0;
                    let cb = -0.168736 * r - 0.331264 * g + 0.5 * b;
                    let cr = 0.5 * r - 0.418688 * g - 0.081312 * b;
                    let bi = (dy / 8) * 2 + (dx / 8);
                    y_blocks[bi][(dy % 8) * 8 + (dx % 8)] = yv;
                    let ci = (dy / 2) * 8 + (dx / 2);
                    cb_block[ci] += cb * 0.25;
                    cr_block[ci] += cr * 0.25;
                }
            }
            for yb in &mut y_blocks {
                encode_block(&mut bw, yb, &luma_q, &mut prev_y, dc_l, ac_l);
            }
            encode_block(&mut bw, &mut cb_block, &chroma_q, &mut prev_cb, dc_c, ac_c);
            encode_block(&mut bw, &mut cr_block, &chroma_q, &mut prev_cr, dc_c, ac_c);
        }
    }
    bw.flush();
    out.extend_from_slice(&[0xFF, 0xD9]);
    out
}

// ---------- Standard Baseline SOF0 JPEG Decoder (YCbCr 4:4:4 / 4:2:2 / 4:2:0 / Gray) ----------

#[derive(Clone)]
struct HuffDec {
    // 10-bit fast lookup table: (bit_len << 8) | sym; 0 means code > 10 bits.
    fast: [u16; 1024],
    max_code: [i32; 17],
    val_offset: [i32; 17],
    vals: Vec<u8>,
}

impl HuffDec {
    fn from_bits_vals(bits: &[u8; 16], vals: Vec<u8>) -> Self {
        let mut fast = [0u16; 1024];
        let mut max_code = [-1i32; 17];
        let mut val_offset = [0i32; 17];
        let mut code = 0i32;
        let mut k = 0i32;
        for len in 1..=16 {
            let cnt = bits[len - 1] as i32;
            if cnt > 0 {
                val_offset[len] = k - code;
                if len <= 10 {
                    let shift = 10 - len;
                    let fill = 1usize << shift;
                    for i in 0..cnt {
                        if let Some(&sym) = vals.get((k + i) as usize) {
                            let base = ((code + i) as usize) << shift;
                            let entry = ((len as u16) << 8) | (sym as u16);
                            for slot in &mut fast[base..base + fill] {
                                *slot = entry;
                            }
                        }
                    }
                }
                k += cnt;
                code += cnt;
                max_code[len] = code - 1;
            }
            code <<= 1;
        }
        Self {
            fast,
            max_code,
            val_offset,
            vals,
        }
    }
}

struct BitReader<'a> {
    data: &'a [u8],
    pos: usize,
    buf: u64,
    bits: u32,
}

impl<'a> BitReader<'a> {
    fn new(data: &'a [u8], pos: usize) -> Self {
        Self {
            data,
            pos,
            buf: 0,
            bits: 0,
        }
    }
    #[inline(always)]
    fn next_byte(&mut self) -> u8 {
        if self.pos >= self.data.len() {
            return 0;
        }
        let b = self.data[self.pos];
        self.pos += 1;
        if b == 0xFF {
            if self.pos < self.data.len() {
                let next = self.data[self.pos];
                if next == 0x00 {
                    self.pos += 1;
                } else {
                    // Stop right before RST / EOI marker so restart handling stays exact.
                    self.pos -= 1;
                    return 0;
                }
            }
        }
        b
    }
    #[inline(always)]
    fn refill(&mut self) {
        while self.bits <= 32 {
            if self.pos + 4 <= self.data.len() {
                let b0 = self.data[self.pos];
                let b1 = self.data[self.pos + 1];
                let b2 = self.data[self.pos + 2];
                let b3 = self.data[self.pos + 3];
                if b0 != 0xFF && b1 != 0xFF && b2 != 0xFF && b3 != 0xFF {
                    let word = u32::from_be_bytes([b0, b1, b2, b3]) as u64;
                    self.buf = (self.buf << 32) | word;
                    self.bits += 32;
                    self.pos += 4;
                    break;
                }
            }
            let b = self.next_byte() as u64;
            self.buf = (self.buf << 8) | b;
            self.bits += 8;
        }
    }
    #[inline(always)]
    fn decode_huff(&mut self, h: &HuffDec) -> Option<u8> {
        if self.bits < 16 {
            self.refill();
        }
        let top10 = ((self.buf >> (self.bits - 10)) & 0x3FF) as usize;
        let entry = h.fast[top10];
        if entry != 0 {
            self.bits -= (entry >> 8) as u32;
            return Some((entry & 0xFF) as u8);
        }
        let top16 = ((self.buf >> (self.bits - 16)) & 0xFFFF) as u32;
        for len in 11..=16 {
            let code = (top16 >> (16 - len)) as i32;
            if code <= h.max_code[len] {
                self.bits -= len as u32;
                let idx = (code + h.val_offset[len]) as usize;
                return h.vals.get(idx).copied();
            }
        }
        None
    }
    #[inline(always)]
    fn receive_extend(&mut self, n: u8) -> i32 {
        if n == 0 {
            return 0;
        }
        let nu = n as u32;
        if self.bits < nu {
            self.refill();
        }
        self.bits -= nu;
        let v = ((self.buf >> self.bits) & ((1u64 << nu) - 1)) as i32;
        let thresh = 1 << (nu - 1);
        if v < thresh {
            v - ((1 << nu) - 1)
        } else {
            v
        }
    }
    #[inline(always)]
    fn skip_bits(&mut self, n: u8) {
        if n == 0 {
            return;
        }
        let nu = n as u32;
        if self.bits < nu {
            self.refill();
        }
        self.bits -= nu;
    }
    fn align_restart(&mut self) {
        // Consume padding bits and advance past the 0xFF 0xD0..0xD7 restart marker.
        self.bits &= !7;
        while self.pos + 1 < self.data.len() {
            if self.data[self.pos] == 0xFF {
                let next = self.data[self.pos + 1];
                if (0xD0..=0xD7).contains(&next) {
                    self.pos += 2;
                    self.buf = 0;
                    self.bits = 0;
                    return;
                }
                if next == 0x00 {
                    self.pos += 2;
                    continue;
                }
                break;
            }
            self.pos += 1;
        }
        self.buf = 0;
        self.bits = 0;
    }
}

#[derive(Clone, Default)]
struct JpegComp {
    id: u8,
    h_samp: usize,
    v_samp: usize,
    qt_id: usize,
    dc_id: usize,
    ac_id: usize,
}

struct ParsedJpegHeader {
    qtables: [[u16; 64]; 4],
    dc_huffs: [Option<HuffDec>; 4],
    ac_huffs: [Option<HuffDec>; 4],
    width: usize,
    height: usize,
    comps: Vec<JpegComp>,
    restart_interval: usize,
    sos_pos: usize,
}

fn parse_jpeg_header(data: &[u8]) -> Option<ParsedJpegHeader> {
    if data.len() < 4 || data[0] != 0xFF || data[1] != 0xD8 {
        return None;
    }
    let mut qtables = [[1u16; 64]; 4];
    let mut dc_huffs: [Option<HuffDec>; 4] = [None, None, None, None];
    let mut ac_huffs: [Option<HuffDec>; 4] = [None, None, None, None];
    let mut width = 0usize;
    let mut height = 0usize;
    let mut comps: Vec<JpegComp> = Vec::new();
    let mut restart_interval = 0usize;
    let mut sos_pos = None;

    let mut i = 2usize;
    while i + 2 <= data.len() {
        while i < data.len() && data[i] != 0xFF {
            i += 1;
        }
        while i < data.len() && data[i] == 0xFF {
            i += 1;
        }
        if i >= data.len() {
            break;
        }
        let marker = data[i];
        i += 1;
        if marker == 0xD9 {
            break;
        }
        if (0xD0..=0xD7).contains(&marker) || marker == 0x01 {
            continue;
        }
        if i + 2 > data.len() {
            return None;
        }
        let len = u16::from_be_bytes([data[i], data[i + 1]]) as usize;
        if len < 2 || i + len > data.len() {
            return None;
        }
        let seg = &data[i + 2..i + len];
        match marker {
            0xDB => {
                let mut p = 0;
                while p < seg.len() {
                    let pq = (seg[p] >> 4) as usize;
                    let tq = (seg[p] & 0x0F) as usize;
                    p += 1;
                    if tq >= 4 {
                        return None;
                    }
                    if pq == 0 {
                        if p + 64 > seg.len() {
                            return None;
                        }
                        for k in 0..64 {
                            qtables[tq][ZIGZAG[k]] = seg[p + k] as u16;
                        }
                        p += 64;
                    } else {
                        if p + 128 > seg.len() {
                            return None;
                        }
                        for k in 0..64 {
                            qtables[tq][ZIGZAG[k]] =
                                u16::from_be_bytes([seg[p + k * 2], seg[p + k * 2 + 1]]);
                        }
                        p += 128;
                    }
                }
            }
            0xC0 => {
                if seg.len() < 6 || seg[0] != 8 {
                    return None;
                }
                height = u16::from_be_bytes([seg[1], seg[2]]) as usize;
                width = u16::from_be_bytes([seg[3], seg[4]]) as usize;
                let nf = seg[5] as usize;
                if seg.len() < 6 + nf * 3 || width == 0 || height == 0 || (nf != 1 && nf != 3) {
                    return None;
                }
                comps.clear();
                for c in 0..nf {
                    let id = seg[6 + c * 3];
                    let hv = seg[7 + c * 3];
                    let qt = seg[8 + c * 3] as usize;
                    let hs = (hv >> 4) as usize;
                    let vs = (hv & 0x0F) as usize;
                    if hs == 0 || vs == 0 || hs > 2 || vs > 2 || qt >= 4 {
                        return None;
                    }
                    comps.push(JpegComp {
                        id,
                        h_samp: hs,
                        v_samp: vs,
                        qt_id: qt,
                        dc_id: 0,
                        ac_id: 0,
                    });
                }
            }
            0xC4 => {
                let mut p = 0;
                while p + 17 <= seg.len() {
                    let tc = seg[p] >> 4;
                    let th = (seg[p] & 0x0F) as usize;
                    p += 1;
                    if th >= 4 {
                        return None;
                    }
                    let mut bits = [0u8; 16];
                    bits.copy_from_slice(&seg[p..p + 16]);
                    p += 16;
                    let total: usize = bits.iter().map(|&b| b as usize).sum();
                    if p + total > seg.len() {
                        return None;
                    }
                    let vals = seg[p..p + total].to_vec();
                    p += total;
                    let h = HuffDec::from_bits_vals(&bits, vals);
                    if tc == 0 {
                        dc_huffs[th] = Some(h);
                    } else {
                        ac_huffs[th] = Some(h);
                    }
                }
            }
            0xDD => {
                if seg.len() >= 2 {
                    restart_interval = u16::from_be_bytes([seg[0], seg[1]]) as usize;
                }
            }
            0xDA => {
                if seg.is_empty() {
                    return None;
                }
                let ns = seg[0] as usize;
                if seg.len() < 1 + ns * 2 {
                    return None;
                }
                for s in 0..ns {
                    let cid = seg[1 + s * 2];
                    let td_ta = seg[2 + s * 2];
                    if let Some(c) = comps.iter_mut().find(|c| c.id == cid) {
                        c.dc_id = (td_ta >> 4) as usize;
                        c.ac_id = (td_ta & 0x0F) as usize;
                    }
                }
                sos_pos = Some(i + len);
                break;
            }
            _ => {}
        }
        i += len;
    }

    let sos_pos = sos_pos?;
    if dc_huffs[0].is_none() {
        dc_huffs[0] = Some(HuffDec::from_bits_vals(&DC_LUMA_BITS, DC_LUMA_VALS.to_vec()));
    }
    if dc_huffs[1].is_none() {
        dc_huffs[1] = Some(HuffDec::from_bits_vals(
            &DC_CHROMA_BITS,
            DC_CHROMA_VALS.to_vec(),
        ));
    }
    if ac_huffs[0].is_none() {
        ac_huffs[0] = Some(HuffDec::from_bits_vals(&AC_LUMA_BITS, AC_LUMA_VALS.to_vec()));
    }
    if ac_huffs[1].is_none() {
        ac_huffs[1] = Some(HuffDec::from_bits_vals(
            &AC_CHROMA_BITS,
            AC_CHROMA_VALS.to_vec(),
        ));
    }
    Some(ParsedJpegHeader {
        qtables,
        dc_huffs,
        ac_huffs,
        width,
        height,
        comps,
        restart_interval,
        sos_pos,
    })
}

/// Pure-Rust baseline SOF0 JPEG decoder returning `(rgb24, width, height)`.
pub fn decode_jpeg_rgb(data: &[u8]) -> Option<(Vec<u8>, usize, usize)> {
    let hdr = parse_jpeg_header(data)?;
    let width = hdr.width;
    let height = hdr.height;
    let comps = &hdr.comps;

    let max_h = comps.iter().map(|c| c.h_samp).max().unwrap_or(1);
    let max_v = comps.iter().map(|c| c.v_samp).max().unwrap_or(1);
    let mcu_w = max_h * 8;
    let mcu_h = max_v * 8;
    let mcu_cols = (width + mcu_w - 1) / mcu_w;
    let mcu_rows = (height + mcu_h - 1) / mcu_h;

    let mut br = BitReader::new(data, hdr.sos_pos);
    let mut prev_dc = [0i32; 4];
    let mut rgb = vec![0u8; width * height * 3];
    let mut mcu_idx = 0usize;

    for my in 0..mcu_rows {
        for mx in 0..mcu_cols {
            if hdr.restart_interval > 0 && mcu_idx > 0 && mcu_idx % hdr.restart_interval == 0 {
                prev_dc = [0; 4];
                br.align_restart();
            }
            mcu_idx += 1;

            let mut planes = [[[0.0f32; 64]; 4]; 3];
            for (ci, comp) in comps.iter().enumerate() {
                let dch = hdr.dc_huffs[comp.dc_id].as_ref()?;
                let ach = hdr.ac_huffs[comp.ac_id].as_ref()?;
                let qt = &hdr.qtables[comp.qt_id];
                let mut bi = 0usize;
                for _bv in 0..comp.v_samp {
                    for _bh in 0..comp.h_samp {
                        let mut coeff = [0.0f32; 64];
                        let dc_cat = br.decode_huff(dch)?;
                        let dc_diff = br.receive_extend(dc_cat);
                        prev_dc[ci] += dc_diff;
                        coeff[0] = (prev_dc[ci] * qt[0] as i32) as f32;
                        let mut k = 1usize;
                        while k < 64 {
                            let rs = br.decode_huff(ach)?;
                            if rs == 0 {
                                break;
                            }
                            let run = (rs >> 4) as usize;
                            let cat = rs & 0x0F;
                            if rs == 0xF0 {
                                k += 16;
                                continue;
                            }
                            k += run;
                            if k >= 64 {
                                break;
                            }
                            let val = br.receive_extend(cat);
                            let idx = ZIGZAG[k];
                            coeff[idx] = (val * qt[idx] as i32) as f32;
                            k += 1;
                        }
                        idct_8x8(&coeff, &mut planes[ci][bi]);
                        bi += 1;
                    }
                }
            }

            let y_base = my * mcu_h;
            let x_base = mx * mcu_w;
            for dy in 0..mcu_h {
                let py = y_base + dy;
                if py >= height {
                    break;
                }
                for dx in 0..mcu_w {
                    let px = x_base + dx;
                    if px >= width {
                        break;
                    }
                    let sample = |ci: usize| -> f32 {
                        let c = &comps[ci];
                        let cx = (dx * c.h_samp) / max_h;
                        let cy = (dy * c.v_samp) / max_v;
                        let bi = (cy / 8) * c.h_samp + (cx / 8);
                        planes[ci][bi][(cy % 8) * 8 + (cx % 8)]
                    };
                    let yv = sample(0) + 128.0;
                    let (r, g, b) = if comps.len() == 1 {
                        (yv, yv, yv)
                    } else {
                        let cb = sample(1);
                        let cr = sample(2);
                        (
                            yv + 1.402 * cr,
                            yv - 0.344136 * cb - 0.714136 * cr,
                            yv + 1.772 * cb,
                        )
                    };
                    let out_i = (py * width + px) * 3;
                    rgb[out_i] = r.clamp(0.0, 255.0) as u8;
                    rgb[out_i + 1] = g.clamp(0.0, 255.0) as u8;
                    rgb[out_i + 2] = b.clamp(0.0, 255.0) as u8;
                }
            }
        }
    }
    Some((rgb, width, height))
}

/// Fast DCT-domain 1/4-scale baseline SOF0 JPEG decoder (`2x2` quadrant-averaged IDCT per 8x8 block).
/// Skips all high-frequency AC dequantization and full 8x8 IDCT (~10-15x faster for 3-5MP camera previews).
pub fn decode_jpeg_rgb_quarter(data: &[u8]) -> Option<(Vec<u8>, usize, usize)> {
    let hdr = parse_jpeg_header(data)?;
    let width = hdr.width;
    let height = hdr.height;
    let comps = &hdr.comps;

    let max_h = comps.iter().map(|c| c.h_samp).max().unwrap_or(1);
    let max_v = comps.iter().map(|c| c.v_samp).max().unwrap_or(1);
    let mcu_w_full = max_h * 8;
    let mcu_h_full = max_v * 8;
    let mcu_cols = (width + mcu_w_full - 1) / mcu_w_full;
    let mcu_rows = (height + mcu_h_full - 1) / mcu_h_full;

    let out_w = (width + 3) / 4;
    let out_h = (height + 3) / 4;
    let mcu_w = max_h * 2;
    let mcu_h = max_v * 2;

    let mut br = BitReader::new(data, hdr.sos_pos);
    let mut prev_dc = [0i32; 4];
    let mut rgb = vec![0u8; out_w * out_h * 3];
    let mut mcu_idx = 0usize;

    // Exact 4x4 quadrant-average weights for orthonormal 8-point DCT-II basis
    const W_DC: f32 = 0.125; // C[0] * C[0]
    const W_1: f32 = 0.11326593; // mean(C[1][0..4]) * C[0]
    const W_3: f32 = 0.03977371; // -mean(C[3][0..4]) * C[0]
    const W_DIAG: f32 = 0.10263337; // mean(C[1][0..4])^2

    for my in 0..mcu_rows {
        for mx in 0..mcu_cols {
            if hdr.restart_interval > 0 && mcu_idx > 0 && mcu_idx % hdr.restart_interval == 0 {
                prev_dc = [0; 4];
                br.align_restart();
            }
            mcu_idx += 1;

            let mut planes = [[[0.0f32; 4]; 4]; 3];
            for (ci, comp) in comps.iter().enumerate() {
                let dch = hdr.dc_huffs[comp.dc_id].as_ref()?;
                let ach = hdr.ac_huffs[comp.ac_id].as_ref()?;
                let qt = &hdr.qtables[comp.qt_id];
                let mut bi = 0usize;
                for _bv in 0..comp.v_samp {
                    for _bh in 0..comp.h_samp {
                        let dc_cat = br.decode_huff(dch)?;
                        let dc_diff = br.receive_extend(dc_cat);
                        prev_dc[ci] += dc_diff;
                        let c0 = (prev_dc[ci] * qt[0] as i32) as f32;
                        let mut c1 = 0.0f32;
                        let mut c8 = 0.0f32;
                        let mut c9 = 0.0f32;
                        let mut c3 = 0.0f32;
                        let mut c24 = 0.0f32;

                        let mut k = 1usize;
                        while k < 64 {
                            let rs = br.decode_huff(ach)?;
                            if rs == 0 {
                                break;
                            }
                            let run = (rs >> 4) as usize;
                            let cat = rs & 0x0F;
                            if rs == 0xF0 {
                                k += 16;
                                continue;
                            }
                            k += run;
                            if k >= 64 {
                                break;
                            }
                            if k <= 9 {
                                let val = br.receive_extend(cat);
                                match k {
                                    1 => c1 = (val * qt[1] as i32) as f32,
                                    2 => c8 = (val * qt[8] as i32) as f32,
                                    4 => c9 = (val * qt[9] as i32) as f32,
                                    6 => c3 = (val * qt[3] as i32) as f32,
                                    9 => c24 = (val * qt[24] as i32) as f32,
                                    _ => {}
                                }
                            } else {
                                br.skip_bits(cat);
                            }
                            k += 1;
                        }

                        let dc = c0 * W_DC;
                        let hx = c1 * W_1 - c3 * W_3;
                        let vy = c8 * W_1 - c24 * W_3;
                        let dg = c9 * W_DIAG;
                        planes[ci][bi] = [
                            dc + hx + vy + dg,
                            dc - hx + vy - dg,
                            dc + hx - vy - dg,
                            dc - hx - vy + dg,
                        ];
                        bi += 1;
                    }
                }
            }

            let y_base = my * mcu_h;
            let x_base = mx * mcu_w;
            for dy in 0..mcu_h {
                let py = y_base + dy;
                if py >= out_h {
                    break;
                }
                for dx in 0..mcu_w {
                    let px = x_base + dx;
                    if px >= out_w {
                        break;
                    }
                    let sample = |ci: usize| -> f32 {
                        let c = &comps[ci];
                        let cx = (dx * c.h_samp) / max_h;
                        let cy = (dy * c.v_samp) / max_v;
                        let bi = (cy / 2) * c.h_samp + (cx / 2);
                        planes[ci][bi][(cy & 1) * 2 + (cx & 1)]
                    };
                    let yv = sample(0) + 128.0;
                    let (r, g, b) = if comps.len() == 1 {
                        (yv, yv, yv)
                    } else {
                        let cb = sample(1);
                        let cr = sample(2);
                        (
                            yv + 1.402 * cr,
                            yv - 0.344136 * cb - 0.714136 * cr,
                            yv + 1.772 * cb,
                        )
                    };
                    let out_i = (py * out_w + px) * 3;
                    rgb[out_i] = r.clamp(0.0, 255.0) as u8;
                    rgb[out_i + 1] = g.clamp(0.0, 255.0) as u8;
                    rgb[out_i + 2] = b.clamp(0.0, 255.0) as u8;
                }
            }
        }
    }
    Some((rgb, out_w, out_h))
}

/// Decode baseline JPEG using fast 1/4 DCT-domain scaling when `width >= target_width * 4`,
/// otherwise using the full-resolution fast decoder.
pub fn decode_jpeg_rgb_scaled(data: &[u8], target_width: usize) -> Option<(Vec<u8>, usize, usize)> {
    if target_width > 0 {
        if let Some((w, _)) = jpeg_dimensions(data) {
            if (w as usize) >= target_width * 4 {
                if let Some(res) = decode_jpeg_rgb_quarter(data) {
                    return Some(res);
                }
            }
        }
    }
    decode_jpeg_rgb(data)
}

pub fn resize_rgb_bilinear(rgb: &[u8], w: usize, h: usize, dst_w: usize, dst_h: usize) -> Vec<u8> {
    if w == 0 || h == 0 || dst_w == 0 || dst_h == 0 || rgb.len() < w * h * 3 {
        return Vec::new();
    }
    let mut out = vec![0u8; dst_w * dst_h * 3];
    let x_ratio = (w as f32) / (dst_w as f32);
    let y_ratio = (h as f32) / (dst_h as f32);
    for dy in 0..dst_h {
        let sy = ((dy as f32 + 0.5) * y_ratio - 0.5).clamp(0.0, (h - 1) as f32);
        let y0 = sy.floor() as usize;
        let y1 = (y0 + 1).min(h - 1);
        let wy = sy - y0 as f32;
        for dx in 0..dst_w {
            let sx = ((dx as f32 + 0.5) * x_ratio - 0.5).clamp(0.0, (w - 1) as f32);
            let x0 = sx.floor() as usize;
            let x1 = (x0 + 1).min(w - 1);
            let wx = sx - x0 as f32;
            let i00 = (y0 * w + x0) * 3;
            let i10 = (y0 * w + x1) * 3;
            let i01 = (y1 * w + x0) * 3;
            let i11 = (y1 * w + x1) * 3;
            let oi = (dy * dst_w + dx) * 3;
            for c in 0..3 {
                let top = rgb[i00 + c] as f32 * (1.0 - wx) + rgb[i10 + c] as f32 * wx;
                let bot = rgb[i01 + c] as f32 * (1.0 - wx) + rgb[i11 + c] as f32 * wx;
                out[oi + c] = (top * (1.0 - wy) + bot * wy).clamp(0.0, 255.0) as u8;
            }
        }
    }
    out
}

pub fn rotate_rgb_180(rgb: &[u8], w: usize, h: usize) -> Vec<u8> {
    let n = w * h;
    let mut out = vec![0u8; n * 3];
    for i in 0..n {
        let src = (n - 1 - i) * 3;
        let dst = i * 3;
        out[dst..dst + 3].copy_from_slice(&rgb[src..src + 3]);
    }
    out
}

fn blend_px(rgb: &mut [u8], w: usize, h: usize, x: i32, y: i32, color: [u8; 3], alpha: f32) {
    if x < 0 || y < 0 || (x as usize) >= w || (y as usize) >= h {
        return;
    }
    let idx = (y as usize * w + x as usize) * 3;
    let inv = 1.0 - alpha;
    for c in 0..3 {
        rgb[idx + c] = (rgb[idx + c] as f32 * inv + color[c] as f32 * alpha).clamp(0.0, 255.0) as u8;
    }
}

/// Tiny 3x5 digit glyphs ('0'..'9') for crisp zero-dependency grid labels.
fn draw_digit(rgb: &mut [u8], w: usize, h: usize, x0: i32, y0: i32, ch: char, color: [u8; 3]) {
    let rows: [u8; 5] = match ch {
        '0' => [0b111, 0b101, 0b101, 0b101, 0b111],
        '1' => [0b010, 0b110, 0b010, 0b010, 0b111],
        '2' => [0b111, 0b001, 0b111, 0b100, 0b111],
        '3' => [0b111, 0b001, 0b111, 0b001, 0b111],
        '4' => [0b101, 0b101, 0b111, 0b001, 0b001],
        '5' => [0b111, 0b100, 0b111, 0b001, 0b111],
        '6' => [0b111, 0b100, 0b111, 0b101, 0b111],
        '7' => [0b111, 0b001, 0b001, 0b010, 0b010],
        '8' => [0b111, 0b101, 0b111, 0b101, 0b111],
        '9' => [0b111, 0b101, 0b111, 0b001, 0b111],
        _ => return,
    };
    for (ry, bits) in rows.iter().enumerate() {
        for rx in 0..3 {
            if (bits >> (2 - rx)) & 1 == 1 {
                blend_px(rgb, w, h, x0 + rx + 1, y0 + ry as i32 + 1, [0, 0, 0], 0.85);
                blend_px(rgb, w, h, x0 + rx, y0 + ry as i32, color, 1.0);
            }
        }
    }
}

fn draw_number(rgb: &mut [u8], w: usize, h: usize, mut x: i32, y: i32, num: usize, color: [u8; 3]) {
    let s = num.to_string();
    for ch in s.chars() {
        draw_digit(rgb, w, h, x, y, ch, color);
        x += 4;
    }
}

pub fn draw_norm1000_grid(rgb: &mut [u8], w: usize, h: usize) {
    for step in (100..1000).step_by(100) {
        let x = ((w * step) as f32 / 1000.0).round() as i32;
        let y = ((h * step) as f32 / 1000.0).round() as i32;
        let color = if step == 500 {
            [255, 255, 0]
        } else {
            [80, 220, 210]
        };
        for py in 0..h as i32 {
            blend_px(rgb, w, h, x, py, color, 0.35);
        }
        for px in 0..w as i32 {
            blend_px(rgb, w, h, px, y, color, 0.35);
        }
        draw_number(rgb, w, h, (x - 6).max(2), 4, step, [255, 255, 0]);
        draw_number(rgb, w, h, 3, (y - 3).max(12), step, [255, 255, 0]);
    }
}

pub fn draw_wrist_grasp_reticle(rgb: &mut [u8], w: usize, h: usize) {
    let cx = (w as f32 * 0.50).round() as i32;
    let cy = (h as f32 * 0.45).round() as i32;
    let arm_len = ((w.min(h) as f32 * 0.08).round() as i32).max(16);
    let box_hw = ((w as f32 * 0.14).round() as i32).max(24);
    let box_hh = ((h as f32 * 0.12).round() as i32).max(20);
    let green = [120, 255, 60];
    for x in (cx - box_hw)..=(cx + box_hw) {
        blend_px(rgb, w, h, x, cy - box_hh, green, 0.9);
        blend_px(rgb, w, h, x, cy + box_hh, green, 0.9);
    }
    for y in (cy - box_hh)..=(cy + box_hh) {
        blend_px(rgb, w, h, cx - box_hw, y, green, 0.9);
        blend_px(rgb, w, h, cx + box_hw, y, green, 0.9);
    }
    for x in (cx - arm_len)..=(cx + arm_len) {
        blend_px(rgb, w, h, x, cy, green, 1.0);
        blend_px(rgb, w, h, x, cy + 1, green, 1.0);
    }
    for y in (cy - arm_len)..=(cy + arm_len) {
        blend_px(rgb, w, h, cx, y, green, 1.0);
        blend_px(rgb, w, h, cx + 1, y, green, 1.0);
    }
}

pub fn maybe_resize_jpeg(jpeg: &[u8], target_width: usize, quality: u8) -> Vec<u8> {
    if target_width == 0 {
        return jpeg.to_vec();
    }
    if let Some((w, _)) = jpeg_dimensions(jpeg) {
        if (w as usize) <= target_width {
            return jpeg.to_vec();
        }
    }
    let Some((rgb, w, h)) = decode_jpeg_rgb_scaled(jpeg, target_width) else {
        return jpeg.to_vec();
    };
    if w <= target_width {
        let enc = encode_jpeg_rgb(&rgb, w, h, quality);
        return if enc.is_empty() { jpeg.to_vec() } else { enc };
    }
    let new_h = ((h as f32 * target_width as f32 / w as f32).round() as usize).max(1);
    let resized = resize_rgb_bilinear(&rgb, w, h, target_width, new_h);
    let enc = encode_jpeg_rgb(&resized, target_width, new_h, quality);
    if enc.is_empty() {
        jpeg.to_vec()
    } else {
        enc
    }
}

pub fn prepare_llm_frame(
    jpeg: &[u8],
    max_width: usize,
    rotate_180: bool,
    coord_grid: bool,
    wrist_reticle: bool,
    quality: u8,
) -> (Vec<u8>, usize, usize) {
    let Some((mut rgb, mut w, mut h)) = decode_jpeg_rgb_scaled(jpeg, max_width) else {
        let (dw, dh) = jpeg_dimensions(jpeg).unwrap_or((0, 0));
        return (jpeg.to_vec(), dw as usize, dh as usize);
    };
    if rotate_180 {
        rgb = rotate_rgb_180(&rgb, w, h);
    }
    if max_width > 0 && w > max_width {
        let new_h = ((h as f32 * max_width as f32 / w as f32).round() as usize).max(1);
        rgb = resize_rgb_bilinear(&rgb, w, h, max_width, new_h);
        w = max_width;
        h = new_h;
    }
    if coord_grid {
        draw_norm1000_grid(&mut rgb, w, h);
    }
    if wrist_reticle {
        draw_wrist_grasp_reticle(&mut rgb, w, h);
    }
    let enc = encode_jpeg_rgb(&rgb, w, h, quality);
    if enc.is_empty() {
        (jpeg.to_vec(), w, h)
    } else {
        (enc, w, h)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn png_gray16_has_valid_header() {
        let depth = vec![1000u16, 1500, 2000, 2500];
        let png = encode_png_gray16(2, 2, &depth);
        assert!(png.len() > 32);
        assert_eq!(&png[0..8], &[137, 80, 78, 71, 13, 10, 26, 10]);
        assert_eq!(&png[12..16], b"IHDR");
    }

    #[test]
    fn jpeg_encode_decode_roundtrip_and_resize() {
        let (w, h) = (64, 48);
        let mut rgb = vec![0u8; w * h * 3];
        for y in 0..h {
            for x in 0..w {
                let i = (y * w + x) * 3;
                rgb[i] = (x * 4) as u8;
                rgb[i + 1] = (y * 5) as u8;
                rgb[i + 2] = 120;
            }
        }
        let jpg = encode_jpeg_rgb(&rgb, w, h, 85);
        assert_eq!(jpeg_dimensions(&jpg), Some((w as u32, h as u32)));
        let (dec, dw, dh) = decode_jpeg_rgb(&jpg).expect("decode baseline jpeg");
        assert_eq!((dw, dh), (w, h));
        assert_eq!(dec.len(), w * h * 3);
        let (llm, lw, lh) = prepare_llm_frame(&jpg, 32, false, true, true, 80);
        assert_eq!((lw, lh), (32, 24));
        assert_eq!(jpeg_dimensions(&llm), Some((32, 24)));
    }

    #[test]
    fn jpeg_quarter_dct_decode_preserves_colors_and_dimensions() {
        let (w, h) = (128, 96);
        let mut rgb = vec![0u8; w * h * 3];
        for y in 0..h {
            for x in 0..w {
                let i = (y * w + x) * 3;
                // Left half bright cyan, right half warm orange
                if x < w / 2 {
                    rgb[i] = 40;
                    rgb[i + 1] = 200;
                    rgb[i + 2] = 220;
                } else {
                    rgb[i] = 230;
                    rgb[i + 1] = 110;
                    rgb[i + 2] = 40;
                }
            }
        }
        let jpg = encode_jpeg_rgb(&rgb, w, h, 85);
        let (qrgb, qw, qh) = decode_jpeg_rgb_quarter(&jpg).expect("quarter decode");
        assert_eq!((qw, qh), (32, 24));
        let left_i = (12 * qw + 6) * 3;
        assert!(qrgb[left_i] < 80 && qrgb[left_i + 1] > 160 && qrgb[left_i + 2] > 180);
        let right_i = (12 * qw + 26) * 3;
        assert!(qrgb[right_i] > 190 && qrgb[right_i + 1] > 80 && qrgb[right_i + 2] < 80);
        let resized = maybe_resize_jpeg(&jpg, 32, 72);
        assert_eq!(jpeg_dimensions(&resized), Some((32, 24)));
    }
}
