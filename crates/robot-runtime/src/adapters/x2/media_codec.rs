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

/// Tiny 3x5 glyphs for crisp zero-dependency overlays (digits, punctuation, and uppercase ASCII).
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
        '+' => [0b000, 0b010, 0b111, 0b010, 0b000],
        '-' => [0b000, 0b000, 0b111, 0b000, 0b000],
        '=' => [0b000, 0b111, 0b000, 0b111, 0b000],
        '.' => [0b000, 0b000, 0b000, 0b000, 0b010],
        ':' => [0b000, 0b010, 0b000, 0b010, 0b000],
        '/' => [0b001, 0b001, 0b010, 0b100, 0b100],
        'A' | 'a' => [0b010, 0b101, 0b111, 0b101, 0b101],
        'B' | 'b' => [0b110, 0b101, 0b110, 0b101, 0b110],
        'C' | 'c' => [0b111, 0b100, 0b100, 0b100, 0b111],
        'D' | 'd' => [0b110, 0b101, 0b101, 0b101, 0b110],
        'E' | 'e' => [0b111, 0b100, 0b110, 0b100, 0b111],
        'F' | 'f' => [0b111, 0b100, 0b110, 0b100, 0b100],
        'G' | 'g' => [0b111, 0b100, 0b101, 0b101, 0b111],
        'H' | 'h' => [0b101, 0b101, 0b111, 0b101, 0b101],
        'I' | 'i' => [0b111, 0b010, 0b010, 0b010, 0b111],
        'K' | 'k' => [0b101, 0b101, 0b110, 0b101, 0b101],
        'L' | 'l' => [0b100, 0b100, 0b100, 0b100, 0b111],
        'm' | 'M' => [0b000, 0b101, 0b111, 0b101, 0b101],
        'N' | 'n' => [0b110, 0b101, 0b101, 0b101, 0b101],
        'O' | 'o' => [0b111, 0b101, 0b101, 0b101, 0b111],
        'P' | 'p' => [0b111, 0b101, 0b111, 0b100, 0b100],
        'R' | 'r' => [0b110, 0b101, 0b110, 0b101, 0b101],
        'S' | 's' => [0b111, 0b100, 0b111, 0b001, 0b111],
        'T' | 't' => [0b111, 0b010, 0b010, 0b010, 0b010],
        'U' | 'u' => [0b101, 0b101, 0b101, 0b101, 0b111],
        'V' | 'v' => [0b101, 0b101, 0b101, 0b101, 0b010],
        'W' | 'w' => [0b101, 0b101, 0b111, 0b111, 0b101],
        'X' | 'x' => [0b101, 0b101, 0b010, 0b101, 0b101],
        'Y' | 'y' => [0b101, 0b101, 0b010, 0b010, 0b010],
        'Z' | 'z' => [0b111, 0b001, 0b010, 0b100, 0b111],
        ' ' => return,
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

fn draw_label(rgb: &mut [u8], w: usize, h: usize, mut x: i32, y: i32, text: &str, color: [u8; 3]) {
    for ch in text.chars() {
        draw_digit(rgb, w, h, x, y, ch, color);
        x += 4;
    }
}

fn draw_thick_line(
    rgb: &mut [u8],
    w: usize,
    h: usize,
    x0: i32,
    y0: i32,
    x1: i32,
    y1: i32,
    color: [u8; 3],
    thickness: i32,
) {
    let dx = (x1 - x0).abs();
    let dy = (y1 - y0).abs();
    let steps = dx.max(dy).max(1);
    let r = (thickness / 2).max(0);
    for s in 0..=steps {
        let t = s as f32 / steps as f32;
        let x = (x0 as f32 + (x1 - x0) as f32 * t).round() as i32;
        let y = (y0 as f32 + (y1 - y0) as f32 * t).round() as i32;
        for oy in -r..=r {
            for ox in -r..=r {
                blend_px(rgb, w, h, x + ox, y + oy, color, 0.95);
            }
        }
    }
}

#[derive(Clone, Debug, Default)]
pub struct ObserverOverlaySpec {
    /// `[origin, +X_tip, +Y_tip, +Z_tip]` in normalized `0..1000` image coordinates.
    pub axes_norm1000: Option<[(f32, f32); 4]>,
    /// Active arm TCP projected into observer camera in normalized `0..1000` image coordinates.
    pub tcp_norm1000: Option<(f32, f32)>,
    /// Optional center D405 live depth readout in millimeters (`D=142mm`) drawn near the grasp center.
    pub center_depth_mm: Option<u32>,
}

/// Draw Phase-2 third-person observer 3D `base_link` RGB axes (+X red, +Y green, +Z blue)
/// and projected active-arm TCP crosshair directly onto the observer wrist image.
pub fn draw_observer_overlay(rgb: &mut [u8], w: usize, h: usize, spec: &ObserverOverlaySpec) {
    let to_px = |u_n: f32, v_n: f32| -> (i32, i32) {
        (
            ((u_n / 1000.0) * w as f32).round() as i32,
            ((v_n / 1000.0) * h as f32).round() as i32,
        )
    };
    if let Some([orig, x_tip, y_tip, z_tip]) = spec.axes_norm1000 {
        let (ox, oy) = to_px(orig.0, orig.1);
        let (xx, xy) = to_px(x_tip.0, x_tip.1);
        let (yx, yy) = to_px(y_tip.0, y_tip.1);
        let (zx, zy) = to_px(z_tip.0, z_tip.1);
        // Subtle dark circular backdrop behind compass for high contrast against cluttered scenes
        let rad = ((w.min(h) as f32 * 0.13).round() as i32).clamp(24, 56);
        for dy in -rad..=rad {
            for dx in -rad..=rad {
                if dx * dx + dy * dy <= rad * rad {
                    blend_px(rgb, w, h, ox + dx, oy + dy, [12, 16, 22], 0.55);
                }
            }
        }
        draw_thick_line(rgb, w, h, ox, oy, xx, xy, [255, 70, 70], 2);
        draw_thick_line(rgb, w, h, ox, oy, yx, yy, [70, 255, 95], 2);
        draw_thick_line(rgb, w, h, ox, oy, zx, zy, [80, 175, 255], 2);
        draw_label(rgb, w, h, (xx + 3).clamp(2, w as i32 - 12), (xy - 3).clamp(2, h as i32 - 8), "+X", [255, 100, 100]);
        draw_label(rgb, w, h, (yx + 3).clamp(2, w as i32 - 12), (yy - 3).clamp(2, h as i32 - 8), "+Y", [95, 255, 115]);
        draw_label(rgb, w, h, (zx + 3).clamp(2, w as i32 - 12), (zy - 3).clamp(2, h as i32 - 8), "+Z", [110, 200, 255]);
    }
    if let Some((tu, tv)) = spec.tcp_norm1000 {
        if (0.0..=1000.0).contains(&tu) && (0.0..=1000.0).contains(&tv) {
            let (tx, ty) = to_px(tu, tv);
            let arm = ((w.min(h) as f32 * 0.045).round() as i32).clamp(10, 24);
            let cyan = [0, 255, 255];
            let dark = [0, 0, 0];
            // Outer diamond + crosshair for unmistakable active-arm TCP anchor
            draw_thick_line(rgb, w, h, tx - arm, ty, tx + arm, ty, dark, 3);
            draw_thick_line(rgb, w, h, tx, ty - arm, tx, ty + arm, dark, 3);
            draw_thick_line(rgb, w, h, tx - arm, ty, tx + arm, ty, cyan, 1);
            draw_thick_line(rgb, w, h, tx, ty - arm, tx, ty + arm, cyan, 1);
            draw_label(
                rgb,
                w,
                h,
                (tx + 6).clamp(2, w as i32 - 16),
                (ty - 9).clamp(2, h as i32 - 8),
                "TCP",
                cyan,
            );
        }
    }
    if let Some(d_mm) = spec.center_depth_mm {
        draw_wrist_center_depth_badge(rgb, w, h, d_mm);
    }
}

/// Draw a compact live center-reticle D405 depth badge (`D=142mm`) on wrist frames so both
/// VLM and human operators can read physical range directly inside the image.
pub fn draw_wrist_center_depth_badge(rgb: &mut [u8], w: usize, h: usize, depth_mm: u32) {
    let text = format!("D={depth_mm}mm");
    let bx = ((w as f32 * 0.50).round() as i32 + 8).clamp(4, (w as i32 - 44).max(4));
    let by = ((h as f32 * 0.45).round() as i32 - 12).clamp(14, (h as i32 - 12).max(14));
    let pill_w = (text.len() as i32) * 4 + 6;
    let pill_h = 9;
    for dy in 0..pill_h {
        for dx in 0..pill_w {
            blend_px(rgb, w, h, bx - 3 + dx, by - 2 + dy, [10, 18, 28], 0.78);
        }
    }
    draw_label(rgb, w, h, bx, by, &text, [120, 255, 160]);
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

pub fn prepare_llm_crop_zoom(
    jpeg: &[u8],
    x0_frac: f32,
    y0_frac: f32,
    x1_frac: f32,
    y1_frac: f32,
    max_width: usize,
    coord_grid: bool,
    quality: u8,
) -> (Vec<u8>, usize, usize) {
    // Decode at full resolution (or high enough resolution) before cropping so the zoomed ROI stays crisp
    let decode_target = if max_width > 0 {
        (max_width as f32 / (x1_frac - x0_frac).clamp(0.2, 1.0)).ceil() as usize
    } else {
        1920
    };
    let Some((rgb, w, h)) = decode_jpeg_rgb_scaled(jpeg, decode_target.clamp(640, 1920)) else {
        let (dw, dh) = jpeg_dimensions(jpeg).unwrap_or((0, 0));
        return (jpeg.to_vec(), dw as usize, dh as usize);
    };
    let x0 = ((w as f32 * x0_frac.clamp(0.0, 0.9)).round() as usize).min(w.saturating_sub(2));
    let y0 = ((h as f32 * y0_frac.clamp(0.0, 0.9)).round() as usize).min(h.saturating_sub(2));
    let x1 = ((w as f32 * x1_frac.clamp(0.1, 1.0)).round() as usize).clamp(x0 + 2, w);
    let y1 = ((h as f32 * y1_frac.clamp(0.1, 1.0)).round() as usize).clamp(y0 + 2, h);
    let cw = x1 - x0;
    let ch = y1 - y0;
    let mut cropped = vec![0u8; cw * ch * 3];
    for row in 0..ch {
        let src_start = ((y0 + row) * w + x0) * 3;
        let dst_start = row * cw * 3;
        cropped[dst_start..dst_start + cw * 3]
            .copy_from_slice(&rgb[src_start..src_start + cw * 3]);
    }
    let (mut out_rgb, out_w, out_h) = if max_width > 0 && cw != max_width {
        let nh = ((ch as f32 * max_width as f32 / cw as f32).round() as usize).max(1);
        (resize_rgb_bilinear(&cropped, cw, ch, max_width, nh), max_width, nh)
    } else {
        (cropped, cw, ch)
    };
    if coord_grid {
        draw_norm1000_grid(&mut out_rgb, out_w, out_h);
    }
    let enc = encode_jpeg_rgb(&out_rgb, out_w, out_h, quality);
    if enc.is_empty() {
        (jpeg.to_vec(), out_w, out_h)
    } else {
        (enc, out_w, out_h)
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
    prepare_llm_frame_with_overlay(jpeg, max_width, rotate_180, coord_grid, wrist_reticle, None, quality)
}

pub fn prepare_llm_frame_with_overlay(
    jpeg: &[u8],
    max_width: usize,
    rotate_180: bool,
    coord_grid: bool,
    wrist_reticle: bool,
    observer_overlay: Option<&ObserverOverlaySpec>,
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
    if let Some(ov) = observer_overlay {
        draw_observer_overlay(&mut rgb, w, h, ov);
    }
    let enc = encode_jpeg_rgb(&rgb, w, h, quality);
    if enc.is_empty() {
        (jpeg.to_vec(), w, h)
    } else {
        (enc, w, h)
    }
}

/// Draw a dark translucent badge pill with crisp 3x5 text at `(x, y)` (top-left).
fn draw_badge_pill(rgb: &mut [u8], w: usize, h: usize, x: i32, y: i32, text: &str, color: [u8; 3]) {
    if text.is_empty() {
        return;
    }
    let pill_w = (text.len() as i32) * 4 + 6;
    let pill_h = 9;
    for dy in 0..pill_h {
        for dx in 0..pill_w {
            blend_px(rgb, w, h, x + dx, y + dy, [10, 14, 22], 0.78);
        }
    }
    draw_label(rgb, w, h, x + 3, y + 2, text, color);
}

/// Center-crop or top-biased-crop an RGB buffer to match `dst_w / dst_h` aspect ratio, then resize
/// to exact `(dst_w, dst_h)` without stretching.
fn fit_cover_rgb(
    src: &[u8],
    sw: usize,
    sh: usize,
    dst_w: usize,
    dst_h: usize,
    vertical_bias: f32, // 0.0 = keep top, 0.5 = center, 1.0 = keep bottom
) -> Vec<u8> {
    if sw == 0 || sh == 0 || dst_w == 0 || dst_h == 0 || src.len() < sw * sh * 3 {
        return vec![18u8; dst_w * dst_h * 3];
    }
    let target_aspect = dst_w as f32 / dst_h as f32;
    let src_aspect = sw as f32 / sh as f32;
    let (cx, cy, cw, ch) = if (src_aspect - target_aspect).abs() < 0.02 {
        (0, 0, sw, sh)
    } else if src_aspect > target_aspect {
        // Source is wider: crop horizontally around center
        let cw = ((sh as f32 * target_aspect).round() as usize).clamp(1, sw);
        let cx = (sw - cw) / 2;
        (cx, 0, cw, sh)
    } else {
        // Source is taller: crop vertically using vertical_bias (0.0=top, 0.5=center)
        let ch = ((sw as f32 / target_aspect).round() as usize).clamp(1, sh);
        let max_y = sh.saturating_sub(ch);
        let cy = ((max_y as f32 * vertical_bias.clamp(0.0, 1.0)).round() as usize).min(max_y);
        (0, cy, sw, ch)
    };

    if cx == 0 && cy == 0 && cw == sw && ch == sh {
        return if sw == dst_w && sh == dst_h {
            src[..sw * sh * 3].to_vec()
        } else {
            resize_rgb_bilinear(src, sw, sh, dst_w, dst_h)
        };
    }

    let mut cropped = vec![0u8; cw * ch * 3];
    for row in 0..ch {
        let s_off = ((cy + row) * sw + cx) * 3;
        let d_off = row * cw * 3;
        cropped[d_off..d_off + cw * 3].copy_from_slice(&src[s_off..s_off + cw * 3]);
    }
    if cw == dst_w && ch == dst_h {
        cropped
    } else {
        resize_rgb_bilinear(&cropped, cw, ch, dst_w, dst_h)
    }
}

fn blit_rgb(
    canvas: &mut [u8],
    cw: usize,
    ch: usize,
    tile: &[u8],
    tw: usize,
    th: usize,
    dst_x: usize,
    dst_y: usize,
) {
    let copy_w = tw.min(cw.saturating_sub(dst_x));
    let copy_h = th.min(ch.saturating_sub(dst_y));
    for row in 0..copy_h {
        let s_off = row * tw * 3;
        let d_off = ((dst_y + row) * cw + dst_x) * 3;
        canvas[d_off..d_off + copy_w * 3].copy_from_slice(&tile[s_off..s_off + copy_w * 3]);
    }
}

/// Input specification for the asymmetric T-shaped 3-view composite (`HEAD` top + `L-WRIST` / `R-WRIST` bottom).
pub struct TMosaicInput<'a> {
    pub head_jpeg: Option<&'a [u8]>,
    pub head_tag: &'a str,
    /// Vertical crop bias for head camera: `0.15` for downward `rgbd_rgb` (crops lower chest bezel), `0.5` for horizontal `front_center`.
    pub head_vertical_bias: f32,
    pub wrist_left_jpeg: Option<&'a [u8]>,
    pub wrist_right_jpeg: Option<&'a [u8]>,
    pub target_w: usize,
    pub target_h: usize,
    pub quality: u8,
}

/// Compose a single JPEG of exact `(target_w, target_h)` matching `video-agent-gateway` profiles
/// (`384x288`, `512x384`, `640x480`) for zero-copy `/dev/shm` ingestion:
/// - Top band (full width): Head middle eye (`384x180` / `512x240` / `640x300`)
/// - Bottom-left & bottom-right (exact 16:9): Left & Right wrist D405 (`192x108` / `256x144` / `320x180`)
pub fn compose_t_mosaic_3cam_jpeg(input: &TMosaicInput<'_>) -> (Vec<u8>, usize, usize) {
    let cw = input.target_w.clamp(192, 1280);
    let ch = input.target_h.clamp(144, 960);
    let wrist_w = cw / 2;
    // Exact 16:9 wrist tile height: 192->108, 256->144, 320->180
    let wrist_h = ((wrist_w * 9) / 16).min(ch / 2).max(16);
    let head_h = ch.saturating_sub(wrist_h).max(16);

    let mut canvas = vec![16u8; cw * ch * 3];

    // 1) Top: Head middle eye
    if let Some(hj) = input.head_jpeg {
        if let Some((rgb, sw, sh)) = decode_jpeg_rgb_scaled(hj, cw) {
            let tile = fit_cover_rgb(&rgb, sw, sh, cw, head_h, input.head_vertical_bias);
            blit_rgb(&mut canvas, cw, ch, &tile, cw, head_h, 0, 0);
            draw_badge_pill(&mut canvas, cw, ch, 4, 4, input.head_tag, [120, 240, 255]);
        } else {
            draw_badge_pill(&mut canvas, cw, ch, 4, 4, "HEAD-ERR", [255, 110, 110]);
        }
    } else {
        draw_badge_pill(&mut canvas, cw, ch, 4, 4, "HEAD-OFFLINE", [255, 110, 110]);
    }

    // 2) Bottom-left: Left wrist D405
    if let Some(lj) = input.wrist_left_jpeg {
        if let Some((rgb, sw, sh)) = decode_jpeg_rgb_scaled(lj, wrist_w) {
            let tile = fit_cover_rgb(&rgb, sw, sh, wrist_w, wrist_h, 0.5);
            blit_rgb(&mut canvas, cw, ch, &tile, wrist_w, wrist_h, 0, head_h);
            draw_badge_pill(
                &mut canvas,
                cw,
                ch,
                4,
                head_h as i32 + 4,
                "L-WRIST",
                [140, 255, 150],
            );
        } else {
            draw_badge_pill(
                &mut canvas,
                cw,
                ch,
                4,
                head_h as i32 + 4,
                "WL-ERR",
                [255, 110, 110],
            );
        }
    } else {
        draw_badge_pill(
            &mut canvas,
            cw,
            ch,
            4,
            head_h as i32 + 4,
            "WL-OFFLINE",
            [255, 180, 90],
        );
    }

    // 3) Bottom-right: Right wrist D405
    let rx = wrist_w;
    let rw = cw.saturating_sub(wrist_w);
    if let Some(rj) = input.wrist_right_jpeg {
        if let Some((rgb, sw, sh)) = decode_jpeg_rgb_scaled(rj, rw) {
            let tile = fit_cover_rgb(&rgb, sw, sh, rw, wrist_h, 0.5);
            blit_rgb(&mut canvas, cw, ch, &tile, rw, wrist_h, rx, head_h);
            draw_badge_pill(
                &mut canvas,
                cw,
                ch,
                rx as i32 + 4,
                head_h as i32 + 4,
                "R-WRIST",
                [255, 220, 110],
            );
        } else {
            draw_badge_pill(
                &mut canvas,
                cw,
                ch,
                rx as i32 + 4,
                head_h as i32 + 4,
                "WR-ERR",
                [255, 110, 110],
            );
        }
    } else {
        draw_badge_pill(
            &mut canvas,
            cw,
            ch,
            rx as i32 + 4,
            head_h as i32 + 4,
            "WR-OFFLINE",
            [255, 180, 90],
        );
    }

    // Crisp 2px dark divider lines separating top/bottom and left/right wrist panels
    let divider = [28u8, 34, 44];
    for x in 0..cw {
        for dy in 0..2 {
            let y = head_h.saturating_sub(1) + dy;
            if y < ch {
                let i = (y * cw + x) * 3;
                canvas[i..i + 3].copy_from_slice(&divider);
            }
        }
    }
    for y in head_h..ch {
        for dx in 0..2 {
            let x = wrist_w.saturating_sub(1) + dx;
            if x < cw {
                let i = (y * cw + x) * 3;
                canvas[i..i + 3].copy_from_slice(&divider);
            }
        }
    }

    let enc = encode_jpeg_rgb(&canvas, cw, ch, input.quality);
    (enc, cw, ch)
}

/// Resize (letterbox/preserve full FOV) a single camera frame to exact `(target_w, target_h)` for
/// zero-copy gateway ingestion, optionally applying an ROI crop and `0..1000` coordinate grid.
pub fn prepare_exact_single_jpeg(
    jpeg: &[u8],
    crop_roi: Option<(f32, f32, f32, f32)>,
    target_w: usize,
    target_h: usize,
    coord_grid: bool,
    tag: Option<&str>,
    quality: u8,
) -> (Vec<u8>, usize, usize) {
    let cw = target_w.clamp(192, 1280);
    let ch = target_h.clamp(144, 960);
    let decode_w = if let Some((x0, _, x1, _)) = crop_roi {
        ((cw as f32 / (x1 - x0).clamp(0.2, 1.0)).ceil() as usize).clamp(cw, 1920)
    } else {
        cw
    };
    let Some((rgb, sw, sh)) = decode_jpeg_rgb_scaled(jpeg, decode_w) else {
        let (dw, dh) = jpeg_dimensions(jpeg).unwrap_or((0, 0));
        return (jpeg.to_vec(), dw as usize, dh as usize);
    };
    let (src_rgb, src_w, src_h) = if let Some((x0f, y0f, x1f, y1f)) = crop_roi {
        let x0 = ((sw as f32 * x0f.clamp(0.0, 0.9)).round() as usize).min(sw.saturating_sub(2));
        let y0 = ((sh as f32 * y0f.clamp(0.0, 0.9)).round() as usize).min(sh.saturating_sub(2));
        let x1 = ((sw as f32 * x1f.clamp(0.1, 1.0)).round() as usize).clamp(x0 + 2, sw);
        let y1 = ((sh as f32 * y1f.clamp(0.1, 1.0)).round() as usize).clamp(y0 + 2, sh);
        let rw = x1 - x0;
        let rh = y1 - y0;
        let mut cropped = vec![0u8; rw * rh * 3];
        for row in 0..rh {
            let s_off = ((y0 + row) * sw + x0) * 3;
            let d_off = row * rw * 3;
            cropped[d_off..d_off + rw * 3].copy_from_slice(&rgb[s_off..s_off + rw * 3]);
        }
        (cropped, rw, rh)
    } else {
        (rgb, sw, sh)
    };

    // Preserve full FOV inside exact (cw, ch) via direct bilinear resize so norm1000 coordinates
    // map 1:1 to the camera's full sensor image without cropping edges.
    let mut out_rgb = if src_w == cw && src_h == ch {
        src_rgb
    } else {
        resize_rgb_bilinear(&src_rgb, src_w, src_h, cw, ch)
    };
    if coord_grid {
        draw_norm1000_grid(&mut out_rgb, cw, ch);
    }
    if let Some(t) = tag.filter(|s| !s.is_empty()) {
        draw_badge_pill(&mut out_rgb, cw, ch, 4, 4, t, [120, 240, 255]);
    }
    let enc = encode_jpeg_rgb(&out_rgb, cw, ch, quality);
    if enc.is_empty() {
        (jpeg.to_vec(), cw, ch)
    } else {
        (enc, cw, ch)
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
    fn crop_zoom_produces_valid_resized_jpeg() {
        let (w, h) = (160, 120);
        let mut rgb = vec![0u8; w * h * 3];
        for y in 0..h {
            for x in 0..w {
                let idx = (y * w + x) * 3;
                rgb[idx] = (x % 255) as u8;
                rgb[idx + 1] = (y % 255) as u8;
                rgb[idx + 2] = 128;
            }
        }
        let jpg = encode_jpeg_rgb(&rgb, w, h, 85);
        let (zoomed, zw, zh) = prepare_llm_crop_zoom(&jpg, 0.25, 0.35, 0.90, 1.0, 128, true, 82);
        assert!(!zoomed.is_empty());
        assert_eq!(zw, 128);
        assert!(zh > 60 && zh < 120);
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

    #[test]
    fn observer_overlay_renders_valid_jpeg_with_axes_and_tcp() {
        let (w, h) = (160, 120);
        let rgb = vec![60u8; w * h * 3];
        let jpg = encode_jpeg_rgb(&rgb, w, h, 85);
        let spec = ObserverOverlaySpec {
            axes_norm1000: Some([(850.0, 820.0), (930.0, 820.0), (850.0, 740.0), (810.0, 870.0)]),
            tcp_norm1000: Some((480.0, 420.0)),
            center_depth_mm: None,
        };
        let (out, ow, oh) =
            prepare_llm_frame_with_overlay(&jpg, 160, false, true, false, Some(&spec), 82);
        assert_eq!((ow, oh), (160, 120));
        assert_eq!(jpeg_dimensions(&out), Some((160, 120)));
    }

    #[test]
    fn t_mosaic_3cam_matches_exact_gateway_profiles_and_handles_missing_wrist() {
        let make_jpg = |w: usize, h: usize, color: [u8; 3]| -> Vec<u8> {
            let mut rgb = vec![0u8; w * h * 3];
            for px in rgb.chunks_exact_mut(3) {
                px.copy_from_slice(&color);
            }
            encode_jpeg_rgb(&rgb, w, h, 82)
        };
        let head = make_jpg(160, 120, [40, 160, 220]);
        let wl = make_jpg(160, 90, [50, 210, 90]);
        let wr = make_jpg(160, 90, [220, 160, 40]);

        for (tw, th) in [(384, 288), (512, 384), (640, 480)] {
            let (out, ow, oh) = compose_t_mosaic_3cam_jpeg(&TMosaicInput {
                head_jpeg: Some(&head),
                head_tag: "HEAD-F",
                head_vertical_bias: 0.5,
                wrist_left_jpeg: Some(&wl),
                wrist_right_jpeg: if tw == 512 { Some(&wr) } else { None },
                target_w: tw,
                target_h: th,
                quality: 80,
            });
            assert!(!out.is_empty());
            assert_eq!((ow, oh), (tw, th));
            assert_eq!(jpeg_dimensions(&out), Some((tw as u32, th as u32)));
        }

        let (single, sw, sh) = prepare_exact_single_jpeg(
            &head,
            None,
            640,
            480,
            true,
            Some("RGBD"),
            82,
        );
        assert_eq!((sw, sh), (640, 480));
        assert_eq!(jpeg_dimensions(&single), Some((640, 480)));
    }
}
