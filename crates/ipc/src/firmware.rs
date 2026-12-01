//! Firmware loading. The emulator ships without any Ford / Visteon data: you supply the two VBF files of the
//! cluster software (application "main" at 0x5000 and external "flash" at 0x30000000), the EEPROM images are
//! derived from the application image itself (the firmware's own factory defaults).
use std::path::{Path, PathBuf};

const MAIN_ADDR: u32 = 0x0000_5000;
const FLASH_ADDR: u32 = 0x3000_0000;
/// factory-default NVM content = initial values of the RAM shadow (.data image in the application): EE 0x000..0x65F and EE 0x708..0x7FF
const ROM_DEF_A: usize = 0xC1D60;
const ROM_DEF_B: usize = 0xC23C4;
const EE_SIZE: usize = 2048;
const CSUM_LEN: usize = 0x114;
const CSUM_POS: usize = 0x008;
/// bytes the firmware itself rewrites during its first boot (runtime state): ee, value
const FIRST_BOOT: [(usize, u8); 5] = [(0x718, 0x00), (0x73C, 0x00), (0x742, 0x00), (0x748, 0x00), (0x788, 0xD0)];

#[derive(Clone)]
pub struct Firmware {
    /// application image, loaded at 0x00005000
    pub main: Vec<u8>,
    /// external flash image, loaded at 0x30000000
    pub flash: Vec<u8>,
}

/// Parse a VBF file: ASCII header ending in `file_checksum = 0x...; }` followed by blocks `addr(4,BE) len(4,BE) data crc16(2,BE)`.
pub fn parse_vbf(raw: &[u8]) -> Result<Vec<(u32, Vec<u8>)>, String> {
    let key = b"file_checksum";
    let k = raw.windows(key.len()).position(|w| w == key).ok_or("not a VBF file (no file_checksum in header)")?;
    let mut pos = raw[k..].iter().position(|&b| b == b'}').map(|p| k + p + 1).ok_or("VBF header not terminated")?;
    let mut blocks = vec![];
    while pos + 8 <= raw.len() {
        let addr = u32::from_be_bytes(raw[pos..pos + 4].try_into().unwrap());
        let len = u32::from_be_bytes(raw[pos + 4..pos + 8].try_into().unwrap()) as usize;
        if pos + 10 + len > raw.len() {
            return Err("truncated VBF block".into());
        }
        blocks.push((addr, raw[pos + 8..pos + 8 + len].to_vec()));
        pos += 10 + len;
    }
    Ok(blocks)
}

fn block_at(blocks: Vec<(u32, Vec<u8>)>, addr: u32, what: &str) -> Result<Vec<u8>, String> {
    blocks.into_iter().find(|b| b.0 == addr).map(|b| b.1).ok_or_else(|| format!("{what}: no block at 0x{addr:08X}"))
}

impl Firmware {
    /// From the two VBF files (application and flash).
    pub fn from_vbf(main_vbf: &Path, flash_vbf: &Path) -> Result<Self, String> {
        let rd = |p: &Path| std::fs::read(p).map_err(|e| format!("{}: {e}", p.display()));
        let main = block_at(parse_vbf(&rd(main_vbf)?)?, MAIN_ADDR, &main_vbf.display().to_string())?;
        let flash = block_at(parse_vbf(&rd(flash_vbf)?)?, FLASH_ADDR, &flash_vbf.display().to_string())?;
        if main.len() > 0xFB000 || main.len() < 0xD0000 || flash.len() > 0x20_0000 {
            return Err("unexpected image sizes (is this the Convers+ IPC firmware?)".into());
        }
        Ok(Firmware { main, flash })
    }

    /// From a directory that holds the two VBF files (names containing "main" and "flash", extension .vbf).
    pub fn from_dir(dir: &Path) -> Result<Self, String> {
        let mut main = None;
        let mut flash = None;
        for e in std::fs::read_dir(dir).map_err(|e| format!("{}: {e}", dir.display()))?.flatten() {
            let n = e.file_name().to_string_lossy().to_lowercase();
            if n.ends_with(".vbf") {
                if n.contains("main") { main = Some(e.path()); } else if n.contains("flash") { flash = Some(e.path()); }
            }
        }
        match (main, flash) {
            (Some(m), Some(f)) => Self::from_vbf(&m, &f),
            _ => Err(format!("{}: need two .vbf files, one with \"main\" and one with \"flash\" in the name", dir.display())),
        }
    }

    /// Find the firmware: an explicit directory, else `$CONVERS_FIRMWARE`, else a `firmware/` folder in the current
    /// directory, in a parent of it, or next to the executable.
    pub fn locate(explicit: Option<&Path>) -> Result<Self, String> {
        if let Some(d) = explicit {
            return Self::from_dir(d);
        }
        if let Some(d) = std::env::var_os("CONVERS_FIRMWARE") {
            return Self::from_dir(Path::new(&d));
        }
        let mut starts: Vec<PathBuf> = vec![];
        if let Ok(c) = std::env::current_dir() { starts.push(c); }
        if let Ok(e) = std::env::current_exe() { if let Some(p) = e.parent() { starts.push(p.to_path_buf()); } }
        for s in starts {
            let mut p = Some(s);
            while let Some(d) = p {
                let f = d.join("firmware");
                if f.is_dir() {
                    if let Ok(fw) = Self::from_dir(&f) {
                        return Ok(fw);
                    }
                }
                p = d.parent().map(|x| x.to_path_buf());
            }
        }
        Err("firmware not found: put the two .vbf files in a `firmware/` folder, or set CONVERS_FIRMWARE / pass --firmware <dir>".into())
    }

    /// The firmware's own factory-default EEPROM image (2048 bytes, header checksum fixed), including the bytes the
    /// firmware rewrites on its first boot, so that a boot performs no repair writes.
    pub fn default_eeprom(&self) -> Vec<u8> {
        let mut img = vec![0xFFu8; EE_SIZE];
        let a = ROM_DEF_A - MAIN_ADDR as usize;
        let b = ROM_DEF_B - MAIN_ADDR as usize;
        img[0..0x660].copy_from_slice(&self.main[a..a + 0x660]);
        img[0x708..0x800].copy_from_slice(&self.main[b..b + 0xF8]);
        for (ee, v) in FIRST_BOOT {
            img[ee] = v;
        }
        fix_checksum(&mut img);
        img
    }

    /// Default image with the gateway enabled (EE 0x163 = 2): FlexCAN_A (MS-CAN) is serviced, needed for radio / multimedia.
    pub fn gateway_eeprom(&self) -> Vec<u8> {
        let mut img = self.default_eeprom();
        img[0x163] = 2;
        img
    }

    /// EEPROM selector used by the GUI and tools: `None` / "" / "default" = factory default, "gateway" = gateway image, otherwise a file path.
    pub fn eeprom(&self, sel: Option<&Path>) -> std::io::Result<Vec<u8>> {
        match sel.map(|p| p.to_string_lossy().to_string()) {
            None => Ok(self.default_eeprom()),
            Some(s) if s.is_empty() || s == "default" => Ok(self.default_eeprom()),
            Some(s) if s == "gateway" => Ok(self.gateway_eeprom()),
            Some(s) => std::fs::read(s),
        }
    }
}

fn csum(img: &[u8]) -> u16 {
    img[..CSUM_LEN].chunks(2).fold(0u16, |s, w| s.wrapping_add(u16::from_be_bytes([w[0], w[1]])))
}

/// make the 16-bit word sum of EE 0x000..0x113 zero by setting the checksum word at EE 0x008
pub fn fix_checksum(img: &mut [u8]) {
    img[CSUM_POS] = 0;
    img[CSUM_POS + 1] = 0;
    let s = csum(img);
    img[CSUM_POS..CSUM_POS + 2].copy_from_slice(&0u16.wrapping_sub(s).to_be_bytes());
    debug_assert_eq!(csum(img), 0);
}
