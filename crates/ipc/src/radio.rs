//! Emulated multimedia unit ("radio") on bus A.
//!
//! What was reverse engineered (section "Radio"):
//! * signal frames: RX 0x1E6 (source/status), 0x1E9 (8-char station name), 0x2D5 (band, frequency), 0x2D8 B2[7:4] (display type), 0x2DC B0[4:0] (preset number);
//! * the cluster requests a station list with TX 0x1F1 (B2[7:5] = band 1..6, B2[4:0] = number of entries, B3 = first entry);
//! * the radio answers with an ISO-TP message on RX 0x4C1 (flow control from the cluster on 0x4C9, block size 8, STmin 40 ms):
//!   `3C 03 00 01 08 N (idx name\0)*`.  Every CAN frame of the transfer **must be padded to 8 bytes**, otherwise the cluster silently drops the last consecutive frame.
//! * CD source (section "CD"): RX 0x1E6 B3 = 0x18 (+B2 = 0x04, RX 0x4D0 B1[7:6] = 2) makes the cluster show the CD pages; in the "Loading data" state it
//!   requests content with TX 0x1F3 (`B0[5:1]` = max name length, B1 = tag, B2[7:3] = entries per page, B4:B5[7:6] = first entry) and shows the list answered by the
//!   ISO-TP message `37 tag total<<5|n { idx_hi idx_lo name<NUL> type id32 }*` (same channel RX 0x4C1 / FC 0x4C9).
use crate::devices::CanFrame;
use crate::scenario::Feeder;

/// iPod pages selected by RX 0x2E5 (label, B1, B3): B1[4:2] = state (1 disconnected, 2 initialising, 3 connected), B1[7:5] = 4 -> "Seeking...", B3[3:0] = error text
pub const IPOD_STATES: &[(&str, u8, u8)] = &[
    ("connected (blank page)", 0x0C, 0),
    ("Disconnected", 0x04, 0),
    ("Initialising...", 0x08, 0),
    ("Seeking...", 0x8C, 0),
    ("Invalid file", 0x0C, 2),
    ("Not supported", 0x0C, 3),
    ("No files", 0x0C, 5),
    ("Read error", 0x0C, 6),
    ("No tracks", 0x0C, 8),
];

/// Phone pages (RX 0x2D0 B3[4:0] with RX 0x1E6 B3 = 0x61, RX 0x4D0 B0 = 0x60, RX 0x4D4 B0 = 1). Only "Incoming" opens the Phone page by itself; the other states are shown after an incoming call.
pub const PHONE_STATES: &[(&str, u8)] = &[
    ("none (leave the Phone page)", 0),
    ("Incoming call (Accept / Reject)", 6),
    ("Dialling", 2),
    ("Connected", 3),
    ("Conference", 13),
    ("Audio mute", 1),
    ("Phone not ready", 4),
    ("Number unobtainable", 5),
    ("Initialising connection", 8),
    ("Phone busy", 9),
    ("VR active in phone", 10),
    ("Phone in private", 12),
];

/// USB pages selected by RX 0x2E5 (label, B0, B2, B3); same structure as the iPod: B0[4:2] state, B0[7:5] flags, B3[7:4] error text
pub const USB_STATES: &[(&str, u8, u8, u8)] = &[
    ("connected (blank page)", 0x0C, 0, 0),
    ("Initialising...", 0x10, 0, 0),
    ("Seeking...", 0x8C, 0, 0),
    ("Scan", 0x0C, 0x02, 0),
    ("Read error", 0x08, 0, 0x60),
    ("No files", 0x10, 0, 0x50),
    ("No tracks", 0x10, 0, 0x80),
    ("Not supported", 0x10, 0, 0x30),
    ("Invalid file", 0x10, 0, 0x20),
];

/// BT Audio pages selected by RX 0x2EA (label, B5, B6, B7)
pub const BT_STATES: &[(&str, u8, u8, u8)] = &[
    ("connected (blank page)", 0, 0, 0),
    ("Seeking...", 0, 0x10, 0),
    ("Unsupported device", 0, 0, 0x30),
    ("Unable to play", 0, 0, 0x50),
    ("Read error", 0, 0, 0x60),
    ("No active player", 0, 0, 0x02),
];

/// CD changer pages selected by RX 0x2E2 (label, payload)
pub const CHANGER_STATES: &[(&str, [u8; 5])] = &[
    ("Scan", [0, 0, 0, 0, 0]),
    ("connected (blank page)", [0x0C, 0, 0, 0, 0]),
    ("Track (playing, no text yet)", [0x0C, 0x40, 0, 0, 0]),
    ("Seeking...", [0x0C, 0x80, 0, 0, 0]),
    ("Loading CD", [0, 0x10, 0, 0x80, 0]),
    ("CD not readable (disc 4)", [0, 0x10, 0, 0, 0x05]),
    ("Bad CD (disc 1)", [0, 0x04, 0, 0, 0x03]),
    ("Mech. Error", [0, 0x04, 0, 0, 0x11]),
    ("VIN Error", [0, 0x10, 0, 0, 0x21]),
    ("Overheated", [0, 0x10, 0, 0, 0x09]),
];

pub const BAND_NAMES: [&str; 6] = ["FM1", "FM2", "FM3", "FM-AST", "LW", "MW"];

#[derive(Clone, Debug)]
pub struct RadioState {
    /// the radio unit answers list requests and sends the station frames (needs `media` in CarState and the gateway EEPROM)
    pub enabled: bool,
    /// station names per band (index 0 = FM1 .. 5 = MW); one name per preset, shown in the list and (first 8 chars) on the station page
    pub stations: [Vec<String>; 6],
    /// currently tuned band 1..6 (the cluster's list request switches it)
    pub band: u8,
    /// currently tuned preset, 1-based
    pub preset: u8,
    /// tuned frequency in 0.1 MHz (sent in RX 0x2D5)
    pub freq_dmhz: u16,
    /// the active source is the CD player (RX 0x1E6 B3 = 0x18) instead of the radio
    pub cd_source: bool,
    /// navigation unit: destination lists (RX 0x4C0 / FC 0x4C8)
    pub nav: NavState,
    /// the active source is the CD changer (RX 0x1E6 B3 = 0x28 + RX 0x4D5 = 0x10 + RX 0x2E2): the cluster shows "Changer - CD"
    pub changer: bool,
    /// AUX-family source announced in RX 0x1E6 B3: 0 none, 1 BT Audio (0xDB), 2 iPod (0xFB), 3 voice commands (0xAC)
    pub aux: u8,
    /// radio volume 0..=31, sent with the radio source. The cluster shows "Volume N" in the left panel (where the range is shown)
    /// for about 3 s after the value changes. None = no volume frame (the cluster shows the range).
    pub volume: Option<u8>,
    /// iPod status page (index into IPOD_STATES) sent in RX 0x2E5
    pub ipod_state: u8,
    /// USB page (index into USB_STATES); the track number (`ipod_track`) and the texts are shared with the iPod
    pub usb_state: u8,
    /// BT Audio page (index into BT_STATES), RX 0x2EA
    pub bt_state: u8,
    /// CD changer page (index into CHANGER_STATES), RX 0x2E2
    pub changer_state: u8,
    /// iPod: track number shown on the playing page (0 = none); title / artist / album are taken from `cd`
    pub ipod_track: u16,
    /// phone call source (RX 0x1E6 B3 = 0x61): index into PHONE_STATES chosen in the GUI
    pub phone: bool,
    pub phone_state: u8,
    /// value of RX 0x2D0 B3 currently sent (driven by `System::service_radio`, which inserts the incoming call before other states)
    pub phone_out: u8,
    /// contact name / number shown on the Voice control page (source 0x44): ISO-TP id 0x41 `name 0A number 00` on RX 0x2B6 + RX 0x2D5 B6[2:0] = 2
    pub phone_name: String,
    pub phone_number: String,
    /// changer playing page: track number (RX 0x2E1 B4:B5) and disc code (RX 0x2E2 B1[4:3]: 0 blank, 1 "2", 2 "4", 3 "6")
    pub changer_track: u16,
    /// phone unit answers the Phone menu lists (phone book, missed / received / dialled calls): (name, number)
    pub phone_lists: bool,
    pub phone_book: Vec<(String, String)>,
    pub calls_in: Vec<(String, String)>,
    pub calls_out: Vec<(String, String)>,
    pub calls_missed: Vec<(String, String)>,
    /// iPod / USB library sizes of the three browse levels (RX 0x2E9 B0:B1, B2:B3, B4[1:0]:B5; non-zero opens the browse list level by level)
    pub ipod_counts: [u16; 3],
    /// RX 0x2E9 B4[6:2] (5 bit; part of the library position the cluster echoes in its list requests)
    pub ipod_sel: u8,
    /// entries of the iPod / USB browse list answered to TX 0x1FC
    pub ipod_list: Vec<String>,
    /// entries of the USB browse list (index = entry id)
    pub usb_list: Vec<String>,
    pub changer_disc: u8,
    pub cd: CdState,
}

/// Children of the node reached by `path` (1-based indices) in an indented tree (2 spaces or a tab per level); `path = []` gives the top level.
pub fn tree_children(lines: &[String], path: &[usize]) -> Vec<String> {
    let depth_of = |l: &String| -> usize {
        let mut w = 0;
        for c in l.chars() {
            match c {
                ' ' => w += 1,
                '\t' => w += 2,
                _ => break,
            }
        }
        w / 2
    };
    let items: Vec<(usize, String)> = lines.iter().filter(|l| !l.trim().is_empty()).map(|l| (depth_of(l), l.trim().to_string())).collect();
    let (mut lo, mut hi) = (0usize, items.len());
    for (d, &p) in path.iter().enumerate() {
        let mut n = 0;
        let mut found = None;
        for i in lo..hi {
            if items[i].0 == d {
                n += 1;
                if n == p {
                    found = Some(i);
                    break;
                }
            }
        }
        match found {
            Some(i) => {
                let mut end = i + 1;
                while end < hi && items[end].0 > d {
                    end += 1;
                }
                lo = i + 1;
                hi = end;
            }
            None => return vec![],
        }
    }
    let d = path.len();
    items[lo..hi].iter().filter(|x| x.0 == d).map(|x| x.1.clone()).collect()
}

/// default iPod library (top level = categories; two levels)
pub const DEFAULT_IPOD_TREE: &str = "Playlists
  Favourites
  Road trip
  Workout
Artists
  Linkin Park
  System of a Down
  Rammstein
  Metallica
  Queen
  Nirvana
  Muse
Albums
  Toxicity
  Hybrid Theory
  Reise, Reise
  Master of Puppets
Songs
  Aerials
  Chop Suey!
  Prison Song
  Needles
  Science
Genres
  Rock
  Metal
  Pop
Composers
  Serj Tankian
  Daron Malakian";

/// default USB file tree (three levels)
pub const DEFAULT_USB_TREE: &str = "Rock
  Toxicity
    Prison Song.mp3
    Needles.mp3
    Chop Suey!.mp3
    Aerials.mp3
    Science.mp3
    Toxicity.mp3
    Forest.mp3
  Hybrid Theory
    Papercut.mp3
    One Step Closer.mp3
    In the End.mp3
Metal
  Master of Puppets
    Battery.mp3
    Master of Puppets.mp3
    Welcome Home.mp3
  Reise, Reise
    Mein Teil.mp3
    Amerika.mp3
Pop
  Greatest Hits
    Track 01.mp3
    Track 02.mp3
Podcasts
  Episode 1.mp3
  Episode 2.mp3
Audiobooks
  Chapter 1.mp3
Various
  Mix 1.mp3
  Mix 2.mp3
  Mix 3.mp3
  Mix 4.mp3
  Mix 5.mp3
  Mix 6.mp3
  Mix 7.mp3";

/// Flattened indented tree: (name, id = 1-based position in file order, parent id (0 = top level)).
pub fn tree_nodes(lines: &[String]) -> Vec<(String, u16, u16)> {
    let mut out: Vec<(String, u16, u16)> = Vec::new();
    let mut stack: Vec<(usize, u16)> = vec![];
    for l in lines.iter().filter(|l| !l.trim().is_empty()) {
        let mut w = 0;
        for c in l.chars() {
            match c {
                ' ' => w += 1,
                '\t' => w += 2,
                _ => break,
            }
        }
        let depth = w / 2;
        while stack.last().map_or(false, |s| s.0 >= depth) {
            stack.pop();
        }
        let id = out.len() as u16 + 1;
        out.push((l.trim().to_string(), id, stack.last().map_or(0, |s| s.1)));
        stack.push((depth, id));
    }
    out
}

/// Navigation unit (in the radio): destination lists answered to the cluster's TX 0x1F1 requests (B2 = 0, B4[7:5] = 2 memory, 3 A-Z, 4 last destinations) with the ISO-TP
/// message `35 total 02 count { idx name<NUL> }*` on RX 0x4C0 / FC 0x4C8; OK on an entry sends TX 0x1F2 `0C 0E 00 FF FF 40 <entry>`.
#[derive(Clone, Debug)]
pub struct NavState {
    pub enabled: bool,
    /// destination memory, A-Z, last destinations
    pub lists: [Vec<String>; 3],
    /// last entry chosen in the cluster (list index 0..2, entry number 1-based)
    pub chosen: Option<(u8, u8)>,
    /// route guidance: the "Nav." panel on the right of the main screen (pictogram, direction, distance)
    pub guidance: bool,
    /// pictogram type (second byte of the item pair, see docs "Prowadzenie")
    pub g_type: u8,
    /// direction code (first byte of the item pair; 0x00 straight, 0x10 slight left, 0x40 left, 0x50 sharp left, 0x80 back, 0x90, 0xC0 right, 0xD0 slight right)
    pub g_dir: u8,
    /// distance to the manoeuvre: units of 10 m (flags bit0 = 0) or 100 m (bit0 = 1); 0 = no distance shown
    pub g_dist: u16,
    /// message byte 1: bit0 = unit 100 m instead of 10 m, bit1 = miles / yards instead of km / m
    pub g_flags: u8,
    /// progress bar next to the distance (message byte 4, 0..255)
    pub g_bar: u8,
    /// extra item (0, type 1) before the manoeuvre: draws a small dot above the pictogram
    pub g_marker: bool,
    /// "TMC" label under the distance (RX 0x1E6 B4[5:4] = 2)
    pub g_tmc: bool,
}

impl Default for NavState {
    fn default() -> Self {
        let v = |a: &[&str]| a.iter().map(|s| s.to_string()).collect::<Vec<_>>();
        NavState {
            enabled: false,
            lists: [v(&["Dom", "Praca", "Mama", "Dzialka", "Lotnisko"]), v(&["Bydgoszcz", "Gdansk", "Krakow", "Lodz", "Poznan", "Warszawa", "Wroclaw", "Zakopane"]), v(&["Warszawa Centrum", "Radom", "Plock"])],
            chosen: None,
            guidance: false,
            g_type: 0x0D,
            g_dir: 0x40,
            g_dist: 10,
            g_flags: 1,
            g_bar: 5,
            g_marker: false,
            g_tmc: true,
        }
    }
}

impl NavState {
    /// Guidance message the navigation sends every second on RX 0x4C0: `22 flags dist_lo dist_hi bar count { dir type }*` (cluster shows the "Nav." panel after about 10 s of it)
    pub fn guidance_message(&self) -> Vec<u8> {
        let mut m = vec![0x22, self.g_flags & 3, self.g_dist as u8, (self.g_dist >> 8) as u8, self.g_bar, if self.g_marker { 2 } else { 1 }];
        if self.g_marker {
            m.extend([0x00, 0x01]);
        }
        m.extend([self.g_dir, self.g_type]);
        m
    }

    /// `35 total 02 count { idx name<NUL> }*` for entries `first..first+n` (1-based) of list `kind` (0 memory, 1 A-Z, 2 last)
    fn list_message(&self, kind: usize, first: usize, n: usize, maxlen: usize) -> Vec<u8> {
        let names: Vec<&String> = self.lists[kind.min(2)].iter().filter(|s| !s.trim().is_empty()).collect();
        let total = names.len().min(255);
        // the cluster's ISO-TP buffer for this channel answers flow control 'overflow' above ~50 bytes: fill the page only up to that
        let mut room = 50usize - 4;
        let mut sel: Vec<(usize, &&String)> = Vec::new();
        for (i, name) in names.iter().enumerate().skip(first.saturating_sub(1)).take(n.clamp(1, 6)) {
            let need = 2 + name.bytes().filter(|b| b.is_ascii() && *b >= 0x20).take(maxlen.clamp(1, 19)).count();
            if need > room && !sel.is_empty() { break; }
            room = room.saturating_sub(need);
            sel.push((i, name));
        }
        let mut m = vec![0x35, total as u8, 0x02 + kind.min(2) as u8, sel.len() as u8];
        for (i, name) in sel {
            m.push(i as u8 + 1);
            m.extend(name.bytes().filter(|b| b.is_ascii() && *b >= 0x20).take(maxlen.clamp(1, 19)));
            m.push(0);
        }
        m
    }
}

/// CD player content answered to the cluster's requests (TX 0x1F3 = track list page, TX 0x1F0 = track selected).
#[derive(Clone, Debug)]
pub struct CdState {
    /// answer the cluster's requests automatically (off: the cluster keeps waiting / re-requesting every 5 s)
    pub auto_reply: bool,
    /// track names of the list page
    pub tracks: Vec<String>,
    /// metadata shown on the playing page; the title is the selected track unless `title` is not empty
    pub title: String,
    pub artist: String,
    pub album: String,
    /// MP3 disc (disc graphic with the MP3 label) instead of an audio CD; both show the same three lines
    pub mp3: bool,
    /// selected track (1-based) once the cluster sent TX 0x1F0; the playing page is shown (RX 0x2DA/0x2DB + text messages)
    pub playing: Option<u8>,
}

impl Default for CdState {
    fn default() -> Self {
        let t = ["Prison Song", "Needles", "Deer Dance", "Jet Pilot", "X", "Chop Suey!", "Bounce", "Forest", "ATWA", "Science", "Shimmy", "Toxicity", "Psycho", "Aerials"];
        CdState { auto_reply: true, tracks: t.iter().map(|s| s.to_string()).collect(), title: String::new(), artist: "System of a Down".into(), album: "Toxicity".into(), mp3: false, playing: None }
    }
}

impl CdState {
    fn entries(&self) -> Vec<&str> {
        self.tracks.iter().map(|s| s.as_str()).filter(|s| !s.trim().is_empty()).collect()
    }
    /// title of the track shown on the playing page
    pub fn title_of(&self, track: u8) -> String {
        if !self.title.trim().is_empty() {
            return self.title.clone();
        }
        self.entries().get((track as usize).wrapping_sub(1)).map(|s| s.to_string()).unwrap_or_default()
    }
    /// ISO-TP payload answering a TX 0x1F3 request (`tag` = request B1, `start` = first entry (0-based), `n` = entries per page, `maxlen` = longest name).
    fn list_message(&self, tag: u8, start: usize, n: usize, maxlen: usize) -> Vec<u8> {
        let ents = self.entries();
        let total = ents.len();
        let sel: Vec<(usize, &str)> = ents.iter().enumerate().skip(start).take(n.clamp(1, 6)).map(|(i, s)| (i, *s)).collect();
        let v = ((total as u16) << 5) | sel.len() as u16;
        let mut m = vec![0x37, tag, (v >> 8) as u8, v as u8];
        for (i, name) in sel {
            m.extend_from_slice(&(i as u16).to_be_bytes());
            m.extend(name.bytes().filter(|b| b.is_ascii() && *b >= 0x20).take(maxlen.clamp(1, 19)));
            m.push(0);
            m.push(1); // type: track (music note)
            m.extend_from_slice(&(i as u32 + 1).to_be_bytes());
        }
        m
    }
    /// Text messages of the playing page, in the order the cluster needs: `0C` = top line, `28` = bottom line, `08`/`27` = album, then `40` commits (redraws) the page.
    pub fn playing_messages(&self, track: u8) -> Vec<Vec<u8>> {
        let txt = |id: u8, t: &str| {
            let mut v = vec![id];
            v.extend(t.bytes().filter(|b| b.is_ascii() && *b >= 0x20).take(15));
            v.push(0);
            v
        };
        vec![txt(0x0C, &self.title_of(track)), txt(0x28, &self.artist), txt(0x08, &self.album), txt(0x27, &self.album), vec![0x40, 0x01, b' ']]
    }
}

impl Default for RadioState {
    fn default() -> Self {
        let v = |a: &[&str]| a.iter().map(|s| s.to_string()).collect::<Vec<_>>();
        RadioState {
            enabled: false,
            stations: [
                v(&["RMF FM", "Radio ZET", "Eska", "RMF MAXX", "Trojka", "Chilli ZET"]),
                v(&["Antyradio", "TOK FM", "RMF Classic", "Zlote Przeboje", "Eska Rock", "Vox FM"]),
                v(&["Radio 357", "Jedynka", "Dwojka", "Trojka", "Czworka", "PR24"]),
                v(&["RMF FM", "Radio ZET", "Eska", "RMF MAXX", "Trojka", "Chilli ZET"]),
                v(&["Polskie Radio 1"]),
                v(&["Radio Maryja", "Jedynka", "Dwojka", "Trojka"]),
            ],
            band: 1,
            preset: 1,
            freq_dmhz: 980,
            cd_source: false,
            nav: NavState::default(),
            changer: false,
            aux: 0,
            volume: None,
            ipod_state: 0,
            usb_state: 0,
            bt_state: 0,
            changer_state: 0,
            ipod_track: 0,
            phone: false,
            phone_state: 0,
            phone_out: 0,
            phone_name: "Jan Kowalski".into(),
            phone_number: "+48123456789".into(),
            changer_track: 5,
            phone_lists: true,
            phone_book: [("Jan Kowalski", "+48123456789"), ("Anna Nowak", "+48600100200"), ("Mama", "+48501234567"), ("Praca", "+48221234567"), ("Warsztat", "+48225556677"), ("Taxi", "+48919191919"), ("Dr Zielinski", "+48227778899")].iter().map(|(a, b)| (a.to_string(), b.to_string())).collect(),
            calls_in: [("Mama", "+48501234567"), ("Praca", "+48221234567"), ("", "+48700800900")].iter().map(|(a, b)| (a.to_string(), b.to_string())).collect(),
            calls_out: [("Anna Nowak", "+48600100200"), ("Taxi", "+48919191919")].iter().map(|(a, b)| (a.to_string(), b.to_string())).collect(),
            calls_missed: [("Jan Kowalski", "+48123456789"), ("", "+48555666777"), ("Anna Nowak", "+48600100200"), ("Taxi", "+48919191919"), ("Warsztat", "+48225556677"), ("Mama", "+48501234567")].iter().map(|(a, b)| (a.to_string(), b.to_string())).collect(),
            ipod_counts: [10, 20, 30],
            ipod_sel: 0,
            usb_list: DEFAULT_USB_TREE.lines().map(|s| s.to_string()).collect(),
            ipod_list: DEFAULT_IPOD_TREE.lines().map(|s| s.to_string()).collect(),
            changer_disc: 1,
            cd: CdState::default(),
        }
    }
}

impl RadioState {
    /// ISO-TP text messages of the iPod playing page (RX 0x2B7, FC 0x2BF): `46 14 11 01 title` (top line), `42 14 11 01 artist` (bottom line), `3F 14 11 01 album` (bottom line if the artist is empty).
    /// They must follow each other within ~0.5 s: the cluster clears the strings about a second after they arrived.
    pub fn ipod_messages(&self) -> Vec<Vec<u8>> {
        let txt = |id: u8, t: &str| {
            let mut v = vec![id, 0x14, 0x11, 0x01];
            v.extend(t.bytes().filter(|b| b.is_ascii() && *b >= 0x20).take(18));
            v.push(0);
            v
        };
        let tr = self.ipod_track.min(255) as u8;
        let b1 = if self.aux == 5 { 0x13 } else { 0x14 };
        let txt = |id: u8, t: &str| { let mut v = txt(id, t); v[1] = b1; v };
        vec![txt(0x46, &self.cd.title_of(tr)), txt(0x42, &self.cd.artist), txt(0x3F, &self.cd.album)]
    }

    fn names(&self) -> &Vec<String> {
        &self.stations[(self.band.clamp(1, 6) - 1) as usize]
    }
    /// name of the tuned station padded/truncated to the 8 characters of RX 0x1E9
    pub fn name8(&self) -> [u8; 8] {
        let mut out = [b' '; 8];
        let n = self.names().get(self.preset as usize - 1).cloned().unwrap_or_default();
        for (i, b) in n.bytes().take(8).enumerate() {
            out[i] = if b.is_ascii() && b >= 0x20 { b } else { b'?' };
        }
        out
    }
    /// Periodic signal frames of the radio (called from CarState::push; `cd_b0`/`cd_b1` = the CD-state bits that share RX 0x2DC B0 / 0x2D8 B1).
    /// ISO-TP message 0x51 answering TX 0x1FC (iPod / USB browse list). Request: B0:B1 = x0, B2:B3 = x1 (library sizes), B4[1:0]:B5 = x2, B4[6:2] = `sel` (category chosen one level up, 0 = top level), B7 = first entry.
    /// The library sizes are echoed (`x2 << 5 | sel`); entry ids start at `first`. Top level = the category names of `ipod_list`; below, generic items named after the chosen category.
    pub fn ipod_list_message(&self, x0: u16, x1: u16, x2: u16, sel: u8, first: u8, names: &[String]) -> Vec<u8> {
        let mut m = vec![0x51, 0x14, 0x00, 0x01, (x0 >> 8) as u8, x0 as u8, (x1 >> 8) as u8, x1 as u8];
        let w = (x2 << 5) | (sel as u16 & 0x1F);
        m.extend([(w >> 8) as u8, w as u8, (names.len() >> 8) as u8, names.len() as u8, 0, 0]);
        let mut n = 0usize;
        let start = first.max(1) as usize - 1;
        for (i, name) in names.iter().enumerate().skip(start).take(6) {
            let t: Vec<u8> = name.bytes().filter(|b| b.is_ascii() && *b >= 0x20).take(14).collect();
            if m.len() + 3 + t.len() > 60 {
                break;
            }
            m.extend([0, (i + 1) as u8]);
            m.extend(t);
            m.push(0);
            n += 1;
        }
        m[12] = n as u8;
        m
    }

    /// USB browse list answer (ISO-TP 0x3D): 6 entries `id:2 name<NUL> b u16 u16` starting at id `first` (the module needs a full page of 6 to finish loading)
    pub fn usb_list_message(&self, first: u16, entries: &[(String, u16, u8)], parent: u16) -> Vec<u8> {
        let total = entries.len() as u16;
        let mut m = vec![0x3D, 0x13, 0x01, 0x01, (parent >> 8) as u8, parent as u8, (total >> 8) as u8, total as u8, 0];
        for k in 0..6u16 {
            let idx = first + k;
            let (name, nid, ty) = entries.get(idx as usize).map(|(s, n, t)| (s.as_str(), *n, *t)).unwrap_or(("", 0, 0));
            m.extend([(idx >> 8) as u8, idx as u8]);
            m.extend(name.bytes().filter(|b| b.is_ascii() && *b >= 0x20).take(14));
            // after the name: b = entry type (0 folder with arrow, 1 song, 2 playlist, >= 3 generic file), u16 = node id (the cluster sends it back as the parent of the next level), u16
            m.extend([0, ty, (nid >> 8) as u8, nid as u8, 0, 0]);
        }
        m
    }

    /// ISO-TP message 0x3E: USB library sizes of the three levels (`3E 13 09 { type hh ll }*3`)
    pub fn usb_info_message(&self) -> Vec<u8> {
        let c = self.ipod_counts;
        vec![0x3E, 0x13, 0x09, 0, (c[0] >> 8) as u8, c[0] as u8, 1, (c[1] >> 8) as u8, c[1] as u8, 2, (c[2] >> 8) as u8, c[2] as u8]
    }

    /// ISO-TP message 0x24 answering a phone list request `0E x` (x = entry<<2 | list: 1 received, 2 dialled, 3 missed): `24 x 01 count { 4 bytes, name<NUL>, number<NUL> }`.
    /// The cluster keeps room for one record per answer, so one entry (number `x >> 2`, 0-based) is sent; `count` 0 when the list is shorter.
    pub fn phone_list_message(&self, x: u8, list: &[(String, String)]) -> Vec<u8> {
        let mut m = vec![0x24, x & 0x0F, 0x01, 0];
        let clean = |s: &str, k: usize| s.bytes().filter(|b| b.is_ascii() && *b >= 0x20).take(k).collect::<Vec<u8>>();
        if let Some((name, num)) = list.get((x >> 2) as usize) {
            m.extend([0, 1, 0, 0]);
            m.extend(clean(name, 17));
            m.push(0);
            m.extend(clean(num, 24));
            m.push(0);
            m[3] = 1;
        }
        m
    }

    /// ISO-TP message 0x41 with the contact name and number (Voice control page)
    pub fn voice_message(&self) -> Vec<u8> {
        let clean = |s: &str| s.bytes().filter(|b| b.is_ascii() && *b >= 0x20).take(28).collect::<Vec<u8>>();
        let mut m = vec![0x41];
        m.extend(clean(&self.phone_name));
        m.push(0x0A);
        m.extend(clean(&self.phone_number));
        m.push(0);
        m
    }

    /// Put the radio's frames into the feeder (source-specific part + navigation guidance overlay).
    pub fn push(&self, f: &mut Feeder, cd_b0: u8, cd_b1: u8) {
        self.push_source(f, cd_b0, cd_b1);
        if let Some(v) = self.volume {
            // volume frame: B1[7:3] = volume; the low bits must be 0 (other values are the CD / source state bits).
            // Only the radio source carries it; the cluster shows the popup when the value changes.
            if self.enabled && !self.cd_source && !self.changer && self.aux == 0 && !self.phone {
                f.set_payload(b'A', 0x2D8, &[0, (v & 0x1F) << 3, 0x10]);
            }
        }
        if self.nav.guidance {
            // guidance needs: RX 0x1E6 B4[5:4] = 2 (TMC label; the panel also works without it), RX 0x2E4 B0[7:6] = 1, RX 0x4DB value (B0[7:3]) with bits 0 and 2 set (0x28), then the 0x22 messages
            let mut p = f.get_payload(b'A', 0x1E6).unwrap_or(vec![0, 0, 0x04, 0, 0]);
            if p.len() > 4 {
                p[4] = (p[4] & !0x30) | if self.nav.g_tmc { 0x20 } else { 0 };
            }
            f.set_payload(b'A', 0x1E6, &p);
            f.set_payload(b'A', 0x2E4, &[0x40, 0, 0]);
            let mut q = f.get_payload(b'A', 0x4DB).unwrap_or(vec![0, 0]);
            q[0] |= 0x28;
            f.set_payload(b'A', 0x4DB, &q);
        }
    }

    fn push_source(&self, f: &mut Feeder, cd_b0: u8, cd_b1: u8) {
        if !self.enabled {
            return;
        }
        if self.phone_lists && !self.phone {
            // phone unit present (Phone menu lists): 4D4 / 4DB / 4DC gating frames
            f.set_payload(b'A', 0x4D4, &[0x01, 0x00]);
            f.set_payload(b'A', 0x4DB, &[0xF8, 0x00]);
            f.set_payload(b'A', 0x4DC, &[0xF8, 0x0F]);
        }
        if self.phone {
            f.set_payload(b'A', 0x1E6, &[0, 0, 0x04, 0x61, 0x00]);
            f.set_payload(b'A', 0x2D0, &[0, 0, 0, self.phone_out]);
            f.set_payload(b'A', 0x2D1, &[0, 0, 0, 0x08]);
            f.set_payload(b'A', 0x4D0, &[0x60, 0x80, 0, 0]);
            f.set_payload(b'A', 0x4D4, &[0x01, 0x00]);
            return;
        }
        if self.aux != 0 {
            let b3 = match self.aux { 1 => 0xDB, 2 => 0xFB, 4 => 0x44, 5 => 0xEB, 6 => 0x9B, _ => 0xAC };
            f.set_payload(b'A', 0x1E6, &[0, 0, 0x04, b3, 0x00]);
            // gating frames of the AUX modules (present with the bits their modules test; see docs)
            f.set_payload(b'A', 0x4DB, &[0xF8, 0x00]);
            f.set_payload(b'A', 0x4DC, &[0xF8, 0x0F]);
            f.set_payload(b'A', 0x4D4, &[0x0F, 0x00]);
            f.set_payload(b'A', 0x2E9, &[0; 8]);
            f.set_payload(b'A', 0x2EA, &[0; 8]);
            f.set_payload(b'A', 0x2E2, &[0; 5]);
            f.set_payload(b'A', 0x4D5, &[0x00]);
            f.set_payload(b'A', 0x1D6, &[0; 8]);
            if self.aux == 4 {
                // voice control page of the phone unit
                f.set_payload(b'A', 0x4D0, &[0x60, 0x80, 0, 0]);
                f.set_payload(b'A', 0x4D4, &[0x01, 0x00]);
                f.set_payload(b'A', 0x2D1, &[0; 4]);
                if !self.phone_name.trim().is_empty() {
                    // name valid: RX 0x2D5 B6[2:0] = 2
                    f.set_payload(b'A', 0x2D5, &[0, 0, 0, 0, 0, 0, 0x02]);
                }
            }
            if self.aux == 1 {
                let (_, b5, b6, b7) = BT_STATES[(self.bt_state as usize).min(BT_STATES.len() - 1)];
                f.set_payload(b'A', 0x2EA, &[0, 0, 0, 0, 0, b5, b6, b7]);
            }
            if self.aux == 5 {
                let (_, b0, b2, b3) = USB_STATES[(self.usb_state as usize).min(USB_STATES.len() - 1)];
                if self.usb_state == 0 && self.ipod_track > 0 {
                    f.set_payload(b'A', 0x2E5, &[0x4C, 0, 0, 0x10, 0, 0]);
                    f.set_payload(b'A', 0x2E8, &[0, 0, (self.ipod_track >> 8) as u8, self.ipod_track as u8, 0]);
                } else {
                    f.set_payload(b'A', 0x2E5, &[b0, 0, b2, b3, 0, 0]);
                    f.set_payload(b'A', 0x2E8, &[0; 5]);
                }
            }
            if self.aux == 2 {
                let (_, b1, b3) = IPOD_STATES[(self.ipod_state as usize).min(IPOD_STATES.len() - 1)];
                if self.ipod_state == 0 && self.ipod_track > 0 {
                    // playing page: state 3 + B1[7:5] = 2; 2E9 B6:B7 = track number
                    f.set_payload(b'A', 0x2E5, &[0, 0x4C, 0, 0x01, 0, 0]);
                    let c = self.ipod_counts;
                    f.set_payload(b'A', 0x2E9, &[(c[0] >> 8) as u8, c[0] as u8, (c[1] >> 8) as u8, c[1] as u8, ((c[2] >> 8) & 3) as u8 | ((self.ipod_sel & 0x1F) << 2), c[2] as u8, (self.ipod_track >> 8) as u8, self.ipod_track as u8]);
                } else {
                    f.set_payload(b'A', 0x2E5, &[0, b1, 0, b3, 0, 0]);
                    f.set_payload(b'A', 0x2E9, &[0; 8]);
                }
            }
            return;
        }
        if self.changer {
            f.set_payload(b'A', 0x1E6, &[0, 0, 0x04, 0x28, 0x00]);
            f.set_payload(b'A', 0x4D5, &[0x10]);
            let mut st = CHANGER_STATES[(self.changer_state as usize).min(CHANGER_STATES.len() - 1)].1;
            if self.changer_state == 2 {
                // playing page: disc number in "Changer - CD n" and "Track n"
                st[1] |= (self.changer_disc & 3) << 3;
                f.set_payload(b'A', 0x2E1, &[0, 0, 0, 0, (self.changer_track >> 8) as u8, self.changer_track as u8, 0, 0]);
            }
            f.set_payload(b'A', 0x2E2, &st);
            return;
        }
        if self.cd_source {
            // CD source: the 2D8/2DC state bits are the CD player states (CarState::cd_bits)
            f.set_payload(b'A', 0x1E6, &[0, 0, 0x04, 0x18, 0x00]);
            f.set_payload(b'A', 0x2D8, &[0, cd_b1, 0]);
            if self.cd.playing.is_some() {
                // playing page: state 3 + disc/format info (2DA: B0[7:6] = 2 (MP3-style 3-line page), B1[7:5] = 1, B3[5:4] = 2, B4[7:5] = 1); 2DB = track number / position (0 = title line)
                f.set_payload(b'A', 0x2D8, &[0, 0x02, 0]);
                f.set_payload(b'A', 0x2DC, &[0x60, 0, 0]);
                f.set_payload(b'A', 0x2DA, &[if self.cd.mp3 { 0x80 } else { 0x40 }, 0x20, 0x00, 0x20, 0x20]);
                // 2DB: B4:B5 = track number ("Track N" line), B6:B7 = number of tracks (scroll bar position)
                let (tr, tot) = (self.cd.playing.unwrap_or(0) as u16, self.cd.tracks.iter().filter(|t| !t.trim().is_empty()).count() as u16);
                f.set_payload(b'A', 0x2DB, &[0, 0, 0, 0, (tr >> 8) as u8, tr as u8, (tot >> 8) as u8, tot as u8]);
            } else {
                f.set_payload(b'A', 0x2DA, &[0; 5]);
            }
            return;
        }
        f.set_payload(b'A', 0x1E6, &[0, 0, 0x04, 0x00, 0x00]);
        let fr = self.freq_dmhz & 0x7FF;
        f.set_payload(b'A', 0x2D5, &[self.band & 7, 0, 0, 0, (fr >> 8) as u8, fr as u8, 0]);
        f.set_payload(b'A', 0x2D8, &[0, cd_b1, 0x10]);
        f.set_payload(b'A', 0x2DC, &[cd_b0 | (self.preset & 0x1F), 0, 0]);
        f.set_payload(b'A', 0x1E9, &self.name8());
    }
    /// ISO-TP payload answering a list request.
    fn list_message(&self, band: u8, first: u8, count: u8) -> Vec<u8> {
        let names = &self.stations[(band.clamp(1, 6) - 1) as usize];
        let first = first.max(1) as usize;
        let mut ents: Vec<(u8, &str)> = vec![];
        for (i, n) in names.iter().enumerate() {
            let idx = i + 1;
            if idx >= first && ents.len() < count.max(1) as usize {
                ents.push((idx as u8, n.as_str()));
            }
        }
        let mut m = vec![0x3C, 0x03, 0x00, 0x01, 0x08, ents.len() as u8];
        for (idx, n) in ents {
            m.push(idx);
            m.extend(n.bytes().filter(|b| b.is_ascii() && *b >= 0x20).take(16));
            m.push(0);
        }
        m
    }
}

/// ISO-TP sender (radio -> cluster) state.
#[derive(Clone, Debug, Default)]
pub struct RadioLink {
    /// timestamp (fIPS) of the newest cluster frame already looked at (the GUI drains `can_out`, so indices are not stable)
    last_t: u64,
    frames: Vec<[u8; 8]>,
    next: usize,
    due_ms: f64,
    waiting_fc: bool,
    fc_deadline_ms: f64,
    stmin_ms: f64,
    block: u8,
    in_block: u8,
    /// further ISO-TP messages to send one after another (the playing page needs several)
    pending: std::collections::VecDeque<(Option<(u32, u32)>, Vec<u8>)>,
    /// the cluster sent the OK command (TX 0x1F2 `20 07 ..`) in radio mode; `System::service_radio` then reads the list cursor
    pub select_pending: bool,
    /// channel of the message being sent: (RX id of the radio -> cluster, FC id of the cluster); default 0x4C1/0x4C9, RX 0x2B7/0x2BF carries the AUX (iPod/USB) group
    pub channel: Option<(u32, u32)>,
    pub tx_count: u64,
    pub requests: u64,
    pub log: Vec<(f64, u8, u8, u8)>,
    /// browse list code (iPod 0x1701 / 0x1801, USB 0x1301 / 0x1401 / 0x1501) and the USB list cursor (1-based), read from the cluster by `System::service_radio`
    pub hint_code: u16,
    pub hint_cursor: u32,
    /// ISO-TP message being received from the cluster on 0x4CE (phone requests): bytes so far, announced length
    ph_rx: Vec<u8>,
    ph_len: usize,
    /// frames to inject because of the cluster's ISO-TP traffic (flow control)
    fc_out: Vec<(u32, [u8; 8])>,
    /// complete phone requests received from the cluster (taken by the handler)
    pub phone_req: Vec<Vec<u8>>,
    usb_cursors: [usize; 3],
}

pub const RX_ID: u32 = 0x4C1;
pub const FC_ID: u32 = 0x4C9;
pub const REQ_ID: u32 = 0x1F1;

impl RadioLink {
    /// Look at frames the cluster transmitted since the last call. Returns frames to inject (bus A) now, as (id, data) and mutates the radio (band switch).
    pub fn service(&mut self, can_out: &[CanFrame], now_ms: f64, radio: &mut RadioState, user_active: bool) -> Vec<(u32, [u8; 8])> {
        let seen_t = self.last_t;
        let mut band_changed = false;
        if (0x1301..=0x1501).contains(&self.hint_code) && self.hint_cursor > 0 {
            // USB list: remember the selected item of the level being shown (the parent of the next level)
            let lv = ((self.hint_code - 0x1301) >> 8) as usize;
            self.usb_cursors[lv.min(2)] = self.hint_cursor as usize;
        }
        for f in can_out.iter().filter(|f| f.t_ips > seen_t) {
            self.last_t = self.last_t.max(f.t_ips);
            if f.bus != b'A' {
                continue;
            }
            if f.id == 0x4CE && f.dlc >= 2 && f.data[0] >> 4 != 3 {
                // cluster -> phone unit ISO-TP (list requests): SF / FF (+ our flow control) / CF
                let d = &f.data;
                match d[0] >> 4 {
                    0 => {
                        let n = (d[0] & 0xF) as usize;
                        self.phone_req.push(d[1..(1 + n).min(8)].to_vec());
                    }
                    1 => {
                        self.ph_len = (((d[0] & 0xF) as usize) << 8) | d[1] as usize;
                        self.ph_rx = d[2..8].to_vec();
                        self.fc_out.push((0x4C6, [0x30, 0, 0, 0, 0, 0, 0, 0]));
                    }
                    2 => {
                        self.ph_rx.extend_from_slice(&d[1..8]);
                        if self.ph_rx.len() >= self.ph_len && self.ph_len > 0 {
                            self.ph_rx.truncate(self.ph_len);
                            self.phone_req.push(std::mem::take(&mut self.ph_rx));
                            self.ph_len = 0;
                        }
                    }
                    _ => {}
                }
                if let Some(m) = self.phone_req.pop() {
                    self.log.push((now_ms, 0xE0, m[0], m.get(1).copied().unwrap_or(0)));
                    for k in 1..4usize { self.log.push((now_ms, 0xE0 + k as u8, m.get(2 * k).copied().unwrap_or(0), m.get(2 * k + 1).copied().unwrap_or(0))); }
                    if radio.phone_lists {
                        let reply = match (m[0], m.get(1).copied().unwrap_or(0)) {
                            (0x58, _) if m.len() >= 7 => {
                                // phone book: 58 key(3) 00 count mode 00 00; key = id of an entry the cluster shows (0 = none),
                                // mode 1 = from the start, 5 = `count` entries after the key, 8 = `count` entries before it; answered with message 0x48
                                let id = ((m[1] as usize) << 16) | ((m[2] as usize) << 8) | m[3] as usize;
                                let cnt = (m[5] as usize).clamp(1, 6);
                                let total = radio.phone_book.len();
                                let take = cnt.min(total);
                                // the list is circular: entries after the last one are the first ones again
                                let first = match m[6] {
                                    5 => id,
                                    8 => (id + total * 6).saturating_sub(1 + take),
                                    _ => 0,
                                };
                                let mut r = vec![0x48, 0x01, 0x01, 0];
                                let mut n = 0;
                                for k in 0..take {
                                    let ix = (first + k) % total;
                                    let (name, num) = &radio.phone_book[ix];
                                    let id = ix + 1;
                                    r.extend([(id >> 16) as u8, (id >> 8) as u8, id as u8, 0]);
                                    r.extend(name.bytes().filter(|b| b.is_ascii() && *b >= 0x20).take(17));
                                    r.push(0);
                                    r.extend(num.bytes().filter(|b| b.is_ascii() && *b >= 0x20).take(24));
                                    r.push(0);
                                    n += 1;
                                }
                                r[3] = n;
                                Some(r)
                            }
                            (0x0E, x) if (1..=3).contains(&(x & 3)) => Some(radio.phone_list_message(x, match x & 3 { 1 => &radio.calls_in, 2 => &radio.calls_out, _ => &radio.calls_missed })),
                            _ => None,
                        };
                        if let Some(msg) = reply {
                            self.channel = Some((0x4C6, 0x4CE));
                            self.start(&msg, now_ms);
                            self.requests += 1;
                        }
                    }
                }
                continue;
            }
            if radio.nav.enabled && f.id == REQ_ID && f.dlc >= 6 && f.data[2] == 0 && (2..=4).contains(&(f.data[4] >> 5)) {
                // navigation list request: type in B4[7:5], name length B4[4:0], page size B5, first entry B6 (1-based)
                let kind = (f.data[4] >> 5) as usize - 2;
                let msg = radio.nav.list_message(kind, if f.dlc >= 7 && f.data[6] > 1 { f.data[6] as usize + 1 } else { 1 }, f.data[5] as usize, (f.data[4] & 0x1F) as usize);
                self.channel = Some((0x4C0, 0x4C8));
                self.log.push((now_ms, 100 + kind as u8, f.data[6], f.data[5]));
                self.start(&msg, now_ms);
                self.requests += 1;
                continue;
            }
            if radio.nav.enabled && f.id == 0x1F2 && f.dlc >= 7 && f.data[0] == 0x0C && f.data[1] == 0x0E {
                // OK in the Navigation menu: B5[7:5] = 0 "Cancel guidan.", 1 "Home", 2/3/4 entry B6 of Destinat. mem. / A-Z / Last destinat.
                match f.data[5] >> 5 {
                    0 => radio.nav.guidance = false,
                    1 => radio.nav.guidance = true,
                    k if f.data[6] != 0 => {
                        radio.nav.chosen = Some(((k - 2).min(2), f.data[6]));
                        radio.nav.guidance = true;
                    }
                    _ => {}
                }
                continue;
            }
            if f.id == self.fc_id() && f.dlc >= 3 && f.data[0] >> 4 == 3 && self.waiting_fc {
                // flow control of the cluster: needed whichever source is active (e.g. navigation answers with the radio switched off)
                if f.data[0] & 0xF == 0 {
                    self.waiting_fc = false;
                    self.block = f.data[1];
                    self.in_block = 0;
                    self.stmin_ms = if f.data[2] < 0x80 { f.data[2] as f64 } else { 1.0 };
                    self.due_ms = now_ms + 3.0;
                } else {
                    self.frames.clear();
                }
                continue;
            }
            if !radio.enabled {
                continue;
            }
            if f.id == 0x1F9 && f.dlc >= 8 && f.data[0] == 0x26 && radio.aux == 5 {
                // USB browse list request (first of the two 0x1F9 frames): B2:B3 = id of the item chosen one level up (0 = top), B4:B5 = first row
                let parent = u16::from_be_bytes([f.data[2], f.data[3]]);
                let all = tree_nodes(&radio.usb_list);
                let entries: Vec<(String, u16, u8)> = all.iter().filter(|n| n.2 == parent).map(|n| (n.0.clone(), n.1, if all.iter().any(|c| c.2 == n.1) { 0 } else { 1 })).collect();
                let msg = radio.usb_list_message(u16::from_be_bytes([f.data[4], f.data[5]]), &entries, parent);
                self.channel = Some((0x2B7, 0x2BF));
                self.log.push((now_ms, 0xF9, f.data[1], f.data[2]));
                self.log.push((now_ms, 0xFA, f.data[3], f.data[4]));
                self.log.push((now_ms, 0xFB, f.data[5], f.data[6]));
                self.start(&msg, now_ms);
                self.requests += 1;
            } else if f.id == 0x1FC && f.dlc >= 8 && radio.aux == 2 {
                // iPod browse list request: x0:x1:x2 library sizes, sel = item chosen one level up, B7 = first entry; code 0x1701 = top level, 0x1801 = children of `sel`
                let sel = (f.data[4] >> 2) & 0x1F;
                let path: Vec<usize> = if self.hint_code == 0x1801 && sel > 0 { vec![sel as usize] } else { vec![] };
                let names = tree_children(&radio.ipod_list, &path);
                let msg = radio.ipod_list_message(u16::from_be_bytes([f.data[0], f.data[1]]), u16::from_be_bytes([f.data[2], f.data[3]]), (((f.data[4] & 3) as u16) << 8) | f.data[5] as u16, sel, f.data[7], &names);
                self.channel = Some((0x2B7, 0x2BF));
                self.log.push((now_ms, 0xFC, f.data[1], f.data[3]));
                self.log.push((now_ms, 0xFD, f.data[4], f.data[7]));
                self.start(&msg, now_ms);
                self.requests += 1;
            } else if f.id == 0x1F2 && f.dlc >= 2 && f.data[0] == 0x20 && f.data[1] == 0x07 && !radio.cd_source {
                self.select_pending = true;
            } else if f.id == 0x1F0 && f.dlc >= 7 && radio.cd_source && radio.cd.auto_reply {
                // track selected in the list (B6 = track number, 1-based)
                let track = f.data[6];
                if track != 0 && radio.cd.playing != Some(track) {
                    radio.cd.playing = Some(track);
                    self.pending = radio.cd.playing_messages(track).into_iter().map(|m| (None, m)).collect();
                    self.requests += 1;
                }
            } else if f.id == 0x1F3 && f.dlc >= 6 {
                // answered whatever the source: an unanswered content request keeps the cluster's list driver busy (e.g. the iPod / USB browse driver would never start)
                if radio.cd.auto_reply {
                    radio.cd.playing = None;
                    self.pending.clear();
                    self.log.push((now_ms, ((f.data[4] as usize) << 2 | (f.data[5] >> 6) as usize) as u8, f.data[2] >> 3, f.data[1]));
                    let start = ((f.data[4] as usize) << 2) | (f.data[5] >> 6) as usize;
                    let msg = radio.cd.list_message(f.data[1], start, (f.data[2] >> 3) as usize, ((f.data[0] >> 1) & 0x1F) as usize);
                    self.channel = None;
                    self.start(&msg, now_ms);
                    self.requests += 1;
                }
            } else if f.id == REQ_ID && f.dlc >= 4 && !radio.cd_source && radio.cd.auto_reply {
                let band = f.data[2] >> 5;
                let count = f.data[2] & 0x1F;
                if (1..=6).contains(&band) && count != 0 {
                    if radio.band != band && user_active {
                        radio.band = band;
                        radio.preset = radio.preset.min(radio.stations[(band - 1) as usize].len().max(1) as u8);
                        band_changed = true;
                    }
                    self.log.push((now_ms, band, f.data[3], count));
                    let msg = radio.list_message(band, f.data[3], count);
                    self.channel = None;
                    self.start(&msg, now_ms);
                    self.requests += 1;
                }
            } else if f.id == self.fc_id() && f.dlc >= 3 && f.data[0] >> 4 == 3 && self.waiting_fc {
                if f.data[0] & 0xF == 0 {
                    self.waiting_fc = false;
                    self.block = f.data[1];
                    self.in_block = 0;
                    self.stmin_ms = if f.data[2] < 0x80 { f.data[2] as f64 } else { 1.0 };
                    self.due_ms = now_ms + 3.0;
                } else {
                    self.frames.clear();
                }
            }
        }
        let _ = band_changed;
        if self.frames.is_empty() && !self.pending.is_empty() && now_ms >= self.due_ms {
            let (ch, m) = self.pending.pop_front().unwrap();
            self.channel = ch;
            self.start(&m, now_ms);
        }
        let mut out: Vec<(u32, [u8; 8])> = std::mem::take(&mut self.fc_out);
        if !self.frames.is_empty() {
            if self.waiting_fc && now_ms > self.fc_deadline_ms {
                self.frames.clear();
            } else if !self.waiting_fc && now_ms >= self.due_ms && self.next < self.frames.len() {
                out.push((self.rx_id(), self.frames[self.next]));
                self.tx_count += 1;
                let first = self.next == 0;
                self.next += 1;
                if self.next >= self.frames.len() {
                    self.frames.clear();
                } else if first {
                    self.waiting_fc = true;
                    self.fc_deadline_ms = now_ms + 1000.0;
                } else {
                    self.in_block += 1;
                    if self.block != 0 && self.in_block >= self.block {
                        self.waiting_fc = true;
                        self.fc_deadline_ms = now_ms + 1000.0;
                    }
                    self.due_ms = now_ms + self.stmin_ms + 5.0;
                }
            }
        }
        out
    }

    /// Queue several ISO-TP messages (sent one after another).
    pub fn queue_messages(&mut self, msgs: Vec<Vec<u8>>) {
        self.pending = msgs.into_iter().map(|m| (None, m)).collect();
    }

    /// Append one message on another channel to the queue (dropped when the queue is already long).
    pub fn enqueue_on(&mut self, ch: (u32, u32), msg: Vec<u8>) {
        if self.pending.len() < 4 {
            self.pending.push_back((Some(ch), msg));
        }
    }

    /// Same on another channel (RX id, FC id).
    pub fn queue_messages_on(&mut self, ch: (u32, u32), msgs: Vec<Vec<u8>>) {
        self.pending = msgs.into_iter().map(|m| (Some(ch), m)).collect();
    }

    fn rx_id(&self) -> u32 {
        self.channel.map(|c| c.0).unwrap_or(RX_ID)
    }
    fn fc_id(&self) -> u32 {
        self.channel.map(|c| c.1).unwrap_or(FC_ID)
    }
    /// Send an ISO-TP message on another channel (RX id, FC id of the cluster).
    pub fn send_message_on(&mut self, rx: u32, fc: u32, msg: &[u8], now_ms: f64) {
        self.channel = Some((rx, fc));
        self.start(msg, now_ms);
    }

    /// Queue an arbitrary ISO-TP message (radio -> cluster on RX 0x4C1); frames are sent by `service`.
    pub fn send_message(&mut self, msg: &[u8], now_ms: f64) {
        self.channel = None;
        self.start(msg, now_ms);
    }

    fn start(&mut self, msg: &[u8], now_ms: f64) {
        let pad = |d: &[u8]| -> [u8; 8] {
            let mut a = [0u8; 8];
            a[..d.len()].copy_from_slice(d);
            a
        };
        self.frames.clear();
        self.next = 0;
        if msg.len() <= 7 {
            let mut d = vec![msg.len() as u8];
            d.extend_from_slice(msg);
            self.frames.push(pad(&d));
        } else {
            let len = msg.len();
            let mut d = vec![0x10 | (len >> 8) as u8, (len & 0xFF) as u8];
            d.extend_from_slice(&msg[..6]);
            self.frames.push(pad(&d));
            let mut off = 6;
            let mut sn = 1u8;
            while off < len {
                let end = (off + 7).min(len);
                let mut d = vec![0x20 | (sn & 0xF)];
                d.extend_from_slice(&msg[off..end]);
                self.frames.push(pad(&d));
                off = end;
                sn = sn.wrapping_add(1);
            }
        }
        self.waiting_fc = false;
        self.due_ms = now_ms + 30.0;
    }
}
