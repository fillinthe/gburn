//! Writes a colour test for the Aurora 8 (Max Photonics M7-100M MOPA) on anodised aluminium: 4 rows × 3 blocks,
//! one layer per block. Rows = pulse width / frequency families (white → grey → black), columns = power.
//! `cargo run -p gburn-core --example galvo_color_test -- out.gburn`
use gburn_core::{default_layer, geom, pt, Document, Mode};

// (row name, pulse ns, kHz, speed mm/s, interval mm, powers %)
type Row = (&'static str, u32, f64, f64, f64, [f64; 3]);
const ROWS: [Row; 4] = [
    // round 2 (2026-12-02): round 1's white row (1500 mm/s, 0.03 mm, 10-30 %) came out dark grey on a MacBook, all three alike
    ("White", 200, 40.0, 3000.0, 0.05, [5.0, 8.0, 12.0]),
    ("Grey", 20, 250.0, 2000.0, 0.03, [10.0, 20.0, 30.0]),
    ("Dark", 4, 500.0, 1200.0, 0.02, [15.0, 25.0, 35.0]),
    ("Black", 2, 900.0, 600.0, 0.02, [15.0, 25.0, 35.0]),
];

fn main() {
    let out = std::env::args().nth(1).unwrap_or_else(|| "Aurora colour test.gburn".into());
    let (size, gap) = (1.5, 1.0); // small: it goes on the underside of a MacBook
    let mut d = Document::default();
    d.name = "Aurora colour test".into();
    d.bed = [110.0, 110.0];
    d.layers.clear();
    let (w, h) = (3.0 * size + 2.0 * gap, 4.0 * size + 3.0 * gap);
    let (x0, top) = (55.0 - w / 2.0, 55.0 + h / 2.0);
    let square = |x: f64, y: f64, s: f64| {
        let mut b = geom::Builder::default();
        b.start(pt(x, y));
        b.line(pt(x + s, y));
        b.line(pt(x + s, y + s));
        b.line(pt(x, y + s));
        b.close();
        b.c
    };
    for (r, (name, pulse, khz, speed, interval, powers)) in ROWS.iter().enumerate() {
        for (c, p) in powers.iter().enumerate() {
            let k = d.layers.len();
            let mut l = default_layer(k);
            l.name = format!("{name} {p}% · {pulse} ns {khz} kHz {speed} mm/s");
            l.mode = Mode::Fill;
            l.power = *p;
            l.speed = *speed;
            l.interval = *interval;
            l.angle = 0.0;
            l.freq_khz = *khz;
            l.pulse_ns = *pulse;
            l.passes = 1;
            d.layers.push(l);
            let (x, y) = (x0 + c as f64 * (size + gap), top - size - r as f64 * (size + gap));
            d.add(square(x, y, size), k);
        }
    }
    // orientation: a 0.5 mm square beside the top-left block, burnt like the faintest white block
    d.add(square(x0 - gap - 0.5, top - 0.5, 0.5), 0);
    d.notes = "Colour test, anodised aluminium, MOPA. Rows top to bottom: White (200 ns 40 kHz), Grey (20 ns 250 kHz), \
Dark (4 ns 500 kHz), Black (2 ns 900 kHz). Columns left to right = rising power (layer names list each). \
The small square marks the top-left. Frame first; turn layers' Output off to run one row at a time."
        .into();
    std::fs::write(&out, d.to_json()).expect("write");
    println!("wrote {out}");
}
