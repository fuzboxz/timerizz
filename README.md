# Timerizz

**Stereo filter feedback matrix** — an open-source (MIT) VST2 effect plugin for
Akai MPC, by Fuzboxz.

A creative filter-delay effect: two 24 dB/oct transistor-ladder lowpass
filters are self-coupled (Feedback), cross-coupled (Mix), audio-rate cross-FM'd
(FM), modulated by an envelope follower and an LFO, and woven into 8 digital
delay programs whose outputs feed the filters (Delay In) while the filter
outputs feed them back (Delay FB). Run it as a light touch on a drum loop or
push the feedback into a screaming instrument.

Unofficial, independent recreation inspired by the **Jomox T-Resonator MK II**
(Jürgen Michaelis / Jomox GmbH, Berlin). Not affiliated with or endorsed by
Jomox; Jomox and T-Resonator are their trademarks.

![Timerizz — Filter page](docs/preview-TUI-1-FILTER.png)

## Screens

| Filter | Delay | Tweaks |
|---|---|---|
| ![Filter page](docs/preview-TUI-1-FILTER.png) | ![Delay page](docs/preview-TUI-2-DELAY.png) | ![Tweaks page](docs/preview-TUI-3-Tweaks.png) |

Rendered from the skin by the SDK's `tools/preview_ui.py` (1280 × 628, the MPC
touch screen size).

## Install

1. Unzip and copy the folder `Fuzboxz - VST - Timerizz` into a `VST2 Plugins`
   folder on a drive attached to the MPC (internal drive, SD card or USB).
2. On the MPC: **Preferences → Enhancements (Beta) → Enable Enhancements** and
   **External Plugin Support**.
3. Add Timerizz from the plugin browser under **External Plugins**. After
   updating an already-loaded instance, remove and re-add it or restart the MPC.

Requires MPC OS 3.10.1 or later.

## Controls

| Control | Range | What it does |
|---|---|---|
| Limiter | Off / On | Output soft limiter (default On). The effect is self-bounding with it off too, so external limiters are fine. |
| Distortion | 0–40 dB | Drive into the selected Drive model. Loudness-compensated: it changes the harmonics, not the level. |
| LFO Rate | 0.15–22 Hz | Shared LFO speed. |
| LFO Shape | Sine / Tri / Saw / Sqr / S+H / Random | LFO waveform (Sine is the hardware's). |
| LFO Intens | −100…+100 % | Left of centre: envelope-shaped LFO. Right: free LFO. |
| Env Amt 1 / 2 | −100…+100 % | Depth of the LFO/envelope modulation on Cutoff 1 / 2. |
| Cutoff 1 / 2 | 20 Hz–16 kHz | Filter base cutoff. |
| Feedback 1 / 2 | −100…+100 % | Centre 0: CW = in-loop resonance (self-oscillates near the top of the knob); CCW = external sub-bass regeneration. |
| Mix 2-1 / 1-2 | −100…+100 % | Cross-feed of one filter's output into the other. |
| FM 2-1 / 1-2 | 0–100 % | Audio-rate cross-FM: one filter's output shifts the other's cutoff. |
| Program | 8 programs | Delay: Chorus/Rvb, Flang/Rvb, Wvguide I, Wvguide II, Delay I, Delay II, Reverb I, Reverb II. |
| Para 1 / 2 | 0–100 % | Program-dependent delay parameter (rate, depth, time…). |
| Delay In 1 / 2 | −100…+100 % | Delay output into the filter. |
| Delay FB 1 / 2 | −100…+100 % | Filter output into the delay. |
| Mix | 0–100 % | Dry/wet. The parameter default is 100 % wet; the factory presets are blends (see Presets). |
| Level | −60…+6 dB | Output level. |

**Tweaks page** (second page, "back panel"):

- **Filter** — Ladder (the hardware's transistor ladder), SVF (state-variable,
  cleaner resonance, exact notch), Diode (single-ended diode ladder: even
  harmonics, different scream).
- **Slope** — 24 / 12 / 6 dB (a tap on the ladder loop; 12 and 6 dB change the
  listening point, not the feedback loop).
- **Type** — LP / BP / HP / Notch on every circuit.
- **FB Tap** — where the CCW regenerative path takes its signal: Filter, Pre
  (post-drive, pre-filter) or Delay.
- **Drive** — Clean, Asym (single-ended, even harmonics), Diode (hard knee),
  Fuzz (high-gain asymmetric), Fold (polynomial wavefolder). Loudness-matched
  to Clean, applied at full strength; Distortion sets how hard it is driven.
- **Delay Char** — Chip (FV-1-style 18 kHz converter band-limit), Clean (full
  bandwidth), Lofi (sample-and-hold + 8-bit), BBD (bucket-brigade: band-limited,
  saturated, hissy).
- **Program Morph** — Off / 250 ms / 1 s crossfade when the delay Program
  changes.
- **Level Trim** — ±12 dB output trim.
- **Oversampling** — Off / 2x (default) / 4x. 2x is the fidelity default; 4x is
  for extreme cross-FM. Adds 31 samples of latency at 2x, ~46 at 4x.

## Presets

| # | Program | Mix | Character |
|---|---|---|---|
| 0 | Neutral LP | 100 % (INIT) | Every parameter at its default — Ladder LP 24 dB, 600 Hz, no modulation, no delay, no feedback. |
| 1 | Quick Start | 60 % | Delay II, 3 Hz LFO + envelope on both cutoffs, Cutoff 900 Hz, light delay. |
| 2 | Godzilla Bass | 70 % | Sub-bass regeneration (Feedback −55 %), Cutoff 170 Hz, slow 0.6 Hz LFO, Delay II tail. |
| 3 | Klingon Party | 55 % | Waveguide II, feedback, delay loops, S+H LFO, cross-FM 20 %, Drive Asym. |
| 4 | Scream Narrow | 45 % | Cross-mix ±40 %, feedback +32 %, Tri LFO, Filter SVF + Type BP. |
| 5 | Membrane | 55 % | Waveguide I, envelope-shaped LFO, cutoff 450 Hz, delay in. |
| 6 | Chorus Wash | 50 % | Chorus/Reverb program, 0.7 Hz LFO, light feedback, delay in. |
| 7 | Space Reverb | 35 % | Reverb I, 0.9 Hz LFO, cutoff 2400 Hz, Delay Char BBD. |

Only Neutral LP is fully wet (INIT); the other seven are wet/dry blends, so the
original sound stays present in the mix. Set Mix to 100 % on any program for the
fully wet effect.

## Warnings

- Deep feedback and high resonance settings can produce very loud screams and
  sub-bass. Keep the limiter on or use one after the MPC, and watch your levels.
- Feedback (CW) self-oscillates near the top of the knob; on the Ladder from
  roughly 85–98 % depending on cutoff and type. The SVF and Diode circuits
  self-limit instead of oscillating.

## Build from source

This project is a plugin project for the
[MPC Plugin Builder SDK](https://github.com/inmusic-software/mpc-plugin-builder-sdk)
(MIT).

```sh
git clone https://github.com/inmusic-software/mpc-plugin-builder-sdk.git
cd mpc-plugin-builder-sdk
git clone https://github.com/fuzboxz/timerizz.git plugins/timerizz
git apply plugins/timerizz/patches/mpc-plugin-builder-sdk-preset-refresh.patch
python3 tools/build.py plugins/timerizz      # native test build, arm32 + arm64, skins
python3 tools/validate.py plugins/timerizz
python3 tools/package.py plugins/timerizz    # release zip
```

The patch is a small SDK change the plugin needs so the MPC skin refreshes when
a preset is selected (`effSetProgram` notifies the host for each parameter and
requests a display update). Requires Python 3.9+ and a C++17 compiler; the
cross-compiler (Zig) is downloaded on first use. `python3 tools/preview_ui.py
plugins/timerizz` renders the UI previews.

## License

MIT — see [LICENSE](LICENSE). Copyright (c) 2026 Fuzboxz.

Built on the **MPC Plugin Builder SDK** (MIT, Copyright (c) 2026 inMusic Brands,
Inc.); its `framework/` headers are used at build time. This is an independent
project: not affiliated with or endorsed by inMusic Brands / Akai Professional,
Steinberg Media Technologies, or Jomox. "VST" is a trademark of Steinberg Media
Technologies GmbH; "MPC" and "Akai Professional" are trademarks of inMusic
Brands, Inc.; Jomox and T-Resonator are trademarks of Jomox GmbH.
