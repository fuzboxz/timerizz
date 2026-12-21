// Tweaks.h - Tweaks-page DSP for Timerizz (stage 1)
//
// SPDX-License-Identifier: MIT
//
// Implements research/filter-modes-proposal.md 5 and addenda A.1-A.5b:
//   SVFModel      - the TPT/ZDF state-variable filter (same algebra as SDK
//                   dsp/svf.h) written out for audio-rate cutoff: a fastTan
//                   replaces std::tan per sample, fastTanh on the input node is
//                   the in-loop bound.
//   DriveStage    - Clean / Asym / Diode / Fuzz / Fold shapers, blended by
//                   Drive Lvl; every model is a memoryless polynomial/tanh
//                   evaluated at the matrix rate (Fold included: it gets its
//                   oversampling from HQ, which defaults to 2x).
//   DriveMakeup   - loudness compensation: base(k,r) * R_clean(k r) / R_blend(k r)
//                   on a fixed multi-sine table, so every model lands on Clean's
//                   loudness and amt == 0 is bit-identical to v1.0.9.
//   Halfband2x    - the HQ rate converter (1x <-> 2x, cascaded for 4x).
// All of it is allocation-free in process(); tables are built in prepare().

#ifndef TIMERIZZ_TWEAKS_H
#define TIMERIZZ_TWEAKS_H

#include <cmath>
#include <cstdint>
#include <cstring>
#include "dsp/math.h"

namespace timerizz {

using mpc::dsp::fastTanh;
using mpc::dsp::clamp;

// ---------------------------------------------------------------------------
// fastTan: rational approximation for the SVF's g = tan(pi*fc/sr), 0 < x < pi/2.
// x(27+x^2)/(27-9x^2) is the 3rd-order continued-fraction form (error < 0.3 %
// for |x| < 0.5); beyond that the identity tan x = 1/tan(pi/2 - x) keeps the
// argument small. The result is clamped well away from the pole at pi/2.
// ---------------------------------------------------------------------------
inline float fastTan(float x)
{
    if (x < 0.0f) x = 0.0f;
    if (x > 1.55f) x = 1.55f;                        // keep clear of the pole
    if (x > 0.5f)
    {
        const float y = mpc::dsp::kHalfPi - x;       // 0 < y <= pi/2 - 0.5
        const float y2 = y * y;
        return (27.0f - 9.0f * y2) / (y * (27.0f + y2));
    }
    const float x2 = x * x;
    return x * (27.0f + x2) / (27.0f - 9.0f * x2);
}

// ---------------------------------------------------------------------------
// SVFModel: the "SVF" filter circuit of the Tweaks page.
//   Type  selects LP / BP / HP / Notch.
//   Poles selects the order (research/filter-matrix-spec.md): 1 = the TPT 1-pole,
//   2 = the TPT 2-pole (both bit-identical to v1.6), 4 = two cascaded 2-pole
//   stages, 8 = four cascaded 2-pole stages. In a cascade every stage feeds the
//   next one the SAME Type output (LP->LP, HP->HP, BP->BP, Notch->Notch: feeding
//   the next stage the LP output and taking HP from it would give LP*HP, i.e. a
//   bandpass), and only the last stage takes the resonance - the earlier stages
//   run at k = 2, so the cascade does not square the resonant peak.
//   v1.7: the 6 dB SVF position used the 2-pole coefficient and sat 6 dB low;
//   corrected to the TPT 1-pole (a1 = 1/(1+g)), which also makes 6 dB HP a real
//   6 dB/oct highpass. (v1.9 adds the integrator saturation below, so the 2-pole
//   path is no longer bit-identical to v1.6 - its linear response is unchanged.)
//   Output level (v1.7.1): every type is normalised to unity in its passband
//   (LP at DC, HP at Nyquist, Notch at DC/Nyquist, BP at its peak - v1 peaks at
//   0.5, so BP carries a x2 per stage on top of the cascade compensation), and
//   LP then keeps the ladder's per-slope tap trims (1.0 / 0.61 / 0.47). The old
//   single 0.32 (-10 dB) trim was calibrated on one scream setting and left BP
//   15 dB and HP/Notch 9 dB below the ladder (measured on the mode atlas), so
//   switching Filter dropped the level hard. The input fastTanh is mandatory:
//   without it the Godzilla loop is unbounded (peak 1.95e7 vs 0.84).
//
//   Circuit character (v1.9.0): the input tanh was the SVF's ONLY nonlinearity,
//   so at high drive it and the Ladder produced the same harmonics (0.5 dB
//   separation in h2..h5 at Cutoff 16000) and its resonance was merely louder.
//   A real OTA state-variable filter's resonance integrators saturate, so the
//   damped integrator states are now soft-clipped: svfSat(s, kSatKnee) =
//   tanh(s / knee) * knee, knee = 0.40, on the final (resonant) stage's BP and
//   LP states ic1eq_ / ic2eq_ and on lp1_ in the 1-pole (6 dB) path. Small
//   signals see tanh(x) ~ x so the linear response is untouched (mode-matrix
//   AMP 0.02: rolloff/peak/null unchanged). Deliberate trade-offs, measured on
//   the 36-combo grid (Drive=Diode, Distortion +40, Feedback 100/100, limiter
//   OFF): worst SVF peak 10.5 dBFS (OS Off) / 9.5 (4x) -> 3.3 / 2.6 - the SVF
//   now self-limits better than the Ladder (2.8 / 3.9). Harmonic separation
//   from the Ladder at high drive (200 Hz sine, Drive=Diode +12 dB): Cutoff
//   600 Fb 0 4.6 -> 12.1 dB, Cutoff 1200 Fb 0 1.3 -> 7.2 dB, Cutoff 16000
//   Fb 50 (Drive Clean) 10.7 -> 31.4 dB. NOTE: at Cutoff 16000 with a 200 Hz
//   tone the LP is a wire in both circuits, so that measurement tests the
//   DriveStage, not the circuit - use a cutoff in band for the high-drive
//   comparison. The one band metric that dips is the SVF-vs-Ladder band
//   distance at Fb 50 (noise, Cutoff 600): 8.08 -> 7.77 dB (-4 %) because
//   saturation compresses the resonance peak; Fb 0 stays 6.24 -> 6.19 and
//   Fb 100 rises 11.82 -> 12.53. Neutral level (Cutoff 600, Fb 0, Drive Clean)
//   SVF - Ladder +0.7 -> -0.3 dB. Cost: one fastTanh per saturating state.
// ---------------------------------------------------------------------------
class SVFModel
{
public:
    enum Type { LP = 0, BP, HP, Notch };
    static constexpr int kMaxExtraStages = 3;    // poles 8 = 3 earlier stages + the last
    static constexpr float kSatKnee = 0.40f;
    static float svfSat(float x, float knee) { return fastTanh(x / knee) * knee; }

    // Per-type output trim: LP follows the ladder's tap trims so the SVF LP lands
    // on the ladder's level at every slope; HP / BP / Notch are unity-normalised.
    static float outTrimFor(int type, int poles)
    {
        if (type != LP) return 1.0f;
        return (poles >= 4) ? 1.0f : (poles == 2 ? 0.61f : 0.47f);
    }

    void setSampleRate(double sr)
    {
        sr_ = (float)sr; nyq_ = 0.49f * sr_;
        lastFc_ = -1.0f; lastFcNr_ = -1.0f;
    }
    void reset()
    {
        lp1_ = 0.0f;
        lastFc_ = -1.0f;
        lastFcNr_ = -1.0f;
        for (int i = 0; i < kMaxExtraStages; ++i) { c1_[i] = 0.0f; c2_[i] = 0.0f; }
    }

    // x: input (pre-saturation); fcHz: this sample's cutoff; res01: 0..1;
    // type: LP/BP/HP/Notch; poles: 1, 2, 4 or 8.
    float process(float x, float fcHz, float res01, int type, int poles)
    {
        fcHz = clamp(fcHz, 5.0f, nyq_);
        const float res = clamp(res01, 0.0f, 1.0f);
        // v1.5: the coefficients depend only on (fc, res); with the knobs alone they are
        // constant for the whole block, so recompute only when one moves. The division in
        // a1 is the expensive part of this call. Same values either way, so the output is
        // bit-identical.
        if (fcHz != lastFc_ || res != lastRes_)
        {
            lastFc_ = fcHz;
            lastRes_ = res;
            g_ = fastTan(mpc::dsp::kPi * fcHz / sr_);
            k_ = 2.0f - 1.98f * res;
            a1_ = 1.0f / (1.0f + g_ * (g_ + k_));
            a1p_ = 1.0f / (1.0f + g_);            // v1.7: the TPT 1-pole coefficient
            a2_ = g_ * a1_;
            a3_ = g_ * a2_;
        }
        // The earlier cascade stages carry no resonance (k = 2), so their coefficients
        // depend on fc alone. Only a 4- or 8-pole call needs them: the 1- and 2-pole
        // paths must not pay for them (they are the hot paths).
        if (poles >= 4 && fcHz != lastFcNr_)
        {
            lastFcNr_ = fcHz;
            gNr_ = fastTan(mpc::dsp::kPi * fcHz / sr_);
            a1Nr_ = 1.0f / (1.0f + gNr_ * (gNr_ + 2.0f));
            a2Nr_ = gNr_ * a1Nr_;
            a3Nr_ = gNr_ * a2Nr_;
        }
        const float trim = outTrimFor(type, poles);
        x = fastTanh(x);                                   // in-loop bound
        if (poles <= 1)
        {
            // TPT 1-pole with its own coefficient (v1.7 fix: a1p_, not the 2-pole a1).
            // Unity DC gain, -3 dB at the cutoff; HP is x - lp from the same state.
            const float v = a1p_ * (lp1_ + g_ * x);
            // v1.9: the 6 dB path's integrator saturates too, so every slope
            // carries the SVF's own clipping character.
            lp1_ = svfSat(2.0f * v - lp1_, kSatKnee);
            return ((type == HP) ? (x - v) : v) * trim;
        }

        float in = x;
        int extra = 0;
        if (poles >= 4)
        {
            extra = (poles == 4) ? 1 : kMaxExtraStages;
            for (int s = 0; s < extra; ++s)
                in = stage(in, 2.0f, a1Nr_, a2Nr_, a3Nr_, type, c1_[s], c2_[s]);
        }
        // The 2-pole BP peak is v1 = 0.5 at cutoff (k = 2), and each extra cascade
        // stage halves it again: x2 per stage brings BP to unity peak at every order
        // (v1.7.1 - the old 1<<extra only cancelled the cascade, leaving BP 6 dB low).
        const float bpComp = (type == BP) ? (float)(2 << extra) : 1.0f;
        // Final (resonant) stage: the v1.6 2-pole algebra when poles == 2 (in == x),
        // plus the v1.9 state saturation on its integrators.
        const float v3 = in - ic2eq_;
        const float v1 = a1_ * ic1eq_ + a2_ * v3;
        const float v2 = ic2eq_ + a2_ * ic1eq_ + a3_ * v3;
        // v1.9: the final (resonant) stage's integrators saturate - the SVF's own
        // in-loop bound. Transparent at small signal; self-limits the scream.
        ic1eq_ = svfSat(2.0f * v1 - ic1eq_, kSatKnee);
        ic2eq_ = svfSat(2.0f * v2 - ic2eq_, kSatKnee);
        float y;
        switch (type)
        {
            case BP:     y = v1; break;
            case HP:     y = in - k_ * v1 - v2; break;
            case Notch:  y = (in - k_ * v1 - v2) + v2; break;   // lp + hp
            default:     y = v2; break;                         // LP
        }
        return y * trim * bpComp;
    }

private:
    // One 2-pole TPT stage: returns the selected type from its input and advances
    // its own state.
    static float stage(float x, float k, float a1, float a2, float a3, int type,
                       float& ic1, float& ic2)
    {
        const float v3 = x - ic2;
        const float v1 = a1 * ic1 + a2 * v3;
        const float v2 = ic2 + a2 * ic1 + a3 * v3;
        ic1 = 2.0f * v1 - ic1;
        ic2 = 2.0f * v2 - ic2;
        switch (type)
        {
            case BP:     return v1;
            case HP:     return x - k * v1 - v2;
            case Notch:  return (x - k * v1 - v2) + v2;
            default:     return v2;
        }
    }

    float sr_ = 44100.0f, nyq_ = 21609.0f;
    // cached coefficients (v1.5): the resonant final stage, then the non-resonant stages
    float lastFc_ = -1.0f, lastRes_ = -1.0f;
    float g_ = 0.0f, k_ = 0.0f, a1_ = 0.0f, a2_ = 0.0f, a3_ = 0.0f;
    float a1p_ = 0.0f;                   // 1-pole TPT coefficient (v1.7)
    float lastFcNr_ = -1.0f;
    float gNr_ = 0.0f, a1Nr_ = 0.0f, a2Nr_ = 0.0f, a3Nr_ = 0.0f;
    float ic1eq_ = 0.0f, ic2eq_ = 0.0f; // final stage state
    float lp1_ = 0.0f;                  // 1-pole state
    float c1_[kMaxExtraStages] = {0.0f, 0.0f, 0.0f};   // earlier cascade stages
    float c2_[kMaxExtraStages] = {0.0f, 0.0f, 0.0f};
};

// ---------------------------------------------------------------------------
// DriveStage: the five shapers. All take t = drive * x and are memoryless.
//   Clean: tanh(t)                          (v1.0.9 stage, unchanged)
//   Asym : tanh(1.2 t + 0.5) - tanh(0.5)    single-ended, genuinely asymmetric:
//          one half clips at +0.54, the other at -1.46, y(0) = 0. The old
//          tanh(t + 0.35 t |t|) was ODD (t|t| is odd) and emitted no even
//          harmonics at all (h2 -115 dB); this one puts h2 at -15 dB.
//   Diode: tanh(3.4 t)                      diode knee: a much harder clip
//          than Clean (the knee sits at 1/3.4 of the drive) - near-square
//          odd series, no even harmonics.
//   Fuzz : tanh(5 (t + 0.12)) - tanh(0.60)  high-gain asymmetric, y(0) = 0
//   Fold : u (1 - u^2 + 0.45 u^4), u = tanh(t)
//          quintic fold: odd, bounded (|y| <= 0.45), and monotonic by the
//          narrowest margin - f'(u) = (1 - 1.5 u^2)^2 >= 0 - so it has a flat
//          shoulder where a folder turns over instead of a turnover. A
//          polynomial rather than a sine/triangle folder, so it puts far less
//          above Nyquist. (A harder cubic fold u(1 - 1.4 u^2) was measured
//          too: h3 +0.2 dB, but a non-monotonic law makes DriveMakeup's
//          loudness ratio crest-dependent - Fold landed 2.0 dB under Clean on
//          a 1 kHz sine and 2.3 dB under on noise, and it aliased ~6 dB more
//          at 2x. The monotonic fold keeps the loudness match and the alias.)
//          Measured harmonic series at Distortion +12 dB (200 Hz sine,
//          cutoff 16 kHz): h3 -12.3, h5 -22.1, h7 -32.2 dB rel. fundamental
//          (Clean: -19.3 / -35.9 / -51.7; the v1.8 polynomial: -15.3 / -27.3).
//          Alias (7 kHz sine, Distortion +30 dB, energy > 9 kHz rel.
//          fundamental - the research/mode-analysis.py metric): Off -14.5,
//          2x -25.7, 4x -38.2 dB (the v1.8 0.5/0.15 polynomial: -15.2 / -27.6
//          / -44.3). Evaluated at the MATRIX rate; HQ (default 2x) is its
//          oversampling.
// Measured signatures at Distortion +12 dB (h2 / h3 / h5 dB rel. fundamental,
// 200 Hz sine, cutoff 16 kHz, loudness-compensated):
//   Clean  -114   / -19.3 / -36    soft, odd only
//   Asym     -15 / -20.4 / -43    even harmonics emerge
//   Diode  -117   / -11.1 / -18    hard knee, odd only
//   Fuzz    -20   / -10.7 / -17    even + odd
//   Fold   -114   / -12.3 / -22    folded odd series (h7 -32)
// Closest pair (Diode vs Fold), max |delta| over h2/h3/h5: 3.7 dB at +12 dB
// and 7.8 dB at 0 dB (Clean vs Fold); at +24 dB the hard-clipping models
// converge (0.7 dB), as any two square-ish waves must. RMS is matched by
// DriveMakeup (its multi-sine excitation): on the mode-analysis 1 kHz sine at
// Distortion +20 dB the models land within 1.0 dB of Clean (Asym -0.2,
// Diode -0.6, Fuzz -0.9, Fold -0.5 dB).
// Blend: out = Clean + (model - Clean) * amt ; amt == 0 -> Clean exactly.
// ---------------------------------------------------------------------------
struct DriveStage
{
    enum Model { Clean = 0, Asym, Diode, Fuzz, Fold, kNumModels };
    static constexpr int kNum = kNumModels;

    static float shape(int model, float t)
    {
        switch (model)
        {
            case Asym:  return fastTanh(1.2f * t + 0.5f) - 0.46211716f;   // tanh(0.5) folded in
            case Diode: return fastTanh(3.4f * t);
            case Fuzz:  return fastTanh(5.0f * (t + 0.12f)) - fastTanh(0.60f);
            case Fold:
            {
                // v1.9.0 quintic fold: monotonic (f' = (1 - 1.5 u^2)^2 >= 0), so the
                // loudness ratio stays crest-independent (DriveMakeup).
                const float u = fastTanh(t);
                const float u2 = u * u;
                return u * (1.0f - u2 + 0.45f * u2 * u2);
            }
            default:    return fastTanh(t);
        }
    }

    // Every model, including Fold, at the matrix rate.
    // v1.7.2: amt is only ever 0 or 1 now that Drive Lvl is retired, so return
    // the selected shaper directly at amt >= 1 (the old blend computed Clean's
    // fastTanh and then the model's, i.e. two fastTanh per sample per channel;
    // the difference at amt == 1 is float rounding alone).
    static float process(int model, float amt, float t)
    {
        if (amt <= 0.0f) return fastTanh(t);
        if (amt >= 1.0f) return shape(model, t);
        const float c = fastTanh(t);
        return c + (shape(model, t) - c) * amt;
    }
};

// ---------------------------------------------------------------------------
// Halfband2x: a 2x interpolator / decimator pair for HQ oversampling (stage 2).
// Direct (textbook) form, so there is no polyphase phase
// alignment to get wrong:
//   up  : zero-stuff x2, run h at the 2x rate (x4 for the stuffing gain; see below)
//   down: run h at the 2x rate, keep every other output on the wire phase
// h is a 63-tap Kaiser (beta 9) halfband at the 2x rate, cutoff at the 1x
// Nyquist: every odd tap is 0 except the centre, and the 32 even taps are kP0
// (sum 1.0). The up filter uses g = 1 (sum 2, restores the zero-stuffing loss);
// the down filter uses g = 1/2 (sum 1, the 2x stream is dense). Linear phase,
// 31 samples (2x) each way, so the round trip is a pure 31-sample (1x) delay.
// Stopband -39 dB from 0.30 of the 2x rate. Cascaded twice for 4x.
// ---------------------------------------------------------------------------
class Halfband2x
{
public:
    static constexpr int kN = 63;
    static constexpr int kC = 31;                // centre tap index

    void reset()
    {
        for (auto& v : up_) v = 0.0f;
        for (auto& v : dn_) v = 0.0f;
        posUp_ = kHist;
        posDn_ = kHist;
    }

    // One 1x sample -> two 2x samples. Impulse-verified: out[0] is the FIR (the
    // 32 even taps over the stuffed stream; the centre lands on the zero) and out[1]
    // is the pass-through wire sample x[n] (the centre tap). Both are emitted in that
    // stream order, so the midpoint is interpolated AHEAD of its wire sample by the
    // filter's 15-sample (2x) group delay - i.e. out[0] at call n is the interpolation
    // between x[n-16] and x[n-15]. down() takes them in the same order.
    void up(float x, float* out)
    {
        push(x, up_, posUp_);      out[0] = conv(up_, posUp_, 1.0f);
        push(0.0f, up_, posUp_);   out[1] = conv(up_, posUp_, 1.0f);
    }

    // Two 2x samples, in up() order (FIR phase, wire phase) -> one 1x sample. The down filter is
    // h_dn = {h[2k] = kP0[k]/2, h[31] = 1/2} (sum 1): the 2x stream is dense, so unity
    // DC needs no gain. Evaluated after the midpoint so the centre lands on the wire
    // phase that up() produced. Measured round trip (standalone): 0.00 +/- 0.09 dB
    // to 0.40 of the 1x rate, +0.34 dB at 0.45, -7.5 dB at 0.49 (the halfband edge).
    float down(float a, float b)
    {
        push(a, dn_, posDn_);
        push(b, dn_, posDn_);
        return conv(dn_, posDn_, 0.5f);
    }

private:
    static constexpr float kP0[32] = {
        -1.470606169e-03f,  5.259762802e-03f, -8.068948066e-03f,  1.103468606e-02f,
        -1.430806796e-02f,  1.800931945e-02f, -2.228191952e-02f,  2.732552114e-02f,
        -3.344106666e-02f,  4.111249748e-02f, -5.117530846e-02f,  6.520859922e-02f,
        -8.659842628e-02f,  1.241526105e-01f, -2.101742069e-01f,  6.354155534e-01f,
         6.354155534e-01f, -2.101742069e-01f,  1.241526105e-01f, -8.659842628e-02f,
         6.520859922e-02f, -5.117530846e-02f,  4.111249748e-02f, -3.344106666e-02f,
         2.732552114e-02f, -2.228191952e-02f,  1.800931945e-02f, -1.430806796e-02f,
         1.103468606e-02f, -8.068948066e-03f,  5.259762802e-03f, -1.470606169e-03f
    };

    // v1.5: history in a linear buffer instead of shifting a 63-tap array by one on
    // every push (4 pushes per host sample: 4 x 62 float moves). The buffer holds the
    // last 64 samples contiguously and is compacted once per 64 pushes, so a push is a
    // store. conv() keeps the identical coefficient order and pairing; only the memory
    // layout changed, so the output differs from the shifting version by float rounding
    // alone (measured max |difference| 6e-8 over 20k samples = -144 dBFS).
    static constexpr int kHist = 64;             // >= kN, power of two
    static float conv(const float* buf, int pos, float g)
    {
        float acc = g * buf[pos - 1 - kC];       // centre tap
        for (int k = 0; k < 32; ++k) acc += g * kP0[k] * buf[pos - 1 - 2 * k];
        return acc;
    }
    static void push(float x, float* buf, int& pos)
    {
        buf[pos++] = x;
        if (pos == 2 * kHist)
        {
            std::memcpy(buf, buf + kHist, sizeof(float) * kHist);
            pos = kHist;
        }
    }

    float up_[2 * kHist] = {}, dn_[2 * kHist] = {};
    int posUp_ = kHist, posDn_ = kHist;
};

// ---------------------------------------------------------------------------
// DriveMakeup: loudness compensation across drive models (proposal A.2).
//   makeup = base(k, r) * R_clean(k r) / R_blend(k r)
//   base(k, r) = r / tanh(k r)  (the v1.0.9 formula; unity in the linear regime)
//   R_x(t)     = RMS of shaper x over a unit-sine multi-sine of amplitude t
//   blend      = (1 - amt) Clean + amt model
// Evaluated on a fixed 128-point multi-sine table (built in prepare()). With
// amt == 0 the ratio is R_clean / R_clean = 1 exactly, so callers get the
// untouched v1.0.9 makeup; with amt > 0 every model lands on Clean's RMS.
//
// v1.7.2: with amt == 1 (the only non-zero blend the plugin uses now that Drive
// Lvl is retired) the ratio R_clean(t) / R_model(t) depends only on (model, t),
// not on k and r separately. init() tabulates it per model on a log grid of t,
// so makeup() is an interpolated lookup instead of two 128-point RMS scans per
// channel per block (measured: that scan was ~640 fastTanh per call, +8 % CPU
// for Drive = Asym/Fuzz over Clean). A partial blend (0 < amt < 1) still runs
// the exact scan.
// ---------------------------------------------------------------------------
class DriveMakeup
{
public:
    static constexpr int kPoints = 128;
    static constexpr int kRatioPoints = 512;      // log grid of t for the ratio table
    static constexpr float kTRatioMin = 1.0e-3f;
    static constexpr float kTRatioMax = 128.0f;

    // The excitation the loudness ratio is measured on. A single sine makes the
    // compensation exact only for sine-like signals: the models differ in SPECTRUM
    // (Fold/Fuzz are harmonic-rich), so anything after the shaper (the ladder, the DC
    // blocker) colours them differently and the plugin-level result drifts with the
    // material (measured: Fold -1.3 dB on drums but -6.3 dB on noise with a sine
    // table). A fixed multi-sine (16 harmonics of f0 with a deterministic phase set)
    // spreads the measurement over the band the way programme does, so one ratio
    // fits all sources within ~1 dB. RMS is unchanged as the metric; this is the
    // standard loudness-measurement excitation, just made deterministic.
    void init()
    {
        // 16 partials, amplitudes 1/k (pink-ish, like music), Schroeder phases.
        constexpr int kPartials = 16;
        double norm = 0.0;
        for (int k = 1; k <= kPartials; ++k) norm += 1.0 / (double)k;
        for (int i = 0; i < kPoints; ++i)
        {
            const double ph = 2.0 * 3.14159265358979323846 * (double)i / (double)kPoints;
            double v = 0.0;
            for (int k = 1; k <= kPartials; ++k)
                v += (1.0 / (double)k) * std::sin(k * ph - k * (k - 1) * 3.14159265358979323846 / 2.0);  // Schroeder
            sinTab_[i] = (float)(v / norm / 1.2);     // peak ~1; RMS is what matters below
        }
        // Normalise so the excitation has unit RMS: the caller passes t as an AMPLITUDE
        // scale, and base(k, r) expects t = k*r to be an RMS-scaled drive level.
        double e = 0.0;
        for (int i = 0; i < kPoints; ++i) e += (double)sinTab_[i] * sinTab_[i];
        const float g = (float)(1.0 / std::sqrt(e / kPoints));
        for (int i = 0; i < kPoints; ++i) sinTab_[i] *= g;
        // v1.7.2: precompute the loudness ratio R_clean(t) / R_model(t) at full
        // blend (amt == 1) for every model, on a log grid of t.
        ratioLnMin_ = std::log(kTRatioMin);
        ratioLnMax_ = std::log(kTRatioMax);
        ratioStep_ = (float)((kRatioPoints - 1)) / (ratioLnMax_ - ratioLnMin_);
        for (int m = 1; m < DriveStage::kNum; ++m)
        {
            for (int i = 0; i < kRatioPoints; ++i)
            {
                const float t = std::exp(ratioLnMin_ + (ratioLnMax_ - ratioLnMin_)
                                         * (float)i / (float)(kRatioPoints - 1));
                const float rc = rmsClean(t);
                const float rb = rms(m, 1.0f, t);
                ratioTab_[m - 1][i] = rc / (rb > 1e-9f ? rb : 1e-9f);
            }
        }
        ratioBuilt_ = true;
    }

    // The v1.0.9 makeup, unchanged.
    static float base(float k, float r)
    {
        const float t = k * r;
        if (t < 0.05f) return 1.0f / (k > 1e-4f ? k : 1e-4f);
        return r / fastTanh(t);
    }

    // Shaper output for the blend, matching DriveStage::process exactly.
    static float shaper(int model, float amt, float t)
    {
        return DriveStage::process(model, amt, t);
    }

    // RMS of shaper(model, amt) over a unit-RMS multi-sine of amplitude t, measured
    // the way the audio path treats it: AC-coupled - the mean over the table is
    // removed, because the plugin's 15 Hz DC blocker removes exactly that (Asym/Fuzz
    // put real energy at 0 Hz). Every model, Fold included, is now the memoryless
    // polynomial evaluated at the matrix rate, so one code path measures them all.
    // (v1.1.0-1.2.0 measured Fold through its own 4x halfband; that path is gone.)
    float rms(int model, float amt, float t) const
    {
        // v1.7.2: one shaper pass per point (the mean and the variance used to call
        // shaper twice). Same arithmetic order -> bit-identical.
        float v[kPoints];
        float mean = 0.0f;
        for (int i = 0; i < kPoints; ++i) { v[i] = shaper(model, amt, t * sinTab_[i]); mean += v[i]; }
        mean *= 1.0f / (float)kPoints;
        float acc = 0.0f;
        for (int i = 0; i < kPoints; ++i)
        {
            const float d = v[i] - mean;
            acc += d * d;
        }
        return std::sqrt(acc * (1.0f / (float)kPoints));
    }

    // The v1.0.9 stage is symmetric so its mean is 0; AC coupling changes nothing.
    // Compensated makeup. amt == 0 -> base(k, r) bit-identically (the ratio
    // is skipped entirely).
    float makeup(float k, float r, int model, float amt) const
    {
        if (amt <= 0.0f) return base(k, r);
        // No "linear regime" shortcut here: Clean's linear-regime makeup is 1/k
        // (tanh is unity-gain for small t), but the models are NOT unity in their
        // linear region (the polynomial Fold is unity-gain at small t but its
        // large-signal RMS differs, Asym's differs too), so the ratio is applied at
        // every level (measured through the plugin).
        const float t = k * r;
        // v1.7.2: at full blend the ratio is a tabulated function of t alone.
        if (amt >= 1.0f && ratioBuilt_ && model >= 1 && model < DriveStage::kNum)
            return base(k, r) * ratioAt(model, t);
        const float rc = rmsClean(t);
        const float rb = rms(model, amt, t);
        return base(k, r) * (rc / (rb > 1e-9f ? rb : 1e-9f));
    }

private:
    // Linear interpolation of the tabulated R_clean / R_model ratio in ln(t).
    float ratioAt(int model, float t) const
    {
        const float tt = clamp(t, kTRatioMin, kTRatioMax);
        const float pos = (std::log(tt) - ratioLnMin_) * ratioStep_;
        int i = (int)pos;
        if (i < 0) i = 0;
        if (i >= kRatioPoints - 1) return ratioTab_[model - 1][kRatioPoints - 1];
        const float f = pos - (float)i;
        const float a = ratioTab_[model - 1][i];
        const float b = ratioTab_[model - 1][i + 1];
        return a + f * (b - a);
    }
    float rmsClean(float t) const
    {
        float acc = 0.0f;
        for (int i = 0; i < kPoints; ++i)
        {
            const float y = fastTanh(t * sinTab_[i]);
            acc += y * y;
        }
        return std::sqrt(acc * (1.0f / (float)kPoints));
    }

    float sinTab_[kPoints];
    // v1.7.2: tabulated R_clean/R_model ratio at full blend (amt == 1), log grid.
    float ratioTab_[DriveStage::kNum - 1][kRatioPoints];
    float ratioLnMin_ = 0.0f, ratioLnMax_ = 0.0f, ratioStep_ = 0.0f;
    bool ratioBuilt_ = false;
};

} // namespace timerizz

#endif // TIMERIZZ_TWEAKS_H
