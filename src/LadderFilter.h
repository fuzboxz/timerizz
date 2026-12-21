// LadderFilter.h - discrete 4-pole transistor-ladder lowpass (timerizz)
//
// SPDX-License-Identifier: MIT
//
// Huovilainen-style ladder per research/design.md 5.2: 5 one-pole sections
// (input stage + 4 poles), each stage  s += g * (tanh(in) - s),  pole-4 output
// fed back to the input node with gain k (negative phase = classic resonance;
// k ~ 3.9 self-oscillates = the "regular resonance whistle" of the hardware).
// The per-stage tanh is the discrete-transistor saturation that bounds every
// feedback loop wrapped around the filter (the hardware's "considerable
// headroom, (ab)use the distortion" character).
//
// g is passed in per sample because the cutoff is modulated at audio rate
// (cross-FM + env/LFO), see design.md 5.1:
//   fc_eff = cutoff * 2^oct,  oct = 3.5*envAmt*mod + 1.7*fm*tanh(2*y_other)
//   g = 1 - exp(-2*pi*fc_eff / sr)   (fc_eff clamped to [18, 0.45*sr])
//
// Tweaks page (filter-modes-proposal.md 5):
//   Slope = a TAP on the same 4-pole loop: tap 4 = 24 dB, tap 2 = 12 dB,
//   tap 1 = 6 dB. The resonance k is always fed from s_[4], so the loop
//   (self-oscillation threshold, Godzilla, cross-mix scream) is unchanged by
//   the slope; only the listening point moves. Each tap is trimmed
//   {4: 1.0, 2: 0.61, 1: 0.47} so whistle loudness matches (measured +3 /
//   +6.5 dB at the 12 / 6 dB taps).
//   Diode = the same ladder family, but a SINGLE-ENDED (diode) stage law
//   (v1.9.0):  f(x) = tanh(a x + b) - tanh(b)  with b = 0.20, a = cosh^2(b).
//   The bias makes the diode conduct harder on one half than the other, so a
//   signal through the diode circuit picks up EVEN harmonics the symmetric
//   ladder cannot make (measured with a 200 Hz sine at Cutoff 16 kHz, Fb 0,
//   Drive Clean: h2 -18.3 dB vs -113 dB on the ladder; at Fb 50: -28.9 vs
//   -106 dB; at Drive=Diode+12 dB: -22 dB).
//   a = 1/sech^2(b) keeps the small-signal gain f'(0) = 1, so the diode
//   circuit's linear response and level equal the ladder's at every type and
//   slope (the old law tanh(0.7x)*1.3 had gain 0.91 per stage and sat 1.4-3.9
//   dB below the ladder; now every one of the 36 combinations is within 0.25 dB
//   on noise).
//   f is monotonic and bounded in [-(1+tanh b), 1-tanh b] = [-1.1974, 0.8026],
//   so the stage saturations still bound the loop; k is still fed from s_[4].
//   Because the stage gain went from 0.91 to 1, kResDiode is rescaled by 0.91^5
//   (3.4 -> 2.12) so the resonance/scream threshold stays where it was.
//
// Multimode (v1.7.0, research/filter-matrix-spec.md): the same ladder taps also
// give BP / HP / Notch. With H = 1/(1+p) the taps are s_[k] = H^(k+1) x
// (s_[0] is the input stage, s_[1..4] the poles), so every output is a linear
// combination of x and s_[0..4]:
//   LP    tap 1 / 2 / 4  = s_[1] / s_[2] / s_[4]   (unchanged, trimmed as before)
//   HP    (1-H)^2 / (1-H)^3 / (1-H)^5              (complement of the same power)
//   BP    2 (s_[0]-s_[1]) = 2H(1-H)                (2-pole, unity peak)
//         4 (s_[1]-2s_[2]+s_[3]) = 4H^2(1-H)^2      (4-pole, unity peak)
//   (the peak of |H(1-H)| is 0.5 at cutoff, not 0.25: the spec's 4x/16x
//    factors normalise the real-H peak and leave BP 6 dB hot)
//   Notch x-2s_[0]+2s_[1] = H^2+(1-H)^2            (2-pole, null at cutoff)
//         x-4s_[0]+8s_[1]-8s_[2]+4s_[3] = (H^2+(1-H)^2)^2  (4-pole, null at cutoff)
//   8-pole BP/Notch = the 4-pole combination cascaded through a second ladder
//   state (s2_), with the caller's k on both stages.
// Note: the spec's Notch_4 form (LP4+HP4) does not null at cutoff (it measures
// 0.5 there); the squared 2-pole notch above does, and is what is implemented.
//
// No allocation; state = 5 + 5 floats; ~5 fastTanh per ladder pass.

#ifndef TIMERIZZ_LADDER_FILTER_H
#define TIMERIZZ_LADDER_FILTER_H

#include "dsp/math.h"

namespace timerizz {

using mpc::dsp::fastTanh;

class LadderFilter
{
public:
    // Which ladder circuit (Tweaks "Filter": Ladder / Diode; SVF lives in
    // Timerizz.cpp wrapping the SDK's dsp/svf.h).
    enum Model { Ladder = 0, Diode };

    // Response type (Tweaks "Type"), same order as the parameter's choices.
    enum Type { LP = 0, BP, HP, Notch };

    // Resonance maps: the diode's softer stages push the audible scream up
    // the knob, so its k map is lower (measured self-oscillation threshold
    // is the same k ~ 3.4 on the 4-pole loop for both).
    // v1.9.0: the diode stage now has unity small-signal gain (like the ladder's)
    // instead of 0.91, so the loop gain is 1/0.91^5 higher at the same k; kResDiode
    // is rescaled by 0.91^5 (3.4 -> 2.12) to keep the resonance/scream threshold
    // exactly where it was calibrated.
    static constexpr float kResLadder = 3.9f;
    static constexpr float kResDiode  = 2.12f;

    // Diode stage law (v1.9.0): single-ended biased tanh, unity small-signal gain.
    //   b = 0.20, tanh(b) = 0.19737532, a = 1/sech^2(b) = 1.04052206
    //   f(x) = tanh(a*x + b) - tanh(b)  in [-(1+tanh b), 1-tanh b] = [-1.1974, 0.8026]
    // f(0) = 0, f'(x) = a*sech^2(ax+b) > 0 (monotonic), bounded. b is kept
    // small so the asymmetry is clearly audible (h2 -18 dB) while the noise
    // level across the 36-combo grid stays within 0.25 dB of the ladder's.
    static constexpr float kDiodeBias  = 0.20f;
    static constexpr float kDiodeTanhB = 0.19737532f;   // tanh(0.20)
    static constexpr float kDiodeA     = 1.04052206f;   // 1 / sech^2(0.20) = cosh^2(0.20)

    static float diodeStage(float x)
    {
        return fastTanh(kDiodeA * x + kDiodeBias) - kDiodeTanhB;
    }

    void reset()
    {
        for (int i = 0; i < 5; ++i) { s_[i] = 0.0f; s2_[i] = 0.0f; }
    }

    // Multimode entry (v1.7.0). poles: 1, 2 or 4 for LP/HP (the tap index, so the
    // powers are H^2, H^3, H^5 as in the existing taps); 2, 4 or 8 for BP/Notch
    // (the even order, 8 = two cascaded 4-pole stages). Returns the type's output
    // for this sample. The default LP path keeps its per-tap trim; HP/BP/Notch are
    // normalised as noted above (HP unity at Nyquist, BP unity peak, Notch unity at
    // DC and Nyquist).
    float processMulti(float x, float g, float k, Model model, Type type, int poles)
    {
        // LP/HP have taps 1/2/4 only; an 8 would read past s_[4] (the plugin never
        // asks for it - BP/Notch are the only 8-pole types - but clamp defensively).
        if (poles > 4 && (type == LP || type == HP)) poles = 4;
        if (type == BP || type == Notch)
        {
            if (poles >= 8)
            {
                // 8-pole: the 4-pole combination cascaded through a second ladder.
                runStage(x, g, k, model, s_);
                const float mid = evenType(type, 4, x, s_);
                runStage(mid, g, k, model, s2_);
                return evenType(type, 4, mid, s2_);
            }
            runStage(x, g, k, model, s_);
            return evenType(type, poles, x, s_);
        }
        runStage(x, g, k, model, s_);
        if (type == LP) return s_[poles] * tapTrimFor(poles);
        return hpFor(poles, x, s_);
    }

    // x: filter input sum; g: pole coefficient for this sample's fc_eff;
    // k: resonance 0..~3.9 (0 = no resonance; only the CW side of the
    // Feedback knob maps here - the CCW side is the external regenerative
    // path in Timerizz.cpp).
    // tap: 4 (24 dB), 2 (12 dB) or 1 (6 dB) - see the header.
    // tapTrim: the per-tap output trim (1.0 / 0.61 / 0.47).
    // The original single-argument form is the v1.0.9 call and must stay
    // bit-identical: it is exactly process(x, g, k, Ladder, 4, 1.0f).
    float process(float x, float g, float k) { return processLadder(x, g, k, 4, 1.0f); }

    float process(float x, float g, float k, Model model, int tap, float tapTrim)
    {
        if (model == Ladder) return processLadder(x, g, k, tap, tapTrim);
        // Diode: the same five-stage loop with the single-ended diode law. Its
        // unity small-signal gain means the tap trims already land on the ladder's
        // level (no extra trim: measured within +-0.3 dB at every slope).
        runStage(x, g, k, Diode, s_);
        return s_[tap] * tapTrim;
    }

private:
    // One ladder pass over an arbitrary state array (the same arithmetic as
    // processLadder / the diode branch of process(), so the default path is
    // untouched: process(x,g,k) still calls processLadder directly).
    static void runStage(float x, float g, float k, Model model, float* s)
    {
        if (model == Ladder)
        {
            const float in = x - k * s[4];
            s[0] += g * (fastTanh(in)    - s[0]);
            s[1] += g * (fastTanh(s[0]) - s[1]);
            s[2] += g * (fastTanh(s[1]) - s[2]);
            s[3] += g * (fastTanh(s[2]) - s[3]);
            s[4] += g * (fastTanh(s[3]) - s[4]);
        }
        else
        {
            // Diode: single-ended biased tanh per stage (v1.9.0), one fastTanh each.
            const float in = x - k * s[4];
            s[0] += g * (diodeStage(in)   - s[0]);
            s[1] += g * (diodeStage(s[0]) - s[1]);
            s[2] += g * (diodeStage(s[1]) - s[2]);
            s[3] += g * (diodeStage(s[2]) - s[3]);
            s[4] += g * (diodeStage(s[3]) - s[4]);
        }
    }

    static float tapTrimFor(int poles)
    {
        return (poles == 4) ? 1.0f : (poles == 2 ? 0.61f : 0.47f);
    }

    // (1-H)^(poles+1): the highpass complement of the LP tap's power.
    static float hpFor(int poles, float x, const float* s)
    {
        if (poles == 1) return x - 2.0f * s[0] + s[1];                                  // (1-H)^2
        if (poles == 2) return x - 3.0f * s[0] + 3.0f * s[1] - s[2];                    // (1-H)^3
        return x - 5.0f * s[0] + 10.0f * s[1] - 10.0f * s[2] + 5.0f * s[3] - s[4];      // (1-H)^5
    }

    // BP / Notch at an even order (2 or 4). BP is scaled to unity peak; Notch is
    // the squared 2-pole notch for order 4, which nulls at cutoff.
    static float evenType(Type type, int poles, float x, const float* s)
    {
        if (poles <= 2)
        {
            if (type == BP) return 2.0f * (s[0] - s[1]);
            return x - 2.0f * s[0] + 2.0f * s[1];
        }
        if (type == BP) return 4.0f * (s[1] - 2.0f * s[2] + s[3]);
        return x - 4.0f * s[0] + 8.0f * s[1] - 8.0f * s[2] + 4.0f * s[3];
    }

    float processLadder(float x, float g, float k, int tap, float tapTrim)
    {
        // Resonance feedback: classic negative phase around all 5 sections.
        const float in = x - k * s_[4];
        s_[0] += g * (fastTanh(in)    - s_[0]);   // input stage (diff pair)
        s_[1] += g * (fastTanh(s_[0]) - s_[1]);   // pole 1
        s_[2] += g * (fastTanh(s_[1]) - s_[2]);   // pole 2
        s_[3] += g * (fastTanh(s_[2]) - s_[3]);   // pole 3
        s_[4] += g * (fastTanh(s_[3]) - s_[4]);   // pole 4 = output
        return s_[tap] * tapTrim;
    }

    float s_[5] = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
    float s2_[5] = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f};   // second ladder for the 8-pole cascade
};

} // namespace timerizz

#endif // TIMERIZZ_LADDER_FILTER_H
