// DelaySection.h - timerizz digital delay section: the 8 programs
//
// SPDX-License-Identifier: MIT
//
// The hardware's FX engine: two channels, per program 2 knob parameters
// (Para 1 / Para 2) and one fixed-depth line modulated by the shared LFO/Env
// signal (research/design.md 5.4). Input per channel is the delay input sum
// dx = gained input + Delay Feedback * previous filter output; the output d
// feeds the analog filter input sums via the Delay In knobs.
//
// Programs (all lengths/rates exactly per design.md 5.4):
//   0 Chorus/Rvb  : 2 modulated voices/ch (L 13,21 ms / R 15,23 ms),
//                   internal rate 0.1*80^p1 Hz, L/R antiphase, voice amp 0.5;
//                   mod -> chorus depth (max 2.5 ms, 25..100 % scaled);
//                   Para 2 = mix of a parallel small FDN reverb (RT 1.4 s).
//   1 Flang/Rvb   : 1 comb/ch (base L 2.2 / R 2.8 ms, feedback 0.55),
//                   internal rate 0.05*100^p1 Hz; mod -> depth 0.5..4 ms;
//                   Para 2 = parallel small reverb mix.
//   2 Wvguide I   : 4 regenerative pipes/ch (fb 0.90); Para 1/2 = pipe 1/2
//                   length 0.6*50^p ms (0.6-30 ms); pipes 3+4 fixed
//                   (L 7.3/11.7 ms, R 8.1/12.9 ms), modulated +-15 % by mod.
//   3 Wvguide II  : 6 pipes/ch (fb 0.88) tuned from pipe 1 in octave/fifth
//                   ratios; pipe 2 = Para 2 (0.3*50^p2, 0.3-15 ms); R set
//                   detuned; all lengths weakly modulated (+-2 %).
//                   ("Klingon party".)
//   4 Delay I     : 2 equal delays 3*166.7^p ms (3-500 ms), tape-bend 60 ms.
//   5 Delay II    : long 3*333.3^p1 (3-1000 ms) + short 0.6*100^p2
//                   (0.6-60 ms). (Manual quick-start program.)
//   6 Reverb I    : input HP 20*100^p1 Hz (20-2000); FDN (4 combs 29.7/37.1/
//                   41.1/43.7 ms cross-coupled + 2 allpasses, predelay 28 ms);
//                   RT = 0.3*13.3^p2 s (0.3-4 s); mod -> output LP
//                   400*2^(1.6*(0.5+0.5*mod)) Hz.
//   7 Reverb II   : same structure, combs x0.72, predelay 10 ms,
//                   RT = 0.2*12.5^p2 s (0.2-2.5 s), LP base 600 Hz, allpass
//                   order swapped (before the FDN).
//
// Delay times/lengths change with the "genre typical bend": linear
// interpolation reads + 60 ms smoothing on knob-driven times (design.md 5.2).
// All allocation happens in prepare(); reset() clears every line.
//
// Deviations from the design text (documented per contract 10):
//   - Reverb RT60 comb feedback uses the standard formula g = 10^(-3*L/RT)
//     (L = delay seconds); the design doc's "g = 10^(-3*RT/delaySec)" is the
//     same formula with the fraction inverted (typo - the printed version
//     gives g = 0 for any sane RT).
//   - Wvguide II: the design lists 7 length tokens for 6 pipes; the set used
//     here is {P1, Para2, P1/2, (2/3)P1, P1/3, P1/6} (pipe frequencies 1, -,
//     2, 1.5, 3, 6 = octaves and fifths), dropping the redundant 1/4.
//   - The delay-section inputs are DC-blocked at 8 Hz (AC coupling like the
//     hardware's A/D-D/A converters) so the regenerative combs cannot drift.
//   - Chorus small reverb variant: lines x0.72, predelay 8 ms, input HP
//     120 Hz, fixed output LP 3.5 kHz (design says only "FDN, RT 1.4 s").

#ifndef TIMERIZZ_DELAY_SECTION_H
#define TIMERIZZ_DELAY_SECTION_H

#include <cmath>
#include "dsp/math.h"
#include "dsp/delay_line.h"
#include "dsp/onepole.h"
#include "dsp/smoother.h"

namespace timerizz {

using mpc::dsp::DelayLine;
using mpc::dsp::OnePoleHP;
using mpc::dsp::OnePoleLP;
using mpc::dsp::Smoother;
using mpc::dsp::clamp;
using mpc::dsp::fastSin01;
using mpc::dsp::msToSamples;

// ---------------------------------------------------------------------------
// FDN reverb engine: 4 cross-coupled combs (orthogonal Hadamard matrix),
// 2 Schroeder allpasses, per-channel predelay, input HP and output LP.
// One instance serves the small reverb (programs 1/2) and Reverb I/II with
// per-block parameters.
// ---------------------------------------------------------------------------
class FdnReverb
{
public:
    void prepare(double sr)
    {
        sr_ = (float)sr;
        const float baseMs[4] = {29.7f, 37.1f, 41.1f, 43.7f};
        for (int i = 0; i < 4; ++i)
            fdn_[i].prepare((int)msToSamples(baseMs[i], sr) + 1);
        preL_.prepare((int)msToSamples(30.0f, sr) + 1);   // 28 ms + margin
        preR_.prepare((int)msToSamples(30.0f, sr) + 1);
        apL_.prepare((int)msToSamples(6.0f, sr) + 1);
        apR_.prepare((int)msToSamples(6.0f, sr) + 1);
        haveBlock_ = false;
        reset();
    }

    void reset()
    {
        for (auto& d : fdn_) d.reset();
        preL_.reset(); preR_.reset(); apL_.reset(); apR_.reset();
        inHpL_.reset(); inHpR_.reset(); lpL_.reset(); lpR_.reset();
        lpCount_ = 0;
    }

    // variant: 0 = small (shared by chorus/flanger), 1 = Reverb I, 2 = Reverb II.
    // RT in seconds, inHp/lpBase in Hz; lpModulated = the shared mod sweeps
    // the output LP (2^1.6 range around lpBase); predelay in ms.
    void setBlock(int variant, float rtSeconds, float inHpHz, float lpBaseHz,
                  bool lpModulated, float predelayMs, double sr)
    {
        // v1.7.2: memoised. DelaySection::setBlock calls this on every block and the body
        // runs std::pow (the four RT60 comb gains) and std::exp (the input HP cutoffs).
        // The inputs are unchanged on almost every block, and the values produced are
        // the same whenever any of them does change (sr is part of the key).
        if (haveBlock_ && variant == lastVariant_ && rtSeconds == lastRt_ && inHpHz == lastInHp_
            && lpBaseHz == lastLpBase_ && lpModulated == lastLpMod_
            && predelayMs == lastPredelay_ && sr == lastSr_)
            return;
        haveBlock_ = true;
        lastVariant_ = variant; lastRt_ = rtSeconds; lastInHp_ = inHpHz;
        lastLpBase_ = lpBaseHz; lastLpMod_ = lpModulated;
        lastPredelay_ = predelayMs; lastSr_ = sr;
        const float scale = (variant == 1) ? 1.0f : 0.72f;
        const float rt = rtSeconds < 0.1f ? 0.1f : rtSeconds;
        const float baseMs[4] = {29.7f, 37.1f, 41.1f, 43.7f};
        for (int i = 0; i < 4; ++i)
        {
            len_[i] = msToSamples(baseMs[i] * scale, sr);
            // Standard RT60 comb feedback: g = 10^(-3 * L / RT).
            g_[i] = std::pow(10.0f, -3.0f * (baseMs[i] * scale * 0.001f) / rt);
        }
        preDelay_ = msToSamples(predelayMs, sr);
        apDelay_ = msToSamples((variant == 1) ? 5.0f : 3.6f, sr);
        allpassFirst_ = (variant == 2);           // Reverb II: allpass before the FDN
        inHpL_.setCutoff(clamp(inHpHz, 10.0f, 5000.0f), sr);
        inHpR_.setCutoff(clamp(inHpHz, 10.0f, 5000.0f), sr);
        lpBase_ = lpBaseHz;
        lpModulated_ = lpModulated;
        if (!lpModulated) { lpL_.setCutoff(lpBase_, sr); lpR_.setCutoff(lpBase_, sr); }
    }

    // mod = shared LFO/Env signal (-1..1); used only when lpModulated.
    void process(float inL, float inR, float mod, float& outL, float& outR)
    {
        if (lpModulated_ && (++lpCount_ & 15u) == 0)
        {
            const float lpHz = lpBase_ * std::pow(2.0f, 1.6f * (0.5f + 0.5f * clamp(mod, -1.0f, 1.0f)));
            lpL_.setCutoff(lpHz, sr_);
            lpR_.setCutoff(lpHz, sr_);
        }

        const float hl = inHpL_.process(inL);
        const float hr = inHpR_.process(inR);
        const float pl = preL_.process(hl, preDelay_);
        const float pr = preR_.process(hr, preDelay_);

        float al = pl, ar = pr;
        if (allpassFirst_) { al = allpass(apL_, al); ar = allpass(apR_, ar); }

        // FDN core: read, orthogonal Hadamard feedback, write (read before
        // write -> every line is causal). L feeds lines 0/2, R lines 1/3.
        const float y0 = fdn_[0].readLinear(len_[0]);
        const float y1 = fdn_[1].readLinear(len_[1]);
        const float y2 = fdn_[2].readLinear(len_[2]);
        const float y3 = fdn_[3].readLinear(len_[3]);
        const float h0 = 0.5f * (y0 + y1 + y2 + y3);
        const float h1 = 0.5f * (y0 - y1 + y2 - y3);
        const float h2 = 0.5f * (y0 + y1 - y2 - y3);
        const float h3 = 0.5f * (y0 - y1 - y2 + y3);
        fdn_[0].write(al + g_[0] * h0);
        fdn_[1].write(ar + g_[1] * h1);
        fdn_[2].write(al + g_[2] * h2);
        fdn_[3].write(ar + g_[3] * h3);

        float ol = 0.5f * (y0 + y2);
        float orr = 0.5f * (y1 + y3);
        if (!allpassFirst_) { ol = allpass(apL_, ol); orr = allpass(apR_, orr); }

        outL = lpL_.process(ol);
        outR = lpR_.process(orr);
    }

private:
    // Schroeder allpass: y = w[n-d] - a*x;  w[n] = x + a*y  (|H| = 1).
    float allpass(DelayLine& dl, float x)
    {
        const float delayed = dl.readLinear(apDelay_);
        const float y = delayed - kApCoeff * x;
        dl.write(x + kApCoeff * y);
        return y;
    }

    static constexpr float kApCoeff = 0.7f;

    DelayLine fdn_[4], preL_, preR_, apL_, apR_;
    OnePoleHP inHpL_, inHpR_;
    OnePoleLP lpL_, lpR_;
    // v1.7.2: setBlock memoisation key.
    bool haveBlock_ = false;
    int lastVariant_ = -1;
    float lastRt_ = 0.0f, lastInHp_ = 0.0f, lastLpBase_ = 0.0f, lastPredelay_ = 0.0f;
    bool lastLpMod_ = false;
    double lastSr_ = 0.0;
    float len_[4] = {0.0f, 0.0f, 0.0f, 0.0f};
    float g_[4] = {0.0f, 0.0f, 0.0f, 0.0f};
    float preDelay_ = 0.0f, apDelay_ = 0.0f, lpBase_ = 3500.0f;
    bool lpModulated_ = false, allpassFirst_ = false;
    unsigned int lpCount_ = 0;
    float sr_ = 44100.0f;
};

// ---------------------------------------------------------------------------
// The delay section itself: program dispatch + per-channel line pools.
// ---------------------------------------------------------------------------
class DelaySection
{
public:
    void prepare(double sr)
    {
        sr_ = (float)sr;
        // Pipe pool (6 lines/channel, 34 ms): chorus, flanger and both
        // waveguide programs share it (one program is active at a time).
        const int pipeMax = (int)msToSamples(34.0f, sr) + 2;
        for (int i = 0; i < 6; ++i) { pipeL_[i].prepare(pipeMax); pipeR_[i].prepare(pipeMax); }
        longL_.prepare((int)msToSamples(1000.0f, sr) + 1);
        longR_.prepare((int)msToSamples(500.0f, sr) + 1);
        reverb_.prepare(sr);

        // Fixed program geometry (samples).
        chBase0L_ = msToSamples(13.0f, sr);  chBase1L_ = msToSamples(21.0f, sr);
        chBase0R_ = msToSamples(15.0f, sr);  chBase1R_ = msToSamples(23.0f, sr);
        chDepthMax_ = msToSamples(2.5f, sr);
        flBaseL_ = msToSamples(2.2f, sr);    flBaseR_ = msToSamples(2.8f, sr);
        flDepthBase_ = msToSamples(0.5f, sr); flDepthRange_ = msToSamples(3.5f, sr);
        wg3L_ = msToSamples(7.3f, sr);  wg4L_ = msToSamples(11.7f, sr);
        wg3R_ = msToSamples(8.1f, sr);  wg4R_ = msToSamples(12.9f, sr);

        timeL_.setTime(60.0f, sr); timeR_.setTime(60.0f, sr);
        p1_.setTime(60.0f, sr);    p2_.setTime(60.0f, sr);
        rvbMix_.setTime(20.0f, sr);
        reset();
    }

    void reset()
    {
        for (int i = 0; i < 6; ++i) { pipeL_[i].reset(); pipeR_[i].reset(); }
        longL_.reset(); longR_.reset();
        reverb_.reset();
        chPhase_ = 0.0f; flPhase_ = 0.0f;
        // v1.7.2: the snap below changes the smoother values, so the next setBlock() must
        // re-arm them - invalidate its memo. The reverb is marked inactive so the first
        // block that needs it starts from an empty FDN.
        haveBlock_ = false;
        rvbActive_ = false;
        // Snap the time smoothers to a sane mid value so a fresh load never
        // starts from a degenerate 0 ms target.
        timeL_.snap(msToSamples(100.0f, sr_));
        timeR_.snap(msToSamples(100.0f, sr_));
        p1_.snap(msToSamples(10.0f, sr_));
        p2_.snap(msToSamples(10.0f, sr_));
        rvbMix_.snap(0.0f);
    }

    // Per block: program (0..7) and the raw Para 1/2 plain values (0..100).
    void setBlock(int program, float para1, float para2)
    {
        // v1.7.2: memoised - Timerizz calls this on every block, and the body does
        // std::pow (program frequencies) and std::exp (the reverb cutoffs). Unchanged
        // inputs are the common case; the values produced are identical either way.
        if (haveBlock_ && program == lastProgram_ && para1 == lastPara1_ && para2 == lastPara2_)
            return;
        haveBlock_ = true;
        lastProgram_ = program; lastPara1_ = para1; lastPara2_ = para2;
        program_ = clamp(program, 0, 7);
        // The reverb is only in the chain for programs 0 and 1: leaving them invalidates
        // the active flag so a later return restarts the FDN instead of reusing old state.
        if (program_ != 0 && program_ != 1) rvbActive_ = false;
        const float q1 = clamp(para1, 0.0f, 100.0f) * 0.01f;
        const float q2 = clamp(para2, 0.0f, 100.0f) * 0.01f;
        switch (program_)
        {
        case 0:   // Chorus/Rvb
            chInc_ = (0.1f * std::pow(80.0f, q1)) / sr_;
            reverb_.setBlock(0, 1.4f, 120.0f, 3500.0f, false, 8.0f, sr_);
            rvbMix_.setTarget(q2);
            break;
        case 1:   // Flang/Rvb
            flInc_ = (0.05f * std::pow(100.0f, q1)) / sr_;
            reverb_.setBlock(0, 1.4f, 120.0f, 3500.0f, false, 8.0f, sr_);
            rvbMix_.setTarget(q2);
            break;
        case 2:   // Wvguide I: pipes 1/2 = Para 1/2 (0.6-30 ms)
            p1_.setTarget(msToSamples(0.6f * std::pow(50.0f, q1), sr_));
            p2_.setTarget(msToSamples(0.6f * std::pow(50.0f, q2), sr_));
            break;
        case 3:   // Wvguide II: pipe 1 = Para 1 (0.6-30), pipe 2 = Para 2 (0.3-15)
            p1_.setTarget(msToSamples(0.6f * std::pow(50.0f, q1), sr_));
            p2_.setTarget(msToSamples(0.3f * std::pow(50.0f, q2), sr_));
            break;
        case 4:   // Delay I: 3-500 ms both
            timeL_.setTarget(msToSamples(3.0f * std::pow(166.7f, q1), sr_));
            timeR_.setTarget(msToSamples(3.0f * std::pow(166.7f, q2), sr_));
            break;
        case 5:   // Delay II: 3-1000 ms + 0.6-60 ms
            timeL_.setTarget(msToSamples(3.0f * std::pow(333.3f, q1), sr_));
            timeR_.setTarget(msToSamples(0.6f * std::pow(100.0f, q2), sr_));
            break;
        case 6:   // Reverb I
            reverb_.setBlock(1, 0.3f * std::pow(13.3f, q2),
                             20.0f * std::pow(100.0f, q1), 400.0f, true, 28.0f, sr_);
            break;
        case 7:   // Reverb II
            reverb_.setBlock(2, 0.2f * std::pow(12.5f, q2),
                             20.0f * std::pow(100.0f, q1), 600.0f, true, 10.0f, sr_);
            break;
        }
    }

    // Per sample: dx = delay input sum per channel; mod = shared LFO/Env
    // signal; outputs d1/d2 feed the filter input sums (Delay In knobs).
    void process(float dxL, float dxR, float mod, float& d1, float& d2)
    {
        switch (program_)
        {
        case 0:   // ---------------- Chorus/Rvb ----------------
        {
            chPhase_ += chInc_;
            if (chPhase_ >= 1.0f) chPhase_ -= 1.0f;
            const float depth = chDepthMax_ * (0.25f + 0.75f * (0.5f + 0.5f * mod));
            // Two read taps per channel (write once, read twice), L/R in
            // antiphase, voice phase offsets 0 / 0.35, voice amplitude 0.5.
            pipeL_[0].write(dxL);
            pipeR_[0].write(dxR);
            const float vL = 0.5f * (pipeL_[0].readLinear(chBase0L_ + depth * fastSin01(chPhase_)) +
                                     pipeL_[0].readLinear(chBase1L_ + depth * fastSin01(chPhase_ + 0.35f)));
            const float vR = 0.5f * (pipeR_[0].readLinear(chBase0R_ + depth * fastSin01(chPhase_ + 0.5f)) +
                                     pipeR_[0].readLinear(chBase1R_ + depth * fastSin01(chPhase_ + 0.85f)));
            // v1.7.2: the FDN only runs while the reverb mix is non-zero. rvbMix_.process()
            // is still called every sample (its smoother state must advance); when the mix
            // comes back from 0 the reverb restarts empty, so no stale tail pops in.
            const float m = rvbMix_.process();
            if (m > 0.0f)
            {
                if (!rvbActive_) { reverb_.reset(); rvbActive_ = true; }
                float rvL, rvR;
                const float monoIn = 0.5f * (dxL + dxR);
                reverb_.process(monoIn, monoIn, mod, rvL, rvR);
                d1 = vL + m * rvL;
                d2 = vR + m * rvR;
            }
            else { d1 = vL; d2 = vR; }
            break;
        }
        case 1:   // ---------------- Flang/Rvb ----------------
        {
            flPhase_ += flInc_;
            if (flPhase_ >= 1.0f) flPhase_ -= 1.0f;
            // Mod -> depth 0.5..4 ms; LFO unipolar sweep so the delay never
            // clips at the 1-sample minimum; comb feedback 0.55; L/R antiphase.
            const float depth = flDepthBase_ + flDepthRange_ * (0.5f + 0.5f * mod);
            const float yl = pipeL_[0].readLinear(flBaseL_ + depth * (0.5f + 0.5f * fastSin01(flPhase_)));
            pipeL_[0].write(dxL + 0.55f * yl);
            const float yr = pipeR_[0].readLinear(flBaseR_ + depth * (0.5f + 0.5f * fastSin01(flPhase_ + 0.5f)));
            pipeR_[0].write(dxR + 0.55f * yr);
            // v1.7.2: as in Chorus/Rvb, the FDN is skipped while the reverb mix is 0.
            const float m = rvbMix_.process();
            if (m > 0.0f)
            {
                if (!rvbActive_) { reverb_.reset(); rvbActive_ = true; }
                float rvL, rvR;
                const float monoIn = 0.5f * (dxL + dxR);
                reverb_.process(monoIn, monoIn, mod, rvL, rvR);
                d1 = yl + m * rvL;
                d2 = yr + m * rvR;
            }
            else { d1 = yl; d2 = yr; }
            break;
        }
        case 2:   // ---------------- Wvguide I ----------------
        {
            const float P1 = p1_.process();
            const float P2 = p2_.process();
            const float m34 = 1.0f + 0.15f * mod;      // pipes 3+4 modulated +-15 %
            // L: {P1, P2, 7.3, 11.7} ms; R: {1.13*P1, 0.94*P2, 8.1, 12.9} ms.
            float acc = 0.0f, accr = 0.0f;
            float y = pipeL_[0].readLinear(P1);
            pipeL_[0].write(dxL + 0.90f * y); acc += y;
            y = pipeL_[1].readLinear(P2);
            pipeL_[1].write(dxL + 0.90f * y); acc += y;
            y = pipeL_[2].readLinear(wg3L_ * m34);
            pipeL_[2].write(dxL + 0.90f * y); acc += y;
            y = pipeL_[3].readLinear(wg4L_ * m34);
            pipeL_[3].write(dxL + 0.90f * y); acc += y;
            y = pipeR_[0].readLinear(1.13f * P1);
            pipeR_[0].write(dxR + 0.90f * y); accr += y;
            y = pipeR_[1].readLinear(0.94f * P2);
            pipeR_[1].write(dxR + 0.90f * y); accr += y;
            y = pipeR_[2].readLinear(wg3R_ * m34);
            pipeR_[2].write(dxR + 0.90f * y); accr += y;
            y = pipeR_[3].readLinear(wg4R_ * m34);
            pipeR_[3].write(dxR + 0.90f * y); accr += y;
            d1 = 0.25f * acc;
            d2 = 0.25f * accr;
            break;
        }
        case 3:   // ---------------- Wvguide II ----------------
        {
            const float P1 = p1_.process();
            const float P2 = p2_.process();
            const float mw = 1.0f + 0.02f * mod;       // all pipes weakly modulated
            // L: {P1, P2, P1/2, (2/3)P1, P1/3, P1/6}; R: detuned per pipe.
            float acc = 0.0f, accr = 0.0f;
            for (int i = 0; i < 6; ++i)
            {
                const float baseL = (i == 1) ? P2 : P1 * kRatios[i];
                const float lenL = baseL * mw;
                const float yl = pipeL_[i].readLinear(lenL);
                pipeL_[i].write(dxL + 0.88f * yl);
                acc += yl;
                const float lenR = baseL * kDetune[i] * mw;
                const float yr = pipeR_[i].readLinear(lenR);
                pipeR_[i].write(dxR + 0.88f * yr);
                accr += yr;
            }
            d1 = 0.25f * acc;
            d2 = 0.25f * accr;
            break;
        }
        case 4:   // ---------------- Delay I / Delay II ----------------
        case 5:
        {
            // Plain feed-forward delays, read before write (always causal).
            d1 = longL_.readLinear(timeL_.process());
            longL_.write(dxL);
            d2 = longR_.readLinear(timeR_.process());
            longR_.write(dxR);
            break;
        }
        case 6:   // ---------------- Reverb I / Reverb II ----------------
        case 7:
        default:
            reverb_.process(dxL, dxR, mod, d1, d2);
            break;
        }
    }

private:
    // Wvguide II fixed ratios from pipe 1 (index 1 = pipe 2, Para 2 driven)
    // and the R-channel detune factors.
    static constexpr float kRatios[6]  = {1.0f, 1.0f, 0.5f, 2.0f / 3.0f, 1.0f / 3.0f, 1.0f / 6.0f};
    static constexpr float kDetune[6]  = {1.07f, 0.96f, 1.11f, 0.93f, 1.05f, 0.98f};

    float sr_ = 44100.0f;
    int program_ = 5;
    DelayLine pipeL_[6], pipeR_[6];
    // v1.7.2: setBlock memoisation key + whether the FDN is currently being fed.
    bool haveBlock_ = false;
    int lastProgram_ = -1;
    float lastPara1_ = 0.0f, lastPara2_ = 0.0f;
    bool rvbActive_ = false;
    DelayLine longL_, longR_;
    FdnReverb reverb_;
    Smoother timeL_, timeR_;      // Delay I/II times (60 ms tape bend)
    Smoother p1_, p2_;            // waveguide base lengths (60 ms)
    Smoother rvbMix_;             // chorus/flanger reverb mix
    float chPhase_ = 0.0f, chInc_ = 0.0f;
    float flPhase_ = 0.0f, flInc_ = 0.0f;
    float chBase0L_ = 0, chBase1L_ = 0, chBase0R_ = 0, chBase1R_ = 0, chDepthMax_ = 0;
    float flBaseL_ = 0, flBaseR_ = 0, flDepthBase_ = 0, flDepthRange_ = 0;
    float wg3L_ = 0, wg4L_ = 0, wg3R_ = 0, wg4R_ = 0;
};

} // namespace timerizz

#endif // TIMERIZZ_DELAY_SECTION_H
