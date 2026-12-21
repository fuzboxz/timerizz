// Timerizz - time-woven stereo filter feedback matrix for the MPC
// by Fuzboxz. An unofficial, independent software recreation inspired by the
// Jomox T-Resonator MK II designed by Juergen Michaelis (see README.md).
//
// SPDX-License-Identifier: MIT
//
// Signal flow (research/design.md 5.1, the binding contract):
//   in -> gain/sat (loudness-compensated: adds harmonics at ~constant level)
//        -> [mono env follower + peak -> LFO (retrig, shape) -> mod]
//   delay in  : dx  = dcblock(g + delayFB * yPrev)     (yPrev = filter out, z^-1)
//   delay out : d   = Program(dx; para1, para2, mod)     (8 programs)
//   filter in : x   = g + mixCross * yOtherPrev + delayIn * d
//                    + (feedback<0 ? 1.25*|fb| * LP120(dcblock15(yPrev)) : 0)
//   ladder    : y   = Ladder4(x, cutoff * 2^(3.5*envAmt*mod + 1.7*fm*tanh(2*yOtherPrev)),
//                              k = 3.9 * max(0, fb)^2)      (v1.10.0 taper, see below)
//   out       : dry + (dcblock8(y) - dry)*mix -> level -> limiter softclip
//
// Feedback CW (positive plain) = classic in-ladder resonance (whistle);
// CCW = the external regenerative 15-120 Hz "Godzilla" loop, bounded by the
// ladder's per-stage tanh and the output soft clip. All feedback paths use
// the previous sample's ladder outputs (z^-1), so there are no delay-free
// loops anywhere in the matrix.
//
// Feedback knob taper (v1.10.0): the CW resonance uses max(0, fb)^2, not fb
// (0 -> 0 and 1 -> 1 exactly, so Feedback 0 and +100 % are unchanged). The old
// linear map reached the ladder's self-oscillation (infinite feedback) at
// Feedback ~72-77 % and was already very resonant at 50 %; with the square law
// the measured onset is 85-98 % (cutoff dependent) and 50 % is a quarter of the
// old k. The CCW regenerative path stays linear (the Godzilla Bass preset is
// calibrated at -28 %).

#include "mpc_plugin.h"
#include "dsp/math.h"
#include "dsp/smoother.h"
#include "dsp/onepole.h"
#include "dsp/oscillator.h"
#include "dsp/noise.h"
#include "LadderFilter.h"
#include "DelaySection.h"
#include "DelayChar.h"
#include "Tweaks.h"

using namespace mpc::dsp;
using timerizz::LadderFilter;
using timerizz::DelaySection;
using timerizz::DelayChar;
using timerizz::SVFModel;
using timerizz::DriveStage;
using timerizz::DriveMakeup;
using timerizz::Halfband2x;

class Timerizz : public mpc::Plugin
{
public:
    // Order is identity: matches plugin.json "knobs"/"shiftKnobs" (0-based)
    // and build/params.json. Never reorder once released. See design.md 2.
    enum Params
    {
        kLimiter = 0,  // On/Off output soft limiter (addition; harmless at param 0)
        kGain,         // dB, input sensitivity + drive
        kLfoRate,      // Hz, sine LFO 0.15..22
        kLfoInt,       // %, center 0: left env*LFO, right free LFO
        kEnvAmt1,      // %, bipolar env/LFO -> cutoff 1
        kEnvAmt2,      // %, bipolar env/LFO -> cutoff 2
        kCutoff1,      // Hz, ladder 1 base cutoff
        kCutoff2,      // Hz, ladder 2 base cutoff
        kFeedback1,    // %, center 0: CW resonance, CCW regenerative sub-bass
        kFeedback2,    // %, same for filter 2
        kMix21,        // %, bipolar: filter 2 out -> filter 1 in
        kMix12,        // %, bipolar: filter 1 out -> filter 2 in
        kFm21,         // %, filter 2 out -> filter 1 cutoff FM
        kFm12,         // %, filter 1 out -> filter 2 cutoff FM
        kProgram,      // delay program 0..7
        kPara1,        // program-dependent parameter 1
        kPara2,        // program-dependent parameter 2
        kDelayIn1,     // %, bipolar: delay 1 out -> filter 1 in
        kDelayIn2,     // %, bipolar: delay 2 out -> filter 2 in
        kDelayFb1,     // %, bipolar: filter 1 out -> delay 1 in
        kDelayFb2,     // %, bipolar: filter 2 out -> delay 2 in
        kMix,          // % wet (addition; 100 = authentic)
        kLevel,        // dB output (addition)
        kLfoShape,     // LFO waveform (addition; 0..5, Sine = authentic hardware)
        // --- Tweaks page (stage 1; appended, never reordered) -----------------
        kFilterModel,  // 24: Ladder / SVF / Diode (which filter circuit)
        kSlope,        // 25: 24 / 12 / 6 dB (a tap on the ladder loop; SVF 2-/1-pole)
        kFilterType,   // 26: LP / BP / HP / Notch (all circuits since v1.7)
        kFbTap,        // 27: Filter / Pre / Delay (where the regenerative path taps)
        kDriveType,    // 28: Clean / Asym / Diode / Fuzz / Fold (input shaper)
        kDriveAmt,     // 29: retired (was Drive Lvl; registered, never read - v1.4)
        kOutTrim,      // 30: dB, per-model output trim (0 = v1.0.9)
        kHq,           // 31: Off / 2x / 4x oversampling of the whole feedback matrix (stage 2)
        // --- delay tweaks (v1.8.0; appended, never reordered) ------------------
        kDelayChar,    // 32: Chip / Clean / Lofi / BBD (delay path character)
        kProgMorph,    // 33: Off / 250 ms / 1 s (crossfade between delay programs)
        kNumParams
    };

    static mpc::PluginInfo makeInfo()
    {
        mpc::PluginInfo i;
        i.name = "Timerizz";
        i.vendor = "Fuzboxz";
        i.uniqueId = MPC_FOURCC('T', 'm', 'r', 'z');   // == "uid" in plugin.json
        i.version = 1000;                              // 1.0.0.0
        i.isInstrument = false;                        // effect
        i.numInputs = 2;
        i.numOutputs = 2;
        i.tailSamples = 176400;                        // 4 s at 44.1 kHz: the longest reverb tail (Reverb I RT 4 s)
        return i;
    }

    Timerizz() : mpc::Plugin(makeInfo())
    {
        using namespace mpc;
        // --- additions (software-only) --------------------------------------
        addParam(boolParam ("limiter", "Limiter", true));                     // 0: host-nudge-safe
        // --- analog section --------------------------------------------------
        addParam(floatParam("gain",     "Distortion", 0.0f,  40.0f,    0.0f,  "dB", 1));
        addParam(logParam  ("lfo_rate", "LFO Rate",   0.15f, 22.0f,    2.0f,  "Hz", 2));
        addParam(floatParam("lfo_int",  "LFO Intens", -100.0f, 100.0f,  0.0f,  "%", 0));
        addParam(floatParam("env_amt1", "Env Amt 1",  -100.0f, 100.0f,  0.0f,  "%", 0));
        addParam(floatParam("env_amt2", "Env Amt 2",  -100.0f, 100.0f,  0.0f,  "%", 0));
        addParam(logParam  ("cutoff1",  "Cutoff 1",   20.0f, 16000.0f, 600.0f, "Hz", 0));
        addParam(logParam  ("cutoff2",  "Cutoff 2",   20.0f, 16000.0f, 600.0f, "Hz", 0));
        addParam(floatParam("feedback1","Feedback 1", -100.0f, 100.0f,  0.0f,  "%", 0));
        addParam(floatParam("feedback2","Feedback 2", -100.0f, 100.0f,  0.0f,  "%", 0));
        addParam(floatParam("mix21",    "Mix 2-1",    -100.0f, 100.0f,  0.0f,  "%", 0));
        addParam(floatParam("mix12",    "Mix 1-2",    -100.0f, 100.0f,  0.0f,  "%", 0));
        addParam(floatParam("fm21",     "FM 2-1",     0.0f,  100.0f,   0.0f,  "%", 0));
        addParam(floatParam("fm12",     "FM 1-2",     0.0f,  100.0f,   0.0f,  "%", 0));
        // --- digital delay section -------------------------------------------
        addParam(choiceParam("program", "Program",
            {"Chorus/Rvb", "Flang/Rvb", "Wvguide I", "Wvguide II",
             "Delay I", "Delay II", "Reverb I", "Reverb II"}, 5));            // 14
        addParam(floatParam("para1",    "Para 1",     0.0f,  100.0f,   50.0f,  "%", 0));
        addParam(floatParam("para2",    "Para 2",     0.0f,  100.0f,   50.0f,  "%", 0));
        addParam(floatParam("delay_in1","Delay In 1", -100.0f, 100.0f,  0.0f,  "%", 0));
        addParam(floatParam("delay_in2","Delay In 2", -100.0f, 100.0f,  0.0f,  "%", 0));
        addParam(floatParam("delay_fb1","Delay FB 1", -100.0f, 100.0f,  0.0f,  "%", 0));
        addParam(floatParam("delay_fb2","Delay FB 2", -100.0f, 100.0f,  0.0f,  "%", 0));
        // --- additions --------------------------------------------------------
        addParam(floatParam("mix",      "Mix",        0.0f,  100.0f, 100.0f,  "%", 0));
        addParam(floatParam("level",    "Level",     -60.0f,   6.0f,   0.0f,  "dB", 1));
        addParam(choiceParam("lfo_shape", "LFO Shape",
            {"Sine", "Tri", "Saw", "Sqr", "S+H", "Random"}, 0));
        // --- Tweaks page: hardware-level circuit choices (research/filter-modes-proposal.md 3).
        // Every default reproduces v1.0.9 exactly: Ladder, 24 dB, LP, Filter tap, Clean, 0 %, 0 dB.
        addParam(choiceParam("filter_model", "Filter",
            {"Ladder", "SVF", "Diode"}, 0));                                 // 24
        addParam(choiceParam("slope", "Slope",
            {"24 dB", "12 dB", "6 dB"}, 0));                                 // 25
        addParam(choiceParam("filter_type", "Type",
            {"LP", "BP", "HP", "Notch"}, 0));                                // 26
        addParam(choiceParam("fb_tap", "FB Tap",
            {"Filter", "Pre", "Delay"}, 0));                                 // 27
        addParam(choiceParam("drive_type", "Drive",
            {"Clean", "Asym", "Diode", "Fuzz", "Fold"}, 0));                 // 28
        // v1.4 retired Drive Lvl (the models apply at full strength); the parameter stays
        // registered (append-only) but is never read, so its name says so (v1.7.2).
        addParam(floatParam("drive_amt", "Drive Lvl (retired)", 0.0f, 100.0f, 0.0f, "%", 0));   // 29
        addParam(floatParam("out_trim", "Level Trim", -12.0f, 12.0f, 0.0f, "dB", 1));  // 30
        // --- HQ (stage 2): the whole matrix at 2x / 4x the host rate. Off = the 1x path exactly.
        // Default 2x: filter-level cross-FM measures -19.0 dB of aliasing at 1x against
        // -27.2 dB at 2x (4x is the band-limited reference), and the hardware's FM is
        // analog, i.e. alias-free - so 2x is the fidelity default, not an option. 4x is
        // for extreme FM and costs ~2x the CPU of 2x. The delay lines for all three
        // rates are prepared up front, so this default allocates nothing at runtime.
        addParam(choiceParam("hq", "Oversampling", {"Off", "2x", "4x"}, 1));            // 31
        // --- delay tweaks (v1.8.0; appended). Defaults reproduce v1.7.2 exactly. -------
        // Delay Char: the character of the delay path (send and return). Chip = the
        // fixed 18 kHz converter band-limit (default, bit-identical to v1.7.2), Clean =
        // no band-limit, Lofi = early-digital sample-and-hold + 8-bit, BBD = bucket-brigade.
        addParam(choiceParam("delay_char", "Delay Char", {"Chip", "Clean", "Lofi", "BBD"}, 0));   // 32
        // Program Morph: crossfade the delay output from the old delay program to the new
        // one over 250 ms or 1 s instead of switching at once. Off = v1.7.2 behaviour.
        addParam(choiceParam("prog_morph", "Program Morph", {"Off", "250 ms", "1 s"}, 0));       // 33
        if (numParams() != kNumParams) mpc::log("Timerizz: parameter count mismatch");

        // Built-in programs (plain values, parameter order; see design.md 6).
        // Program 0 (Neutral LP) is the INIT patch: NO overrides at all - every
        // parameter at its default, Mix 100 % (fully wet = the authentic hardware
        // path), no modulation, no delay, no feedback.
        // Programs 1-7 are a spice-insert's toolkit: Timerizz adds tonal variation
        // and experimentation to the original sound (drum loops etc.) with the dry
        // signal still present, so each sets Mix to 35-70 % instead of 100 %. The
        // Mix PARAMETER's own default stays 100 %, so a host that resets a
        // parameter, or a user who dials Mix back up, still gets the untouched
        // effect.
        // v1.0.1: every program 1-7 now carries audible modulation instead of
        // static settings. The cutoff modulation depth is Env Amt x LFO Int (the
        // shared LFO also drives one parameter of 6 of the 8 delay programs), so a
        // program that sets LFO Int without Env Amt 1/2 - as Quick Start used to -
        // did nothing at all. Each of 1-7 therefore sets both, and a few use the
        // Tweaks palette: Scream Narrow = SVF circuit + BP type, Klingon Party =
        // Drive Asym + cross-FM + LFO Shape S+H, Scream Narrow = LFO Shape Tri,
        // Space Reverb = Delay Char BBD.
        auto program = [this](const char* name, std::initializer_list<std::pair<int, float>> overrides)
        {
            std::vector<float> v((size_t)numParams());
            for (int i = 0; i < numParams(); ++i) v[(size_t)i] = param(i).def;
            for (const auto& o : overrides) v[(size_t)o.first] = o.second;
            addProgram(name, std::move(v));
        };
        program("Neutral LP",     {});                                            // INIT: all defaults
        program("Quick Start",    {{kProgram, 5}, {kLfoRate, 3.0f}, {kLfoInt, 45.0f},
                                   {kEnvAmt1, 30.0f}, {kEnvAmt2, 30.0f},
                                   {kCutoff1, 900.0f}, {kCutoff2, 900.0f},
                                   {kDelayIn1, 18.0f}, {kDelayIn2, 18.0f},
                                   {kDelayFb1, 25.0f}, {kDelayFb2, 25.0f},
                                   {kMix, 60.0f}});
        program("Godzilla Bass",  {{kFeedback1, -55.0f}, {kFeedback2, -55.0f},
                                   {kCutoff1, 170.0f}, {kCutoff2, 170.0f},
                                   {kProgram, 5}, {kDelayIn1, 15.0f}, {kDelayIn2, 15.0f},
                                   {kDelayFb1, 25.0f}, {kDelayFb2, 25.0f},
                                   {kEnvAmt1, 15.0f}, {kEnvAmt2, 15.0f},
                                   {kLfoInt, -20.0f}, {kLfoRate, 0.6f},
                                   {kLevel, 8.0f}, {kMix, 70.0f}});
        program("Klingon Party",  {{kProgram, 3}, {kDelayFb1, 40.0f}, {kDelayFb2, 40.0f},
                                   {kDelayIn1, 35.0f}, {kDelayIn2, 35.0f},
                                   {kFeedback1, 22.0f}, {kFeedback2, 22.0f},
                                   {kPara1, 35.0f}, {kPara2, 55.0f},
                                   {kCutoff1, 900.0f}, {kCutoff2, 900.0f},
                                   {kEnvAmt1, 25.0f}, {kEnvAmt2, 25.0f},
                                   {kLfoInt, 30.0f}, {kLfoRate, 1.2f},
                                   {kFm21, 20.0f}, {kFm12, 20.0f},
                                   {kDriveType, 1.0f}, {kLfoShape, 4.0f},
                                   {kMix, 55.0f}});
        program("Scream Narrow",  {{kMix21, 40.0f}, {kMix12, -40.0f},
                                   {kFeedback1, 32.0f}, {kFeedback2, 32.0f},
                                   {kCutoff1, 1400.0f}, {kCutoff2, 1400.0f}, {kProgram, 5},
                                   {kEnvAmt1, 20.0f}, {kEnvAmt2, 20.0f},
                                   {kLfoInt, 35.0f}, {kLfoRate, 2.5f},
                                   {kFilterModel, 1.0f}, {kFilterType, 1.0f},
                                   {kLfoShape, 1.0f},
                                   {kLevel, 4.0f}, {kMix, 45.0f}});
        program("Membrane",       {{kProgram, 2}, {kLfoInt, -45.0f}, {kLfoRate, 1.6f},
                                   {kEnvAmt1, 45.0f}, {kEnvAmt2, 45.0f},
                                   {kDelayIn1, 32.0f}, {kDelayIn2, 32.0f},
                                   {kPara1, 26.0f}, {kPara2, 38.0f},
                                   {kCutoff1, 450.0f}, {kCutoff2, 450.0f},
                                   {kMix, 55.0f}});
        program("Chorus Wash",    {{kProgram, 0}, {kPara1, 32.0f}, {kPara2, 28.0f},
                                   {kLfoInt, 45.0f}, {kLfoRate, 0.7f},
                                   {kFeedback1, 12.0f}, {kFeedback2, 12.0f},
                                   {kDelayIn1, 55.0f}, {kDelayIn2, 55.0f},
                                   {kEnvAmt1, 26.0f}, {kEnvAmt2, 26.0f},
                                   {kMix, 50.0f}});
        program("Space Reverb",   {{kProgram, 6}, {kPara1, 16.0f}, {kPara2, 68.0f},
                                   {kDelayIn1, 34.0f}, {kDelayIn2, 34.0f},
                                   {kLfoInt, 22.0f}, {kLfoRate, 0.9f},
                                   {kCutoff1, 2400.0f}, {kCutoff2, 2400.0f},
                                   {kEnvAmt1, 12.0f}, {kEnvAmt2, 12.0f},
                                   {kDelayChar, 3.0f},
                                   {kMix, 35.0f}});
    }

    void prepare(double sampleRate, int maxBlockSize) override
    {
        srHost_ = (float)sampleRate;
        // v1.7.2: honour the host's announced maximum block size instead of assuming 512.
        // The HQ buffers hold one full block at 4x; allocation happens only here.
        maxBlock_ = (maxBlockSize > kMaxBlock) ? maxBlockSize : kMaxBlock;
        {
            const size_t hiSize = (size_t)maxBlock_ * 4u;
            hiInL_.assign(hiSize, 0.0f);  hiInR_.assign(hiSize, 0.0f);
            hiOutL_.assign(hiSize, 0.0f); hiOutR_.assign(hiSize, 0.0f);
        }
        // HQ (stage 2): one fully-prepared delay section per rate, allocated here, never in
        // process(). DelaySection keeps every length in samples, so each rate is prepared at
        // its own sample rate; the active one is chosen at a block boundary (see applyRate).
        // v1.8.0 Program Morph: two delay engines per rate, [0] the active engine and [1]
        // its partner for the program crossfade (rate index 0 = 1x, 1 = 2x, 2 = 4x).
        delayEng_[0][0].prepare(sampleRate);       delayEng_[0][1].prepare(sampleRate);
        delayEng_[1][0].prepare(2.0 * sampleRate); delayEng_[1][1].prepare(2.0 * sampleRate);
        delayEng_[2][0].prepare(4.0 * sampleRate); delayEng_[2][1].prepare(4.0 * sampleRate);
        for (auto* s : { &hbIn1_, &hbIn2_, &hbInR_, &hbOut1_, &hbOut2_, &hbOutR_ }) s->reset();
        rate_ = 0;                      // force applyRate() to run for the 1x path below
        applyRate(1);
        // Settle on the rate the first block will actually use, so the host sees the
        // right latency (v1.7.2) at load instead of only after the first process() call.
        // The first process() call's applyRate() is then a no-op.
        applyRate(hqToRate(getInt(kHq)));
        makeup_.init();                       // the 128-point multi-sine table (proposal A.2)
        reset();
    }

    // (Re)derive every rate-dependent coefficient for the effective rate effRate = rate * srHost_.
    // All of these are O(1) coefficient updates (no allocation), so this is safe at a block
    // boundary when HQ changes. Delay lines are pre-prepared per rate; only the pointer moves.
    void applyRate(int rate)
    {
        if (rate == rate_) return;
        const int oldRi = rateIdx_;
        rate_ = rate;
        rateIdx_ = rateIndex(rate);
        // A Program Morph never straddles a rate change: finish it on the old rate (the
        // incoming engine is promoted to the active one) and continue on the new pair.
        if (morphing_)
        {
            actIdx_[oldRi] = 1 - actIdx_[oldRi];
            morphing_ = false;
        }
        // Report the resampler latency to the host (v1.7.2): the halfband round trip is
        // 62 samples at the band's own rate -> 31 host samples at 2x, 62/2 + 62/4 = 46.5
        // (47) at 4x, 0 at Off. Measured impulse peak (input at 500, Mix = 0): 530 at 2x
        // and 546 at 4x - the half-sample offset is the interpolator's phase.
        {
            const int lat = latencyForRate(rate);
            if (info().latencySamples != lat) setLatency(lat);
        }
        const double eff = (double)rate * (double)srHost_;
        sr_ = (float)eff;
        nyq45_ = 0.45f * sr_;
        // Modulation section coefficients (shared, mono).
        envAtt_ = onePoleCoeff(1.0f, eff);      // snappy attack
        envRel_ = onePoleCoeff(120.0f, eff);    // release
        peakDecay_ = std::exp(-1.0f / (0.03f * eff));
        refractory_ = (int)(0.005f * eff);
        lfo_.setSampleRate(eff);
        // Godzilla regenerative path: DC block 15 Hz + LP 120 Hz.
        dc15_1_.prepare(eff, 15.0f); dc15_2_.prepare(eff, 15.0f);
        regLP1_.setCutoff(120.0f, eff); regLP2_.setCutoff(120.0f, eff);
        // Delay-section inputs are AC coupled like the hardware A/D-D/A.
        dcDxL_.prepare(eff, 8.0f); dcDxR_.prepare(eff, 8.0f);
        // Output DC blocker.
        dcOutL_.prepare(eff, 8.0f); dcOutR_.prepare(eff, 8.0f);
        delay_ = &delayEng_[rateIdx_][actIdx_[rateIdx_]];
        delayAlt_ = &delayEng_[rateIdx_][1 - actIdx_[rateIdx_]];
        // Each rate owns its own delay buffers. Without clearing the newly selected one,
        // switching 2x -> 4x -> 2x would replay the stale 2x tail (v1.7.2). The first call
        // from prepare() is followed by reset() anyway, so this only affects HQ switches.
        delay_->reset();
        delay_->setBlock(getInt(kProgram), get(kPara1), get(kPara2));
        // Delay character (v1.8.0): the delay path's converter character, replacing the
        // fixed 18 kHz band-limit (Chip = the same band-limit, bit-identical).
        charL_.prepare(eff); charR_.prepare(eff);
        charL_.setKind(getInt(kDelayChar), eff);
        charR_.setKind(getInt(kDelayChar), eff);
        // Parameter smoothing (~20 ms) on everything that touches audio.
        for (auto* s : { &drive_, &mixN_, &level_, &lfoIntn_, &envAmt1n_, &envAmt2n_,
                         &cut1_, &cut2_, &fb1n_, &fb2n_, &mix21n_, &mix12n_,
                         &fm21n_, &fm12n_, &dIn1n_, &dIn2n_, &dFb1n_, &dFb2n_ })
            s->setTime(20.0f, eff);
        // Tweaks page (stage 1).
        outTrim_.setTime(20.0f, eff);
        svf1_.setSampleRate(eff); svf2_.setSampleRate(eff);
        dcDriveL_.prepare(eff, 15.0f); dcDriveR_.prepare(eff, 15.0f);
        lastFc1_ = -1.0f; lastFc2_ = -1.0f;   // recompute ladder g (new sr)
    }

    void reset() override
    {
        ladder1_.reset(); ladder2_.reset();
        for (int r = 0; r < 3; ++r) for (int e = 0; e < 2; ++e) delayEng_[r][e].reset();
        for (auto* s : { &hbIn1_, &hbIn2_, &hbInR_, &hbOut1_, &hbOut2_, &hbOutR_ }) s->reset();
        charL_.reset(); charR_.reset();
        rng_.reseed(kLfoSeed);            // deterministic, reproducible renders
        shVal_ = 0.0f; rndFrom_ = 0.0f; rndTo_ = 0.0f;
        retrigLfo(getInt(kLfoShape));     // retrigger convention (samples for S+H/Random)
        env_ = 0.0f; peakHold_ = 0.0f; refractoryLeft_ = 0;
        y1z_ = 0.0f; y2z_ = 0.0f;
        msqL_ = 0.0f; msqR_ = 0.0f;   // silence -> linear-regime makeup
        mkL_ = 1.0f; mkR_ = 1.0f;     // first block after reset = unity
        dc15_1_.reset(); dc15_2_.reset(); regLP1_.reset(); regLP2_.reset();
        dcDxL_.reset(); dcDxR_.reset(); dcOutL_.reset(); dcOutR_.reset();
        lastFc1_ = -1.0f; lastFc2_ = -1.0f;   // recompute ladder g (new sr)
        // Snap smoothers to current parameter values (no glides after resume).
        drive_.snap(driveTarget(get(kGain)));
        mixN_.snap(get(kMix) * 0.01f);
        level_.snap(dbToGain(get(kLevel)));
        lfoIntn_.snap(get(kLfoInt) * 0.01f);
        envAmt1n_.snap(get(kEnvAmt1) * 0.01f);
        envAmt2n_.snap(get(kEnvAmt2) * 0.01f);
        cut1_.snap(get(kCutoff1));
        cut2_.snap(get(kCutoff2));
        fb1n_.snap(get(kFeedback1) * 0.01f);
        fb2n_.snap(get(kFeedback2) * 0.01f);
        mix21n_.snap(get(kMix21) * 0.01f);
        mix12n_.snap(get(kMix12) * 0.01f);
        fm21n_.snap(get(kFm21) * 0.01f);
        fm12n_.snap(get(kFm12) * 0.01f);
        dIn1n_.snap(get(kDelayIn1) * 0.01f);
        dIn2n_.snap(get(kDelayIn2) * 0.01f);
        dFb1n_.snap(get(kDelayFb1) * 0.01f);
        dFb2n_.snap(get(kDelayFb2) * 0.01f);
        // Tweaks page (stage 1).
        outTrim_.snap(dbToGain(get(kOutTrim)));
        svf1_.reset(); svf2_.reset();
        dcDriveL_.reset(); dcDriveR_.reset();
        // Program Morph state (v1.8.0): a state load cancels any crossfade and snaps the
        // active engine to the current program. delay_/delayAlt_ are re-pointed from the
        // per-rate bookkeeping so they can never disagree with actIdx_.
        morphing_ = false; morphPos_ = 0; morphLen_ = 0;
        oldProgram_ = -1;
        delay_ = &delayEng_[rateIdx_][actIdx_[rateIdx_]];
        delayAlt_ = &delayEng_[rateIdx_][1 - actIdx_[rateIdx_]];
        curProgram_ = getInt(kProgram);
        curPara1_ = get(kPara1);
        curPara2_ = get(kPara2);
        delay_->setBlock(curProgram_, curPara1_, curPara2_);
    }

    // A Smoother read once per block (v1.7.2): if it is not moving (its value already
    // equals its target) it stays constant for the whole block, because targets are set
    // only once per block above. In that case the per-sample process() call is skipped
    // and the held value is returned. Smoother::process() with value == target returns
    // target every sample, so the audio is bit-identical - this only removes work in
    // the common (knob not moving) case.
    struct BlockSmoother
    {
        Smoother* s_ = nullptr;
        float held_ = 0.0f;
        bool moving_ = true;
        void arm(Smoother& s) { s_ = &s; moving_ = s.isSmoothing(); held_ = s.value(); }
        float next() { return moving_ ? s_->process() : held_; }
    };

    void process(mpc::ProcessContext& ctx) override
    {
        // ----- per block: read parameters once, set smoother targets -------
        drive_.setTarget(driveTarget(get(kGain)));
        mixN_.setTarget(get(kMix) * 0.01f);
        level_.setTarget(dbToGain(get(kLevel)));
        lfoIntn_.setTarget(get(kLfoInt) * 0.01f);
        envAmt1n_.setTarget(get(kEnvAmt1) * 0.01f);
        envAmt2n_.setTarget(get(kEnvAmt2) * 0.01f);
        cut1_.setTarget(get(kCutoff1));
        cut2_.setTarget(get(kCutoff2));
        fb1n_.setTarget(get(kFeedback1) * 0.01f);
        fb2n_.setTarget(get(kFeedback2) * 0.01f);
        mix21n_.setTarget(get(kMix21) * 0.01f);
        mix12n_.setTarget(get(kMix12) * 0.01f);
        fm21n_.setTarget(get(kFm21) * 0.01f);
        fm12n_.setTarget(get(kFm12) * 0.01f);
        dIn1n_.setTarget(get(kDelayIn1) * 0.01f);
        dIn2n_.setTarget(get(kDelayIn2) * 0.01f);
        dFb1n_.setTarget(get(kDelayFb1) * 0.01f);
        dFb2n_.setTarget(get(kDelayFb2) * 0.01f);
        lfo_.setFrequency(clamp(get(kLfoRate), 0.15f, 22.0f));
        const bool limiter = getBool(kLimiter);
        const int lfoShape = getInt(kLfoShape);       // 0..5: Sine Tri Saw Sqr S+H Random
        // Tweaks page: circuit choices read once per block (block-boundary switch,
        // like Program), continuous ones smoothed.
        outTrim_.setTarget(dbToGain(get(kOutTrim)));
        const int filterModel = getInt(kFilterModel);     // 0 Ladder, 1 SVF, 2 Diode
        const int slope = getInt(kSlope);                 // 0 = 24 dB, 1 = 12 dB, 2 = 6 dB
        const int filterType = getInt(kFilterType);       // LP BP HP Notch (SVF)
        // v1.7: every (circuit x type x slope) combination is a real filter - all three
        // circuits implement LP/BP/HP/Notch, so nothing is coerced and no control is
        // hidden. Slope is the rolloff in dB/oct, so the pole count follows from it:
        //   LP / HP  : 6 / 12 / 24 dB -> 1 / 2 / 4 poles
        //   BP / Notch: 6 / 12 / 24 dB -> 2 / 4 / 8 poles (a bandpass needs two poles
        //               for 6 dB/oct skirts; 8 poles are two cascaded 4-pole stages)
        static const int kPolesWide[3] = {4, 2, 1};      // LP/HP at 24, 12, 6 dB
        static const int kPolesBand[3] = {8, 4, 2};      // BP/Notch at 24, 12, 6 dB
        const bool wideType = (filterType == 0 || filterType == 2);   // LP or HP
        const int poles = wideType ? kPolesWide[slope] : kPolesBand[slope];
        const int fbTap = getInt(kFbTap);                 // 0 Filter, 1 Pre, 2 Delay
        const int driveType = getInt(kDriveType);         // Clean Asym Diode Fuzz Fold
        // v1.4: Drive Lvl (param 29) is retired - the selected model applies at full strength
        // and Distortion (param 1) sets how hard it is driven. Param 29 stays registered
        // (parameters are append-only) but is no longer read.
        const float driveMix = (driveType != DriveStage::Clean) ? 1.0f : 0.0f;
        const bool isSVF = (filterModel == 1);
        const int tap = (slope == 0) ? 4 : (slope == 1 ? 2 : 1);
        const float tapTrim = (slope == 0) ? 1.0f : (slope == 1 ? 0.61f : 0.47f);
        const LadderFilter::Model lm = (filterModel == 2) ? LadderFilter::Diode : LadderFilter::Ladder;
        const float kMap = (filterModel == 2) ? LadderFilter::kResDiode : LadderFilter::kResLadder;

        // HQ (stage 2): the whole matrix at 2x / 4x. Block-boundary switch; at rate 1 the
        // loop below runs the untouched v1.1.0 path on the host buffers directly.
        const int hq = getInt(kHq);
        applyRate(hqToRate(hq));
        const int R = rate_;
        // --- Delay Char + Program Morph (v1.8.0), read once per block -----------
        // Delay Char: the delay path's converter character (Chip / Clean / Lofi / BBD).
        const int charKind = getInt(kDelayChar);
        charL_.setKind(charKind, sr_);
        charR_.setKind(charKind, sr_);
        // Program Morph: when the delay Program changes and the tweak is on, crossfade
        // the delay output from the outgoing engine (delay_) to the incoming partner
        // (delayAlt_) over 250 ms or 1 s. Off = the v1.7.2 instant switch.
        const int program = getInt(kProgram);
        const float para1 = get(kPara1);
        const float para2 = get(kPara2);
        const int morphKind = getInt(kProgMorph);
        if (morphing_ && program != curProgram_)
        {
            // A second Program change mid-crossfade: finish the running crossfade at once
            // (the incoming engine becomes the active one) so the new crossfade starts
            // from it instead of jumping back to the oldest program.
            actIdx_[rateIdx_] = 1 - actIdx_[rateIdx_];
            std::swap(delay_, delayAlt_);
            morphing_ = false;
        }
        if (!morphing_)
        {
            if (morphKind > 0 && program != curProgram_)
            {
                // Start a crossfade: the partner restarts from clean lines and takes the
                // new program; the outgoing snapshot is frozen for the length of the fade.
                delayAlt_->reset();
                delayAlt_->setBlock(program, para1, para2);
                oldProgram_ = curProgram_; oldP1_ = curPara1_; oldP2_ = curPara2_;
                morphLen_ = (int)((morphKind == 2 ? 1.0f : 0.25f) * sr_);
                if (morphLen_ < 1) morphLen_ = 1;
                morphPos_ = 0;
                morphing_ = true;
            }
            else
            {
                delay_->setBlock(program, para1, para2);
            }
            curProgram_ = program; curPara1_ = para1; curPara2_ = para2;
        }
        if (morphing_)
        {
            delay_->setBlock(oldProgram_, oldP1_, oldP2_);    // outgoing: frozen snapshot
            delayAlt_->setBlock(program, para1, para2);        // incoming: live params
        }
        // Limiter headroom (v1.6): the limiter runs at the matrix rate and the decimation
        // halfband overshoots the limited signal - measured +3.1 dBFS at 4x (SVF HP +
        // resonance + Level Trim 12), and heavier limiting makes the waveform squarer,
        // which overshoots more. Ceilings measured against the two worst cases:
        //   0.68 -> +0.7 dBFS, 0.60 -> -0.3, 0.52 -> -1.4
        // 0.60 is the highest ceiling that keeps the host-rate output at or below 0 dBFS.
        // At R == 1 nothing overshoots, so the ceiling stays 1.0 and the HQ-Off path is
        // unchanged (bit-identical). The trade-off is that material above ~0.5 peak is
        // compressed by about 1 dB more than before.
        const float limHead = (R > 1) ? 0.60f : 1.0f;
        const float limInv = 1.0f / limHead;   // one divide per block, not per sample (1.0 at R == 1)

        const float* inL = ctx.inputs[0];
        const float* inR = ctx.numInputs > 1 ? ctx.inputs[1] : ctx.inputs[0];
        float* outL = ctx.outputs[0];
        float* outR = ctx.numOutputs > 1 ? ctx.outputs[1] : ctx.outputs[0];
        const float invSr = 1.0f / (float)(R * ctx.sampleRate);

        // Oversampled I/O: the host block is resampled into member buffers sized in
        // prepare() for maxBlockSize (at least the SDK's 512, so 4x needs >= 2048 per
        // channel). At R == 1 the pointers alias the host buffers and nothing is copied.
        // v1.5/v1.7.2 defensive clamp: a host that passes more frames than announced is
        // truncated rather than writing past the buffers (UBSan caught exactly that at
        // block 1024). Never happens on the MPC, but truncating is better than corrupting
        // memory. frames <= 0 returns early: the RMS block below would otherwise divide
        // by 0 and poison its state with NaN.
        const int frames = ctx.numFrames > maxBlock_ ? maxBlock_ : ctx.numFrames;
        if (frames <= 0) return;
        int n = frames;
        const float* srcL = inL; const float* srcR = inR;
        float* dstL = outL; float* dstR = outR;
        if (R > 1)
        {
            for (int i = 0; i < n; ++i)
            {
                float o[2];
                hbIn1_.up(inL[i], o);          // [FIR phase, wire phase]
                if (R == 2) { hiInL_[2 * i] = o[0]; hiInL_[2 * i + 1] = o[1]; }
                else
                {
                    float p[2], q[2];
                    hbIn2_.up(o[0], p); hbIn2_.up(o[1], q);
                    hiInL_[4 * i] = p[0]; hiInL_[4 * i + 1] = p[1]; hiInL_[4 * i + 2] = q[0]; hiInL_[4 * i + 3] = q[1];
                }
                hbInR_.up(inR[i], o);
                if (R == 2) { hiInR_[2 * i] = o[0]; hiInR_[2 * i + 1] = o[1]; }
                else
                {
                    float p[2], q[2];
                    hbInR2_.up(o[0], p); hbInR2_.up(o[1], q);
                    hiInR_[4 * i] = p[0]; hiInR_[4 * i + 1] = p[1]; hiInR_[4 * i + 2] = q[0]; hiInR_[4 * i + 3] = q[1];
                }
            }
            srcL = hiInL_.data(); srcR = hiInR_.data(); dstL = hiOutL_.data(); dstR = hiOutR_.data();
            n *= R;
        }
        const float* const bufInL = srcL; const float* const bufInR = srcR;
        float* const bufOutL = dstL; float* const bufOutR = dstR;

        // --- input loudness tracking (block rate, per channel) ------------
        // Running RMS of the raw inputs plus a drive makeup r/tanh(k*r)
        // (~20 ms glide) keeps the wet path's loudness roughly constant while
        // Gain raises the harmonic content. The RMS detector is symmetric
        // (~250 ms one-pole): an attack-heavy follower would track the
        // envelope peak of bursty material and over-compensate (measured
        // +5.7 dB on drums; symmetric tracking measures within ~1 dB).
        // Owner-approved deviation: the hardware raises level AND drive.
        // Measured on the HOST-rate input (the same samples at every HQ rate), so the
        // makeup is HQ-independent; blk is the block's wall-clock length at any rate.
        {
            const float nf = (float)frames;
            float msqBL = 0.0f, msqBR = 0.0f;
            for (int i = 0; i < frames; ++i)
            {
                msqBL += inL[i] * inL[i];
                msqBR += inR[i] * inR[i];
            }
            msqBL /= nf; msqBR /= nf;
            const float blk = nf / (float)ctx.sampleRate;
            const float aRms = 1.0f - std::exp(-blk / 0.250f);  // ~250 ms RMS
            const float aMk = 1.0f - std::exp(-blk / 0.020f);   // 20 ms makeup
            msqL_ += aRms * (msqBL - msqL_);
            msqR_ += aRms * (msqBR - msqR_);
            const float k = driveTarget(get(kGain));             // target drive
            // Loudness compensation across drive models (proposal A.2): base * R_clean / R_blend.
            // At drive_amt == 0 this is makeupTarget(k, r) bit-identically (the ratio is skipped).
            const float mkL = makeup_.makeup(k, std::sqrt(msqL_), driveType, driveMix);
            const float mkR = makeup_.makeup(k, std::sqrt(msqR_), driveType, driveMix);
            mkL_ += aMk * (mkL - mkL_);
            mkR_ += aMk * (mkR - mkR_);
        }

        // ----- per sample: the whole feedback matrix -------------------------
        // Runs over n = R * numFrames samples from bufIn* into bufOut*. At R == 1 those
        // ARE the host buffers, so this is the v1.1.0 loop verbatim.
        // Arm the per-block smoother fast path (v1.7.2) after all targets are set and
        // after applyRate() has (re)set the smoothing coefficients.
        BlockSmoother smDrive, smMix, smLevel, smLfoInt, smEnv1, smEnv2, smCut1, smCut2,
                      smFb1, smFb2, smMix21, smMix12, smFm21, smFm12,
                      smDIn1, smDIn2, smDFb1, smDFb2, smTrim;
        smDrive.arm(drive_);    smMix.arm(mixN_);      smLevel.arm(level_);
        smLfoInt.arm(lfoIntn_); smEnv1.arm(envAmt1n_); smEnv2.arm(envAmt2n_);
        smCut1.arm(cut1_);      smCut2.arm(cut2_);
        smFb1.arm(fb1n_);       smFb2.arm(fb2n_);
        smMix21.arm(mix21n_);   smMix12.arm(mix12n_);
        smFm21.arm(fm21n_);     smFm12.arm(fm12n_);
        smDIn1.arm(dIn1n_);     smDIn2.arm(dIn2n_);
        smDFb1.arm(dFb1n_);     smDFb2.arm(dFb2n_);
        smTrim.arm(outTrim_);
        for (int i = 0; i < n; ++i)
        {
            const float dryL = bufInL[i], dryR = bufInR[i];   // read before write (in place)

            // Input stage: soft saturation that is ~linear at gain <= 0 dB
            // and increasingly squared above (analog overload character),
            // with loudness-compensating makeup (block-rate section above):
            // Gain adds harmonics into the matrix at ~constant level.
            const float drive = smDrive.next();
            // Input shaper. The default path (Drive = Clean or Drive Lvl = 0) is the
            // v1.0.9 expression, untouched. Otherwise: the chosen model blended by
            // Drive stage: every model (Fold included) is a memoryless shaper at the
            // matrix rate - Fold's oversampling is HQ itself (default 2x) - then a 15 Hz
            // DC block (Asym/Fuzz are asymmetric and would otherwise bias the ladder).
            const float amt = driveMix;
            float gL, gR;
            if (amt > 0.0f)
            {
                gL = dcDriveL_.process(DriveStage::process(driveType, amt, drive * dryL)) * mkL_;
                gR = dcDriveR_.process(DriveStage::process(driveType, amt, drive * dryR)) * mkR_;
            }
            else
            {
                gL = fastTanh(drive * dryL) * mkL_;
                gR = fastTanh(drive * dryR) * mkR_;
            }

            // --- shared modulation section (mono post-gain) ---
            const float mono = 0.5f * (gL + gR);
            const float monoAbs = mono >= 0.0f ? mono : -mono;

            // Envelope follower: ~1 ms attack, ~120 ms release.
            const float ea = monoAbs > env_ ? envAtt_ : envRel_;
            env_ += ea * (monoAbs - env_);
            if (env_ > 1.0f) env_ = 1.0f; else if (env_ < 0.0f) env_ = 0.0f;

            // Peak detector + LFO retrigger (threshold fixed, set by Gain).
            peakHold_ *= peakDecay_;
            if (monoAbs > peakHold_) peakHold_ = monoAbs;
            if (refractoryLeft_ > 0) --refractoryLeft_;
            else if (monoAbs > 0.15f && monoAbs > 0.6f * peakHold_)
            {
                retrigLfo(lfoShape);                    // restart at the onset
                refractoryLeft_ = refractory_;
            }
            const float lfoVal = lfoValue(lfoShape);

            // Shared mod signal: right of center = free LFO,
            // left = envelope-shaped LFO (env masks the LFO).
            const float lfoInt = smLfoInt.next();
            const float mod = (lfoInt >= 0.0f) ? lfoInt * lfoVal
                                               : -lfoInt * env_ * lfoVal;

            // --- delay section (woven into the analog loops) ---
            const float dFb1 = smDFb1.next();
            const float dFb2 = smDFb2.next();
            // Converter band-limit (stage 2): the hardware's delay is behind A/D and
            // D/A, so every loop that crosses it is band-limited. v1.8.0 makes that a
            // parameter (Delay Char): Chip = the fixed two cascaded 1-poles (12 dB/oct,
            // 18 kHz at the effective rate) on the input sum and on the return, as before.
            float dxL = dcDxL_.process(gL + dFb1 * y1z_);
            float dxR = dcDxR_.process(gR + dFb2 * y2z_);
            dxL = charL_.send(dxL);
            dxR = charR_.send(dxR);
            float d1, d2;
            if (morphing_)
            {
                // Program Morph (v1.8.0): run the outgoing and the incoming delay engine
                // and crossfade their outputs with 0.5 - 0.5*cos(pi*phase).
                float a1, a2, b1, b2;
                delay_->process(dxL, dxR, mod, a1, a2);
                delayAlt_->process(dxL, dxR, mod, b1, b2);
                const float ph = (float)morphPos_ / (float)morphLen_;
                const float w = 0.5f - 0.5f * WavetableSine::lookup(0.25f + 0.5f * ph);
                d1 = a1 + (b1 - a1) * w;
                d2 = a2 + (b2 - a2) * w;
                if (++morphPos_ >= morphLen_)
                {
                    // Done: the incoming engine becomes the active one. The rest of the
                    // block runs the single-engine single-path below.
                    actIdx_[rateIdx_] = 1 - actIdx_[rateIdx_];
                    std::swap(delay_, delayAlt_);
                    morphing_ = false;
                }
            }
            else
            {
                delay_->process(dxL, dxR, mod, d1, d2);
            }
            d1 = charL_.ret(d1);
            d2 = charR_.ret(d2);

            // --- analog filter input sums ---
            // CCW Feedback = external regenerative path (15-120 Hz band,
            // loop-gain ceiling 1.25 -> bounded sub-bass "Godzilla").
            const float fb1 = smFb1.next();
            const float fb2 = smFb2.next();
            float x1 = gL, x2 = gR;
            // FB Tap (Tweaks): where the regenerative path takes its signal. Filter =
            // the filter output (v1.0.9); Pre = the post-drive, pre-filter signal
            // ("boosting bass"); Delay = the delay section's output for this channel
            // (the loop now runs through the delay's colour). Same ceiling and chain.
            if (fb1 < 0.0f)
                x1 += 1.25f * (-fb1) * regLP1_.process(dc15_1_.process(fbTap == 0 ? y1z_ : (fbTap == 1 ? gL : d1)));
            if (fb2 < 0.0f)
                x2 += 1.25f * (-fb2) * regLP2_.process(dc15_2_.process(fbTap == 0 ? y2z_ : (fbTap == 1 ? gR : d2)));
            // Cross-mix (bipolar) + delay output into the filter (bipolar).
            x1 += smMix21.next() * y2z_ + smDIn1.next() * d1;
            x2 += smMix12.next() * y1z_ + smDIn2.next() * d2;

            // --- cutoff modulation: env/LFO (bipolar) + cross-FM (saturating)
            // (the FM tanh is skipped when its amount is 0 - the common case)
            float oct1 = 3.5f * smEnv1.next() * mod;
            float oct2 = 3.5f * smEnv2.next() * mod;
            const float fmA1 = smFm21.next();
            const float fmA2 = smFm12.next();
            if (fmA1 > 0.0f) oct1 += 1.7f * fmA1 * fastTanh(2.0f * y2z_);
            if (fmA2 > 0.0f) oct2 += 1.7f * fmA2 * fastTanh(2.0f * y1z_);
            // exp2 only when the cutoff is actually offset; with neutral
            // settings oct == 0 exactly, so the ladder runs with zero
            // per-sample transcendentals. NOTE: with any Env/LFO/FM active the
            // cutoff changes every sample, so the true worst case is 2x exp2 +
            // 2x exp per sample (still well inside the CPU budget).
            const float c1 = smCut1.next();
            const float c2 = smCut2.next();
            const float fc1 = (oct1 != 0.0f) ? clamp(c1 * std::exp2(oct1), 18.0f, nyq45_)
                                            : clamp(c1, 18.0f, nyq45_);
            const float fc2 = (oct2 != 0.0f) ? clamp(c2 * std::exp2(oct2), 18.0f, nyq45_)
                                            : clamp(c2, 18.0f, nyq45_);
            if (fc1 != lastFc1_) { g1_ = 1.0f - std::exp(-kTwoPi * fc1 * invSr); lastFc1_ = fc1; }
            if (fc2 != lastFc2_) { g2_ = 1.0f - std::exp(-kTwoPi * fc2 * invSr); lastFc2_ = fc2; }

            // --- the filters (CW Feedback = resonance) ---
            // v1.10.0 resonance taper: the CW resonance is fb^2 of the knob, not fb
            // (0 -> 0 and 1 -> 1 exactly, so Feedback 0 and +100 % are unchanged).
            // The linear map hit self-oscillation at 72-77 % of the knob; the square
            // law moves the measured onset to 85-98 % (cutoff dependent) and makes
            // 50 % a quarter of the old k. The CCW path (fb < 0) stays linear.
            const float fbR1 = (fb1 > 0.0f) ? fb1 * fb1 : 0.0f;
            const float fbR2 = (fb2 > 0.0f) ? fb2 * fb2 : 0.0f;
            // Default (Ladder, 24 dB): the v1.0.9 call, bit-identical. SVF: the TPT
            // circuit with its input saturator; slope 6 dB = its 1-pole variant.
            // Diode: the second ladder law. Ladder slope = a tap on the same loop.
            float y1, y2;
            if (isSVF)
            {
                y1 = svf1_.process(x1, fc1, fbR1, filterType, poles);
                y2 = svf2_.process(x2, fc2, fbR2, filterType, poles);
            }
            else if (filterType == 0 && filterModel == 0 && slope == 0)
            {
                // LP, Ladder, 24 dB: the v1.0.9 call, bit-identical.
                y1 = ladder1_.process(x1, g1_, 3.9f * fbR1);
                y2 = ladder2_.process(x2, g2_, 3.9f * fbR2);
            }
            else if (filterType == 0)
            {
                // LP at every other slope/circuit: the existing trimmed tap path, unchanged.
                y1 = ladder1_.process(x1, g1_, kMap * fbR1, lm, tap, tapTrim);
                y2 = ladder2_.process(x2, g2_, kMap * fbR2, lm, tap, tapTrim);
            }
            else
            {
                // BP / HP / Notch on the ladder family: the multimode taps (v1.7).
                const LadderFilter::Type lt = (LadderFilter::Type)filterType;
                y1 = ladder1_.processMulti(x1, g1_, kMap * fbR1, lm, lt, poles);
                y2 = ladder2_.processMulti(x2, g2_, kMap * fbR2, lm, lt, poles);
            }
            // v1.10.0 rail on the filter output node (limiter-OFF safety). The LP tap
            // s_[4] is bounded by the ladder's stage tanh, but the multimode outputs
            // (HP/BP/Notch) are linear combinations that INCLUDE the raw input x, so
            // they can pass the ladder's rails; every external loop (CCW regeneration
            // x1.25, delay feedback, cross-mix) sits on that feed-through path, and
            // with Feedback -100 %, Delay In 80 % and Delay FB 90 % the loop gain went
            // above 1 and ran away to Inf (pre-existing, reproduced on v1.7.2/v1.8.0).
            // An analog output stage clips at its rails: clamping the node here bounds
            // every loop with Limiter=Off. |y| <= 1 for the LP taps, so LP (and the
            // CCW Godzilla path, which taps it) is bit-identical; only HP/BP/Notch
            // peaks above +2.9 dBFS at the filter node are clipped (with the default
            // noise test even Feedback +100 % peaks at +2.6 dBFS, so normal resonance
            // never reaches it; the 216-combo stability sweep worst peak drops from
            // Inf to +5.5 dBFS).
            y1 = clamp(y1, -kRail, kRail);
            y2 = clamp(y2, -kRail, kRail);
            y1z_ = y1;   // z^-1: all feedback paths use the previous sample
            y2z_ = y2;

            // --- output stage ---
            const float mix = smMix.next();
            const float level = smLevel.next();
            float l = dryL + (dcOutL_.process(y1) - dryL) * mix;
            float r = dryR + (dcOutR_.process(y2) - dryR) * mix;
            const float trim = smTrim.next();     // Level Trim (Tweaks): 1.0 at default
            l *= trim; r *= trim;
            l *= level;
            r *= level;
            if (limiter) { l = limHead * softClip(l * limInv); r = limHead * softClip(r * limInv); }
            bufOutL[i] = l;
            bufOutR[i] = r;
        }

        // Back to the host rate: decimate the oversampled output through the matching
        // halfbands (state kept across blocks, so no clicks at block edges). At R == 1
        // bufOut* already are the host outputs.
        if (R == 2)
        {
            for (int i = 0; i < frames; ++i)
            {
                outL[i] = hbOut1_.down(hiOutL_[2 * i], hiOutL_[2 * i + 1]);
                outR[i] = hbOutR_.down(hiOutR_[2 * i], hiOutR_[2 * i + 1]);
            }
        }
        else if (R == 4)
        {
            for (int i = 0; i < frames; ++i)
            {
                float l2 = hbOut2_.down(hiOutL_[4 * i], hiOutL_[4 * i + 1]);
                float l3 = hbOut2_.down(hiOutL_[4 * i + 2], hiOutL_[4 * i + 3]);
                float r2 = hbOutR2_.down(hiOutR_[4 * i], hiOutR_[4 * i + 1]);
                float r3 = hbOutR2_.down(hiOutR_[4 * i + 2], hiOutR_[4 * i + 3]);
                outL[i] = hbOut1_.down(l2, l3);
                outR[i] = hbOutR_.down(r2, r3);
            }
        }
    }

private:
    // Unit-bearing value text (the MPC host shows the display text but never
    // appends the unit label - docs/host-contract.md). Choice and bool
    // parameters keep the framework's default label display. UI thread only.
    bool formatValue(int index, float plainValue, std::string& out) override
    {
        const mpc::Param& p = param(index);
        if (p.kind != mpc::Param::Kind::Float) return false;
        char buf[32];
        const float v = plainValue;
        if (p.unit == "Hz")
        {
            if (v >= 1000.0f)      std::snprintf(buf, sizeof(buf), "%.1f kHz", (double)v * 0.001);
            else if (v < 10.0f)    std::snprintf(buf, sizeof(buf), "%.2f Hz", (double)v);
            else if (v < 100.0f)   std::snprintf(buf, sizeof(buf), "%.1f Hz", (double)v);
            else                   std::snprintf(buf, sizeof(buf), "%.0f Hz", (double)v);
        }
        else if (p.unit == "dB")
        {
            if (std::fabs(v) < 0.05f) std::snprintf(buf, sizeof(buf), "0.0 dB");
            else                      std::snprintf(buf, sizeof(buf), "%+.1f dB", (double)v);
        }
        else    // "%" and any future unit: value + unit, sign only if negative
        {
            std::snprintf(buf, sizeof(buf), "%.0f %s", (double)v, p.unit.c_str());
        }
        out = buf;
        return true;
    }

    // Input drive: ~linear at 0 dB (0.99), saturating above; clamped at 40 dB.
    static float driveTarget(float db)
    {
        return 0.99f * dbToGain(clamp(db, -60.0f, 40.0f));
    }

    // Drive makeup: unity in the linear regime (t < 0.05, i.e. silence or
    // 0 dB with quiet signal), r/tanh(k*r) above. Keeps RMS ~constant.
    static float makeupTarget(float k, float msq)
    {
        const float r = std::sqrt(msq);
        const float t = k * r;
        if (t < 0.05f) return 1.0f / std::max(k, 1e-4f);
        return r / fastTanh(t);
    }

    // LFO shape (addition; the hardware LFO is sine-only). All shapes are
    // bipolar in [-1, 1] and retrigger at their "energy onset" point: sine
    // and triangle at their +1 peak, saw at the bottom of its rising ramp,
    // square at the start of its high half, S+H and Random at the cycle
    // start (phase 0) - the point where they pick a new random value.
    static float retrigPhase(int shape)
    {
        return (shape == 2 || shape >= 4) ? 0.0f : 0.25f;
    }
    // New random value at a cycle start (natural wrap or retrigger).
    void lfoNewCycle(int shape)
    {
        if (shape == 4) shVal_ = rng_.nextBipolar();              // S+H: resample
        else            { rndFrom_ = rndTo_; rndTo_ = rng_.nextBipolar(); } // Random: new target
    }
    // Retrigger: restart the cycle. S+H resamples immediately; Random restarts its
    // glide from the CURRENT value (continuous, no jump).
    void retrigLfo(int shape)
    {
        if (shape == 5)
        {
            // v1.7.2 fix: the glide value now is computed, then a fresh target is drawn
            // and the glide restarts FROM that value. Previously lfoNewCycle() ran here
            // too, whose else-branch does rndFrom_ = rndTo_ - throwing the computed value
            // away and stepping the modulation on every energy-onset retrigger.
            const float s = 0.5f * (1.0f - WavetableSine::lookup(0.25f + 0.5f * lfo_.phase()));  // cos(pi*ph) via the table (v1.5: no libm per sample)
            const float now = rndFrom_ + (rndTo_ - rndFrom_) * s;
            lfo_.resetPhase(retrigPhase(shape));
            rndFrom_ = now;
            rndTo_ = rng_.nextBipolar();
            return;
        }
        lfo_.resetPhase(retrigPhase(shape));
        if (shape >= 4) lfoNewCycle(shape);   // S+H: resample immediately
    }
    float lfoValue(int shape)
    {
        if (shape == 0) return lfo_.process();           // sine (advances phase)
        if (shape >= 4)                                   // S+H / Random
        {
            const float phBefore = lfo_.phase();
            lfo_.process();                               // advance the phase
            if (lfo_.phase() < phBefore) lfoNewCycle(shape);   // cycle wrap
            if (shape == 4) return shVal_;                 // held for the cycle
            const float s = 0.5f * (1.0f - WavetableSine::lookup(0.25f + 0.5f * lfo_.phase()));  // cos(pi*ph) via the table (v1.5: no libm per sample)
            return rndFrom_ + (rndTo_ - rndFrom_) * s;    // cosine glide
        }
        const float ph = lfo_.phase();
        lfo_.process();                                   // advance the phase
        if (shape == 1)                                    // triangle, peak at 0.25
        {
            float d = ph - 0.25f; if (d < 0.0f) d += 1.0f;
            return 4.0f * std::fabs(d - 0.5f) - 1.0f;
        }
        if (shape == 2) return 2.0f * ph - 1.0f;          // rising saw from -1
        float d = ph - 0.25f; if (d < 0.0f) d += 1.0f;    // square, high at 0.25
        return (d < 0.5f) ? 1.0f : -1.0f;
    }

    float srHost_ = 44100.0f;          // the host's rate (never changes after prepare)
    float sr_ = 44100.0f, nyq45_ = 19845.0f;   // the EFFECTIVE rate = rate_ * srHost_
    int rate_ = 0;                     // HQ oversampling factor in effect (1, 2, 4); 0 = unset

    // Modulation section.
    WavetableSine lfo_;
    // LFO random state (S+H / Random shapes; deterministic seed).
    static constexpr uint32_t kLfoSeed = 0x5EED1A45u;
    Xorshift32 rng_{ kLfoSeed };
    float shVal_ = 0.0f;                  // S+H: value held for the cycle
    float rndFrom_ = 0.0f, rndTo_ = 0.0f; // Random: cosine glide from -> to
    float env_ = 0.0f, peakHold_ = 0.0f, envAtt_ = 0.5f, envRel_ = 0.01f;
    float peakDecay_ = 0.999f;
    int refractory_ = 220, refractoryLeft_ = 0;

    // Filters / delay / ladders.
    LadderFilter ladder1_, ladder2_;
    // HQ (stage 2): two delay engines per rate, all allocated in prepare() (DelaySection
    // holds its lengths in samples, so each needs its own sr). Index [rate][engine] with
    // rate 0 = 1x, 1 = 2x, 2 = 4x; actIdx_[r] is the active engine of the pair, delay_
    // points at it and delayAlt_ at its partner (the incoming engine during a crossfade).
    DelaySection delayEng_[3][2];
    int actIdx_[3] = {0, 0, 0};
    int rateIdx_ = 0;                 // 0 = 1x, 1 = 2x, 2 = 4x
    DelaySection* delay_ = nullptr;
    DelaySection* delayAlt_ = nullptr;
    // Program Morph state (v1.8.0): crossfade between the delay programs.
    bool morphing_ = false;
    int morphPos_ = 0, morphLen_ = 0; // matrix-rate samples
    int curProgram_ = -1;             // program the active / incoming engine plays
    float curPara1_ = 0.0f, curPara2_ = 0.0f;
    int oldProgram_ = -1;             // outgoing snapshot while a crossfade runs
    float oldP1_ = 0.0f, oldP2_ = 0.0f;
    OnePoleLP regLP1_, regLP2_;       // Godzilla band-pass top
    mpc::dsp::DCBlocker dc15_1_, dc15_2_, dcDxL_, dcDxR_, dcOutL_, dcOutR_;
    // Delay character (v1.8.0): replaces the fixed converter band-limit on the delay path.
    DelayChar charL_, charR_;

    // Previous-sample ladder outputs (z^-1 feedback).
    float y1z_ = 0.0f, y2z_ = 0.0f;

    // Ladder pole coefficients, cached and recomputed only when the
    // (modulated) cutoff actually changes (see process()).
    float g1_ = 0.0f, g2_ = 0.0f, lastFc1_ = -1.0f, lastFc2_ = -1.0f;

    // Resampler latency in host samples (reported to the host in applyRate): the
    // halfband round trip is 62 samples at the band's own rate, so 31 at 2x and
    // 62/2 + 62/4 = 46.5 -> 47 at 4x; HQ Off is 0.
    static int latencyForRate(int rate) { return rate == 4 ? 47 : (rate == 2 ? 31 : 0); }
    // HQ choice index (0 Off, 1 2x, 2 4x) -> oversampling factor.
    static int hqToRate(int hq) { return hq == 2 ? 4 : (hq == 1 ? 2 : 1); }
    // Oversampling factor -> delay engine index (0 = 1x, 1 = 2x, 2 = 4x).
    static int rateIndex(int rate) { return rate == 4 ? 2 : (rate == 2 ? 1 : 0); }

    // Parameter smoothers (~20 ms).
    Smoother drive_, mixN_, level_, lfoIntn_, envAmt1n_, envAmt2n_;
    Smoother cut1_, cut2_, fb1n_, fb2n_, mix21n_, mix12n_, fm21n_, fm12n_;
    Smoother dIn1n_, dIn2n_, dFb1n_, dFb2n_;

    // Loudness-compensated drive (block-rate state; see process()).
    float msqL_ = 0.0f, msqR_ = 0.0f;   // running input mean-square (per ch)
    float mkL_ = 1.0f, mkR_ = 1.0f;     // smoothed makeup gains

    // Tweaks page (stage 1).
    Smoother outTrim_;                  // Level Trim (gain)
    SVFModel svf1_, svf2_;              // the SVF filter circuit
    DriveMakeup makeup_;                // loudness compensation across drive models
    mpc::dsp::DCBlocker dcDriveL_, dcDriveR_;   // 15 Hz, engaged when Drive Lvl > 0

    // HQ (stage 2): the resampler chain and the oversampled I/O buffers.
    // Stage 1 (1x <-> 2x): hbIn1_/hbInR_ up, hbOut1_/hbOutR_ down.
    // Stage 2 (2x <-> 4x): hbIn2_/hbInR2_ up, hbOut2_/hbOutR2_ down (cascaded on the 2x stream).
    Halfband2x hbIn1_, hbInR_, hbIn2_, hbInR2_, hbOut1_, hbOutR_, hbOut2_, hbOutR2_;
    static constexpr int kMaxBlock = 512;        // the SDK's documented maximum block size (fallback)
    // v1.10.0 filter-output rail (the clamp in process()): +-1.4 at the filter node
    // (+2.9 dBFS). LP taps stay at or below 1 (ladder tanh) and never reach it;
    // HP/BP/Notch peaks above the rail (and the SVF BP at max feedback with drive and
    // FM) clip here instead of running away through the external loops with the
    // limiter off. 1.4 leaves the 216-combo sweep worst peak at +5.5 dBFS (a 1.5 rail
    // reached +6.0 through the output DC blocker's edge overshoot).
    static constexpr float kRail = 1.4f;
    int maxBlock_ = kMaxBlock;                   // in effect: max(512, the host's maxBlockSize)
    std::vector<float> hiInL_, hiInR_, hiOutL_, hiOutR_;   // maxBlock_ * 4, sized in prepare()
};

MPC_PLUGIN_ENTRY(Timerizz)
