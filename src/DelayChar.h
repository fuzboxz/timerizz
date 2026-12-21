// DelayChar.h - the "Delay Char" tweak for Timerizz (v1.8.0): the character of the
// delay path, replacing the fixed converter band-limit that used to live in
// Timerizz.cpp (dadc*/dadq*).
//
// SPDX-License-Identifier: MIT
//
//   Chip  (0) - the old Digital behaviour, unchanged: the v1.2.0 converter
//               band-limit, two cascaded one-poles at 18 kHz on the send and on
//               the return (the hardware's A/D-D/A converters). Default:
//               bit-identical to the fixed chain it replaces.
//   Clean (1) - no processing at all: the delay at the native host rate with
//               full bandwidth (send and ret are the identity, stateless).
//   Lo-fi (2) - early-digital sampler: sample-and-hold down to ~11 kHz plus
//               8-bit quantisation on both sides of the delay.
//   BBD   (3) - bucket-brigade: a 2-pole lowpass at 5.2 kHz and gentle
//               saturation on the send, a 2-pole lowpass at 3.2 kHz, the same
//               saturation and a low hiss (-74 dBFS RMS) on the return.
//
// No allocation; no libm per sample except the floor of the Lo-fi quantiser.
// The same object serves one channel: Timerizz owns two (charL_, charR_).

#ifndef TIMERIZZ_DELAY_CHAR_H
#define TIMERIZZ_DELAY_CHAR_H

#include <algorithm>
#include <cmath>
#include <cstdint>
#include "dsp/math.h"
#include "dsp/onepole.h"
#include "dsp/noise.h"

namespace timerizz {

using mpc::dsp::OnePoleLP;
using mpc::dsp::fastTanh;
using mpc::dsp::clamp;

class DelayChar
{
public:
    enum Kind { Chip = 0, Clean, Lofi, Bbd };

    // Effective (matrix) rate. Sets the Chip coefficients and clears state.
    void prepare(double sr)
    {
        srRate_ = sr;
        sr_ = (float)sr;
        kind_ = Chip;
        setChipCutoffs(sr);
        holdN_ = holdLen(sr);
        reset();
    }

    void reset()
    {
        sendA_.reset(); sendB_.reset();
        retA_.reset();  retB_.reset();
        holdS_ = 0.0f; holdR_ = 0.0f;
        holdSLeft_ = 0; holdRLeft_ = 0;
        rng_.reseed(kSeed);
    }

    // Block boundary. Only recomputes coefficients when the kind or the rate moves.
    void setKind(int kind, double sr)
    {
        if (kind < Chip || kind > Bbd) kind = Chip;
        if (kind == kind_ && sr == srRate_) return;
        kind_ = kind;
        srRate_ = sr;
        sr_ = (float)sr;
        switch (kind_)
        {
            case Bbd:
            {
                const float fcIn  = std::min(5200.0f, 0.45f * sr_);
                const float fcOut = std::min(3200.0f, 0.45f * sr_);
                sendA_.setCutoff(fcIn, sr);  sendB_.setCutoff(fcIn, sr);
                retA_.setCutoff(fcOut, sr);  retB_.setCutoff(fcOut, sr);
                break;
            }
            case Lofi:
                holdN_ = holdLen(sr);
                break;
            case Clean:
                break;                       // identity: no coefficients needed
            default:                         // Chip
                setChipCutoffs(sr);
                break;
        }
    }

    // Delay input side (A/D): the current chain is dadcL2(dadcL1(x)). Same call
    // order and the same setCutoff() arguments, so Chip is bit-identical.
    float send(float x)
    {
        if (kind_ == Clean) return x;
        if (kind_ == Lofi)
        {
            if (holdSLeft_ <= 0) { holdS_ = quant(x); holdSLeft_ = holdN_; }
            --holdSLeft_;
            return holdS_;
        }
        x = sendB_.process(sendA_.process(x));
        if (kind_ == Bbd) x = kSatInv * fastTanh(x * kSat);
        return x;
    }

    // Delay return side (D/A): the current chain is dadqL2(dadqL1(x)).
    float ret(float x)
    {
        if (kind_ == Clean) return x;
        if (kind_ == Lofi)
        {
            if (holdRLeft_ <= 0) { holdR_ = quant(x); holdRLeft_ = holdN_; }
            --holdRLeft_;
            return holdR_;
        }
        x = retB_.process(retA_.process(x));
        if (kind_ == Bbd)
        {
            x = kSatInv * fastTanh(x * kSat);
            x += (rng_.nextFloat() - 0.5f) * (2.0f * kHissAmp);
        }
        return x;
    }

private:
    static constexpr float kSat = 1.6f;                     // BBD headroom (soft compression)
    static constexpr float kSatInv = 1.0f / kSat;
    // Hiss: uniform in +-a has RMS a/sqrt(3). -74 dBFS RMS -> a = 10^(-74/20) * sqrt(3).
    static constexpr float kHissAmp = 3.456e-4f;
    static constexpr uint32_t kSeed = 0x0BD11034u;

    void setChipCutoffs(double sr)
    {
        const float fc = std::min(18000.0f, 0.45f * (float)sr);
        sendA_.setCutoff(fc, sr); sendB_.setCutoff(fc, sr);
        retA_.setCutoff(fc, sr);  retB_.setCutoff(fc, sr);
    }

    // ~11 kHz effective sampling rate at any matrix rate (4 at 44.1k, 8 at 2x, 16 at 4x).
    static int holdLen(double sr)
    {
        const long n = std::lround(sr / 11025.0);
        return n < 1 ? 1 : (int)n;
    }

    // 8-bit quantiser (round to nearest 1/128).
    static float quant(float y) { return std::floor(y * 128.0f + 0.5f) * (1.0f / 128.0f); }

    OnePoleLP sendA_, sendB_, retA_, retB_;
    float sr_ = 44100.0f;
    double srRate_ = 44100.0;
    int kind_ = Chip;
    // Lo-fi state (each side has its own hold).
    int holdN_ = 4, holdSLeft_ = 0, holdRLeft_ = 0;
    float holdS_ = 0.0f, holdR_ = 0.0f;
    // BBD hiss.
    mpc::dsp::Xorshift32 rng_{ kSeed };
};

} // namespace timerizz

#endif // TIMERIZZ_DELAY_CHAR_H
