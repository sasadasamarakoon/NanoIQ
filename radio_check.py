"""Offline waveform comparison only. No radio, UART or connection to the board."""
from pathlib import Path
import json
import hashlib
import numpy as np

def error(ref, trial):
    # Remove a single common complex gain and phase. Retain sample timing.
    scale = np.vdot(trial, ref) / np.vdot(trial, trial)
    return 100 * float(np.linalg.norm(ref - trial * scale) / np.linalg.norm(ref))

def compare(return_wave=False):
    base = Path(__file__).resolve().parent / 'results'
    raw = (base/'prach.iq').read_bytes()
    meta = json.loads((base/'prach.json').read_text())
    if hashlib.sha256(raw).hexdigest() != meta['sha256']:
        raise ValueError('Saved USB capture does not match report')
    v = np.frombuffer(raw, '<i2').astype(float).reshape(-1, 2)
    x = (v[:, 0] + 1j*v[:, 1])[198:1734]
    # Compare the 800 us useful body only. Ignore prefix, guard and RF ramps.
    # Interpolate periodically to 16 MS/s, eight samples per nominal LE 2M symbol.
    n = 12800
    spectrum = np.fft.fft(x)
    interp = np.zeros(n, complex)
    interp[:768] = spectrum[:768]
    interp[-768:] = spectrum[-768:]
    ideal = np.fft.ifft(interp)*n/len(x)
    assert np.allclose(ideal[::25], x[::3])
    # Best possible pointwise fixed amplitude with completely free phase:
    # the minimizing amplitude is the mean of the target amplitudes.
    amp = np.abs(ideal)
    lower = error(ideal, np.exp(1j*np.angle(ideal)))
    assert np.isclose(lower,100*np.std(amp)/np.sqrt(np.mean(amp**2)))
    # One illustrative GFSK approximation, with no mandatory packet fields,
    # no whitening or packet length limit. It is not a hardware measurement.
    # Compare several initial phases. Phase can advance or retard by a
    # quarter-turn per symbol at nominal modulation index 0.5.
    sps = 8
    t = np.arange(-3*sps,3*sps+1)/sps
    g = np.exp(-2*np.pi**2*0.5**2*t**2/np.log(2.0))
    g /= g.sum()
    best = 100.
    for offset in np.arange(16)*np.pi/16:
        wanted = ideal.reshape(-1,sps)[:,sps//2]*np.exp(-1j*offset)
        phase = 1+0j
        choices = []
        for value in wanted:
            step = 1 if (value*phase.conjugate()).imag>=0 else -1
            choices.append(step)
            phase *= 1j*step
        z = np.repeat(choices,sps)
        rate = np.convolve(np.pad(z,3*sps,mode='edge'),g,mode='valid')
        angle = (np.cumsum(rate)-rate)*(np.pi/2/sps)
        trial = np.exp(1j*angle)
        score = error(ideal,trial)
        if score < best:
            best = score
            old_wave = trial
    if return_wave:
        return old_wave
    assert best+1e-6>=lower and error(ideal,ideal)<1e-8
    return dict(source_sha256=meta['sha256'],test='offline, unfiltered complex waveform comparison',
                body_us=800,model_sample_rate_hz=16000000,
                fixed_amplitude_floor_percent=round(lower,4),
                example_le_2m_gfsk_error_percent=round(best,4),
                note='These are waveform errors, not a receiver detection test or an RF measurement.',
                radio_transmitted=False)

if __name__=='__main__':
    print(json.dumps(compare(),indent=2))
