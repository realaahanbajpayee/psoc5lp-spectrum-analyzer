"""Independent host-side peak estimation for the firmware's 128-point FFT.
The LUT describes an isolated tone and the actual quantized periodic Hann window.
Raw bin magnitudes are never changed. Edge or overlapping tones may not be resolvable.
"""
import numpy as np

FFT_SIZE = 128
NUM_BINS = 65
# Exact firmware window, Q15 (not the symmetric numpy.hanning window).
WINDOW_Q15 = np.array([
    0, 20, 79, 177, 315, 491, 705, 958,
    1247, 1573, 1935, 2331, 2761, 3224, 3719, 4244,
    4799, 5381, 5990, 6624, 7281, 7961, 8660, 9379,
    10114, 10864, 11628, 12403, 13187, 13980, 14778, 15580,
    16383, 17187, 17989, 18787, 19580, 20364, 21139, 21903,
    22653, 23388, 24107, 24806, 25486, 26143, 26777, 27386,
    27968, 28523, 29048, 29543, 30006, 30436, 30832, 31194,
    31520, 31809, 32062, 32276, 32452, 32590, 32688, 32747,
    32767, 32747, 32688, 32590, 32452, 32276, 32062, 31809,
    31520, 31194, 30832, 30436, 30006, 29543, 29048, 28523,
    27968, 27386, 26777, 26143, 25486, 24806, 24107, 23388,
    22653, 21903, 21139, 20364, 19580, 18787, 17989, 17187,
    16384, 15580, 14778, 13980, 13187, 12403, 11628, 10864,
    10114, 9379, 8660, 7961, 7281, 6624, 5990, 5381,
    4799, 4244, 3719, 3224, 2761, 2331, 1935, 1573,
    1247, 958, 705, 491, 315, 177, 79, 20
], dtype=np.float64)
_OFFSETS = np.linspace(-0.5, 0.5, 2001)
_n = np.arange(FFT_SIZE)
def _response(offset):
    return np.abs(np.exp(-2j*np.pi*np.asarray(offset)[:,None]*_n/FFT_SIZE) @ WINDOW_Q15)/WINDOW_Q15.sum()
_CENTRE = _response(_OFFSETS)
_RATIO = (_response(1-_OFFSETS)-_response(-1-_OFFSETS))/_CENTRE


def estimate_peaks(magnitudes_mV, fs_hz, max_peaks=3, significance=0.025):
    """Detect independent local maxima, then correct isolated-tone Hann scalloping.

    significance is a fraction of the strongest detected amplitude. Boundary
    candidates (bins 1, 63, 64) remain estimates, not validated sub-bin peaks.
    """
    v=np.asarray(magnitudes_mV,dtype=float)
    if v.shape != (NUM_BINS,) or fs_hz<=0 or not np.all(np.isfinite(v)) or np.any(v<0):
        return []
    out=[]
    for k in range(1, NUM_BINS):
        c=float(v[k]); l=float(v[k-1])
        if c<=0 or c<l or (k<64 and c<=v[k+1]) or (k==64 and c<=l):
            continue
        delta=0.; amplitude=c; reliable=2<=k<=62
        if reliable:
            ratio=(float(v[k+1])-l)/c
            delta=float(np.interp(ratio,_RATIO,_OFFSETS))
            gain=float(np.interp(delta,_OFFSETS,_CENTRE))
            amplitude=c/gain
        elif k<64:
            # Log-parabolic fallback, with half-weight endpoint bins restored.
            r=float(v[k+1]); l=l*2 if k==1 else l; r=r*2 if k==63 else r
            a,b,d=np.log(np.maximum([l,c,r],1e-9))
            den=a-2*b+d
            if den < -1e-12:
                delta=float(np.clip(.5*(a-d)/den,-.5,.5))
                amplitude=float(np.exp(b-.25*(a-d)*delta))
        out.append(dict(bin=k,offset=delta,frequency_hz=(k+delta)*fs_hz/FFT_SIZE,
                        amplitude_mV_peak=amplitude,interior=reliable))
    out.sort(key=lambda p:p['amplitude_mV_peak'],reverse=True)
    if not out: return []
    threshold=out[0]['amplitude_mV_peak']*significance
    return [p for p in out if p['amplitude_mV_peak']>=threshold][:max_peaks]
