"""Reference-based measurement comparison. No Qt or hardware dependency."""
from dataclasses import dataclass
import math
import numpy as np
from scipy.optimize import linear_sum_assignment

FFT_SIZE=128
AMP_LIMIT = 10.0
FREQ_LIMIT = 1.0

@dataclass(frozen=True)
class Reference:
    frequency_hz: float
    input_mV_peak: float
    expected_mV_peak: float


def to_peak(value, unit):
    return float(value)*{'mV peak':1.,'mV pp':.5,'V RMS':1000*math.sqrt(2)}[unit]


def filter_gain(freq, fs, coefficients):
    b0,b1,b2,a1,a2=(v/(1<<30) for v in coefficients)
    z=np.exp(-2j*np.pi*freq/fs)
    return float(abs((b0+b1*z+b2*z*z)/(1+a1*z+a2*z*z)))


def compare(references, peaks, fs):
    """One-to-one independent peak assignment, with a one-bin search gate.
    Reference is never used to alter the measured frequency or amplitude.
    """
    n=len(references); m=len(peaks); bw=fs/FFT_SIZE
    if not n: return []
    costs=np.full((n,m+n),1.01)
    if m:
        dist=np.abs(np.array([r.frequency_hz for r in references])[:,None]-
                    np.array([p['frequency_hz'] for p in peaks])[None,:])/bw
        costs[:,:m]=np.where(dist<=1.,dist,1000.)
    rows,cols=linear_sum_assignment(costs)
    result=[]
    for i,j in zip(rows,cols):
        r=references[i]
        if j>=m or costs[i,j]>1.:
            result.append(dict(reference=i,measured_hz=None,measured_mV_peak=None,
                               frequency_error_hz=None,frequency_error_bins=None,amplitude_error_percent=None,peak_bin=None,status='MISSING'))
            continue
        p=peaks[j]; f=p['frequency_hz']; a=p['amplitude_mV_peak']
        ferr=f-r.frequency_hz; aerr=100*(a-r.expected_mV_peak)/r.expected_mV_peak
        status='PASS' if abs(ferr)/bw<=FREQ_LIMIT+1e-12 and abs(aerr)<=AMP_LIMIT+1e-12 else 'FAIL'
        if not p.get('interior',True) and status=='PASS': status='REVIEW EDGE'
        result.append(dict(reference=i,measured_hz=f,measured_mV_peak=a,frequency_error_hz=ferr,
                           frequency_error_bins=abs(ferr)/bw,amplitude_error_percent=aerr,peak_bin=p.get('bin'),status=status))
    return result


def summarize(rows, n):
    """Summarize sampled frames, never hide excursions via averaging."""
    result=[]
    for i in range(n):
        group=[r for r in rows if r['reference']==i]
        matched=[r for r in group if r['measured_hz'] is not None]
        missing=len(group)-len(matched)
        failures=sum(r['status']=='FAIL' for r in group)
        review=sum(r['status']=='REVIEW EDGE' for r in group)
        status='NO DATA' if not group else 'FAIL' if missing or failures else 'REVIEW' if review else 'PASS'
        def median(k): return float(np.median([r[k] for r in matched])) if matched else None
        def worst(k): return max(abs(r[k]) for r in matched) if matched else None
        result.append(dict(samples=len(group),missing=missing,failures=failures,review=review,status=status,
                           measured_hz=median('measured_hz'),measured_mV_peak=median('measured_mV_peak'),
                           max_freq_error_bins=worst('frequency_error_bins'),max_amp_error_percent=worst('amplitude_error_percent')))
    return result
