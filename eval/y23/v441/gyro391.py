import numpy as np
def estimate_static_z(samples):
    x=np.asarray(samples,dtype=float)
    if x.ndim!=2 or x.shape[1]!=3 or len(x)<800 or not np.isfinite(x).all():
        raise ValueError('missing or invalid gyro samples')
    if np.max(abs(x))>.035 or np.max(np.std(x,axis=0))>.006:
        raise ValueError('unsteady calibration')
    means=np.array([b.mean(0) for b in np.array_split(x,4)])
    if np.max(abs(means))>.008 or np.ptp(means,axis=0).max()>.0015:
        raise ValueError('moving or drifting during calibration')
    return float(x[:,2].mean())
