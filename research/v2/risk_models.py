"""Offline research algorithms. No simulator truth or actuator access is implicit.

The caller must supply independently observed residuals and their measurement
covariance for deployment. V1 ground truth is suitable only for oracle replay.
"""
from dataclasses import dataclass
import numpy as np


def _psd(a, floor=1e-10):
    a = np.asarray(a, dtype=float)
    if a.ndim != 2 or a.shape[0] != a.shape[1] or not np.isfinite(a).all():
        raise ValueError('finite square matrix required')
    vals, vecs = np.linalg.eigh((a + a.T) / 2)
    return (vecs * np.maximum(vals, floor)) @ vecs.T


@dataclass
class AdaptiveResidual:
    """EW moments; subtract separately specified observation covariance.

    Residuals must be in a consistent frame. Yaw must be unwrapped locally.
    No cross-correlation with the observation noise is assumed.
    """
    mean: np.ndarray
    covariance: np.ndarray
    alpha: float = .10

    def __post_init__(self):
        self.mean = np.asarray(self.mean, dtype=float).copy()
        self.covariance = _psd(self.covariance)
        if self.mean.ndim != 1 or not np.isfinite(self.mean).all() or self.covariance.shape != (self.mean.size, self.mean.size):
            raise ValueError('invalid initial moments')
        if not 0 < self.alpha <= 1:
            raise ValueError('alpha must be in (0,1]')
        self.count = 0

    def update(self, observation, observation_covariance=None):
        z = np.asarray(observation, dtype=float)
        if z.shape != self.mean.shape or not np.isfinite(z).all():
            raise ValueError('invalid residual')
        R = np.zeros_like(self.covariance) if observation_covariance is None else _psd(observation_covariance, 0.)
        if R.shape != self.covariance.shape:
            raise ValueError('invalid observation covariance')
        delta = z - self.mean
        a = self.alpha
        self.mean += a * delta
        # Centered EW covariance with the new mean, corrected for measurement noise.
        self.covariance = _psd((1-a)*self.covariance + a*(1-a)*np.outer(delta, delta) - a*(1-a)*R)
        self.count += 1


def _probabilities(p, y):
    p, y = np.asarray(p, float), np.asarray(y, float)
    if p.ndim != 1 or p.size == 0 or y.shape != p.shape or not np.isfinite(p).all() or np.any((p<0)|(p>1)) or not np.isin(y, [0,1]).all():
        raise ValueError('nonempty probabilities and binary outcomes required')
    return p, y


def calibration_metrics(p, y, bins=5):
    p, y = _probabilities(p, y)
    if not isinstance(bins, int) or bins < 1:
        raise ValueError('bins must be a positive integer')
    index = np.minimum((p*bins).astype(int), bins-1)
    cells = []
    for i in range(bins):
        mask = index == i
        if mask.any():
            cells.append({'lo': i/bins, 'hi': (i+1)/bins, 'count': int(mask.sum()), 'mean_prediction': float(p[mask].mean()), 'frequency': float(y[mask].mean())})
    ece = sum(c['count']*abs(c['mean_prediction']-c['frequency']) for c in cells)/p.size
    q = np.clip(p, 1e-8, 1-1e-8)
    return {'n': int(p.size), 'positives': int(y.sum()), 'brier': float(np.mean((p-y)**2)), 'ece': float(ece), 'log_loss': float(-np.mean(y*np.log(q)+(1-y)*np.log(1-q))), 'bins': cells}


def _logit(p):
    q = np.clip(p, 1e-6, 1-1e-6)
    return np.log(q/(1-q))


def _sigmoid(z):
    return 1/(1+np.exp(-np.clip(z, -60, 60)))


class LogisticCalibration:
    """Regularised Platt-style calibration on log-odds, with monotone slope."""
    def fit(self, p, y, l2=.01, steps=2000):
        p, y = _probabilities(p, y)
        if len(set(y)) != 2:
            raise ValueError('calibration requires both successful and failed attempts')
        if l2 <= 0 or steps < 1:
            raise ValueError('positive regularisation and steps required')
        x = _logit(p)
        X = np.column_stack((x, np.ones_like(x)))
        w = np.array([1., 0.])
        # Global gradient Lipschitz bound gives a conservative fixed step.
        lr = 1/(.25*np.linalg.norm(X, 2)**2/len(p)+l2)
        for _ in range(steps):
            grad = X.T @ (_sigmoid(X@w)-y)/len(p) + l2*w
            w -= lr*grad
            w[0] = max(0., w[0])
        self.weights = w
        return self

    def predict(self, p):
        if not hasattr(self, 'weights'):
            raise ValueError('fit calibration model first')
        p = np.asarray(p, float)
        if not np.isfinite(p).all() or np.any((p<0)|(p>1)):
            raise ValueError('invalid probability')
        return _sigmoid(self.weights[0]*_logit(p)+self.weights[1])


def expected_information_gain(prior_cov, H, R):
    """Linear-Gaussian information gain (nats); local approximation only."""
    P, R, H = _psd(prior_cov), _psd(R), np.asarray(H, float)
    if H.shape != (R.shape[0], P.shape[0]) or not np.isfinite(H).all():
        raise ValueError('invalid measurement Jacobian')
    return float(max(0., .5*(np.linalg.slogdet(H@P@H.T+R)[1]-np.linalg.slogdet(R)[1])))


def select_view(prior_cov, candidates, time_weight=.02):
    """Candidates contain external feasibility, visibility, H, R and time_s.

    Feasibility must come from IK/collision-checked motion planning, not this function.
    Visibility is a probability of obtaining a usable observation.
    """
    if time_weight < 0:
        raise ValueError('negative time cost')
    scored = []
    for c in candidates:
        if not c['feasible']:
            continue
        v, t = float(c['visibility']), float(c['time_s'])
        if not 0 <= v <= 1 or not np.isfinite(t) or t < 0:
            raise ValueError('invalid visibility/time')
        gain = v*expected_information_gain(prior_cov, c['H'], c['R'])
        scored.append((gain-time_weight*t, c['id']))
    return max(scored, default=(None, None), key=lambda x:x[0])[1]
