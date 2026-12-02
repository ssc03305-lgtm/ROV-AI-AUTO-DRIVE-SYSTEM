# -*- coding: utf-8 -*-
"""Bounded and uncertainty-gated Y-axis current assist for a *simulation* ROV.

The old Ridge model was trained on c02/c05 v0611 logs. No safety certification,
no extrapolation beyond known data, no added physical sway propeller.
This is a SMALL world-frame heading/feedforward correction, NOT a new PID loop.
"""
from __future__ import annotations
import math
from collections import deque
from pathlib import Path
from ai_shadow_v062 import ShadowPredictor
from train_ai_shadow_v062 import features, predict


def clip(v, bound):
    return max(-bound, min(bound, v))


class Assist:
    def __init__(self, enabled=False, gain=30.0, max_force=5.0,
                 horizon_s=1.0, online_min=8, gate_rmse_m=0.18,
                 online_baseline_multiplier=1.0, max_zscore=5.0):
        self.enabled=enabled
        self.gain=gain
        self.max_force=max_force
        self.model=ShadowPredictor()
        self.horizon=horizon_s
        self.online_min=online_min
        self.gate_rmse=gate_rmse_m
        self.online_baseline_multiplier=online_baseline_multiplier
        self.max_zscore=max_zscore
        self.samples=deque(maxlen=30)
        self.pending=deque()
        self.last_eval_sample=-1.e9
        self.last_quality={'ai_rmse_m':None,'cv_rmse_m':None,'n':0}

    def online(self, now, y, wp_id):
        """Resolve predictions once real future position is available."""
        while self.pending and self.pending[0][0] <= now:
            due, recorded_wp, y_pred, y_cv = self.pending.popleft()
            if recorded_wp != wp_id or now - due > 0.25:
                continue
            self.samples.append((y_pred-y, y_cv-y))
        n=len(self.samples)
        if n:
            ai_rmse=math.sqrt(sum(e[0]*e[0] for e in self.samples)/n)
            cv_rmse=math.sqrt(sum(e[1]*e[1] for e in self.samples)/n)
        else:
            ai_rmse=cv_rmse=None
        self.last_quality={'ai_rmse_m':ai_rmse,'cv_rmse_m':cv_rmse,'n':n}
        return self.last_quality

    def evaluate(self, now, row, *, wp_id, heading_error_rad,
                 ground_speed, distance_m, phase='ROUTE'):
        """Return predicted 1-s displacement and guarded world-frame Fy correction.

        Predictions come from the PRE-ASSIST planned action. The intervention
        changes the planned action slightly; it is not policy-invariant.
        """
        no=dict(pred_dy=None, cv_dy=None, residual=None, correction_N=0.0,
                requested_N=0.0, reason='NO_DATA', ood_z=None,
                online_n=self.last_quality['n'],
                online_ai_rmse=self.last_quality['ai_rmse_m'],
                online_cv_rmse=self.last_quality['cv_rmse_m'])
        try:
            ff=features(row)
            mean=self.model.model['mean']
            std=self.model.model['std']
            zz=max(abs((v-m)/s) for v,m,s in zip(ff,mean,std))
            raw=float(predict(self.model.model,ff))
            vy=float(row['actual_vy_m_s'])
            y=float(row['y'])
        except (ValueError, TypeError, KeyError, ZeroDivisionError, OverflowError):
            return no
        if not all(map(math.isfinite,(raw,vy,y,zz))):
            return no
        cv_dy=vy*self.horizon
        residual=raw-cv_dy
        result={**no,'pred_dy':raw,'cv_dy':cv_dy,'residual':residual,'ood_z':zz}
        # Monitor model accuracy in BOTH ablation modes, using sparse (~2 Hz)
        # overlapping holdouts only. This is a weak on-policy validation guard.
        if phase=='ROUTE' and now-self.last_eval_sample >= 0.5 and abs(raw)<2.5:
            self.pending.append((now+self.horizon,wp_id,y+raw,y+cv_dy))
            self.last_eval_sample=now
        if not self.enabled:
            result['reason']='BASELINE_OFF';return result
        if phase!='ROUTE':
            result['reason']='NOT_ROUTE';return result
        cy=float(row.get('current_y_m_s',float('nan')))
        if not (0.2-1.e-6 <= cy <= 0.5+1.e-6):
            result['reason']='UNSEEN_CURRENT';return result
        if zz>self.max_zscore:
            result['reason']='OOD_FEATURES';return result
        if abs(raw)>2.0 or abs(residual)>0.45:
            result['reason']='OUTLIER';return result
        if ground_speed>1.8:
            result['reason']='HIGH_SPEED';return result
        if abs(heading_error_rad)>math.radians(40):
            result['reason']='TURN_FIRST';return result
        if distance_m<0.8:
            result['reason']='ARRIVAL_GATE';return result
        q=self.last_quality
        if q['n'] < self.online_min:
            result['reason']='WARMUP';return result
        if q['ai_rmse_m'] is None or q['ai_rmse_m']>self.gate_rmse:
            result['reason']='POOR_PREDICTION';return result
        if q['cv_rmse_m'] is None or q['ai_rmse_m']>self.online_baseline_multiplier*q['cv_rmse_m']:
            result['reason']='WORSE_THAN_CV';return result
        correction=clip(-self.gain*residual, self.max_force)
        # Conservative taper near arrival, to avoid fighting waypoint dwell.
        correction *= min(1.0, max(0.0,(distance_m-.8)/1.2))
        result.update(requested_N=clip(-self.gain*residual,self.max_force),
                      correction_N=correction,reason=('ACTIVE' if abs(correction)>0.01 else 'NEGLIGIBLE'))
        return result
