from __future__ import annotations
import numpy as np
from bc_v15_qvelscale_common import normalize_v15

ARM_Q = slice(0, 5)
QVEL = slice(6, 12)
ARM_TARGET = slice(12, 17)
ALLOWED_CHANGED = set(range(0, 5)) | set(range(12, 17))

def arm_features(raw, nominal_pregrasp_q):
    x=np.asarray(raw)
    return x[...,ARM_Q]-nominal_pregrasp_q, x[...,ARM_TARGET]-x[...,ARM_Q]

def transform(raw, nominal_pregrasp_q):
    out=np.asarray(raw).copy();qrel,tracking=arm_features(out,nominal_pregrasp_q)
    out[...,ARM_Q]=qrel;out[...,ARM_TARGET]=tracking
    return out

def statistics(values):
    a=np.abs(np.asarray(values,dtype=np.float64))
    return {"max_abs":a.max(0),"p95_abs":np.percentile(a,95,axis=0),"p99_abs":np.percentile(a,99,axis=0),"std":np.asarray(values,dtype=np.float64).std(0)}

def normalize_v16(raw, mean, std, qvel_scale, nominal_pregrasp_q, qrel_scale, tracking_scale):
    z=normalize_v15(raw,mean,std,qvel_scale);qrel,tracking=arm_features(raw,nominal_pregrasp_q)
    z[...,ARM_Q]=np.clip(qrel/qrel_scale,-5,5);z[...,ARM_TARGET]=np.clip(tracking/tracking_scale,-5,5)
    return z
