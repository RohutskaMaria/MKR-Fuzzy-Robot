"""Independent numerical checks of new geometry, not MATLAB execution."""
import numpy as np
from math import pi
N=360; A=-pi+np.arange(N)*2*pi/N; DA=2*pi/N
R0=.17

def wedge_required(q,r):
    d=np.hypot(*q[:2]); phi=np.arctan2(q[1],q[0]); mid=A+DA/2
    b=np.maximum(0,np.abs((phi-mid+pi)%(2*pi)-pi)-DA/2)
    proj=d*np.cos(b); disc=r*r-(d*np.sin(b))**2
    outer=proj+np.sqrt(np.maximum(0,disc))
    return outer,(disc>=0)&(outer>R0+1e-12)

def continuous_gap(q0,q1,c0,c1):
    if len(c0)==0:return np.inf
    x=c0[:,:2]-q0[:2]; y=c1[:,:2]-q1[:2]; dx=y-x
    a=np.sum(dx*dx,axis=1)
    t=np.divide(-np.sum(x*dx,axis=1),a,out=np.zeros_like(a),where=a>0).clip(0,1)
    return np.min(np.linalg.norm(x+t[:,None]*dx,axis=1)-c0[:,2]-.12)

def main():
    rng=np.random.default_rng(2026)
    for _ in range(100):
        q=rng.uniform(-.25,.25,2); r=rng.uniform(.17,.28)
        outer,use=wedge_required(q,r)
        # Directly sample every wedge, verify analytic maximum envelopes samples.
        a=A[:,None]+DA*np.linspace(0,1,17)[None,:]
        b=q[0]*np.cos(a)+q[1]*np.sin(a)
        disc=b*b-np.dot(q,q)+r*r
        rr=b+np.sqrt(np.maximum(0,disc))
        valid=(disc>=0)&(rr>R0+1e-12)
        assert np.all(~np.any(valid,axis=1)|use)
        assert np.all(~valid|(rr<=outer[:,None]+1e-10))
    _,use=wedge_required([0,0],R0); assert not np.any(use)
    _,use=wedge_required([0,0],R0+.01); assert np.all(use)
    assert continuous_gap(np.zeros(3),np.zeros(3),np.array([[-1.,0,.1]]),np.array([[1.,0,.1]]))<0
    assert abs(continuous_gap(np.zeros(3),np.zeros(3),np.array([[1.,0,.1]]),np.array([[1.,0,.1]]))-.78)<1e-12
    print('PASS: wedge envelope contains angular samples (100 cases), dynamic expansion, interval clearance.')
    print('Independent Python numerical checks only; not MATLAB or navigation evidence.')
if __name__=='__main__':main()
