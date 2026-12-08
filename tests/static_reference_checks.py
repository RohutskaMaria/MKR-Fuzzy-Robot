"""Independent geometry checks, not MATLAB execution or navigation experiments."""
import numpy as np
from math import pi
N=360; A=-pi+np.arange(N)*2*pi/N; DA=2*pi/N; R=.17; STEP=.025

def ray(q,c):
    if c is None: return np.full(N,3.5),np.full(N,2)
    o=np.array(q[:2])-c[:2]; b=o[0]*np.cos(A+q[2])+o[1]*np.sin(A+q[2]); disc=b*b-(o@o-c[2]**2)
    h=np.where((disc>=0)&(b<0),-b-np.sqrt(np.maximum(disc,0)),np.inf)
    return np.minimum(h,3.5),np.where(h<=3.5,1,2)
def check(z,st,actual,cmd):
    valid=(st!=0)&np.isfinite(z); pair=valid&np.roll(valid,-1)
    lim=np.where(pair,np.minimum(z,np.roll(z,-1))*np.cos(DA/2),0)
    if np.any(valid&(st==1)&(z<=R)):return False
    v=np.arange(-np.ceil(R/STEP),np.ceil(R/STEP)+1)*STEP
    x,y=np.meshgrid(v,v); keep=np.hypot(x,y)<=R+STEP/np.sqrt(2); x=x[keep]; y=y[keep]
    phi0=np.arange(144)*2*pi/144; x=np.r_[x,(R+STEP/np.sqrt(2))*np.cos(phi0)]; y=np.r_[y,(R+STEP/np.sqrt(2))*np.sin(phi0)]
    q=np.zeros(3); a=np.array(actual,dtype=float)
    for j in range(5+5+40):
        target=np.array(actual if j<5 else cmd if j<10 else [0,0]); a+=np.clip(target-a,-.02*np.array([.4,2]),.02*np.array([.4,2]))
        a*=min(1,.035*12/max(np.max(np.abs([a[0]-.16*a[1]/2,a[0]+.16*a[1]/2])),np.finfo(float).eps))
        q+=.02*np.array([a[0]*np.cos(q[2]),a[0]*np.sin(q[2]),a[1]])
        if np.hypot(*q[:2])<1e-12:continue
        xx,yy=x+q[0],y+q[1]; r=np.hypot(xx,yy); use=r>R+STEP/np.sqrt(2)+1e-12
        phi=(np.arctan2(yy[use],xx[use])+pi)%(2*pi)-pi; idx=np.minimum(N-1,np.floor((phi+pi)/DA).astype(int))
        if np.any(~pair[idx]|(r[use]+STEP/np.sqrt(2)>lim[idx])):return False
    return True

def main():
    old,st=ray([0,0,0],np.array([.8,0,.15])); new,_=ray([.02,0,0],np.array([.8,0,.15]));
    assert abs(new[180]-(old[180]-.02))<1e-12
    assert check(*ray([0,0,0],None),[0,0],[.1,0])
    assert not check(np.full(N,np.nan),np.zeros(N),[.2,0],[.2,0])
    assert not check(np.full(N,np.nan),np.zeros(N),[0,0],[.001,0])
    assert not check(*ray([0,0,0],np.array([.29,0,.1])),[.2,0],[.2,0])
    print('PASS: compensated center ray, clear candidate, rejected unknown and near-obstacle maneuvers (independent Python checks only).')
if __name__=='__main__':main()
