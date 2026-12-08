"""Independent numerical approximation of clean M11 pilots. Not MATLAB execution."""
import numpy as np
from math import pi
from reference_checks import mf,arb
from final_reference_checks import wedge_required,continuous_gap,A,DA,N,R0
X=np.linspace(0,1,101); Y=mf(X); idx=np.minimum(11,np.floor((A+pi)/(pi/6)+1e-12).astype(int)); l=np.roll(np.arange(N),1); r=np.roll(np.arange(N),-1)
raw=np.array([[arb(t,c,X) for c in X] for t in X]); lookup=np.maximum.accumulate(np.maximum.accumulate(raw,axis=0)[:,::-1],axis=1)[:,::-1]
def wrap(a):return (a+pi)%(2*pi)-pi
def centroid(h):
    y=np.max(np.minimum(h[:,None],Y),axis=0); return np.dot(X,y)/y.sum()
def fuzzy_goal(rho,e):
    d=mf(min(1,rho)); a=mf(abs(e)/pi); h=np.zeros(3); rules=[[0,1,2],[0,0,1],[0,0,0]]
    for i in range(3):
        for j in range(3): h[rules[i][j]]=max(h[rules[i][j]],min(a[i],d[j]))
    return np.array([.2*centroid(h) if abs(e)<pi/2 else 0,1.5*np.sign(e)*centroid(a)])
def arbval(t,c):
    t=np.clip(t,0,1)*100;c=np.clip(c,0,1)*100;i=min(99,int(t));j=min(99,int(c)); dt=t-i;dc=c-j
    return (1-dt)*((1-dc)*lookup[i,j]+dc*lookup[i,j+1])+dt*((1-dc)*lookup[i+1,j]+dc*lookup[i+1,j+1])
def ray(q,c):
    z=np.full(N,3.5); st=np.full(N,2)
    for x,y,R in c:
        o=q[:2]-[x,y]; b=o[0]*np.cos(A+q[2])+o[1]*np.sin(A+q[2]); disc=b*b-(o@o-R*R)
        hit=np.where((disc>=0)&(b<0),-b-np.sqrt(np.maximum(0,disc)),np.inf) if o@o>R*R else np.zeros(N)
        h=(hit>=0)&(hit<=z); z[h]=hit[h]; st[h]=1
    return np.maximum(.12,z),st
def spatial(z,st):
    free=(st==2)&(st[l]==2)&(st[r]==2); num=(st==1)&(st[l]==1)&(st[r]==1)&(abs(z[l]-z[r])<=.2)
    return free|num,free|(num&(abs(z-(z[l]+z[r])/2)<=.08))
def sector(z,st,q,prev):
    d=np.array([z[idx==i].min() for i in range(12)]); c=np.full(12,np.nan); nu=c.copy(); gs,ga=spatial(z,st)
    if prev is None:return d,c,nu
    oz,os,oq=prev; oldgs,_=spatial(oz,os); a=A+oq[2]; xx=oq[0]+oz*np.cos(a)-q[0];yy=oq[1]+oz*np.sin(a)-q[1]
    rr=np.hypot(xx,yy); phi=wrap(np.arctan2(yy,xx)-q[2]); bins=(np.floor((phi+pi)/DA+.5).astype(int))%N
    old=np.full(N,-1); order=np.argsort(-rr,kind='stable'); valid=order[oldgs[order]]; old[bins[valid]]=valid
    b=np.maximum(old,0); pl=wrap(phi[l[b]]-A);pr=wrap(phi[r[b]]-A)
    match=(old>=0)&gs&(abs(wrap(phi[b]-A))<=DA/2+1e-10)&(pl<=0)&(pr>=0)&(pr-pl<=4*DA)
    delta=np.where(match&(os[b]==1)&(st==1),z-rr[b],np.nan); free=match&(os[b]==2)&(st==2)
    for i in range(12):
        sec=idx==i; v=delta[sec&np.isfinite(delta)]; nf=np.count_nonzero(free&sec); mt=nf+(len(v) if len(v)>=3 else 0); ta=nf+(np.count_nonzero(abs(v-np.median(v))<=.08) if len(v)>=3 else 0); mg=np.count_nonzero(sec&gs); gaN=np.count_nonzero(sec&ga&gs)
        if mt>=15 and mg>=15:c[i]=min(ta/mt,gaN/mg)
        if np.count_nonzero(sec&(np.isfinite(delta)|free))>=15:nu[i]=(oz[sec].min()-d[i])/.1
    return d,c,nu
def drive(q,act,u):
    act=act+np.clip(u-act,[-.008,-.04],[.008,.04]); act*=min(1,.42/max(np.max(np.abs([act[0]-.08*act[1],act[0]+.08*act[1]])),1e-16)); q=q+.02*np.array([act[0]*np.cos(q[2]),act[0]*np.sin(q[2]),act[1]]);q[2]=wrap(q[2]); return q,act
def predict(z,st,act,cmd,spd):
    if np.any((st==1)&(z<=R0)):return False,np.zeros(12,dtype=bool)
    lim=np.minimum(z,z[r])*np.cos(DA/2); q=np.zeros(3); a=act.copy(); rel=np.zeros(12,dtype=bool)
    for j in range(50):
        target=act if j<5 else cmd if j<10 else np.zeros(2);q,a=drive(q,a,target)
        outer,use=wedge_required(q,R0+spd*(j+1)*.02); rel[idx[use]]=True
        if np.any(outer[use]>lim[use]+1e-12):return False,rel
        if j>=9 and np.linalg.norm(a)<1e-10:break
    return True,rel
def run(name):
    if name=='empty':base=np.empty((0,3));vel=np.empty((0,2));dur=0;spd=0
    elif name=='offset':base=np.array([[.8,.25,.14]]);vel=np.zeros((1,2));dur=0;spd=0
    elif name=='blocking':base=np.array([[.8,0,.15]]);vel=np.zeros((1,2));dur=0;spd=0
    elif name=='crossing':base=np.array([[.8,-.65,.14]]);vel=np.array([[0,.1]]);dur=14;spd=.1
    elif name=='approaching':base=np.array([[1.3,.22,.14]]);vel=np.array([[-.08,0]]);dur=5;spd=.08
    def circles(t):c=base.copy();c[:,:2]+=vel*min(t,dur);return c
    q=np.zeros(3); act=np.zeros(2); g=np.array([1.6,0]);prev=None;turn=1;good=0;recovered=False;stopped=False;gap=np.inf;path=0; reasons={}; best=1.6; stall=0; recovering=False; side=1; entry=1.6; clearN=0
    for k in range(600):
        t=k*.1;z,st=ray(q,circles(t));d,c,nu=sector(z,st,q,prev);oldprev=prev;prev=(z,st,q.copy());u=np.zeros(2);reason='unknown'
        rho=np.linalg.norm(g-q[:2]);e=wrap(np.arctan2(*(g-q[:2])[::-1])-q[2]);stopped=stopped or rho<=.08
        if stopped:reason='goal'
        elif np.all(np.isfinite(c[5:7])):
            ug=fuzzy_goal(rho,e); geo=max(0,1-min(d[5:7])/.8);n=nu[5:7];chi=max(geo,min(1,max(0,np.nanmax(n))/.3)) if np.any(np.isfinite(n)) else geo
            left,right=min(d[7:9]),min(d[3:5]);turn=np.sign(left-right) if abs(left-right)>.05 else turn
            h=mf(chi);ua=ug if geo==0 and np.all(np.isfinite(n)) and max(n)<=0 else np.array([.2*centroid(h[::-1]),1.5*turn*centroid(h)])
            alpha=arbval(chi,min(c[5:7])); um=(1-alpha)*ug+alpha*ua;D=max(0,min(d[5:7])-R0)
            # Common local recovery after 3 seconds without 2 cm progress.
            hit=np.flatnonzero(st==1); closest=np.argmin(z); beta=A[closest]; near=z[closest]
            if rho<best-.02: best=rho;stall=0
            else:stall+=1
            proj=z[hit]*np.cos(A[hit]-e); perp=abs(z[hit]*np.sin(A[hit]-e)); blocked=np.any((proj>0)&(proj<rho+R0)&(perp<R0+.04))
            stationary=spd==0
            if spd>0 and oldprev is not None and len(hit)>=3:
                oz,os,oq=oldprev; oh=np.flatnonzero(os==1)
                if len(oh)>=3:
                    def center(zz,hh,qq):
                        h=hh[zz[hh]<=zz[hh].min()+.3];return qq[:2]+np.mean(zz[h,None]*np.c_[np.cos(A[h]+qq[2]),np.sin(A[h]+qq[2])],axis=0)
                    stationary=np.linalg.norm(center(z,hit,q)-center(oz,oh,oq))/.1<.035
            if not recovering and len(hit) and near<.65 and (stall>=30 or (near<.38 and blocked and stationary)):
                recovering=True; entry=rho; clearN=0
                eplus=abs(wrap(beta+pi/2-e));eminus=abs(wrap(beta-pi/2-e));side=1 if eplus<eminus-1e-8 else -1 if eminus<eplus-1e-8 else turn
            if recovering:
                proj=z[hit]*np.cos(A[hit]-e); perp=abs(z[hit]*np.sin(A[hit]-e)); blocked=np.any((proj>0)&(proj<rho+R0)&(perp<R0+.04))
                clearN=clearN+1 if not blocked and rho<entry-.03 else 0
                if clearN>=3 or not len(hit) or near>.8: recovering=False;best=rho;stall=0
                else:
                    # Tangent + outward correction when closer than 0.30 m.
                    ang=wrap(beta+np.arctan2(side,np.clip(4*(near-.30),-1.5,1.5)))
                    um=np.array([.10*max(0,np.cos(ang)),np.clip(2*ang,-1.5,1.5)])

            candidates=[um*2.**-m for m in range(7)]
            if abs(um[1])>1e-8 or D<.4:candidates.append(np.array([0,.5*(np.sign(um[1]) if abs(um[1])>1e-8 else turn)]))
            reason='no candidate'
            for trial in candidates:
                ok,rel=predict(z,st,act,trial,spd);rel[5:7]=True;cr=np.min(c[rel]);v=max(act[0],trial[0]);
                if not ok or not np.isfinite(cr) or cr<.35 or trial[0]>.2*cr+1e-12 or v*.1+v*v/.8>D+1e-12:continue
                good=good+1 if cr>=.6 else 0
                if good>=2:recovered=True
                if recovered:u=trial;reason='candidate'
                else:reason='waiting'
                break
            if reason=='no candidate':good=0;recovered=False
        if reason=='unknown':good=0;recovered=False
        reasons[reason]=reasons.get(reason,0)+1
        collision=False
        for j in range(5):
            old=q.copy();q,act=drive(q,act,u);t0=t+j*.02;gap=min(gap,continuous_gap(old,q,circles(t0),circles(t0+.02)));path+=np.linalg.norm(q[:2]-old[:2]);
            if gap<=0:collision=True;break
        if collision:break
        if stopped and np.linalg.norm(act)<1e-10:break
    term='collision' if gap<=0 else ('goal' if stopped and np.linalg.norm(g-q[:2])<=.08 else 'timeout/false_goal'); print(name,term,round(t+.1,2),np.round(q,3),round(gap,4),reasons,flush=True)
if __name__=='__main__':
    import sys
    for scene in (sys.argv[1:] or ['empty','offset','blocking','crossing','approaching']):run(scene)
