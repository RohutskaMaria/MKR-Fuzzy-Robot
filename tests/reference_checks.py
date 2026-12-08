"""Independent numerical reference, NOT an execution of MATLAB source."""
import math
import numpy as np

def mf(x):
    return np.array([np.maximum(0,1-2*x),1-np.abs(2*x-1),np.maximum(0,2*x-1)])

def arb(t,c,grid):
    rules=np.array([[2,2,2],[1,2,2],[0,1,2]]) # confidence rows, threat cols
    ct,tt=mf(c),mf(t)
    heights=np.zeros(3)
    for i in range(3):
        for j in range(3):
            k=rules[i,j]
            heights[k]=max(heights[k],min(ct[i],tt[j]))
    y=np.max(np.minimum(heights[:,None],mf(grid)),axis=0)
    return np.sum(grid*y)/np.sum(y)

def main():
    assert math.isclose(0.9*min(.8,.95),.72)
    assert 0.0*min(1.,1.)==0
    assert .2*.6==.12
    # Basic equation (2.7) inversion
    r,L,v,w=.035,.16,.12,.4
    left,right=(v-L*w/2)/r,(v+L*w/2)/r
    assert math.isclose(r*(right+left)/2,v) and math.isclose(r*(right-left)/L,w)
    assert .2*.1+.2**2/(2*.4)>.04
    assert .1*.1+.1**2/(2*.4)<.04
    x=np.linspace(0,1,101); y=np.linspace(0,1,1001)
    surface=np.array([[arb(t,c,y) for c in x] for t in x])
    assert np.all(np.isfinite(surface)) and np.all((surface>=0)&(surface<=1))
    diff=np.diff(surface,axis=1)
    i,j=np.unravel_index(np.argmax(diff),diff.shape)
    print('PASS: scalar confidence, speed cap, wheel conversion, braking; arbiter finite and bounded on 10201 grid points.')
    print(f'Arbiter monotonicity violations (>1e-6): {np.sum(diff>1e-6)} of {diff.size}')
    print(f'Largest one-step increase: {diff[i,j]:.8f}; threat={x[i]:.2f}, confidence {x[j]:.2f} -> {x[j+1]:.2f}, alpha {surface[i,j]:.8f} -> {surface[i,j+1]:.8f}')
    corrected=np.maximum.accumulate(np.maximum.accumulate(surface,axis=0)[:,::-1],axis=1)[:,::-1]
    assert np.all(corrected>=surface) and np.all((corrected>=0)&(corrected<=1))
    assert np.all(np.diff(corrected,axis=0)>=-1e-12) and np.all(np.diff(corrected,axis=1)<=1e-12)
    fine=np.linspace(0,1,201)
    fine_c=np.array([np.interp(fine,x,row) for row in corrected])
    fine_both=np.array([np.interp(fine,x,col) for col in fine_c.T]).T
    assert np.all(np.diff(fine_both,axis=0)>=-1e-12) and np.all(np.diff(fine_both,axis=1)<=1e-12)
    print(f'Raw threat violations (>1e-6): {np.sum(np.diff(surface,axis=0)<-1e-6)}')
    print(f'Corrected confidence violations: {np.sum(np.diff(corrected,axis=1)>1e-6)}')
    print(f'Corrected threat violations: {np.sum(np.diff(corrected,axis=0)<-1e-6)}')
    print(f'Max correction: {np.max(corrected-surface):.8f}; mean: {np.mean(corrected-surface):.8f}')
    print('PASS: interpolated surface on 201 x 201 grid.')
    print('Scope: independent Python numerical reference, NOT MATLAB execution or navigation experiments.')
if __name__=='__main__': main()
