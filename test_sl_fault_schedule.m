function test_sl_fault_schedule
% Verify exactly the same observations and fault labels for both paths.
% Run in MATLAB before building a new SLX.
p=robot.initialConfig(); p.H=1; N=360;
z=1+(.001*(1:N))'; status=ones(N,1);
status(1:3:end)=2; z(status==2)=p.rangeMax;
status(2:11:end)=0; z(status==0)=NaN;
s=struct('angle',-pi+(0:N-1)'*2*pi/N,'z',z,'status',status,'time',0);
profiles={'clean','noise','bias','outliers','dropout','mixed'};
for i=1:numel(profiles)
    f=robot.faultProfile(profiles{i});
    % Also verify explicit invalid-region mask in mixed case.
    if strcmp(profiles{i},'mixed'), f.blockMask=mod((1:N)',17)==0; end
    a=fr_fault_schedule(p,f,13); a2=fr_fault_schedule(p,f,13);
    assert(isequal(a,a2),'Schedule not repeatable');
    stream=RandStream('mt19937ar','Seed',13);
    for k=1:size(a.noise,2)
        s.time=(k-1)*p.dt;
        d=struct('noise',a.noise(:,k),'out',a.out(:,k),'drop',a.drop(:,k));
        [reference,labels]=robot.injectFaults(s,f,p,stream);
        [actual,labels2]=robot.injectFaults(s,f,p,d);
        assert(isequaln(reference,actual)&&isequaln(labels,labels2), ...
            'Fault schedule mismatch: %s, sample %d',profiles{i},k);
    end
end
fprintf('Sensor fault schedule equivalence: PASS (6 profiles)\n');
end
