function fis = buildFis()
% Initial rules from appendix 4.49, sections 2-4; raw FIS retained.
% Goal: inputs rho,error magnitude; outputs speed,turn magnitude.
R=[]; speed=[1 2 3;1 1 2;1 1 1]; % rows error, columns distance
for e=1:3
    for d=1:3
        R(end+1,:)=[d e speed(e,d) 0 1 1]; %#ok<AGROW>
    end
end
for e=1:3
    R(end+1,:)=[0 e 0 e 1 1]; %#ok<AGROW>
end
fis.goal=make('goal',{'rho','errorMagnitude'},{'speed','turn'},R);
fis.avoid=make('avoid',{'threat'},{'speed','turn'},[1 3 1 1 1;2 2 2 1 1;3 1 3 1 1]);
R=[]; arb=[3 3 3;2 3 3;1 2 3]; % rows confidence, columns threat
for c=1:3
    for t=1:3
        R(end+1,:)=[t c arb(c,t) 1 1]; %#ok<AGROW>
    end
end
fis.arb=make('arbitration',{'threat','confidence'},{'alpha'},R);
fis.arbMap=robot.calibrateArbiter(fis.arb);
end
function f=make(name,inputs,outputs,rules)
f=mamfis('Name',name,'AndMethod','min','OrMethod','max', ...
    'ImplicationMethod','min','AggregationMethod','max','DefuzzificationMethod','centroid');
for k=1:numel(inputs)
    f=addInput(f,[0 1],'Name',inputs{k}); f=terms(f,inputs{k},'input');
end
for k=1:numel(outputs)
    f=addOutput(f,[0 1],'Name',outputs{k}); f=terms(f,outputs{k},'output');
end
f=addRule(f,rules);
end
function f=terms(f,name,type)
f=addMF(f,name,'trimf',[0 0 0.5],'Name','low','VariableType',type);
f=addMF(f,name,'trimf',[0 0.5 1],'Name','mid','VariableType',type);
f=addMF(f,name,'trimf',[0.5 1 1],'Name','high','VariableType',type);
end
