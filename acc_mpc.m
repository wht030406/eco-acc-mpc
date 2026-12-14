function command=acc_mpc(input)
% Course adaptation of the distance-domain nominal MPC in Yu et al., Sec. III.
% Eliminate energy via the linear dynamics. Enforce the tight reciprocal
% relation directly so physical and predicted same-position arrival gaps agree.
persistent p options previous lastS
if isempty(p)
    p=acc_parameters;
    options=optimoptions('fmincon','Algorithm','sqp','Display','off',...
        'SpecifyConstraintGradient',true,'SpecifyObjectiveGradient',true,...
        'MaxIterations',650,'MaxFunctionEvaluations',15000,...
        'OptimalityTolerance',2e-5,'ConstraintTolerance',1e-8,'StepTolerance',1e-10);
end
s=input(1); energy=input(2); gap=input(3); scenario=input(5); wF=input(6);
n=min(p.horizon,round((p.length-s)/p.ds));
if n==0, command=0; return; end
ds=p.ds; preview=acc_road(s+ds*(0:n)',scenario);
lead=preview(1:end-1);
referenceEnergy=p.mass*preview(2:end).^2/2000;
decay=1-2*p.drag*ds/p.mass;
map=ds*tril(decay.^((1:n)'-(1:n)));
resist=p.mass*p.gravity*p.roll/1000;
free=decay.^(1:n)'*energy-map*(resist*ones(n,1));
emax=p.mass*p.vLimit^2/2000; emin=p.mass*p.vMin^2/2000;
beforeMap=[zeros(1,n);map(1:end-1,:)];
beforeFree=[energy;free(1:end-1)];
lower=ones(n,1)*(p.regenMin+p.frictionMin)/1000; upper=ones(n,1)*p.driveMax/1000;
G=[map;-map]; b=[emax-free;free-emin]; eq=[]; target=[];
if s+n*ds>=p.length
    eq=map(end,:); target=emax-free(end);
    G(n,:)=[]; b(n)=[];
end
if isempty(previous) || s==0 || s<=lastS
    start=resist*ones(n,1);
else
    shifted=[previous(2:end);previous(end)];
    start=shifted(1:n);
end
if n==1 && ~isempty(eq)
    force=target/eq;
else
    [force,~,flag,stats]=fmincon(@cost,start,G,b,eq,target,lower,upper,@bounds,options);
    if flag<=0
        error('ACC:solver','At %.0f m: flag %d, optimality %.4g, violation %.4g.',...
            s,flag,stats.firstorderopt,stats.constrviolation);
    end
end
assert(all(bounds(force)<1e-6) && all(G*force<b+1e-6) && ...
    all(force>=lower-1e-7 & force<=upper+1e-7),'Predicted constraint violation');
previous=force; lastS=s; command=1000*force(1);

    function [g,J,r]=trajectory(F)
        pre=beforeFree+beforeMap*F;
        % Smooth linear continuation of reciprocal speed for infeasible SQP
        % trial points only. Admissible energies follow the exact square root.
        safe=max(emin,pre); r=sqrt(p.mass./(2000*safe));
        slope=-0.5*r./safe; r=r+slope.*(pre-safe);
        g=gap+ds*cumsum(r-1./lead);
        J=ds*cumsum(slope.*beforeMap,1);
    end
    function [val,grad]=cost(F)
        [g,J,r]=trajectory(F); err=free+map*F-referenceEnergy;
        gapError=g-p.gap0;
        q=1000*p.batteryFit(1); lin=p.batteryFit(2);
        motor=max(F,p.regenMin/1000);
        % Credit terminal kinetic energy, so braking at the preview boundary
        % does not appear to save energy simply by ending the horizon slower.
        val=ds*sum(p.wE*err.^2+wF*(q*motor.^2+lin*motor)+p.wTime*r...
            +p.wGapStage*gapError.^2)+p.wGap*gapError(end)^2-wF*lin*err(end);
        motorSlope=(2*q*motor+lin).*(F>=p.regenMin/1000);
        grad=ds*(2*p.wE*map.'*err+wF*motorSlope+2*p.wGapStage*J.'*gapError)...
            +(p.wTime+2*p.wGap*gapError(end))*J(end,:).'-wF*lin*map(end,:).';
    end
    function [c,ceq,dc,dceq]=bounds(F)
        [g,J]=trajectory(F);
        c=[g-p.gapMax;p.gapMin-g]; dc=[J;-J].'; ceq=[]; dceq=[];
    end
end
