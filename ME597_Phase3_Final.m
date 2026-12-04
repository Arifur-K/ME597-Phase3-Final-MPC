function ME597_Phase3_Final
% ME 597 Phase 3: final friction-aware LTV-MPC and comparison with Phase 2.
% Builds directly on ME597_Phase2_All.m (Phase 2 "smooth" tuning). Every
% Phase 3 change is marked [P3]; all other code is the Phase 2 controller.
%   [P3-1] Combined front/rear tire-utilization constraints in the QP
%          (affine in the force sequence; 16-sided inscribed rear polygon).
%   [P3-2] Tire-slack recovery QP if the hard tire-constrained QP fails.
%   [P3-3] Cross-track steering gain ke = 0.030 -> 0.045 rad/m.
%   [P3-4] Tuned reactive PI speed controller as a conventional benchmark.
% Model-matched nominal simulation only; not a formal safety guarantee.
close all; clc;
assert(exist('quadprog','file')==2,'Optimization Toolbox (quadprog) is required.');

runDesignStudy = true;    % [P3] ke x tire-target sweep (Experiments 1-2), ~9 extra runs
runPlantCheck  = true;    % [P3] plant integrated 10x finer than the predictor
runPITuning    = false;   % [P3] 60-pair PI gain sweep on two development roads (slow)
nTimingReps    = 3;       % repeated runs of the final MPC for timing statistics

%% Parameters (Phase 2 smooth design = starting point)
p = struct('m',1500,'Iz',2500,'lf',1.2,'lr',1.6,'B',12,'C',1.15,'g',9.81, ...
    'kappa',0.010,'muHigh',0.80,'muLow',0.35,'patchStart',45,'patchEnd',90, ...
    'transitionWidth',1.5,'usePatch',true,'cruiseSpeed',20,'curveFactor',0.85, ...
    'Ts',0.10,'hRK4',0.02,'hPlant',0.02,'Tfinal',6.5,'Fscale',3200,'forceFraction',0.60, ...
    'maxDa',0.12,'maxSteer',0.15,'minModelSpeed',0.5,'minQPspeed',5, ...
    'ke',0.030,'kpsi',0.75,'kvy',0.10, ...
    'wv',12,'wey',1,'wepsi',6,'wvy',0.10,'wa',0.10,'wda',5.0, ...
    'wSpeedSlack',100,'wPathSlack',60,'speedTolerance',0.25,'pathTolerance',1.5, ...
    'N',20,'mode','MPC','Kp',NaN,'Ki',NaN, ...
    'useTireConstraints',false,'etaMax',0.95,'polySides',16, ...   % [P3-1]
    'wTireSlack',1e5,'qpTol',1e-6,'checkRollout',true);            % [P3-2]
p.Fzf = p.m*p.g*p.lr/(p.lf+p.lr);
p.Fzr = p.m*p.g*p.lf/(p.lf+p.lr);
p.qpOpts = optimoptions('quadprog','Algorithm','interior-point-convex', ...
    'Display','off','MaxIterations',200);

pPh2 = p;                                                  % Phase 2 smooth benchmark
pMat = p;    pMat.ke = 0.045;                              % [P3-3] matched steering only
pFin = pMat; pFin.useTireConstraints = true; pFin.etaMax = 0.95;   % final Phase 3 MPC
pPI  = pMat; pPI.mode = 'PI'; pPI.Kp = 300; pPI.Ki = 25;   % [P3-4] gains from tunePI
out = fullfile(pwd,'ME597_Phase3_Results'); if ~exist(out,'dir'), mkdir(out); end
if runPITuning, [pPI.Kp,pPI.Ki] = tunePI(pMat,out); end

%% Part 1: four-controller comparison on the nominal road
names = {'Phase2','Matched','Final','PI'}; cfg = {pPh2,pMat,pFin,pPI};
for i = 1:numel(names)
    fprintf('Running %s ...\n',names{i});
    R.(names{i}) = simulateClosedLoop(cfg{i});
    mm(i) = metrics(R.(names{i}),cfg{i}); %#ok<AGROW>
end
T = addvars(struct2table(mm(:)),names(:),'Before',1,'NewVariableNames','Controller');
writetable(T,fullfile(out,'Phase3_Comparison.csv'));
disp('==== FINAL COMPARISON (Table II of the final report) ====');
disp(T(:,{'Controller','SpeedRMSE_mps','SpatialSpeedRMSE_mps','MaxAbsEy_m','LateralRMSE_m', ...
    'PatchEntry_mps','PeakFrontUtil','PeakRearUtil','RearPctAbove095','ForceTV_N', ...
    'RecoveryQPs','QPFailures','MaxTireSlack','MaxRolloutPeak','TimeTo110m_s'}));
disp('==== LTV PREDICTION ERROR OVER THE HORIZON (vs nonlinear rollout) ====');
disp(T(1:3,{'Controller','MaxPredErrVx','MedPredErrVx','MaxPredErrEy','MedPredErrEy'}));

% Reproduction check against the Phase 3 experiment CSVs (timing excluded).
ref = [1.0478 1.5599 0.8770 0.9340 16042; 1.1004 1.3390 0.9205 0.9638 16240; ...
       1.0509 1.3801 0.9116 0.9479 15835; 1.8660 2.8756 0.9934 0.9960  2726];
val = [T.SpeedRMSE_mps T.MaxAbsEy_m T.PeakFrontUtil T.PeakRearUtil T.ForceTV_N];
fprintf('Max |difference| vs Experiment 3 CSV [RMSE ey front rear TV]:\n'); disp(max(abs(val-ref),[],1));

% Timing: repeat the final MPC (identical trajectories, different wall-clock times).
tAll = R.Final.tCtrl;
for r = 2:nTimingReps
    Rr = simulateClosedLoop(pFin); tAll = [tAll Rr.tCtrl]; %#ok<AGROW>
    fprintf('Timing repeat %d: max|dX| vs run 1 = %.3g\n',r,max(abs(Rr.X(:)-R.Final.X(:))));
end
s = tstats(tAll,p.Ts);
fprintf('Final MPC x%d: median %.1f | p95 %.1f | max %.1f ms | late %d/%d\n', ...
    nTimingReps,1e3*s(1),1e3*s(2),1e3*s(3),s(4),s(5));
for i = 1:3
    s = tstats(R.(names{i}).tCtrl,p.Ts);
    fprintf('%-8s median %.1f | p95 %.1f | max %.1f ms | late %d/%d\n',names{i},1e3*s(1:3),s(4),s(5));
end

plotComparison(R,names,p,out);

%% Part 1b [P3]: plant-predictor mismatch (plant RK4 at 0.002 s, predictor at 0.02 s)
if runPlantCheck
    for i = 1:numel(names)
        q = cfg{i}; q.hPlant = 0.002; q.checkRollout = false;
        fprintf('Plant check: %s ...\n',names{i});
        Rf = simulateClosedLoop(q); mf(i) = metrics(Rf,q); %#ok<AGROW>
        fb = find(Rf.fallback); if ~isempty(fb), fprintf('  fallback at t = %s s\n',mat2str((fb-1)*p.Ts)); end
    end
    TF = addvars(struct2table(mf(:)),names(:),'Before',1,'NewVariableNames','Controller');
    writetable(TF,fullfile(out,'Phase3_PlantCheck.csv'));
    disp('==== PLANT CHECK (hPlant = 0.002 s) ====');
    disp(TF(:,{'Controller','SpeedRMSE_mps','SpatialSpeedRMSE_mps','MaxAbsEy_m','LateralRMSE_m', ...
        'PeakFrontUtil','PeakRearUtil','RecoveryQPs','QPFailures'}));
end

%% Part 2: design study, cross-track gain x tire target (Experiments 1-2)
TD = table();
if runDesignStudy
    keList = [0.030 0.045 0.060]; etaList = [NaN 0.95 0.90];
    for ke = keList
        for eta = etaList
            q = p; q.ke = ke; q.checkRollout = false;
            if ~isnan(eta), q.useTireConstraints = true; q.etaMax = eta; end
            fprintf('Design study: ke = %.3f, eta* = %g ...\n',ke,eta);
            Rq = simulateClosedLoop(q); mq = metrics(Rq,q);
            TD = [TD; table(ke,eta,mq.SpeedRMSE_mps,mq.MaxAbsEy_m,mq.PeakFrontUtil, ...
                mq.PeakRearUtil,mq.ForceTV_N,mq.RecoveryQPs,mq.QPFailures, ...
                'VariableNames',{'ke','etaMax','SpeedRMSE_mps','MaxAbsEy_m','PeakFront', ...
                'PeakRear','ForceTV_N','RecoveryQPs','QPFailures'})]; %#ok<AGROW>
        end
    end
    writetable(TD,fullfile(out,'Phase3_DesignStudy.csv'));
    disp('==== DESIGN STUDY (NaN tire target = no tire constraints) ===='); disp(TD);
    plotDesign(TD,p,out);
end

save(fullfile(out,'Phase3_Results.mat'),'p','pPh2','pMat','pFin','pPI','R','T','TD');
fprintf('\nDone. Results in %s\n',out);
end

%% ===================== Closed-loop simulation =====================
function R = simulateClosedLoop(p)
N = p.N; K = round(p.Tfinal/p.Ts); ns = round(p.Ts/p.hPlant);   % plant substeps
isPI = strcmp(p.mode,'PI');
X = zeros(6,K+1); X(:,1) = [20;0;0;0;0;0]; Xd = zeros(6,K*ns+1); Xd(:,1) = X(:,1);
[a,aRaw,amax] = deal(zeros(1,K)); [flag,tC,qpv,tireSlack,affinePeak,rolloutPeak] = deal(NaN(1,K)); predErr = NaN(6,K);
relaxed = false(1,K); fallback = false(1,K);
etaBoth = zeros(2,K*(ns+1)); qBoth = zeros(2,K*(ns+1)); tBoth = zeros(1,K*(ns+1));
abar = zeros(N,1); iErr = 0; completed = true; failureTime = NaN;
for k = 1:K
    tk = tic; aPrev = 0; if k>1, aPrev = a(k-1); end
    if isPI
        % [P3-4] Reactive PI on the local speed error (no preview), conditional
        % integration against both the force bound and the slew limit.
        e = speedRef(X(4,k),p)-X(1,k); lim = forceLimit(X(4,k),p);
        lo = max(-lim,aPrev-p.maxDa); hi = min(lim,aPrev+p.maxDa);
        if lo > hi
            aCmd = max(-lim,min(lim,aPrev));            % force bound has priority
        else
            iTrial = iErr+p.Ts*e; aTrial = (p.Kp*e+p.Ki*iTrial)/p.Fscale;
            if (aTrial>=lo && aTrial<=hi) || (aTrial>hi && e<0) || (aTrial<lo && e>0)
                iErr = iTrial;
            end
            aCmd = max(lo,min(hi,(p.Kp*e+p.Ki*iErr)/p.Fscale));
        end
    else
        [aCmd,aOpt,flag(k),qpv(k),d] = solveQP(X(:,k),aPrev,abar,p);
        relaxed(k) = d.relaxed; tireSlack(k) = d.slack; affinePeak(k) = d.affinePeak;
        if flag(k) <= 0
            fallback(k) = true; aCmd = aPrev;           % Phase 2 fallback: hold force
            if p.useTireConstraints                      % [P3-2] ramp toward zero
                aCmd = sign(aPrev)*max(0,abs(aPrev)-p.maxDa);
            end
            fprintf('  WARNING: final QP failed at t=%.2f s; fallback applied.\n',(k-1)*p.Ts);
        else
            abar = [aOpt(2:end); aOpt(end)];
        end
    end
    amax(k) = forceLimit(X(4,k),p); aRaw(k) = aCmd;
    a(k) = max(-amax(k),min(amax(k),aCmd));
    if fallback(k) && p.useTireConstraints, abar = repmat(a(k),N,1); end
    tC(k) = toc(tk);
    % [P3] Diagnostic only (excluded from timing): roll the optimized sequence
    % through the nonlinear model; record the LTV prediction error over the
    % horizon and the peak predicted tire utilization.
    if ~isPI && p.checkRollout && flag(k) > 0
        z = X(:,k); pk = 0; e = zeros(6,1);
        for j = 1:N
            z = phi(z,aOpt(j),p); q = normalizedForces(z,aOpt(j),p);
            pk = max(pk,max(abs(q(1)),norm(q(2:3))));
            e = max(e,abs(z-d.Xpred(:,j)));
        end
        predErr(:,k) = e;
        if p.useTireConstraints, rolloutPeak(k) = pk; end
    end
    [X(:,k+1),tr] = rk4(@(z) dynCL(z,a(k),p), X(:,k), p.Ts, p.hPlant);  % plant (predictor uses hRK4)
    Xd(:,(k-1)*ns+2:k*ns+1) = tr(:,2:end);
    for j = 1:ns+1           % [P3] utilization on BOTH sides of each force step
        ii = (k-1)*(ns+1)+j;
        [etaBoth(1,ii),etaBoth(2,ii),qBoth(1,ii),qBoth(2,ii)] = tireUtil(tr(:,j),a(k),p);
        tBoth(ii) = (k-1)*p.Ts+(j-1)*p.Ts/ns;
    end
    if any(~isfinite(X(:,k+1))) || X(1,k+1)<=p.minModelSpeed || 1-p.kappa*X(5,k+1)<=0.10
        if ~isPI, error('Vehicle left the nonlinear model domain at t=%.2f s.',k*p.Ts); end
        completed = false; failureTime = k*p.Ts; K = k-1; break  % PI failure = outcome
    end
end
assert(K>0,'No valid control interval.');
X = X(:,1:K+1); Xd = Xd(:,1:K*ns+1); a = a(1:K); aRaw = aRaw(1:K); amax = amax(1:K);
flag = flag(1:K); tC = tC(1:K); qpv = qpv(1:K); relaxed = relaxed(1:K); fallback = fallback(1:K);
tireSlack = tireSlack(1:K); affinePeak = affinePeak(1:K); rolloutPeak = rolloutPeak(1:K); predErr = predErr(:,1:K);
etaBoth = etaBoth(:,1:K*(ns+1)); qBoth = qBoth(:,1:K*(ns+1)); tBoth = tBoth(1:K*(ns+1));
eta = zeros(2,size(Xd,2));                       % Phase 2 sampling convention
for ii = 1:size(Xd,2)
    kk = min(K,max(1,ceil((ii-1)/ns)));
    [eta(1,ii),eta(2,ii)] = tireUtil(Xd(:,ii),a(kk),p);
end
R = struct('X',X,'Xd',Xd,'t',(0:K)*p.Ts,'td',(0:size(Xd,2)-1)*(p.Ts/ns), ...
    'a',a,'aRaw',aRaw,'amax',amax,'Fx',p.Fscale*a, ...
    'vref',arrayfun(@(s) speedRef(s,p),X(4,:)),'eta',eta,'etaBoth',etaBoth,'qBoth',qBoth,'tBoth',tBoth, ...
    'flag',flag,'tCtrl',tC,'qpv',qpv,'relaxed',relaxed,'fallback',fallback, ...
    'tireSlack',tireSlack,'affinePeak',affinePeak,'rolloutPeak',rolloutPeak,'predErr',predErr, ...
    'completed',completed,'failureTime',failureTime,'mode',p.mode);
end

%% ===================== LTV-MPC quadratic program =====================
function [a0,aSeq,flag,viol,d] = solveQP(x,aPrev,abar,p)
% Affine LTV prediction about a nominal RK4 rollout, condensed into one QP.
N = numel(abar);
xbar = zeros(6,N+1); xbar(:,1) = x; S = zeros(6*N,N); G = zeros(6,N);
for j = 1:N                                      % stagewise discrete Jacobians
    xj = xbar(:,j); aj = abar(j);
    Ad = cdiff(@(z) phi(z,aj,p), xj, 1e-5*(1+abs(xj)));
    Bd = cdiff(@(b) phi(xj,b,p), aj, 1e-4);
    xbar(:,j+1) = phi(xj,aj,p);
    G = Ad*G; G(:,j) = G(:,j) + Bd; S(6*(j-1)+(1:6),:) = G;
end
xaff = reshape(xbar(:,2:end),6*N,1) - S*abar;    % predicted X = xaff + S*a
Svx = S(1:6:end,:); avx = xaff(1:6:end);
Svy = S(2:6:end,:); avy = xaff(2:6:end);
Sey = S(5:6:end,:); aey = xaff(5:6:end);
Sep = S(6:6:end,:); aep = xaff(6:6:end);
vref = arrayfun(@(s) speedRef(s,p),   xbar(4,2:end)');   % frozen at nominal s
maxA = arrayfun(@(s) forceLimit(s,p), xbar(4,2:end)');
maxA(1) = min(maxA(1), forceLimit(x(4),p));

% z = [a; speed slack; path slack]; cost 0.5*z'*H*z + f'*z (Phase 2 objective)
I = eye(N); Z = zeros(N); D = I - diag(ones(N-1,1),-1); prev = [aPrev; zeros(N-1,1)];
W = [sqrt(p.wv)*[Svx Z Z]; sqrt(p.wey)*[Sey Z Z]; sqrt(p.wepsi)*[Sep Z Z]; ...
     sqrt(p.wvy)*[Svy Z Z]; sqrt(p.wa)*[I Z Z]; sqrt(p.wda)*[D Z Z]; ...
     sqrt(p.wSpeedSlack)*[Z I Z]; sqrt(p.wPathSlack)*[Z Z I]];
offset = [sqrt(p.wv)*(avx-vref); sqrt(p.wey)*aey; sqrt(p.wepsi)*aep; ...
          sqrt(p.wvy)*avy; zeros(N,1); -sqrt(p.wda)*prev; zeros(2*N,1)];
H = 2*(W'*W + 1e-9*eye(3*N)); f = 2*(W'*offset);
% Soft: vx <= vref+0.25+slack, |ey| <= 1.5+slack. Hard: slew, vx >= 5, force bounds.
Aineq = [Svx -I Z; Sey Z -I; -Sey Z -I; D Z Z; -D Z Z; -Svx Z Z];
bineq = [vref+p.speedTolerance-avx; p.pathTolerance-aey; p.pathTolerance+aey; ...
         p.maxDa*ones(N,1)+prev; p.maxDa*ones(N,1)-prev; avx-p.minQPspeed];
lb = [-maxA; zeros(2*N,1)]; ub = [maxA; Inf(2*N,1)];

% [P3-1] Normalized forces q = [Fyf/(mu Fzf); Fxr/(mu Fzr); Fyr/(mu Fzr)] are
% linearized at the end of each stage: q_j+1 ~ qbar + C_j(x-xbar) + D_j(a-abar).
% Front: |q_yf| <= eta*. Rear: inscribed M-gon, n_l'[q_xr;q_yr] <= eta* cos(pi/M).
d = struct('relaxed',false,'slack',NaN,'affinePeak',NaN,'Xpred',NaN(6,N));
if p.useTireConstraints
    M = p.polySides; theta = ((0:M-1)'+0.5)*2*pi/M;
    P = [1 0 0; -1 0 0; zeros(M,1) cos(theta) sin(theta)];
    bound = p.etaMax*[1;1;cos(pi/M)*ones(M,1)];
    Qmap = zeros(3*N,N); qoff = zeros(3*N,1);
    Cforce = zeros((M+2)*N,N); bforce = zeros((M+2)*N,1);
    Eslack = kron(eye(N),ones(M+2,1));
    for j = 1:N
        ix = 6*(j-1)+(1:6); iq = 3*(j-1)+(1:3); ir = (M+2)*(j-1)+(1:M+2);
        xn = xbar(:,j+1); aj = abar(j);
        Cj = cdiff(@(z) normalizedForces(z,aj,p), xn, 1e-5*(1+abs(xn)));
        Dj = cdiff(@(b) normalizedForces(xn,b,p), aj, 1e-4);
        Gq = Cj*S(ix,:); Gq(:,j) = Gq(:,j) + Dj;
        qj = normalizedForces(xn,aj,p) - Gq*abar;
        Qmap(iq,:) = Gq; qoff(iq) = qj;
        Cforce(ir,:) = P*Gq; bforce(ir) = bound - P*qj;
    end
    A0 = Aineq; b0 = bineq; H0 = H; f0 = f; lb0 = lb; ub0 = ub;
    Aineq = [Aineq; Cforce zeros(size(Cforce,1),2*N)]; bineq = [bineq; bforce];
end
[z,~,flag] = quadprog(H,f,Aineq,bineq,[],[],lb,ub,[],p.qpOpts);
if p.useTireConstraints && ~validQP(z,flag,Aineq,bineq,lb,ub,p.qpTol)
    % [P3-2] Recovery QP: only the tire inequalities are relaxed, with one
    % nonnegative dimensionless slack per stage and penalty wTireSlack.
    d.relaxed = true;
    H = blkdiag(H0,2*p.wTireSlack*eye(N)); f = [f0; zeros(N,1)];
    Aineq = [A0 zeros(size(A0,1),N); Cforce zeros(size(Cforce,1),2*N) -Eslack];
    bineq = [b0; bforce]; lb = [lb0; zeros(N,1)]; ub = [ub0; Inf(N,1)];
    [z,~,flag] = quadprog(H,f,Aineq,bineq,[],[],lb,ub,[],p.qpOpts);
end
if isempty(z) || any(~isfinite(z)) || flag <= 0 || ...
        (p.useTireConstraints && ~validQP(z,flag,Aineq,bineq,lb,ub,p.qpTol))
    if flag > 0, flag = -98; end
    viol = NaN; aSeq = zeros(N,1); a0 = 0; return
end
viol = max([0; Aineq*z-bineq; lb-z; z-ub]); aSeq = z(1:N); a0 = aSeq(1);
d.Xpred = reshape(xaff+S*aSeq,6,N);              % LTV-predicted states x(j+1|k)
if p.useTireConstraints
    d.slack = 0; if d.relaxed, d.slack = max(z(3*N+1:end)); end
    q = reshape(qoff+Qmap*aSeq,3,N);
    d.affinePeak = max([abs(q(1,:)), sqrt(sum(q(2:3,:).^2,1))]);
end
end

function ok = validQP(z,flag,A,b,lb,ub,tol)
ok = flag>0 && ~isempty(z) && all(isfinite(z)) && max([0; A*z-b; lb-z; z-ub]) <= tol;
end

function q = normalizedForces(x,a,p)    % [P3-1] requested (unclipped) rear force
mu = friction(x(4),p);
[Fyf,Fyr] = tires(x,p.Fscale*a,steer(x,p),mu,p);
q = [Fyf/(mu*p.Fzf); p.Fscale*a/(mu*p.Fzr); Fyr/(mu*p.Fzr)];
end

%% ===================== PI tuning (Experiment 3) =====================
function [Kp,Ki] = tunePI(pBase,out)
% Two development roads that differ from the nominal evaluation road.
q1 = pBase; q1.mode = 'PI'; q1.patchStart = 55; q1.patchEnd = 100; q1.muLow = 0.40; q1.Tfinal = 7.5;
q2 = q1;    q2.patchStart = 50; q2.patchEnd = 95; q2.muLow = 0.35;
kpList = [100 200 300 400 500 600 1000 1600 2400 3200]; kiList = [25 50 100 300 600 1000];
rows = [];
for kp = kpList
    for ki = kiList
        sc = Inf(1,2);
        for q = {q1,q2}
            qq = q{1}; qq.Kp = kp; qq.Ki = ki; r = simulateClosedLoop(qq);
            if r.completed
                m = metrics(r,qq); idx = find(isinf(sc),1);
                sc(idx) = m.SpeedRMSE_mps + 2*max(0,m.MaxAbsEy_m-1.5) + ...
                          10*max(0,max(m.PeakFrontUtil,m.PeakRearUtil)-0.95);
            else
                break                                 % rejected: left model domain
            end
        end
        rows(end+1,:) = [kp ki sc mean(sc)]; %#ok<AGROW>
    end
end
Tune = sortrows(array2table(rows,'VariableNames',{'Kp','Ki','Dev1Score','Dev2Score','Score'}),'Score');
writetable(Tune,fullfile(out,'Phase3_PI_Tuning.csv')); disp(Tune(1:5,:));
assert(isfinite(Tune.Score(1)),'No PI candidate completed both development roads.');
Kp = Tune.Kp(1); Ki = Tune.Ki(1);
fprintf('PI: %d/%d candidates completed both roads; selected Kp=%g, Ki=%g\n', ...
    sum(isfinite(Tune.Score)),height(Tune),Kp,Ki);
end

%% ===================== Metrics =====================
function m = metrics(R,p)
dF = diff([0 R.Fx]);
m.SpeedRMSE_mps   = sqrt(mean((R.X(1,:)-R.vref).^2));
ss = 0:0.25:110; m.SpatialSpeedRMSE_mps = NaN; m.TimeTo110m_s = NaN;
if R.Xd(4,end) >= 110 && all(diff(R.Xd(4,:)) > 0)   % common-distance comparison
    m.SpatialSpeedRMSE_mps = sqrt(mean((interp1(R.Xd(4,:),R.Xd(1,:),ss) - ...
        arrayfun(@(s) speedRef(s,p),ss)).^2));
    m.TimeTo110m_s = interp1(R.Xd(4,:),R.td,110);
end
m.MaxAbsEy_m      = max(abs(R.Xd(5,:)));            % 0.02-s plant samples
m.LateralRMSE_m   = sqrt(mean(R.X(5,:).^2));
m.PatchEntry_mps  = interp1(R.X(4,:),R.X(1,:),p.patchStart,'linear',NaN);
m.PeakFrontUtil   = max(R.etaBoth(1,:));            % both sides of force steps
m.PeakRearUtil    = max(R.etaBoth(2,:));
m.FrontPctAbove095 = 100*mean(R.eta(1,:)>0.95);     % Phase 2 convention
m.RearPctAbove095 = 100*mean(R.eta(2,:)>0.95);
m.ForceTV_N       = sum(abs(dF));
m.MaxForceStep_N  = max(abs(dF));
m.SpeedExcess_mps = max(0,max(R.X(1,:)-R.vref-p.speedTolerance));
m.RecoveryQPs     = sum(R.relaxed);
m.QPFailures      = sum(R.flag<=0);
m.MaxTireSlack    = maxFinite(R.tireSlack);
m.MaxAffinePeak   = maxFinite(R.affinePeak);
m.MaxRolloutPeak  = maxFinite(R.rolloutPeak);
m.MaxPredErrVx    = maxFinite(R.predErr(1,:));    % LTV vs nonlinear, over horizon
m.MedPredErrVx    = medFinite(R.predErr(1,:));
m.MaxPredErrEy    = maxFinite(R.predErr(5,:));
m.MedPredErrEy    = medFinite(R.predErr(5,:));
m.MedianCtrlTime_s = median(R.tCtrl);
m.MaxCtrlTime_s   = max(R.tCtrl);
m.LateUpdates     = sum(R.tCtrl>p.Ts);
if strcmp(p.mode,'PI'), m.RecoveryQPs = NaN; m.QPFailures = NaN; end
end

function v = medFinite(a)
a = a(isfinite(a)); if isempty(a), v = NaN; else, v = median(a); end
end

function v = maxFinite(a)
a = a(isfinite(a)); if isempty(a), v = NaN; else, v = max(a); end
end

function s = tstats(v,Ts)
v = sort(v); s = [median(v), v(max(1,ceil(0.95*numel(v)))), v(end), sum(v>Ts), numel(v)];
end

%% ===================== Vehicle model (unchanged from Phase 2) =====================
function dx = dyn(x,Fx,delta,mu,kappa,p)
[FyF,FyR,Fx] = tires(x,Fx,delta,mu,p);
vx = x(1); vy = x(2); r = x(3); ey = x(5); ep = x(6);
sdot = (vx*cos(ep)-vy*sin(ep))/max(0.1,1-kappa*ey);
dx = [r*vy+(Fx-FyF*sin(delta))/p.m; -r*vx+(FyF*cos(delta)+FyR)/p.m; ...
      (p.lf*FyF*cos(delta)-p.lr*FyR)/p.Iz; sdot; vx*sin(ep)+vy*cos(ep); r-kappa*sdot];
end

function [FyF,FyR,Fx] = tires(x,Fx,delta,mu,p)
Fmax = 0.999*mu*p.Fzr; Fx = max(-Fmax,min(Fmax,Fx));
vx = max(x(1),0.2);
aF = delta - atan((x(2)+p.lf*x(3))/vx);
aR = -atan((x(2)-p.lr*x(3))/vx);
FyF = mu*p.Fzf*sin(p.C*atan(p.B*aF));
FyR = sqrt(max(0,(mu*p.Fzr)^2-Fx^2))*sin(p.C*atan(p.B*aR));
end

function dx = dynCL(x,a,p)        % closed loop: road map + steering feedback
dx = dyn(x, p.Fscale*a, steer(x,p), friction(x(4),p), p.kappa, p);
end

function xn = phi(x,a,p)          % discrete map over one control interval
xn = rk4(@(z) dynCL(z,a,p), x, p.Ts, p.hRK4);
end

function [x,tr] = rk4(f,x,T,hmax)
n = round(T/hmax); h = T/n; tr = x;
for i = 1:n
    k1 = f(x); k2 = f(x+(h/2)*k1); k3 = f(x+(h/2)*k2); k4 = f(x+h*k3);
    x = x + (h/6)*(k1+2*k2+2*k3+k4);
    if nargout > 1, tr(:,i+1) = x; end
end
end

function J = cdiff(f,z,h)         % central-difference Jacobian, step h(j)
for j = numel(z):-1:1
    e = zeros(size(z)); e(j) = h(j);
    J(:,j) = (f(z+e)-f(z-e))/(2*h(j));
end
end

function d = steer(x,p)           % separate steering law, NOT a QP decision
d = atan((p.lf+p.lr)*p.kappa) -p.ke*x(5) -p.kpsi*x(6) -p.kvy*x(2)/max(x(1),3);
d = max(-p.maxSteer,min(p.maxSteer,d));
end

function mu = friction(s,p)
if ~p.usePatch, mu = p.muHigh; return; end
z1 = max(-60,min(60,(s-p.patchStart)/p.transitionWidth));
z2 = max(-60,min(60,(s-p.patchEnd)/p.transitionWidth));
mu = p.muHigh - (p.muHigh-p.muLow)/(1+exp(-z1)) + (p.muHigh-p.muLow)/(1+exp(-z2));
end

function v = speedRef(s,p)
v = min(p.cruiseSpeed, sqrt(p.curveFactor*friction(s,p)*p.g/abs(p.kappa)));
end

function amax = forceLimit(s,p)
amax = min(1, p.forceFraction*friction(s,p)*p.Fzr/p.Fscale);
end

function [ef,er,qx,qy] = tireUtil(x,a,p)
mu = friction(x(4),p);
[FyF,FyR,Fx] = tires(x,p.Fscale*a,steer(x,p),mu,p);
ef = abs(FyF)/(mu*p.Fzf); er = sqrt(Fx^2+FyR^2)/(mu*p.Fzr);
qx = Fx/(mu*p.Fzr); qy = FyR/(mu*p.Fzr);   % rear normalized force components
end

%% ===================== Plotting (Phase 2 style) =====================
function newFig(wIn,hIn,fs)
figure('Color','w','Units','inches','Position',[1 1 wIn hIn], ...
    'PaperPositionMode','auto','Renderer','painters','UserData',fs, ...
    'DefaultAxesFontName','Times New Roman','DefaultTextFontName','Times New Roman', ...
    'DefaultAxesFontSize',fs,'DefaultTextFontSize',fs, ...
    'DefaultLineLineWidth',1.4,'DefaultStairLineWidth',1.3);
end

function saveFig(file)
[folder,base] = fileparts(file); fig = gcf; fs = fig.UserData;
set(findall(fig,'-property','FontUnits'),'FontUnits','points');
set(findall(fig,'-property','FontSize'),'FontSize',fs);
drawnow;
exportgraphics(fig,fullfile(folder,[base '.pdf']),'ContentType','vector','BackgroundColor','white');
exportgraphics(fig,fullfile(folder,[base '.png']),'Resolution',300,'BackgroundColor','white');
end

function styleAx(yl,ttl,xl)
if nargin < 3, xl = 'Time (s)'; end
grid on; box on; xlabel(xl); ylabel(yl); title(ttl,'FontWeight','normal');
end

function [lab,S] = ctrlStyles
lab = {'Phase 2 MPC','Matched-steering MPC','Final MPC','Reactive PI'};
S = {{'-', 'Color',[0.55 0.55 0.55],'LineWidth',1.3}, {'--','Color',[0.85 0.45 0.10]}, ...
     {'-', 'Color',[0.10 0.30 0.75],'LineWidth',1.8}, {':', 'Color',[0.75 0.10 0.15],'LineWidth',1.6}};
end

function shadePatch(p,yl)          % grey band over the nominal low-friction patch
patch([p.patchStart p.patchEnd p.patchEnd p.patchStart],[yl(1) yl(1) yl(2) yl(2)], ...
    [0.88 0.88 0.88],'EdgeColor','none','HandleVisibility','off');
end

function plotComparison(R,names,p,out)    % Fig. 4 of the final report (full width)
[lab,S] = ctrlStyles; newFig(7.16,5.0,10);
tl = tiledlayout(3,2,'TileSpacing','compact','Padding','compact');
ax = nexttile; hold on; yl = [16.4 20.6]; shadePatch(p,yl);
for i = 1:4, r = R.(names{i}); plot(r.Xd(4,:),r.Xd(1,:),S{i}{:}); end
ss = 0:0.25:115; plot(ss,arrayfun(@(s) speedRef(s,p),ss),'k-.','LineWidth',1.0);
ylim(yl); xlim([0 115]); styleAx('v_x (m/s)','(a) Speed along the path','Path progress s (m)');
text(67.5,16.62,'\mu = 0.35 patch','HorizontalAlignment','center','FontSize',9);
nexttile; hold on;
for i = 1:4, r = R.(names{i}); plot(r.td,r.Xd(5,:),S{i}{:}); end
yline(p.pathTolerance,'k:','LineWidth',1.0); yline(-p.pathTolerance,'k:','LineWidth',1.0);
xlim([0 p.Tfinal]); styleAx('e_y (m)','(b) Cross-track error (\pm1.5-m target)');
nexttile; hold on;
for i = 1:4, r = R.(names{i}); plot(r.tBoth,r.etaBoth(2,:),S{i}{:}); end
yline(0.95,'k:','LineWidth',1.0); xlim([0 p.Tfinal]); ylim([0.4 1.02]);
styleAx('\eta_r (-)','(c) Rear tire utilization');
nexttile; hold on;
for i = 1:4, r = R.(names{i}); plot(r.tBoth,r.etaBoth(1,:),S{i}{:}); end
yline(0.95,'k:','LineWidth',1.0); xlim([0 p.Tfinal]); ylim([0.4 1.02]);
styleAx('\eta_f (-)','(d) Front tire utilization');
nexttile; hold on;
for i = 1:4, r = R.(names{i}); stairs(r.t,[r.Fx r.Fx(end)],S{i}{:}); end
xlim([0 p.Tfinal]); styleAx('F_{x,r} (N)','(e) Rear longitudinal force');
nexttile; hold on;                 % rear friction circle (timing is printed, not plotted)
th = linspace(0,2*pi,361); M = p.polySides; thv = (0:M)*2*pi/M;
plot(cos(th),sin(th),'k-','LineWidth',0.8);
plot(0.95*cos(thv),0.95*sin(thv),'k:','LineWidth',1.0);       % inscribed 0.95 polygon
for i = 1:4, r = R.(names{i}); plot(r.qBoth(1,:),r.qBoth(2,:),S{i}{:}); end
axis equal; xlim([-1.05 1.05]); ylim([-0.3 1.05]);
styleAx('F_{y,r}/(\mu F_{z,r}) (-)','(f) Rear friction circle','F_{x,r}/(\mu F_{z,r}) (-)');
lg = legend(ax,[lab {'Reference v_{ref}(s)'}],'Orientation','horizontal','NumColumns',5);
lg.Layout.Tile = 'north';
saveFig(fullfile(out,'ME597_Phase3_Comparison.png'));
end

function plotDesign(TD,p,out)      % Fig. 3 of the final report (single column)
newFig(3.5,2.6,9); hold on;
xl = [0.90 0.985]; yl = [1.15 1.70];
patch([xl(1) 0.95 0.95 xl(1)],[yl(1) yl(1) p.pathTolerance p.pathTolerance], ...
    [0.88 0.95 0.88],'EdgeColor','none','HandleVisibility','off');
xline(0.95,'k:'); yline(p.pathTolerance,'k:');
cols = [0.55 0.55 0.55; 0.10 0.30 0.75; 0.75 0.10 0.15]; mk = {'o','s','^'};
keList = unique(TD.ke)'; etaKey = [NaN 0.95 0.90];
for i = 1:3
    for j = 1:3
        if isnan(etaKey(j)), sel = TD.ke==keList(i) & isnan(TD.etaMax);
        else, sel = TD.ke==keList(i) & TD.etaMax==etaKey(j); end
        plot(TD.PeakRear(sel),TD.MaxAbsEy_m(sel),mk{j},'Color',cols(i,:), ...
            'MarkerFaceColor',cols(i,:),'MarkerSize',6,'HandleVisibility','off');
        if TD.RecoveryQPs(sel) > 0
            text(TD.PeakRear(sel)+0.002,TD.MaxAbsEy_m(sel)+0.02,sprintf('%d',TD.RecoveryQPs(sel)), ...
                'FontSize',7,'Color',cols(i,:));
        end
    end
end
sel = TD.ke==0.045 & TD.etaMax==0.95;            % selected final design
plot(TD.PeakRear(sel),TD.MaxAbsEy_m(sel),'ko','MarkerSize',12,'LineWidth',1.2,'HandleVisibility','off');
h = gobjects(1,6);
for i = 1:3, h(i) = plot(NaN,NaN,'s','Color',cols(i,:),'MarkerFaceColor',cols(i,:)); end
for j = 1:3, h(3+j) = plot(NaN,NaN,mk{j},'Color','k'); end
legend(h,{'k_e = 0.030','k_e = 0.045','k_e = 0.060','No tire constr.','\eta^* = 0.95','\eta^* = 0.90'}, ...
    'NumColumns',3,'Location','northoutside','FontSize',7);
xlim(xl); ylim(yl);
styleAx('Max |e_y| (m)','','Peak rear utilization \eta_r (-)');
saveFig(fullfile(out,'ME597_Phase3_DesignStudy.png'));
end