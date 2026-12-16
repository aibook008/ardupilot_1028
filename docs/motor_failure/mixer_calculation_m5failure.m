function design_db3_mixer()
% Derive two known-failure mixers from the previous 350 kg QHOVER case.
out = fileparts(mfilename('fullpath'));
base = fullfile(out,'..','..');
addpath(base);
archive = fullfile(base,'run','plant_1028','20261111_144959');
saved = load(fullfile(archive,'model_results.mat'),'apmPlant','apmPwmMap');
P = saved.apmPlant;
idx = find(P.motorEnabled);
assert(isequal(find(~P.motorEnabled),3) && P.mass==350);
lua = fileread(fullfile(archive,'scripts','df200_motor_matrix.lua'));
% APM M1..M8 -> database motor numbers, via the existing SERVO5..12 map.
order = zeros(1,8);
[~,order] = sort(saved.apmPwmMap);
assert(isequal(order,[1 6 5 2 3 8 7 4]));
rows = regexp(lua,'\{\s*([-.\d]+),\s*([-.\d]+),\s*([-.\d]+),\s*(\d+)\s*\}','tokens');
original = str2double(vertcat(rows{:}));
assert(isequal(original(:,4),(1:8)'));
mix = zeros(8,3);
mix(order,:) = original(:,1:3);
target = [P.mass*P.g;0;0;0];
units = [target(1);target(1);target(1);100];
opt = optimoptions('fmincon','Algorithm','sqp','Display','none', ...
    'ConstraintTolerance',1e-9,'OptimalityTolerance',1e-8,'MaxFunctionEvaluations',5000);
% Maximize the smallest up/down normalized RPM reserve at 10 m.
starts = [.75*ones(7,1), [.91;.62;.92;.71;.72;.93;.39], [.8;.75;.9;.75;.75;.95;.5]];
x = zeros(8,1);
for k = 1:size(starts,2)
    [trial,~,flag] = fmincon(@(x)-x(end),[starts(:,k);.05],[],[],[],[], ...
        zeros(8,1),[ones(7,1);.5],@(x)marginConstraint(x,P,idx,target,units),opt);
    [c,e] = marginConstraint(trial,P,idx,target,units);
    fprintf('Trim start %d, solver flag %d, RPM reserve %.5f, max residual %.3g\n', ...
        k,flag,trial(end),max(abs(e)));
    if max(c)<1e-6 && max(abs(e))<1e-6 && trial(end)>x(end)
        x = trial;
    end
end
u = zeros(8,1);
u(idx) = x(1:7);
[wrench,thrust] = hoverLoads(u,P);
assert(norm(wrench-target,inf)<.01 && x(end)>0,'No verified interior hover point');

% Expo=1 and PWM=1150+800*u give MOTT=u^2 at nominal voltage scaling.
% Use the original full-motor allocation near nominal hover as the scale
% for each axis, then remove force and other axis coupling near this trim.
P8 = P;
P8.motorEnabled(:) = true;
u8 = fzero(@(v)verticalLoad(v*ones(8,1),P8)-target(1),[0 1]);
J8 = effectiveness(u8*ones(8,1),P8,1:8);
J = effectiveness(u,P,idx);
reference = diag(J8(2:4,:)*mix);

assert(all(reference>0) && rank(J)==4);
rpy = zeros(8,3);
rpy(idx,:) = pinv(J./units)*([zeros(1,3);diag(reference)]./units);
% Keep the largest coefficient of each axis within the original range.
rpy = rpy./max(1,max(abs(rpy),[],1));
common = max(u.^2);
weights = u.^2/common;

small = [1 2 5 6];
mentorWeights = ones(8,1);
mentorWeights(small) = .85;
mentorWeights(3) = 0;
mentorRpy = .8*mix;
mentorRpy(small,:) = mix(small,:);
mentorRpy(3,:) = 0;
writeMixer(fullfile(out,'mentor.lua'),lua,order,mentorRpy,mentorWeights);
writeMixer(fullfile(out,'balanced.lua'),lua,order,rpy,weights);
T = table((1:8)',saved.apmPwmMap',u,u.*P.rpmScale,1150+800*u,thrust,weights,rpy(:,1),rpy(:,2),rpy(:,3), ...
    'VariableNames',{'DBmotor','SERVO','RPM_fraction','RPM','EquivalentPWM_us','Thrust_N','ThrottleFactor','Roll','Pitch','Yaw'});
T.EquivalentPWM_us(3) = NaN;
writetable(T,fullfile(out,'trim_db3.csv'));
fprintf('Trim wrench [N,Nm,Nm,Nm]: %s\n',mat2str(wrench',8));
fprintf('Minimum normalized RPM margin %.4f, common mixer thrust %.4f\n',x(end),common);
disp(T);
end

function [c,ceq] = marginConstraint(x,P,idx,target,units)
u = zeros(8,1);
u(idx) = x(1:7);
c = [x(end)-u(idx);u(idx)+x(end)-1];
ceq = (hoverLoads(u,P)-target)./units;
end

function [w,T] = hoverLoads(u,P)
C = eye(3);
y = apm_8rotor_propulsion([u;zeros(6,1);C(:);-10;0],P);
w = [-y(3);y(4:6)];
T = y(7:14);
end

function T = verticalLoad(u,P)
w = hoverLoads(u,P);
T = w(1);
end

function J = effectiveness(u,P,idx)
c = u.^2;
J = zeros(4,numel(idx));
d = 1e-5;
for k = 1:numel(idx)
    e = zeros(8,1);
    e(idx(k)) = d;
    J(:,k) = (hoverLoads(sqrt(c+e),P)-hoverLoads(sqrt(c-e),P))/(2*d);
end
end

function writeMixer(file,lua,order,rpy,weights)
for i = 1:8
    row = sprintf('    { %.8f, %.8f, %.8f, %d }, -- M%d',rpy(order(i),:),i,i);
    pattern = ['(?m)^ *\{[^\r\n]+\}, -- M' num2str(i) '\r?$'];
    assert(numel(regexp(lua,pattern,'match'))==1);
    lua = regexprep(lua,pattern,row);
end
anchor = 'local function apply_factors(roll_s, pitch_s, yaw_s)';
assert(contains(lua,anchor));
lua = strrep(lua,anchor,sprintf('local THROTTLE = { %s }\n%s', ...
    strjoin(compose('%.8f',weights(order)),', '),anchor));
assert(contains(lua,'factors:throttle(i, 1.0)'));
lua = strrep(lua,'factors:throttle(i, 1.0)','factors:throttle(i, THROTTLE[i + 1])');
fid = fopen(file,'w','n','UTF-8');
assert(fid>=0);
cleanup = onCleanup(@() fclose(fid));
fprintf(fid,'-- Known DB3 (APM M5) loss from start, 350 kg QHOVER simulation.\n%s',lua);
end
