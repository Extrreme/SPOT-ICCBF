function [g, k_dock] = call_matlab_policy(x_RED, x_BLACK, x_BLUE, r_KOZ_tar)

%#codegen
%
% MATLAB-only SPOT RL policy
%
% Inputs:
%   x_RED       = [x y theta vx vy omega]'
%   x_BLACK     = [x y theta vx vy omega]'
%   x_BLUE      = [x y theta vx vy omega]'
%   r_KOZ_tar   = [rx ry]'
%
% Outputs:
%   a_KOZ_tar   = [a0 a1 a2]'
%   a_KOZ_obs   = [a0 a1 a2]'
%   a_LOS       = [a0 a1 a2]'
%   k_dock      = CLF decay rate
%   status      = 1 (MATLAB policy executed)

%% ============================================================
%  Load trained policy ONCE
% ============================================================

persistent P

if isempty(P)

    P = coder.load('spot_policy.mat', ...
        'W1','b1', ...
        'W2','b2', ...
        'W3','b3', ...
        'obs_mean','obs_std','clip_obs', ...
        'BASE','BAND', ...
        'ACOEF_HI','HSLACK_LO','HSLACK_HI', ...
        'KDOCK','KBAND');

end


%% ============================================================
%  Force column vectors
% ============================================================

xR = x_RED(:);
xB = x_BLACK(:);
xU = x_BLUE(:);
rTar = r_KOZ_tar(:);


%% ============================================================
%  Constants used by the TRAINING environment
% ============================================================

DOCK_OFF = [0.165;
            0.427;
           -pi/2];

R_KOZ_OBS = [0.43;
             0.43];

R_KOZ_TAR_MIN_X = 0.8;

FOV = 40*pi/180;

SENS_OFF = [0.103;
           -0.0395];

SENS_TGT = [0.0825;
            0.2516];

SENS_NRM = [1.0;
            0.0];

V_MAX  = 0.1;
AV_MAX = 8*pi/180;


%% ============================================================
%  1. Docking error e and CLF V
%     Same construction as Python clf_rows()
% ============================================================

thB = xB(3);
omB = xB(6);

cB = cos(thB);
sB = sin(thB);

RB = [ cB  -sB;
       sB   cB];

dRB = [-sB  -cB;
        cB  -sB];


% Desired docking position
r_des = xB(1:2) + RB*DOCK_OFF(1:2);

% Desired docking attitude
th_des = atan2( ...
    sin(thB + DOCK_OFF(3)), ...
    cos(thB + DOCK_OFF(3)));

% Desired docking-port velocity
v_des = xB(4:5) + ...
        omB*dRB*DOCK_OFF(1:2);

% Desired angular rate
om_des = omB;


% Docking error
e = zeros(6,1);

e(1:2) = xR(1:2) - r_des;

e(3) = atan2( ...
    sin(xR(3) - th_des), ...
    cos(xR(3) - th_des));

e(4:5) = xR(4:5) - v_des;

e(6) = xR(6) - om_des;


% Python:
% Q_DOCK = [I 6I;
%           6I 36I]

I3 = eye(3);

Q_DOCK = [I3,   6*I3;
          6*I3, 36*I3];

V = e.' * Q_DOCK * e;


%% ============================================================
%  2. Target KOZ barrier h_tar
% ============================================================

S_tar = diag(1 ./ (rTar(1:2).^2));

Q_tar = RB * S_tar * RB.';

d_tar = xR(1:2) - xB(1:2);

h_tar = d_tar.' * Q_tar * d_tar - 1;


%% ============================================================
%  3. Obstacle KOZ barrier h_obs
% ============================================================

thU = xU(3);

cU = cos(thU);
sU = sin(thU);

RU = [ cU  -sU;
       sU   cU];

S_obs = diag(1 ./ (R_KOZ_OBS.^2));

Q_obs = RU * S_obs * RU.';

d_obs = xR(1:2) - xU(1:2);

h_obs = d_obs.' * Q_obs * d_obs - 1;


%% ============================================================
%  4. LOS barrier h_los
%     Same quantity used in Python observation
% ============================================================

thR = xR(3);

cR = cos(thR);
sR = sin(thR);

RR = [ cR  -sR;
       sR   cR];


% Sensor -> target feature vector
rLOS = ...
      xB(1:2) ...
    + RB*SENS_TGT ...
    - xR(1:2) ...
    - RR*SENS_OFF;


% RED sensor boresight
eLOS = RR*SENS_NRM;


h_los = (rLOS.'*eLOS)^2 ...
      - cos(FOV)^2 * (rLOS.'*rLOS);


%% ============================================================
%  5. Velocity barrier values
% ============================================================

h_vl = V_MAX^2 ...
     - xR(4)^2 ...
     - xR(5)^2;

h_va = AV_MAX^2 ...
     - xR(6)^2;


%% ============================================================
%  6. Build EXACT 28-D RL observation
% ============================================================

obs = zeros(28,1);


% 1:6  docking error
obs(1:6) = e;


% 7:11  RED state features
obs(7)  = cos(xR(3));
obs(8)  = sin(xR(3));
obs(9)  = xR(4);
obs(10) = xR(5);
obs(11) = xR(6);


% 12:16  RED relative to BLACK
obs(12:13) = xR(1:2) - xB(1:2);
obs(14:15) = xR(4:5) - xB(4:5);
obs(16)    = xB(6);


% 17:21  RED relative to BLUE
obs(17:18) = xR(1:2) - xU(1:2);
obs(19:20) = xR(4:5) - xU(4:5);
obs(21)    = xU(6);


% 22:26  barrier margins
obs(22) = h_tar;
obs(23) = h_obs;
obs(24) = h_los;
obs(25) = h_vl;
obs(26) = h_va;


% 27:28
obs(27) = V;

obs(28) = rTar(1) - R_KOZ_TAR_MIN_X;


% %% ============================================================
% %  Python _obs() returns float32
% % ============================================================
% 
% obs = double(single(obs));
% 
% 
% %% ============================================================
% %  7. VecNormalize
% % ============================================================
% 
% o = (obs - P.obs_mean) ./ P.obs_std;
% 
% o = min(max(o, -P.clip_obs), ...
%               P.clip_obs);
% 
% 
% %% ============================================================
% %  8. PPO actor MLP
% %
% %     28 -> 128 -> 128 -> 10
% % ============================================================
% 
% h1 = tanh(P.W1 * o + P.b1);
% 
% h2 = tanh(P.W2 * h1 + P.b2);
% 
% a = P.W3 * h2 + P.b3;
% 
% 
% %% ============================================================
% %  9. Clip action exactly like PPO Box action
% % ============================================================
% 
% a = min(max(a, -1.0), 1.0);

%% ============================================================
% Match Python VecNormalize + PyTorch float32 inference
% ============================================================

% Python env._obs() returns float32
obs32 = single(obs);

% VecNormalize internally uses its stored statistics,
% then returns float32 observation
o64 = (double(obs32) - P.obs_mean) ./ P.obs_std;

o64 = min(max(o64, -P.clip_obs), ...
                 P.clip_obs);

o = single(o64);


%% ============================================================
% PPO actor -- PyTorch uses float32
% ============================================================

W1 = single(P.W1);
b1 = single(P.b1);

W2 = single(P.W2);
b2 = single(P.b2);

W3 = single(P.W3);
b3 = single(P.b3);


h1 = tanh(W1 * o + b1);

h2 = tanh(W2 * h1 + b2);

a32 = W3 * h2 + b3;


% Python model.predict output is float32.
% _decode then effectively works with ordinary numeric values.
a = double(a32);

a = min(max(a, -1.0), 1.0);

%% ============================================================
%  10. Residual gain decoding
% ============================================================

% Python NumPy reshape is row-major.
% MATLAB needs transpose after reshape.
grid = reshape(a(1:9), [3 3]).';


g = zeros(3,3);

base = P.BASE(:);
band = P.BAND(:);

for ii = 1:3

    g(ii,:) = ...
        base.' + band.'.*grid(ii,:);

end


% a0, a1 limits
g(:,1:2) = min( ...
    max(g(:,1:2), 0), ...
    P.ACOEF_HI);


% a2 limits
g(:,3) = min( ...
    max(g(:,3), P.HSLACK_LO), ...
    P.HSLACK_HI);


%% ============================================================
%  11. k_dock
% ============================================================

k_dock = max( ...
    0.1, ...
    P.KDOCK + P.KBAND*a(10));

% g is already 3x3
end