%% Analog PID Controller: Design & Tuning
% Companion script for "Design & Simulation of a Tuned PID Controller".
% Reproduces the MATLAB results in report order and prints the numbers
% used in the tables. Requires the Control System Toolbox.
% Run Section 0 first, then run all (F5) or one section at a time (Ctrl+Enter).

%% 0. Setup
clear; clc; close all;
s      = tf('s');
Gplant = 120000/((s+30)*(s+50)*(s+80));   % Eq. 2: poles at -30, -50, -80 rad/s, DC gain 1
OSmax  = 22.4;                             % max percent overshoot (design target)
zeta   = -log(OSmax/100)/sqrt(pi^2 + log(OSmax/100)^2);   % Eq. 7 -> 0.43
R      = 10e3;                             % resistor used in every op-amp stage (ohms)
fprintf('zeta for %.1f%% OS = %.3f\n\n', OSmax, zeta);

%% 1. Plant Bode check, MATLAB vs SPICE  (Section II, Table 2)
figure('Name','Plant Bode');
h = bodeplot(Gplant); setoptions(h, 'FreqUnits', 'Hz'); grid on;
title('Plant frequency response');

fpole = [30 50 80]/(2*pi);                                   % Eq. 3
ftest = [fpole(1)/2, (fpole(2)+fpole(3))/2, 2*fpole(3)];     % Eq. 4.1-4.3
magdB = 20*log10(squeeze(bode(Gplant, 2*pi*ftest)));
spicedB = [-1.492 -14.047 -32.179];                          % TopSpice cursors (Figs. 5a, 5b)

fprintf('Table 2: plant magnitude, MATLAB vs SPICE\n');
for k = 1:3
    fprintf('  %7.4f Hz   MATLAB %8.3f dB   SPICE %8.3f dB   diff %5.2f %%\n', ...
        ftest(k), magdB(k), spicedB(k), 100*abs((spicedB(k)-magdB(k))/magdB(k)));
end
fprintf('\n');

%% 2. Unity-feedback step response  (Section III, Table 3)
T1 = feedback(Gplant, 1);
figure('Name','Unity feedback'); step(T1, 0.3); grid on;
title('Plant with unity feedback, K = 1');
printStep('Unity feedback, K = 1', T1);

%% 3. Root-locus gain at zeta = 0.43  (Section IV, Table 4)
figure('Name','Plant root locus');
rlocus(Gplant); sgrid(zeta, 100); axis([-50 2 -2 50]);
title('Plant root locus with \zeta = 0.43 line');

K_P = 1.62;                                  % read from root locus (Fig. 8)
T_P = feedback(K_P*Gplant, 1);
p   = pole(T_P);  p_dom = p(imag(p) > 0);
fprintf('Dominant poles at K = %.2f: %.2f +/- j%.2f\n', K_P, real(p_dom), imag(p_dom));
figure('Name','P-only step'); step(T_P, 0.5); grid on;
title('Proportional control, K = 1.62');
printStep('P only, K = 1.62', T_P);

%% 4. PI compensation: integrator + canceling zero  (Section V, Tables 5-6)
zPI = [6 10];          % canceling-zero locations tried (rad/s)
KPI = [1.56 1.5];      % gains read from each root locus (Figs. 12, 14)
figure('Name','PI step responses'); hold on;
for k = 1:2
    G_PI = Gplant*(s + zPI(k))/s;
    T_PI = feedback(KPI(k)*G_PI, 1);
    step(T_PI, 1.5);
    printStep(sprintf('PI, zero at -%d, K = %.2f', zPI(k), KPI(k)), T_PI);
end
hold off; grid on; legend('Zero at -6', 'Zero at -10', 'Location', 'southeast');
title('PI compensation');

%% 5. PD zero placement for a 55% faster Tp  (Section V, Eqs. 8-17)
% Values from the P-only root locus (Fig. 8)
wd_P    = 47.2;   sigma_P = 22.5;
Tp_P    = pi/wd_P;                     % Eq. 8  -> 66.6 ms
Tp_tgt  = 0.02997;                     % 55% reduction of 66.6 ms (report value)
wd      = pi/Tp_tgt;                   % Eq. 9  -> 104.8 rad/s
sigma   = wd/wd_P*sigma_P;             % Eq. 10 -> 49.97 (same zeta)
sd      = -sigma + 1j*wd;              % target closed-loop pole

olPoles = [0 -30 -50 -80];
olZeros = -10;                         % PI zero
thP = rad2deg(angle(sd - olPoles));    % Eq. 11 (poles)
thZ = rad2deg(angle(sd - olZeros));    % Eq. 11 (PI zero)
net = sum(thZ) - sum(thP);             % Eq. 12
thC = -180 - net;                      % angle the PD zero must add
zc_calc = sigma + wd/tand(thC);        % Eqs. 13-14

fprintf('\nTarget pole: %.2f +/- j%.2f  (Tp target %.2f ms)\n', -sigma, wd, 1e3*Tp_tgt);
fprintf('Pole angles: %s deg | PI-zero angle: %.2f deg\n', mat2str(round(thP,2)), thZ);
fprintf('Net angle %.2f deg -> PD zero adds %.2f deg -> zero at -%.2f rad/s\n', net, thC, zc_calc);

zc = 51.07;                            % value used in the report and the circuit
G_PID = Gplant*(s + 10)*(s + zc)/s;
figure('Name','PID root locus');
rlocus(G_PID); sgrid(zeta, 150); axis([-80 2 -2 110]);
title(sprintf('PID root locus, zeros at -10 and -%.2f', zc));

figure('Name','PID step responses'); hold on;
for K = [0.10 0.13]
    T_PID = feedback(K*G_PID, 1);
    step(T_PID, 0.5);
    printStep(sprintf('PID, K = %.2f', K), T_PID);
end
hold off; grid on; legend('K = 0.10', 'K = 0.13', 'Location', 'southeast');
title('PID compensation before tuning');

% Eqs. 15-17: K(s+10)(s+zc)/s = Kd*s + Kp + Ki/s
K0  = 0.13;
Kd0 = K0;  Kp0 = K0*(10 + zc);  Ki0 = K0*10*zc;
fprintf('\nUntuned PID gains: Kp = %.3f, Ki = %.2f, Kd = %.3f\n', Kp0, Ki0, Kd0);
printComponents(Kp0, Ki0, Kd0, R);

%% 6. Ziegler-Nichols tuning  (Section VII)
C0 = Kd0*s + Kp0 + Ki0/s;              % untuned controller, separated from the plant
figure('Name','Split check'); step(feedback(C0*Gplant, 1), 0.5); grid on;
title('Untuned PID with controller and plant separated');

% Ultimate gain and period (P-only loop at marginal stability)
[Gm, ~, Wcg] = margin(Gplant);
fprintf('\nCalculated: Ku = %.3f, Tu = %.2f ms (oscillation at %.2f rad/s)\n', Gm, 1e3*2*pi/Wcg, Wcg);
Ku = 9.528;  Tu = 0.0706;              % values measured in the report (Figs. 25-27)
figure('Name','Ultimate gain'); step(feedback(Ku*Gplant, 1), 0.5); grid on;
title(sprintf('P-only at Ku = %.3f: sustained oscillation', Ku));

% Z-N variants as {name, Kp/Ku, Ki/(Ku/Tu), Kd/(Ku*Tu)}
rules = { 'Z-N Classic',          0.60, 1.20, 0.075;
          'Z-N Pessen Integral',  0.70, 1.75, 0.105;
          'Z-N Some Overshoot',   0.33, 0.66, 0.11;
          'Z-N No Overshoot',     0.20, 0.40, 0.0667;
          'Hand-tuned (final)',   0.59, 0.70, 0.30 };

fprintf('\nTuning comparison:\n');
printStep('Untuned PID (Section V)', feedback(C0*Gplant, 1));
figure('Name','Tuning comparison'); hold on;
for k = 1:size(rules, 1)
    Kp = rules{k,2}*Ku;  Ki = rules{k,3}*Ku/Tu;  Kd = rules{k,4}*Ku*Tu;
    T  = feedback((Kd*s + Kp + Ki/s)*Gplant, 1);
    step(T, 0.5);
    printStep(rules{k,1}, T);
end
hold off; grid on; legend(rules(:,1), 'Location', 'southeast');
title('Ziegler-Nichols variants vs hand-tuned PID');

%% 7. Final tuned controller vs untuned  (Section VII, Tables 11-12)
Kp1 = 0.59*Ku;  Ki1 = 0.70*Ku/Tu;  Kd1 = 0.30*Ku*Tu;
C1  = Kd1*s + Kp1 + Ki1/s;
T0  = feedback(C0*Gplant, 1);
T1  = feedback(C1*Gplant, 1);

figure('Name','Tuned vs untuned');
step(T0, T1, 0.4); grid on;
legend('Untuned PID', 'Tuned PID', 'Location', 'southeast');
title('Step response: tuned vs untuned PID');
% exportgraphics(gcf, 'step_tuned_vs_untuned.png', 'Resolution', 200);  % R2020a+

fprintf('\nFinal results:\n');
printStep('Untuned PID', T0);
printStep('Tuned PID', T1);
fprintf('\nTuned PID gains: Kp = %.4f, Ki = %.3f, Kd = %.5f\n', Kp1, Ki1, Kd1);
printComponents(Kp1, Ki1, Kd1, R);

%% Local functions
function printStep(name, sys)
    info = stepinfo(sys);            % 2% settling band by default
    fprintf('  %-26s Tp = %6.2f ms   Ts = %6.1f ms   %%OS = %5.2f %%   FV = %.3f\n', ...
        name, 1e3*info.PeakTime, 1e3*info.SettlingTime, info.Overshoot, dcgain(sys));
end

function printComponents(Kp, Ki, Kd, R)
    % Eqs. 18-20: P stage gain Rf/R, I stage 1/(R*CI), D stage R*CD
    fprintf('  Rf = %.3f kOhm,  CI = %.4f uF,  CD = %.3f uF\n', Kp*R/1e3, 1e6/(Ki*R), 1e6*Kd/R);
end