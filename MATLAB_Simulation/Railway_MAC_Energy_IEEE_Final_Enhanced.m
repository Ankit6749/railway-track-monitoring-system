%% Railway_MAC_Energy_IEEE_Final_Enhanced.m
% Analytical + data-driven comparison of TDMA, EA-TDMA, BMA, E-BMA
% + Temporal Deviation + TLHA (Vibration-specific, data-driven)

clear; clc; close all;

%% ---------------- IEEE / CC2420 parameters ----------------
Pt = 50e-3;       % Transmit Power (W)
Pr = 54e-3;       % Receive Power (W)
Pi = 50e-3;       % Idle Listening Power (W)
Pe = Pi;          % Energy-efficient mode
R  = 25e3;        % Data rate (bps)
S_data = 100*8;   % Data packet size (bits)
S_ctrl = 5*8;     % Control packet size (bits)
Td = S_data / R;  % Data packet duration (s)
Tc = S_ctrl / R;  % Control packet duration (s)
Te = Td / 10;     % Energy-efficient duration (s)
Tch = Tc;         % Cluster-head control duration (s)
l = 2;            % Number of rounds/frames
N = 10;           % Number of nodes

fprintf('IEEE params loaded | Td=%.4f s | Tc=%.4f s\n', Td, Tc);

%% ---------------- Analytical energy formulas ----------------
pVec = linspace(0.01, 1, 100);
ETDMA_vec = zeros(size(pVec));
EEA_vec   = zeros(size(pVec));
EBMA_vec  = zeros(size(pVec));
EEBMA_vec = zeros(size(pVec));

for k = 1:length(pVec)
    p = pVec(k);

    ETDMA = (N*Pr*Tc + Pt*Tc) + ...
            (p*Pt*Td + 2*(1-p)*Pi*Td + p*Pr*Td)*l*N;

    EEA = (N*Pr*Tc + Pt*Tc) + ...
          ((p*Pt*Td + (1-p)*Pe*Te) + ...
           (p*Pr*Td + (1-p)*Pi*Td))*l*N;

    EBMA = ((p*Pt*Tc + p*Pr*Tc + 2*(1-p)*Pi*Tc + ...
            (N-1)*Pi*Tc + Pr*Tch + ...
             p*Pt*Td + p*Pr*Td)*N + Pt*Tch)*l;

    EEBMA = ((p*(1-p)*Pt*Tc + p*(1-p)*Pr*Tc + ...
             (1-p*(1-p))*Pi*Tc + Pr*Tch + ...
              p*Pt*Td + p*Pr*Td)*N + Pt*Tch)*l;

    ETDMA_vec(k) = ETDMA;
    EEA_vec(k)   = EEA;
    EBMA_vec(k)  = EBMA;
    EEBMA_vec(k) = EEBMA;
end

%% ---------------- Plot: Energy vs p ----------------
figure('Color', 'w');
plot(pVec, ETDMA_vec, 'k', 'LineWidth', 1.5); hold on;
plot(pVec, EEA_vec, 'b', 'LineWidth', 1.5);
plot(pVec, EBMA_vec, 'g', 'LineWidth', 1.2);
plot(pVec, EEBMA_vec, 'r', 'LineWidth', 1.5);
xlabel('Transmission probability p');
ylabel('Energy per round (J)');
title('Energy vs p (TDMA, EA-TDMA, BMA, E-BMA)');
legend('TDMA', 'EA-TDMA', 'BMA', 'E-BMA', 'Location', 'northwest');
grid on;

%% ---------------- Energy table at p = 0.4 ----------------
p_report = 0.4;
[~, idx] = min(abs(pVec - p_report));
ETDMA0 = ETDMA_vec(idx);
EEA0   = EEA_vec(idx);
EBMA0  = EBMA_vec(idx);
EEBMA0 = EEBMA_vec(idx);

EnergyTable = table( ...
    ["TDMA"; "EA-TDMA"; "BMA"; "E-BMA"], ...
    [ETDMA0; EEA0; EBMA0; EEBMA0], ...
    'VariableNames', {'Protocol', 'Energy_J'});
EnergyTable.Energy_Saved_vs_TDMA_pct = ...
    (ETDMA0 - EnergyTable.Energy_J)/ETDMA0 * 100;

disp(EnergyTable);

%% -------- Load vibration sensor file (SAFE) ----------
dev_energy_used  = NaN;
dev_energy_saved = NaN;
numSamples = 0;

[filename, filepath] = uigetfile({'*.csv;*.txt'}, 'Select vibration sensor file');

if isequal(filename, 0)
    warning('File selection canceled by user. Skipping vibration analysis.');
else
    fullpath = fullfile(filepath, filename);
    [~, ~, ext] = fileparts(fullpath);

    if strcmpi(ext, '.csv')
        T = readtable(fullpath);
        X = table2array(T(:, vartype('numeric')));
        data = X(:, 1);
    else
        raw = fileread(fullpath);
        tok = regexp(raw, '([\d\.]+)', 'tokens');
        data = cellfun(@(x) str2double(x{1}), tok);
    end

    data = data(:)';
    numSamples = length(data);
    windowSize = min(10, floor(numSamples/2));

    %% -------- Vibration statistics (DATA-DRIVEN) --------
    global_mu = mean(data);
    global_sigma = std(data);
    NSD_ref = global_sigma / abs(global_mu);

    XL = 0.5 * NSD_ref;   % Normal
    XM = 1.5 * NSD_ref;   % Minor crack
    XU = 3.0 * NSD_ref;   % Major crack

    class1 = 0; class2 = 0; class3 = 0;
    energy_used_dev = 0;
    deviation_ratio = [];

    for i = 1:windowSize:(numSamples - windowSize)
        w = data(i:i+windowSize-1);
        mu = mean(w);
        sigma = std(w);
        NSD = abs(sigma/mu);
        deviation_ratio(end+1) = NSD*100;

        if NSD < XL
            class1 = class1 + 1;
            energy_used_dev = energy_used_dev + Pt*Tc;
        elseif NSD < XM
            class2 = class2 + 1;
            energy_used_dev = energy_used_dev + Pt*Td;
        else
            class3 = class3 + 1;
            energy_used_dev = energy_used_dev + Pt*windowSize*Tc;
        end
    end

    baseline_energy = Pt*numSamples*Tc;
    dev_energy_saved = (1 - energy_used_dev/baseline_energy)*100;
    dev_energy_used  = energy_used_dev;

    fprintf('\n--- TLHA ---\n');
    fprintf('Normal windows : %d\n', class1);
    fprintf('Minor crack    : %d\n', class2);
    fprintf('Major crack    : %d\n', class3);
    fprintf('Energy Used    : %.6f J\n', dev_energy_used);
    fprintf('Energy Saved   : %.2f %%\n', dev_energy_saved);

    figure('Color', 'w');
    subplot(2,1,1); plot(data); title('Vibration Sensor Data'); grid on;
    subplot(2,1,2); plot(deviation_ratio, 'r'); title('NSD (%)'); grid on;

    %% ===== TLHA WINDOW CLASSIFICATION PLOT =====
    figure('Color', 'w');
    tlha_windows = [class1, class2, class3];
    labels = {'Normal (Skipped)', 'Minor Crack', 'Major Crack'};
    bar(tlha_windows, 'FaceColor', [0.2 0.6 0.8]);
    set(gca, 'XTickLabel', labels, 'FontSize', 11, 'FontWeight', 'bold');
    ylabel('Number of Windows');
    title('TLHA-Based Vibration Window Classification');
    grid on;
    text(1:3, tlha_windows, string(tlha_windows), ...
        'HorizontalAlignment', 'center', 'VerticalAlignment', 'bottom', 'FontWeight', 'bold');
end

%% ---------------- Final Comparison ----------------
if numSamples > 0
    total_rounds = numSamples / l;
    ETDMA_total = ETDMA0 * total_rounds;

    finalNames = {'TDMA', 'EA-TDMA', 'E-BMA', 'Temporal+TLHA'};

    finalEnergy = [ETDMA_total; ...
        EEA0 * total_rounds; ...
        EEBMA0 * total_rounds; ...
        dev_energy_used];

    finalSaved = [0; ...
        (ETDMA0 - EEA0)/ETDMA0 * 100; ...
        (ETDMA0 - EEBMA0)/ETDMA0 * 100; ...
        dev_energy_saved];

    ResultTable = table(finalNames', finalEnergy, finalSaved, ...
        'VariableNames', {'Protocol', 'Total_Energy_J', 'Energy_Saved_Pct'});
    disp(ResultTable);

    figure('Color', 'w');
    b = bar(finalEnergy, 'FaceColor', 'flat');
    b.CData(4, :) = [0.2 0.7 0.2];

    set(gca, 'XTickLabel', finalNames, 'FontWeight', 'bold');
    ylabel('Total Energy (J)');
    title('Final Energy Comparison (Normalized)');
    grid on;

    text(1:4, finalEnergy, compose('%.4f J', finalEnergy), ...
        'HorizontalAlignment', 'center', 'VerticalAlignment', 'bottom', 'FontWeight', 'bold');

    energySaved_noTDMA = finalSaved(2:end);
    protocols_noTDMA   = finalNames(2:end);
    figure('Color', 'w');
    bar(energySaved_noTDMA, 'FaceColor', [0.8 0.4 0.1]);
    set(gca, 'XTickLabel', protocols_noTDMA, 'FontWeight', 'bold');
    ylabel('Energy Saved vs TDMA (%)');
    title('Energy Saving Comparison');
    grid on;
    ylim([0 100]);

    text(1:3, energySaved_noTDMA, compose('%.2f%%', energySaved_noTDMA), ...
        'HorizontalAlignment', 'center', 'VerticalAlignment', 'bottom', 'FontWeight', 'bold');

    fprintf('\n✅ TLHA Saving = %.2f%%\n', dev_energy_saved);
end