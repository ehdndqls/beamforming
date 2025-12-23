clear; clc;

%% =========================================================
%  RF / SDR Parameters
%% =========================================================
radioDevice = "B210";
serialNum   = "31896BB";      % RX USRP
fc          = 2.45e9;         % Center frequency
gain        = 30;

MCR   = 30.72e6;
Decim = 1;                    
fs    = MCR / Decim;

SamplesPerFrame = 4096;

%% =========================================================
%  Create SDRu Receiver (SIMO, 2 Channels)
%% =========================================================
rx = comm.SDRuReceiver( ...
    "Platform", radioDevice, ...
    "SerialNum", serialNum, ...
    "CenterFrequency", fc, ...
    "Gain", gain, ...
    "MasterClockRate", MCR, ...
    "DecimationFactor", Decim, ...
    "ChannelMapping", [1 2], ...
    "SamplesPerFrame", SamplesPerFrame, ...
    "OutputDataType", "double");

disp("Checking radio connection...");
rx();   % one dummy call
disp("RX ready.");

%% =========================================================
%  Array Geometry (ULA)
%% =========================================================
c = physconst("LightSpeed");

d = 0.04;  % <<< 실제 안테나 간격 (4 cm  가정)

array = phased.ULA( ...
    "NumElements", 2, ...
    "ElementSpacing", d);

%% =========================================================
%  MUSIC DOA Estimator
%% =========================================================
estimator = phased.MUSICEstimator( ...
    "SensorArray", array, ...
    "OperatingFrequency", fc, ...
    "NumSignalsSource", "Property", ...
    "NumSignals", 1, ...
    "DOAOutputPort", true, ...
    "ForwardBackwardAveraging", true);

%% =========================================================
%  Spectrum Scope (Debug / Optional)
%% =========================================================
spec = spectrumAnalyzer( ...
    "SampleRate", fs, ...
    "Title", "RX Spectrum (Channel 1)", ...
    "ShowLegend", true, "YLimits", [-40 10]);

%% =========================================================
%  DOA + Beamforming Visualization Loop
%% =========================================================
disp("Start DOA + Beamforming (Ctrl+C to stop)");

figure;

scanAngles = -90:0.5:90;   % 각도 도메인 (공통)

while true

    [data, valid, overrun] = rx();

    if ~valid || overrun
        continue;
    end

    % Normalize (optional)
    data = data ./ max(abs(data(:)) + 1e-12);

    %% =======================
    % 1) MUSIC DOA estimation
    %% =======================
    [~, doa] = estimator(data);

   if ~isscalar(doa) || ~isfinite(doa)
    warning("Invalid DOA (NaN/Inf). Skipping this frame.");
    continue;
   end

    fprintf("Estimated DOA: %.2f deg\n", doa);

    %% =======================
    % 2) MUSIC Spatial Spectrum
    %% =======================
    subplot(2,1,1);
    plotSpectrum(estimator, "NormalizeResponse", true);
    title(sprintf("MUSIC AOA Estimation - Estimated Angle: %.1f°", doa));
    xlabel("Broadside Angle (deg)");
    ylabel("MUSIC Spectrum (dB)");
    xlim([-90 90]);
    ylim([-40 0]);
    grid on;

    %% =======================
    % 3) Beamforming Pattern
    %% =======================
    % Steering vector at estimated DOA
    a = steervec(getElementPosition(array)/physconst("LightSpeed")*fc, doa);

    % Beamforming weights (normalized)
    w = a / norm(a);

    % Beam pattern
    pattern = zeros(size(scanAngles));
    for k = 1:length(scanAngles)
        ak = steervec(getElementPosition(array)/physconst("LightSpeed")*fc, scanAngles(k));
        pattern(k) = abs(w' * ak).^2;
    end

    pattern_dB = 10*log10(pattern / max(pattern));

    subplot(2,1,2);
    plot(scanAngles, pattern_dB, 'r', 'LineWidth', 1.8);
    title("Beamforming Radiation Pattern");
    xlabel("Angle (deg)");
    ylabel("Beam Pattern (dB)");
    ylim([-40 0]);
    xlim([-90 90]);
    grid on;

    drawnow;

end
