

clear; clc;

%% ===== Parameters =====
OFDMParams.FFTLength         = 1024;
OFDMParams.CPLength          = 256;
OFDMParams.NumSubcarriers    = 900;     % active (excluding DC)
OFDMParams.Subcarrierspacing = 30e3;   % 30 kHz

dataParams.modOrder          = 2;      % BPSK
dataParams.numSymPerFrame    = 30;     % OFDM symbols per frame
dataParams.numFrames         = 10000;
dataParams.enableScopes      = false;

% SDR params (edit these)
radioDevice     = "B210";
serialNum       = "31896B8";          
centerFrequency = 2.45e9;             
gain            = 60;

%% ===== Derived sample rate =====
Nfft = OFDMParams.FFTLength;
cp   = OFDMParams.CPLength;
SCS  = OFDMParams.Subcarrierspacing;

fs = Nfft * SCS;                      % 30.72 MS/s (30k * 1024)

%% ===== USRP clocking =====
MCR = 30.72e6;
Interp = round(MCR/fs);              
fs_actual = MCR / Interp;

if abs(fs_actual - fs) > 1
    error("Sample rate mismatch: fs=%.3f, fs_actual=%.3f", fs, fs_actual);
end

%% ===== Guard bands to realize NumSubcarriers with DC null =====
NumSubcarriers = OFDMParams.NumSubcarriers;
numNull = Nfft - NumSubcarriers - 1;  % -1 for DC null
guardL  = floor(numNull/2);
guardR  = ceil(numNull/2);

%% ===== SDR TX object =====
tx = comm.SDRuTransmitter( ...
    "Platform", radioDevice, ...
    "SerialNum", serialNum, ...
    "CenterFrequency", centerFrequency, ...
    "Gain", gain, ...
    "MasterClockRate", MCR, ...
    "InterpolationFactor", Interp, ...
    "ChannelMapping", 1);

%% ===== OFDM Modulator (no pilot port in this minimal TX-only) =====
ofdmMod = comm.OFDMModulator( ...
    "FFTLength", Nfft, ...
    "NumGuardBandCarriers", [guardL; guardR], ...
    "InsertDCNull", true, ...
    "CyclicPrefixLength", cp, ...
    "NumSymbols", dataParams.numSymPerFrame, ...
    "NumTransmitAntennas", 1);

infoMod = info(ofdmMod);
dataSz  = infoMod.DataInputSize;   % [NdataSubcarriers, NumSymbols, 1]
Ndata   = prod(dataSz);

%% ===== (Optional) Spectrum analyzer =====
if dataParams.enableScopes
    spec = spectrumAnalyzer( ...
        "SampleRate", fs, ...
        "ViewType","spectrum", ...
        "SpectrumType","power", ...
        "Method","welch", ...
        "PlotAsTwoSidedSpectrum", true, ...
        "FrequencyOffset", centerFrequency);
end

%% ===== Build ONE frame and repeat (most stable, lowest underrun risk) =====
% BPSK: 1 bit per symbol
bits = randi([0 1], Ndata, 1);

% Map 0->-1, 1->+1
bpsk = 2*bits - 1;
bpsk = complex(bpsk, 0);                 % real-valued constellation

dataIn  = reshape(bpsk, dataSz);
txFrame = ofdmMod(dataIn);
txFrame = txFrame(:);

% Normalize to avoid clipping
txFrame = 0.7 * txFrame / max(abs(txFrame)+1e-12);

% visualize once
if dataParams.enableScopes
    spec(txFrame);
    drawnow;
end

%% ===== Transmit loop =====
tUnderrun = 0;
disp("TX start... (Ctrl+C to stop)");

try
    %for k = 1:dataParams.numFrames
    while true
        underrun = tx(txFrame);        % returns underrun flag (1/0) on many versions
        tUnderrun = tUnderrun + double(underrun);

        if dataParams.enableScopes && mod(k, 200) == 0
            spec(txFrame);
            drawnow limitrate;
        end
    end
catch ME
    release(tx);
    release(ofdmMod);
    if dataParams.enableScopes, release(spec); end
    rethrow(ME);
end

release(tx);
release(ofdmMod);
if dataParams.enableScopes, release(spec); end

fprintf("Done. Total underruns = %d\n", tUnderrun);
