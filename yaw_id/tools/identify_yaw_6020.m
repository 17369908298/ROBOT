function result = identify_yaw_6020(csv_files, options)
% Three-stage GM6020 Small-Yaw System Identification Suite (SOP V3.0).
% Supports Schema 6 (USB CDC 16-ch, 1 kHz) as well as legacy Schema 5/4/3 CSVs
% and VOFA decimal exports (I0..I15 or I0..I9). No serial port is opened.
%
% Stage 1: CRC/schema/sequence/flag/saturation health check and contiguous block splitting.
% Stage 2: Model-free non-parametric pre-check (gyro-vs-encoder & angle consistency,
%          Welch-Hann indirect closed-loop FRF G_hat = S_{r,w}/S_{r,tau}, coherence,
%          inverse-FRF J/B reads, impulse response lag, low-freq K & high-freq delay alarms).
% Stage 3: Double-precision integral-form identification (ISID, no numerical differentiation),
%          3-param centered publish (J,B,tau0), 4-param Coulomb ref, 5-param stiffness K diag,
%          constant-speed friction decoupling, two-stage IV-ISID, delta-t lag scan,
%          independent held-out validation, 6-layer quality gates, discrete ZOH LQR & JSON export.
%
% Examples:
%   r = identify_yaw_6020("data/prbs_run1.csv");
%   r = identify_yaw_6020(["data/prbs1.csv","data/prbs2.csv"], ...
%           ValFiles="data/prbs3.csv", SpeedScanFiles="data/speed.csv", ...
%           SineValFiles="data/sine.csv", ExportJson="data/candidate_small_yaw.json");
arguments
    csv_files string
    options.ValFiles string = string.empty
    options.SpeedScanFiles string = string.empty
    options.SineValFiles string = string.empty
    options.TrimSeconds (1,1) double {mustBeNonnegative} = 0.5
    options.WindowSeconds (1,1) double {mustBePositive} = 0.04
    options.CoulombSmooth (1,1) double {mustBePositive} = 0.10
    options.TorqueLimit (1,1) double {mustBePositive} = 2.2
    options.LagScanMs (1,:) double = -5:0.5:15
    options.LagMs (1,1) double = 0.0
    options.Plot (1,1) logical = true
    options.VerifyCRC (1,1) logical = true
    options.ExportJson string = ""
    options.LqrDt (1,1) double {mustBePositive} = 0.001
    options.LqrQ (1,2) double = [1600, 1]
    options.LqrR (1,1) double {mustBePositive} = 0.2
    options.SmoothSamples (1,1) double {mustBeInteger,mustBePositive} = 5 %#ok<INUSA>
end

% ---------------- Stage 1: Load and segment training files ----------------
train_runs = cell(1, numel(csv_files));
total_crc_rej = 0; total_dups = 0; total_missing = 0;
total_active = 0; total_sat = 0; total_blocks = 0; total_samples = 0;
all_blocks = {};
schemas_seen = zeros(1, numel(csv_files));

for fi = 1:numel(csv_files)
    run = load_and_segment(csv_files(fi), options);
    train_runs{fi} = run;
    schemas_seen(fi) = run.schema;
    total_crc_rej = total_crc_rej + run.crc_rejected;
    total_dups = total_dups + run.imu_duplicates;
    total_missing = total_missing + run.missing_frames;
    total_active = total_active + run.active_frames;
    total_sat = total_sat + run.sat_frames;
    total_blocks = total_blocks + numel(run.blocks);
    total_samples = total_samples + run.usable_samples;
    for bi = 1:numel(run.blocks)
        b = run.blocks{bi};
        b.file_index = fi;
        all_blocks{end+1} = b; %#ok<AGROW>
    end
end
assert(~isempty(all_blocks), 'Insufficient usable data after CRC, state, crop, and continuity checks.');
sat_fraction = total_sat / max(1, total_active);

% ---------------- Stage 2: Model-free non-parametric pre-check ----------------
stage2 = run_stage2_nonparametric(all_blocks, options.WindowSeconds);

% ---------------- Stage 3A: Experiment 1 constant-speed friction scan ----------------
speed_scan = struct('available', false, 'B', NaN, 'Fc', NaN, 'K', NaN, 'tau0', NaN, 'R2', NaN, 'samples', 0);
if ~isempty(options.SpeedScanFiles)
    ss_blocks = {};
    for fi = 1:numel(options.SpeedScanFiles)
        ss_run = load_and_segment(options.SpeedScanFiles(fi), options);
        ss_blocks = [ss_blocks, ss_run.blocks]; %#ok<AGROW>
    end
    speed_scan = fit_constant_speed_friction(ss_blocks, options.CoulombSmooth);
else
    % Also auto-detect mode==6 blocks inside csv_files if user passed a combined log
    ss_blocks = {};
    for bi = 1:numel(all_blocks)
        if median(all_blocks{bi}.mode) == 6
            ss_blocks{end+1} = all_blocks{bi}; %#ok<AGROW>
        end
    end
    if ~isempty(ss_blocks)
        speed_scan = fit_constant_speed_friction(ss_blocks, options.CoulombSmooth);
    end
end

% ---------------- Stage 3B: Build ISID integral windows ----------------
win_data = build_isid_windows(all_blocks, options.WindowSeconds, options.CoulombSmooth, options.LagMs * 1e-3);
assert(win_data.count >= 20, 'Insufficient contiguous ISID windows (<20).');

% Solve 3-param centered publish, 4-param Coulomb ref, 5-param stiffness diag
model3 = solve_isid_model(win_data, 3);
model4 = solve_isid_model(win_data, 4);
model5 = solve_isid_model(win_data, 5);

% Friction-locked single-J fit (if Experiment 1 available)
model_locked = struct('available', false, 'J', NaN, 'tau0', NaN, 'VAF', NaN);
if speed_scan.available
    y_rem = win_data.itau - speed_scan.B * win_data.iw - speed_scan.Fc * win_data.ifric;
    if isfinite(speed_scan.K) && abs(speed_scan.K) > 0.1
        y_rem = y_rem - speed_scan.K * win_data.iq;
    end
    X_lk = [win_data.dw, win_data.T];
    [c_lk, ~] = qr_normalized_solve(X_lk, y_rem);
    pred_lk = X_lk * c_lk;
    vaf_lk = compute_vaf(y_rem, pred_lk);
    model_locked = struct('available', true, 'J', c_lk(1), 'B_fixed', speed_scan.B, ...
        'Fc_fixed', speed_scan.Fc, 'tau0', c_lk(2), 'VAF', vaf_lk);
end

% Two-stage Instrumental Variable IV-ISID (when exogenous tau_id available)
model_iv = solve_iv_isid(win_data);

% Encoder-velocity ISID cross-check (when encoder velocity available, Schema 6)
enc_model3 = struct('available', false, 'J', NaN, 'B', NaN, 'tau0', NaN, 'VAF', NaN);
if win_data.has_enc
    enc_win = build_isid_windows_encoder(all_blocks, options.WindowSeconds, options.LagMs * 1e-3);
    if enc_win.count >= 20
        em = solve_isid_model(enc_win, 3);
        enc_model3 = struct('available', true, 'J', em.J, 'B', em.B, 'tau0', em.tau0, 'VAF', em.VAF);
    end
end

% Multi-run repeatability (J RSD across training files)
per_file_J = nan(1, numel(csv_files));
per_file_B = nan(1, numel(csv_files));
if numel(csv_files) >= 2
    for fi = 1:numel(csv_files)
        fblocks = {};
        for bi = 1:numel(all_blocks)
            if all_blocks{bi}.file_index == fi, fblocks{end+1} = all_blocks{bi}; end %#ok<AGROW>
        end
        if ~isempty(fblocks)
            fw = build_isid_windows(fblocks, options.WindowSeconds, options.CoulombSmooth, options.LagMs * 1e-3);
            if fw.count >= 20
                fm = solve_isid_model(fw, 3);
                per_file_J(fi) = fm.J;
                per_file_B(fi) = fm.B;
            end
        end
    end
end
valid_J = per_file_J(isfinite(per_file_J) & per_file_J > 0);
if numel(valid_J) >= 2
    j_rsd_pct = 100 * std(valid_J) / mean(valid_J);
else
    j_rsd_pct = NaN;
end

% ---------------- Stage 3C: Held-out validation & sine validation ----------------
val_blocks = {};
if ~isempty(options.ValFiles)
    for fi = 1:numel(options.ValFiles)
        vr = load_and_segment(options.ValFiles(fi), options);
        val_blocks = [val_blocks, vr.blocks]; %#ok<AGROW>
    end
end
validation = struct('time_available', false, 'VAF3', NaN, 'VAF4', NaN, 'VAF5', NaN, 'RMSE3', NaN, ...
                    'sine_available', false, 'sine_frf_err_pct', NaN, 'sine_table', []);
if ~isempty(val_blocks)
    vw = build_isid_windows(val_blocks, options.WindowSeconds, options.CoulombSmooth, options.LagMs * 1e-3);
    if vw.count >= 10
        p3 = vw.dw * model3.J + vw.iw * model3.B + vw.T * model3.tau0;
        p4 = vw.dw * model4.J + vw.iw * model4.B + vw.ifric * model4.Fc + vw.T * model4.tau0;
        p5 = vw.dw * model5.J + vw.iw * model5.B + vw.ifric * model5.Fc + vw.iq * model5.K + vw.T * model5.tau0;
        validation.time_available = true;
        validation.VAF3 = compute_vaf(vw.itau, p3);
        validation.VAF4 = compute_vaf(vw.itau, p4);
        validation.VAF5 = compute_vaf(vw.itau, p5);
        validation.RMSE3 = sqrt(mean((vw.itau ./ vw.T - p3 ./ vw.T).^2));
    end
end
if ~isempty(options.SineValFiles)
    sb = {};
    for fi = 1:numel(options.SineValFiles)
        sr = load_and_segment(options.SineValFiles(fi), options);
        sb = [sb, sr.blocks]; %#ok<AGROW>
    end
    [sine_err, sine_tbl] = evaluate_sine_validation(sb, model3.J, model3.B);
    validation.sine_available = ~isempty(sine_tbl);
    validation.sine_frf_err_pct = sine_err;
    validation.sine_table = sine_tbl;
end

% ---------------- Stage 3D: Delta-t lag sensitivity scan ----------------
lag_scan = run_lag_scan(all_blocks, val_blocks, options.WindowSeconds, options.CoulombSmooth, options.LagScanMs);

% ---------------- Stage 2 vs Stage 3 complex FRF cross-validation ----------------
frf_match_err_pct = NaN;
if stage2.frf_ready && model3.J > 0 && model3.B >= 0
    frf_match_err_pct = compare_parametric_frf(stage2, model3.J, model3.B, 0.50);
end

% ---------------- Select primary reported parameters & 6-layer gates ----------------
% Publish 3-param centered ISID for (J, B) unless 4-param is explicitly physical with
% clearly higher explanatory power (>2% VAF gain) and positive B & Fc.
use_model4 = (model4.J > 0 && model4.B > 0 && model4.Fc >= 0 && (model4.VAF - model3.VAF) > 2.0);
if use_model4
    pub_J = model4.J; pub_B = model4.B; pub_Fc = model4.Fc; pub_tau0 = model4.tau0;
    pub_VAF = model4.VAF; pub_RMSE = model4.RMSE; pub_MAE = model4.MAE; pub_R2 = model4.R2;
    pub_cond = model4.cond; pub_pred = model4.pred_tau; pub_model_name = "4-param ISID";
else
    pub_J = model3.J; pub_B = model3.B; pub_Fc = max(0, model4.Fc); pub_tau0 = model3.tau0;
    pub_VAF = model3.VAF; pub_RMSE = model3.RMSE; pub_MAE = model3.MAE; pub_R2 = model3.R2;
    pub_cond = model3.cond; pub_pred = model3.pred_tau; pub_model_name = "3-param centered ISID";
end
if speed_scan.available && speed_scan.Fc >= 0
    pub_Fc = speed_scan.Fc;
end

% Evaluate 6-layer quality gates
gates = evaluate_quality_gates(win_data.count, sat_fraction, stage2, pub_J, pub_B, pub_Fc, ...
    pub_VAF, validation, j_rsd_pct, frf_match_err_pct);

% Compute discrete ZOH LQR reference gains if physical
lqr = struct('valid', false, 'k_position', NaN, 'k_velocity', NaN, 'spectral_radius', NaN);
if pub_J > 0 && pub_B >= 0
    lqr = design_discrete_zoh_lqr(pub_J, pub_B, options.LqrDt, options.LqrQ(1), options.LqrQ(2), options.LqrR);
end

% ---------------- Assemble result struct ----------------
result = struct();
result.schema = median(schemas_seen);
result.published_model = pub_model_name;
result.J = pub_J;
result.B = pub_B;
result.Fc = pub_Fc;
result.tau0 = pub_tau0;
result.K_diag = model5.K;
result.omega_s = options.CoulombSmooth;
result.RMSE = pub_RMSE;
result.MAE = pub_MAE;
result.R2 = pub_R2;
result.VAF = pub_VAF;
result.cond = pub_cond;
result.samples = total_samples;
result.windows = win_data.count;
result.blocks = total_blocks;
result.crc_rejected = total_crc_rej;
result.crc_verified = options.VerifyCRC;
result.missing_frames = total_missing;
result.sat_fraction = sat_fraction;
result.imu_duplicate_frames_rejected = total_dups;
result.phase_shift_s = options.LagMs * 1e-3;
result.physical = (pub_J > 0 && pub_B > 0 && pub_Fc >= 0);
result.j_rsd_pct = j_rsd_pct;
result.per_file_J = per_file_J;
result.per_file_B = per_file_B;
result.frf_match_err_pct = frf_match_err_pct;
result.stage2 = stage2;
result.model3 = model3;
result.model4 = model4;
result.model5 = model5;
result.model_iv = model_iv;
result.model_locked = model_locked;
result.speed_scan = speed_scan;
result.enc_model3 = enc_model3;
result.lag_scan = lag_scan;
result.validation = validation;
result.gates = gates;
result.lqr = lqr;
result.prediction = pub_pred;
result.window_tau = win_data.itau ./ win_data.T;

% ---------------- Diagnostic console report ----------------
fprintf('=== GM6020 Small-Yaw 3-Stage Identification (Schema %d, %d samples / %d ISID windows / %d blocks) ===\n', ...
    result.schema, result.samples, result.windows, result.blocks);
fprintf('[Stage 1] CRC rejected: %d | Missing seq: %d | Saturation: %.2f%% | IMU dup removed: %d | Lag: %.2f ms\n', ...
    result.crc_rejected, result.missing_frames, 100*result.sat_fraction, result.imu_duplicate_frames_rejected, options.LagMs);
fprintf('[Stage 2] Gyro/IMU-angle: scale=%.4f corr=%.5f', stage2.gyro_vs_imu_scale, stage2.gyro_vs_imu_corr);
if stage2.has_encoder
    fprintf(' | Gyro/Encoder: scale=%.4f corr=%.5f', stage2.gyro_scale, stage2.gyro_corr);
end
if stage2.has_attitude
    fprintf(' | Pitch=%.3f rad (span %.3f) | Roll=%.3f rad', stage2.pitch_mean_rad, stage2.pitch_span_rad, stage2.roll_mean_rad);
end
fprintf('\n');
if stage2.frf_ready
    fprintf('[Stage 2] Welch-Hann FRF: segs=%d | coh_mean=%.4f | J_frf=%.5f | B_frf=%.5f | peak_lag=%d win\n', ...
        stage2.segments, stage2.coherence_mean, stage2.nonparam_j_est, stage2.nonparam_b_est, stage2.peak_lag);
end
if stage2.stiffness_suspected
    warning('Stage 2 detected low-frequency phase lead (> +10 deg): elastic restoring stiffness K*theta is likely present!');
end
if stage2.delay_suspected
    warning('Stage 2 detected high-frequency phase lag < -95 deg (est delay %.1f ms): uncompensated lag can drive B negative!', stage2.est_delay_ms);
end
fprintf('[Stage 3] 3-param ISID : J=%.6g, B=%+.6g, tau0=%+.4g | VAF=%.2f%%, R2=%.5f, cond=%.3g\n', ...
    model3.J, model3.B, model3.tau0, model3.VAF, model3.R2, model3.cond);
fprintf('[Stage 3] 4-param ISID : J=%.6g, B=%+.6g, Fc=%+.6g, tau0=%+.4g | VAF=%.2f%%, cond=%.3g\n', ...
    model4.J, model4.B, model4.Fc, model4.tau0, model4.VAF, model4.cond);
fprintf('[Stage 3] 5-param diag : J=%.6g, B=%+.6g, Fc=%+.6g, K=%+.6g, tau0=%+.4g | VAF=%.2f%%\n', ...
    model5.J, model5.B, model5.Fc, model5.K, model5.tau0, model5.VAF);
if abs(model5.K) > 0.10 && (model5.VAF - model4.VAF) > 2.0
    warning('Significant elastic restoring stiffness detected: K = %.4f N*m/rad (VAF +%.2f%%). Inspect harness/feed-tube tension or axis tilt!', ...
        model5.K, model5.VAF - model4.VAF);
end
if model_iv.available
    fprintf('[Stage 3] IV-ISID (3p) : J=%.6g, B=%+.6g, tau0=%+.4g | VAF=%.2f%%\n', ...
        model_iv.J, model_iv.B, model_iv.tau0, model_iv.VAF);
end
if speed_scan.available
    fprintf('[Stage 3] SpeedScan    : B=%.6g, Fc=%.6g, K=%+.4g, tau0=%+.4g (N=%d, R2=%.4f)\n', ...
        speed_scan.B, speed_scan.Fc, speed_scan.K, speed_scan.tau0, speed_scan.samples, speed_scan.R2);
end
if enc_model3.available
    fprintf('[Stage 3] Encoder ISID : J=%.6g, B=%+.6g | VAF=%.2f%%\n', enc_model3.J, enc_model3.B, enc_model3.VAF);
end
if validation.time_available
    fprintf('[Valid  ] Held-out VAF : 3p=%.2f%% | 4p=%.2f%% | 5p=%.2f%% | RMSE3=%.4g N*m\n', ...
        validation.VAF3, validation.VAF4, validation.VAF5, validation.RMSE3);
end
if isfinite(frf_match_err_pct)
    fprintf('[Cross  ] Stage 2 vs 3 complex FRF mismatch = %.2f%%\n', frf_match_err_pct);
end
fprintf('[Gates  ] Overall PASSED = %d | Reasons: %s\n', gates.passed, strjoin(gates.fail_reasons, '; '));
if lqr.valid
    fprintf('[LQR ZOH] k_theta=%.6f, k_omega=%.6f (dt=%.4f s, rho=%.6f)\n', ...
        lqr.k_position, lqr.k_velocity, options.LqrDt, lqr.spectral_radius);
end
if ~result.physical
    warning('Nonphysical coefficients (J<=0 or B<=0 or Fc<0): inspect lag_scan, stage2, and K_diag before using in feedforward.');
end

% ---------------- Optional JSON candidate export ----------------
if strlength(options.ExportJson) > 0
    export_candidate_json(options.ExportJson, result, csv_files, options);
end

% ---------------- Optional diagnostic plots ----------------
if options.Plot
    plot_diagnostics(result, win_data);
end
end

%% ==================== Stage 1: Loading & Segmentation ====================
function run = load_and_segment(csv_path, options)
names_v3 = split("time_s tau_cmd_nm theta_rad omega_rad_s tau_base_nm tau_id_nm mode flags " + ...
    "motor_feedback_age_ms imu_age_ms frame_sequence motor_sequence imu_sequence tx_drops " + ...
    "can_submit_age_ms tau_meas_nm can_submit_torque_nm excitation_frequency_hz " + ...
    "excitation_amplitude_nm excitation_stage motor_temperature_c pitch_rad schema_version frame_crc24");
names_v4 = split("time_s tau_cmd_nm theta_rad omega_rad_s mode flags frame_sequence " + ...
    "feedback_age_ms schema_version frame_crc24");
names_v5 = split("time_s tau_cmd_nm theta_rad omega_rad_s mode flags frame_sequence " + ...
    "imu_time_s schema_version frame_crc24");
names_v6 = split("time_s tau_cmd_nm tau_id_nm theta_imu_rad omega_imu_rad_s " + ...
    "theta_enc_rad omega_enc_rad_s pitch_rad roll_rad imu_time_s " + ...
    "motor_raw_fb mode_stage flags frame_sequence schema_version frame_crc24");

T = readtable(csv_path, VariableNamingRule="preserve");
variables = string(T.Properties.VariableNames);
channels = nan(1, numel(variables));
for col = 1:numel(variables)
    tok = regexp(variables(col), '(?i)^(?:I|CH|CHANNEL)[ _]?([0-9]+)$', 'tokens', 'once');
    if ~isempty(tok), channels(col) = str2double(tok{1}); end
end
if ~ismember("time_s", variables)
    if all(ismember(0:15, channels))
        [~, order] = ismember(0:15, channels);
        sv = double(T{:, order(15)}); sv = sv(isfinite(sv));
        assert(~isempty(sv) && median(sv) == 6, 'VOFA 16-ch export does not have schema_version==6 in I14.');
        T = T(:, order); T.Properties.VariableNames = cellstr(names_v6);
    elseif all(ismember(0:9, channels))
        [~, order] = ismember(0:9, channels);
        sv = double(T{:, order(9)}); sv = sv(isfinite(sv));
        assert(~isempty(sv), 'No finite version channel in VOFA CSV.');
        ver = median(sv);
        if ver == 5, mapped = names_v5; elseif ver == 4, mapped = names_v4;
        else, error('VOFA I8 does not contain schema version 5 or 4.'); end
        T = T(:, order); T.Properties.VariableNames = cellstr(mapped);
    end
end

if all(ismember(names_v6, T.Properties.VariableNames))
    names = names_v6; schema = 6;
elseif all(ismember(names_v5, T.Properties.VariableNames))
    names = names_v5; schema = 5;
elseif all(ismember(names_v4, T.Properties.VariableNames))
    names = names_v4; schema = 4;
elseif all(ismember(names_v3, T.Properties.VariableNames))
    names = names_v3; schema = 3;
else
    error('Expected VOFA I0..I15 / I0..I9 or canonical schema-6/5/4/3 columns.');
end

d = double(T{:, cellstr(names)});
assert(size(d, 1) > 20, 'Too few frames in CSV.');

if options.VerifyCRC
    crc_ok = frame_crc_ok(d);
    if ~any(crc_ok)
        error('No matching frame CRC. Export raw binary and decode with decode_yaw.py, or explicitly pass VerifyCRC=false for decimal VOFA CSV.');
    end
else
    warning('Byte-level CRC checking is disabled for decimal CSV; schema, finite, flag and timestamp checks remain enabled.');
    crc_ok = true(size(d, 1), 1);
end

% Extract unified canonical signal vectors
t_ctrl = d(:, 1);
tau_cmd = d(:, 2);
has_tau_id = false; has_enc = false; has_att = false;
tau_id = zeros(size(t_ctrl));
theta_enc = nan(size(t_ctrl));
omega_enc = nan(size(t_ctrl));
pitch_rad = nan(size(t_ctrl));
roll_rad = nan(size(t_ctrl));
motor_raw_fb = nan(size(t_ctrl));

if schema == 6
    tau_id = d(:, 3); has_tau_id = true;
    theta_imu = d(:, 4); omega_imu = d(:, 5);
    theta_enc = d(:, 6); omega_enc = d(:, 7); has_enc = true;
    pitch_rad = d(:, 8); roll_rad = d(:, 9); has_att = true;
    t_meas = d(:, 10);
    motor_raw_fb = d(:, 11);
    mode_stage = round(d(:, 12));
    mode = floor(mode_stage / 100);
    stage = mod(mode_stage, 100);
    flags = d(:, 13);
    seq = d(:, 14);
    age_ms = (t_ctrl - t_meas) * 1000;
elseif schema == 5
    theta_imu = d(:, 3); omega_imu = d(:, 4);
    mode = round(d(:, 5)); stage = zeros(size(mode));
    flags = d(:, 6); seq = d(:, 7);
    t_meas = d(:, 8);
    age_ms = (t_ctrl - t_meas) * 1000;
elseif schema == 4
    theta_imu = d(:, 3); omega_imu = d(:, 4);
    mode = round(d(:, 5)); stage = zeros(size(mode));
    flags = d(:, 6); seq = d(:, 7);
    age_ms = d(:, 8);
    t_meas = t_ctrl;
else % schema 3
    theta_imu = d(:, 3); omega_imu = d(:, 4);
    tau_id = d(:, 6); has_tau_id = true;
    mode = round(d(:, 7)); stage = round(d(:, 20));
    flags = d(:, 8); seq = d(:, 11);
    age_ms = max(d(:, 9), d(:, 10));
    pitch_rad = d(:, 22);
    t_meas = t_ctrl;
end

invalid_mask = uint32(1 + 4 + 8 + 16 + 512 + 1024 + 8192 + 16384 + 32768);
sat_mask = bitand(uint32(flags), uint32(128)) ~= 0 | abs(tau_cmd) >= 0.98 * options.TorqueLimit;
good_base = crc_ok & all(isfinite(d), 2) & d(:, end-1) == schema & mode > 0 & ...
            bitand(uint32(flags), invalid_mask) == 0 & age_ms >= -0.2 & age_ms < 50;
good = good_base & ~sat_mask;

active = mode > 0 & isfinite(t_ctrl);
active_frames = sum(active);
sat_frames = sum(active & sat_mask);

% Sequence discontinuity count on active region
dseq = mod(diff(round(seq(active))), 16777216);
missing_frames = sum(dseq(dseq > 1 & dseq < 8388608) - 1);

begins = find(active & [true; ~active(1:end-1) | diff(t_ctrl) <= 0]);
blocks = {};
duplicates = 0;
usable_samples = 0;

for first = begins'
    last = first;
    while last < size(d, 1) && active(last+1) && t_ctrl(last+1) > t_ctrl(last)
        last = last + 1;
    end
    trim = t_ctrl >= t_ctrl(first) + options.TrimSeconds & ...
           t_ctrl <= t_ctrl(last) - options.TrimSeconds;
    window = (first:last)';
    if schema == 5
        % Schema 5 (200 Hz) removes duplicate IMU frames as before; Schema 6 runs at 1 kHz
        % where IMU updates at ~400-1000 Hz so control-rate time_s is kept for ZOH torque
        % while IMU duplicates are still counted for diagnostics.
        rep = [false; diff(t_meas(window)) == 0] & good(window);
        duplicates = duplicates + sum(rep);
        window = window(~rep);
    elseif schema == 6
        rep = [false; diff(t_meas(window)) == 0] & good(window);
        duplicates = duplicates + sum(rep);
    end
    sel = good(window) & trim(window);
    dt_c = diff(t_ctrl(window)); dt_c = dt_c(isfinite(dt_c) & dt_c > 0);
    if isempty(dt_c), continue; end
    med_dt = median(dt_c);
    max_gap = 2.5 * med_dt;
    % Split strictly at any invalid, saturated, sequence-gap, or mode-change boundary
    seq_w = round(seq(window));
    seq_jump = mod(diff(seq_w), 16777216) > 2;
    if schema == 5
        % Schema 5 drops repeated IMU frames, so seq may jump by 2; use time gap
        time_base = t_meas(window);
        dt_m = diff(time_base); dt_m = dt_m(isfinite(dt_m) & dt_m > 0);
        if isempty(dt_m), continue; end
        bad_step = [false; diff(t_ctrl(window)) > max_gap | diff(time_base) <= 0 | diff(time_base) > 2.5*median(dt_m)];
    else
        time_base = t_ctrl(window);
        bad_step = [false; diff(t_ctrl(window)) > max_gap | diff(t_ctrl(window)) <= 0 | seq_jump | diff(mode(window)) ~= 0];
    end
    starts = find(sel & ([true; ~sel(1:end-1)] | bad_step));
    for head = starts'
        tail = head;
        while tail < numel(window) && sel(tail+1) && ~bad_step(tail+1)
            tail = tail + 1;
        end
        idx = window(head:tail);
        if numel(idx) < 25, continue; end
        b = struct();
        b.schema = schema;
        b.t = time_base(head:tail);
        b.t_ctrl = t_ctrl(idx);
        b.t_imu = t_meas(idx);
        b.tau_cmd = tau_cmd(idx);
        b.tau_id = tau_id(idx);
        b.has_tau_id = has_tau_id && (std(tau_id(idx)) > 1e-6);
        b.theta_imu = unwrap(theta_imu(idx));
        b.omega_imu = omega_imu(idx);
        b.has_enc = has_enc;
        if has_enc
            b.theta_enc = unwrap(theta_enc(idx));
            b.omega_enc = omega_enc(idx);
        else
            b.theta_enc = nan(size(idx));
            b.omega_enc = nan(size(idx));
        end
        b.has_att = has_att;
        b.pitch_rad = pitch_rad(idx);
        b.roll_rad = roll_rad(idx);
        b.motor_raw_fb = motor_raw_fb(idx);
        b.mode = mode(idx);
        b.stage = stage(idx);
        b.flags = flags(idx);
        b.dt_med = median(diff(b.t));
        blocks{end+1} = b; %#ok<AGROW>
        usable_samples = usable_samples + numel(idx);
    end
end

run = struct('schema', schema, 'blocks', {blocks}, 'crc_rejected', sum(~crc_ok), ...
    'imu_duplicates', duplicates, 'missing_frames', missing_frames, ...
    'active_frames', active_frames, 'sat_frames', sat_frames, 'usable_samples', usable_samples);
end

%% ==================== Stage 2: Non-Parametric Pre-Check ====================
function s2 = run_stage2_nonparametric(blocks, window_s)
% 1) Gyro vs IMU-angle & Gyro vs Encoder consistency
enc2 = 0; enc_gyro = 0; gyro2_enc = 0;
imu2 = 0; imu_gyro = 0; gyro2_imu = 0;
pitch_all = []; roll_all = [];
has_enc = false; has_att = false;

for bi = 1:numel(blocks)
    b = blocks{bi};
    if b.has_att
        has_att = true;
        pitch_all = [pitch_all; b.pitch_rad]; %#ok<AGROW>
        roll_all = [roll_all; b.roll_rad]; %#ok<AGROW>
    end
    n = numel(b.t);
    win_n = max(4, round(window_s / b.dt_med));
    nwin = floor((n - 1) / win_n);
    for k = 1:nwin
        i0 = (k - 1) * win_n + 1;
        i1 = i0 + win_n;
        dts = diff(b.t(i0:i1));
        int_w = sum(0.5 * (b.omega_imu(i0:i1-1) + b.omega_imu(i0+1:i1)) .* dts);
        dq_imu = b.theta_imu(i1) - b.theta_imu(i0);
        imu2 = imu2 + dq_imu^2;
        imu_gyro = imu_gyro + dq_imu * int_w;
        gyro2_imu = gyro2_imu + int_w^2;
        if b.has_enc
            has_enc = true;
            dq_enc = b.theta_enc(i1) - b.theta_enc(i0);
            enc2 = enc2 + dq_enc^2;
            enc_gyro = enc_gyro + dq_enc * int_w;
            gyro2_enc = gyro2_enc + int_w^2;
        end
    end
end

s2 = struct();
s2.gyro_vs_imu_scale = safe_div(imu_gyro, imu2);
s2.gyro_vs_imu_corr = safe_div(imu_gyro, sqrt(imu2 * gyro2_imu));
s2.has_encoder = has_enc;
s2.gyro_scale = NaN; s2.gyro_corr = NaN;
if has_enc && enc2 > 1e-12
    s2.gyro_scale = enc_gyro / enc2;
    s2.gyro_corr = safe_div(enc_gyro, sqrt(enc2 * gyro2_enc));
end
s2.has_attitude = has_att;
s2.pitch_mean_rad = NaN; s2.pitch_span_rad = NaN;
s2.roll_mean_rad = NaN; s2.roll_span_rad = NaN; s2.euler_proj_factor = NaN;
if has_att && ~isempty(pitch_all)
    s2.pitch_mean_rad = mean(pitch_all);
    s2.pitch_span_rad = max(pitch_all) - min(pitch_all);
    s2.roll_mean_rad = mean(roll_all);
    s2.roll_span_rad = max(roll_all) - min(roll_all);
    s2.euler_proj_factor = mean(cos(pitch_all));
end

% 2) Streaming 50%-overlapping Welch-Hann indirect closed-loop FRF & impulse response
freqs_hz = [0.40, 0.65, 1.00, 1.45, 2.10, 3.00, 4.20, 5.80];
nf = numel(freqs_hz);
s_rw = zeros(1, nf); s_rt = zeros(1, nf); s_rr = zeros(1, nf); s_ww = zeros(1, nf);
segments = 0;

max_lag = 16;
corr_rw = zeros(1, max_lag); sum_r2 = 0;

for bi = 1:numel(blocks)
    b = blocks{bi};
    if ~b.has_tau_id, continue; end
    dur = b.t(end) - b.t(1);
    if dur < 4.0, continue; end
    seg_s = min(5.08, dur / 2.0);
    if seg_s < 2.0, continue; end
    hop_s = 0.5 * seg_s;
    t0 = b.t(1);
    while t0 + seg_s <= b.t(end) + 1e-6
        idx = find(b.t >= t0 & b.t <= t0 + seg_s);
        if numel(idx) >= 50
            ts = b.t(idx) - b.t(idx(1));
            dts = [diff(ts); median(diff(ts))];
            hann_w = 0.5 * (1 - cos(2 * pi * ts / seg_s));
            r_seg = b.tau_id(idx) .* hann_w .* dts;
            u_seg = b.tau_cmd(idx) .* hann_w .* dts;
            w_seg = b.omega_imu(idx) .* hann_w .* dts;
            E = exp(-1j * 2 * pi * (ts * freqs_hz));
            R = (r_seg.' * E);
            U = (u_seg.' * E);
            W = (w_seg.' * E);
            s_rw = s_rw + conj(R) .* W;
            s_rt = s_rt + conj(R) .* U;
            s_rr = s_rr + abs(R).^2;
            s_ww = s_ww + abs(W).^2;
            segments = segments + 1;
        end
        t0 = t0 + hop_s;
    end
    % Window-rate impulse response h_{r->omega}[l]
    win_n = max(2, round(window_s / b.dt_med));
    nwin = floor((numel(b.t) - 1) / win_n);
    r_win = zeros(1, nwin); w_win = zeros(1, nwin);
    for k = 1:nwin
        i0 = (k-1)*win_n + 1; i1 = i0 + win_n;
        r_win(k) = mean(b.tau_id(i0:i1));
        w_win(k) = mean(b.omega_imu(i0:i1));
    end
    sum_r2 = sum_r2 + sum(r_win.^2);
    for lag = 0:(max_lag-1)
        if nwin > lag
            corr_rw(lag+1) = corr_rw(lag+1) + sum(r_win(1:end-lag) .* w_win(1+lag:end));
        end
    end
end

s2.freq_hz = freqs_hz;
s2.segments = segments;
s2.frf_ready = (segments >= 2);
s2.frf = complex(zeros(1, nf));
s2.frf_mag = zeros(1, nf);
s2.frf_phase_deg = zeros(1, nf);
s2.coherence = zeros(1, nf);
s2.coherence_mean = NaN;
s2.nonparam_j_est = NaN;
s2.nonparam_b_est = NaN;
s2.impulse_ir = safe_div(corr_rw, sum_r2);
[~, pk_idx] = max(abs(s2.impulse_ir));
s2.peak_lag = pk_idx - 1;
s2.stiffness_suspected = false;
s2.delay_suspected = false;
s2.est_delay_ms = 0.0;

if s2.frf_ready
    for m = 1:nf
        if abs(s_rt(m)) > 1e-12
            s2.frf(m) = s_rw(m) / s_rt(m);
            s2.frf_mag(m) = abs(s2.frf(m));
            s2.frf_phase_deg(m) = rad2deg(angle(s2.frf(m)));
        end
        denom = s_rr(m) * s_ww(m);
        if denom > 1e-18
            s2.coherence(m) = min(1, max(0, abs(s_rw(m))^2 / denom));
        end
    end
    s2.coherence_mean = mean(s2.coherence);
    % Inverse FRF reads: 1/G(jw) = B + jw*J
    b_vals = []; j_vals = [];
    for m = 1:nf
        if s2.coherence(m) < 0.50 || s2.frf_mag(m) < 1e-6, continue; end
        invG = 1 / s2.frf(m);
        if m <= 3, b_vals(end+1) = real(invG); end %#ok<AGROW>
        if m >= 5, j_vals(end+1) = imag(invG) / (2 * pi * freqs_hz(m)); end %#ok<AGROW>
    end
    if ~isempty(b_vals), s2.nonparam_b_est = mean(b_vals); end
    if ~isempty(j_vals), s2.nonparam_j_est = mean(j_vals); end
    % Anomaly alarms
    lf_good = s2.coherence(1:3) >= 0.50;
    if any(lf_good) && any(s2.frf_phase_deg(find(lf_good)) > 10.0)
        s2.stiffness_suspected = true;
    end
    hf_idx = find(s2.coherence >= 0.50 & freqs_hz >= 3.0);
    if ~isempty(hf_idx)
        extra_lag = -(s2.frf_phase_deg(hf_idx) + 90.0);
        if any(extra_lag > 5.0)
            s2.delay_suspected = true;
            delays_ms = deg2rad(max(0, extra_lag)) ./ (2 * pi * freqs_hz(hf_idx)) * 1000;
            s2.est_delay_ms = median(delays_ms(delays_ms > 0));
        end
    end
end
end

%% ==================== Stage 3: ISID Windows & Solvers ====================
function wd = build_isid_windows(blocks, window_s, vc, lag_s)
dw = []; iw = []; ifric = []; iq = []; T = []; itau = []; ir = [];
has_r = true; has_enc = true;
for bi = 1:numel(blocks)
    b = blocks{bi};
    if ~b.has_tau_id, has_r = false; end
    if ~b.has_enc, has_enc = false; end
    t = b.t; w = b.omega_imu; th = b.theta_imu - mean(b.theta_imu);
    if abs(lag_s) > 1e-9
        u = interp1(t, b.tau_cmd, t - lag_s, 'linear', NaN);
        r_sig = interp1(t, b.tau_id, t - lag_s, 'linear', NaN);
        ok = isfinite(u) & isfinite(r_sig);
        t = t(ok); w = w(ok); th = th(ok); u = u(ok); r_sig = r_sig(ok);
    else
        u = b.tau_cmd; r_sig = b.tau_id;
    end
    if numel(t) < 6, continue; end
    win_n = max(2, round(window_s / median(diff(t))));
    nwin = floor((numel(t) - 1) / win_n);
    if nwin < 1, continue; end
    s_tanh = tanh(w / vc);
    dw_b = zeros(nwin, 1); iw_b = zeros(nwin, 1); if_b = zeros(nwin, 1);
    iq_b = zeros(nwin, 1); T_b = zeros(nwin, 1); it_b = zeros(nwin, 1); ir_b = zeros(nwin, 1);
    for k = 1:nwin
        i0 = (k-1)*win_n + 1; i1 = i0 + win_n;
        dts = diff(t(i0:i1));
        dw_b(k) = w(i1) - w(i0);
        iw_b(k) = sum(0.5 * (w(i0:i1-1) + w(i0+1:i1)) .* dts);
        if_b(k) = sum(0.5 * (s_tanh(i0:i1-1) + s_tanh(i0+1:i1)) .* dts);
        iq_b(k) = sum(0.5 * (th(i0:i1-1) + th(i0+1:i1)) .* dts);
        if b.schema == 6
            % 1 kHz discrete motor commands act under Zero-Order Hold on [t_i, t_{i+1}]
            it_b(k) = sum(u(i0:i1-1) .* dts);
            ir_b(k) = sum(r_sig(i0:i1-1) .* dts);
        else
            it_b(k) = sum(0.5 * (u(i0:i1-1) + u(i0+1:i1)) .* dts);
            ir_b(k) = sum(0.5 * (r_sig(i0:i1-1) + r_sig(i0+1:i1)) .* dts);
        end
        T_b(k) = t(i1) - t(i0);
    end
    dw = [dw; dw_b]; iw = [iw; iw_b]; ifric = [ifric; if_b]; %#ok<AGROW>
    iq = [iq; iq_b]; T = [T; T_b]; itau = [itau; it_b]; ir = [ir; ir_b]; %#ok<AGROW>
end
wd = struct('dw', dw, 'iw', iw, 'ifric', ifric, 'iq', iq, 'T', T, 'itau', itau, ...
            'ir', ir, 'count', numel(T), 'has_r', has_r && (std(ir) > 1e-9), 'has_enc', has_enc);
end

function wd = build_isid_windows_encoder(blocks, window_s, lag_s)
dw = []; iw = []; T = []; itau = [];
for bi = 1:numel(blocks)
    b = blocks{bi};
    if ~b.has_enc, continue; end
    t = b.t; w = b.omega_enc;
    if abs(lag_s) > 1e-9
        u = interp1(t, b.tau_cmd, t - lag_s, 'linear', NaN);
        ok = isfinite(u); t = t(ok); w = w(ok); u = u(ok);
    else
        u = b.tau_cmd;
    end
    if numel(t) < 6, continue; end
    win_n = max(2, round(window_s / median(diff(t))));
    nwin = floor((numel(t) - 1) / win_n);
    for k = 1:nwin
        i0 = (k-1)*win_n + 1; i1 = i0 + win_n;
        dts = diff(t(i0:i1));
        dw(end+1, 1) = w(i1) - w(i0); %#ok<AGROW>
        iw(end+1, 1) = sum(0.5 * (w(i0:i1-1) + w(i0+1:i1)) .* dts); %#ok<AGROW>
        itau(end+1, 1) = sum(u(i0:i1-1) .* dts); %#ok<AGROW>
        T(end+1, 1) = t(i1) - t(i0); %#ok<AGROW>
    end
end
wd = struct('dw', dw, 'iw', iw, 'ifric', zeros(size(T)), 'iq', zeros(size(T)), ...
            'T', T, 'itau', itau, 'ir', zeros(size(T)), 'count', numel(T));
end

function m = solve_isid_model(wd, nparams)
if nparams == 3
    Phi = [wd.dw, wd.iw, wd.T];
elseif nparams == 4
    Phi = [wd.dw, wd.iw, wd.ifric, wd.T];
else
    Phi = [wd.dw, wd.iw, wd.ifric, wd.iq, wd.T];
end
[coeff, cond_norm] = qr_normalized_solve(Phi, wd.itau);
pred_int = Phi * coeff;
y_tau = wd.itau ./ wd.T;
p_tau = pred_int ./ wd.T;
err = p_tau - y_tau;
m = struct();
m.J = coeff(1);
m.B = coeff(2);
if nparams == 3
    m.Fc = 0; m.K = 0; m.tau0 = coeff(3);
elseif nparams == 4
    m.Fc = coeff(3); m.K = 0; m.tau0 = coeff(4);
else
    m.Fc = coeff(3); m.K = coeff(4); m.tau0 = coeff(5);
end
m.VAF = compute_vaf(wd.itau, pred_int);
m.R2 = 1 - sum((pred_int - wd.itau).^2) / max(1e-18, sum((wd.itau - mean(wd.itau)).^2));
m.RMSE = sqrt(mean(err.^2));
m.MAE = mean(abs(err));
m.cond = cond_norm;
m.pred_tau = p_tau;
end

function iv = solve_iv_isid(wd)
iv = struct('available', false, 'J', NaN, 'B', NaN, 'tau0', NaN, 'VAF', NaN);
if ~wd.has_r || wd.count < 30, return; end
% Construct delayed exogenous excitation instrument matrix Z = [r_k, r_{k-1}, ..., r_{k-4}, T_k]
lags = 5;
n = wd.count;
Z = zeros(n - lags, lags + 1);
for l = 0:(lags-1)
    Z(:, l+1) = wd.ir((lags - l + 1):(n - l));
end
Z(:, lags+1) = wd.T((lags+1):n);
Phi = [wd.dw((lags+1):n), wd.iw((lags+1):n), wd.T((lags+1):n)];
Y = wd.itau((lags+1):n);
% Stage 1 projection via economy QR of column-normalized Z
zn = vecnorm(Z); zn(zn < 1e-12) = 1;
[Qz, ~] = qr(Z ./ zn, 0);
Phi_hat = Qz * (Qz' * Phi);
[coeff, cond_iv] = qr_normalized_solve(Phi_hat, Y);
if all(isfinite(coeff))
    pred = Phi * coeff;
    iv = struct('available', true, 'J', coeff(1), 'B', coeff(2), 'tau0', coeff(3), ...
                'VAF', compute_vaf(Y, pred), 'cond', cond_iv);
end
end

function ss = fit_constant_speed_friction(blocks, vc)
ss = struct('available', false, 'B', NaN, 'Fc', NaN, 'K', NaN, 'tau0', NaN, 'R2', NaN, 'samples', 0);
w_all = []; th_all = []; u_all = [];
for bi = 1:numel(blocks)
    b = blocks{bi};
    if numel(b.t) < 25, continue; end
    % Smooth rate lightly only to identify quasi-constant-speed masks (|alpha| < 0.2 rad/s^2)
    win = max(5, round(0.05 / b.dt_med));
    w_s = movmean(b.omega_imu, win);
    alpha = gradient(w_s, b.t);
    mask = abs(alpha) < 0.2 & abs(b.omega_imu) > 0.15;
    if sum(mask) >= 10
        w_all = [w_all; b.omega_imu(mask)]; %#ok<AGROW>
        th_all = [th_all; b.theta_imu(mask) - mean(b.theta_imu)]; %#ok<AGROW>
        u_all = [u_all; b.tau_cmd(mask)]; %#ok<AGROW>
    end
end
if numel(w_all) < 40, return; end
Phi = [w_all, tanh(w_all / vc), th_all, ones(size(w_all))];
[c, ~] = qr_normalized_solve(Phi, u_all);
pred = Phi * c;
ss.available = true;
ss.B = c(1); ss.Fc = c(2); ss.K = c(3); ss.tau0 = c(4);
ss.R2 = 1 - sum((u_all - pred).^2) / max(1e-18, sum((u_all - mean(u_all)).^2));
ss.samples = numel(w_all);
end

function ls = run_lag_scan(train_blocks, val_blocks, window_s, vc, lag_grid_ms)
nl = numel(lag_grid_ms);
ls = struct('lag_ms', lag_grid_ms(:), 'J3', nan(nl,1), 'B3', nan(nl,1), 'VAF3', nan(nl,1), ...
            'J4', nan(nl,1), 'B4', nan(nl,1), 'Fc4', nan(nl,1), 'VAF4', nan(nl,1), ...
            'val_VAF3', nan(nl,1), 'best_lag_ms', NaN);
for i = 1:nl
    lag_s = lag_grid_ms(i) * 1e-3;
    wd = build_isid_windows(train_blocks, window_s, vc, lag_s);
    if wd.count < 20, continue; end
    m3 = solve_isid_model(wd, 3);
    m4 = solve_isid_model(wd, 4);
    ls.J3(i) = m3.J; ls.B3(i) = m3.B; ls.VAF3(i) = m3.VAF;
    ls.J4(i) = m4.J; ls.B4(i) = m4.B; ls.Fc4(i) = m4.Fc; ls.VAF4(i) = m4.VAF;
    if ~isempty(val_blocks)
        vw = build_isid_windows(val_blocks, window_s, vc, lag_s);
        if vw.count >= 10
            p3 = vw.dw * m3.J + vw.iw * m3.B + vw.T * m3.tau0;
            ls.val_VAF3(i) = compute_vaf(vw.itau, p3);
        end
    end
end
score = ls.VAF4;
if any(isfinite(ls.val_VAF3)), score = ls.val_VAF3; end
[~, best_i] = max(score);
if isfinite(score(best_i)), ls.best_lag_ms = lag_grid_ms(best_i); end
end

function [err_pct, tbl] = evaluate_sine_validation(blocks, J, B)
err_pct = NaN; tbl = [];
if isempty(blocks) || J <= 0 || B < 0, return; end
rows = [];
for bi = 1:numel(blocks)
    b = blocks{bi};
    stages = unique(b.stage);
    for st = stages'
        idx = find(b.stage == st);
        if numel(idx) < 40, continue; end
        % Trim 15% edge fade of each stage
        edge = max(5, round(0.15 * numel(idx)));
        idx = idx(edge:end-edge);
        if numel(idx) < 30, continue; end
        ts = b.t(idx); u = b.tau_cmd(idx); w = b.omega_imu(idx);
        % Estimate dominant excitation frequency via FFT of u
        fs = 1 / median(diff(ts));
        Ufft = abs(fft(u - mean(u)));
        [~, pk] = max(Ufft(2:floor(end/2)));
        f_hz = pk * fs / numel(u);
        if f_hz < 0.2 || f_hz > 25, continue; end
        c = exp(-1j * 2 * pi * f_hz * ts);
        G_hat = mean(w .* c) / mean(u .* c);
        G_mod = 1 / (B + 1j * 2 * pi * f_hz * J);
        rel_err = 100 * abs(G_mod - G_hat) / max(1e-9, abs(G_hat));
        rows = [rows; f_hz, abs(G_hat), rad2deg(angle(G_hat)), abs(G_mod), rad2deg(angle(G_mod)), rel_err]; %#ok<AGROW>
    end
end
if ~isempty(rows)
    tbl = array2table(rows, 'VariableNames', {'freq_hz','mag_meas','phase_meas_deg','mag_model','phase_model_deg','rel_err_pct'});
    err_pct = mean(rows(:, 6));
end
end

function err_pct = compare_parametric_frf(s2, J, B, min_coh)
err_pct = NaN;
if ~s2.frf_ready || J <= 0 || B < 0, return; end
errs = [];
for m = 1:numel(s2.freq_hz)
    if s2.coherence(m) < min_coh || s2.frf_mag(m) < 1e-6, continue; end
    w = 2 * pi * s2.freq_hz(m);
    G_mod = 1 / (B + 1j * w * J);
    errs(end+1) = 100 * abs(G_mod - s2.frf(m)) / s2.frf_mag(m); %#ok<AGROW>
end
if ~isempty(errs), err_pct = mean(errs); end
end

%% ==================== Gates, LQR, JSON, Helpers ====================
function gates = evaluate_quality_gates(nwin, sat_frac, s2, J, B, Fc, train_vaf, val, j_rsd, frf_err)
reasons = string.empty;
g1 = (nwin >= 100) && (sat_frac <= 0.05);
if ~g1, reasons(end+1) = sprintf('Gate1(win=%d,sat=%.1f%%)', nwin, 100*sat_frac); end

if s2.has_encoder
    g2 = isfinite(s2.gyro_scale) && abs(s2.gyro_scale - 1.0) <= 0.03 && s2.gyro_corr >= 0.995;
    if ~g2, reasons(end+1) = sprintf('Gate2(gyro_scale=%.4f,corr=%.4f)', s2.gyro_scale, s2.gyro_corr); end
else
    g2 = isfinite(s2.gyro_vs_imu_scale) && abs(s2.gyro_vs_imu_scale - 1.0) <= 0.05;
    if ~g2, reasons(end+1) = sprintf('Gate2(gyro_vs_imu=%.4f)', s2.gyro_vs_imu_scale); end
end

if s2.frf_ready
    g3 = isfinite(s2.coherence_mean) && s2.coherence_mean >= 0.70;
    if ~g3, reasons(end+1) = sprintf('Gate3(coh=%.3f)', s2.coherence_mean); end
else
    g3 = true; % Not applicable when legacy schema lacks tau_id
end

g4 = (J > 0.002 && J < 0.08 && B > 0 && B < 1.0 && Fc >= 0);
if ~g4, reasons(end+1) = sprintf('Gate4(J=%.5f,B=%+.5f,Fc=%+.5f)', J, B, Fc); end

vaf_chk = train_vaf;
if val.time_available, vaf_chk = max(val.VAF3, val.VAF4); end
g5 = (vaf_chk >= 85.0) && (~isfinite(j_rsd) || j_rsd < 8.0);
if ~g5, reasons(end+1) = sprintf('Gate5(VAF=%.1f%%,RSD=%.1f%%)', vaf_chk, j_rsd); end

if isfinite(frf_err)
    g6 = frf_err < 15.0;
    if ~g6, reasons(end+1) = sprintf('Gate6(FRF_err=%.1f%%)', frf_err); end
else
    g6 = true;
end

if isempty(reasons), reasons = "NONE"; end
gates = struct('passed', g1 && g2 && g3 && g4 && g5 && g6, ...
    'g1_health', g1, 'g2_sensor', g2, 'g3_coherence', g3, ...
    'g4_physical', g4, 'g5_vaf_repeat', g5, 'g6_frf_match', g6, ...
    'fail_reasons', reasons);
end

function lqr = design_discrete_zoh_lqr(J, B, dt, q_pos, q_vel, r_tau)
% Exact continuous->ZOH discretization for [theta; omega] without toolbox dependency.
if B < 1e-9
    Ad = [1, dt; 0, 1];
    Bd = [0.5 * dt^2 / J; dt / J];
else
    a = B / J;
    e = exp(-a * dt);
    Ad = [1, (1 - e) / a; 0, e];
    Bd = [(dt - (1 - e) / a) / B; (1 - e) / B];
end
Q = diag([q_pos, q_vel]);
P = Q;
for iter = 1:5000
    S = r_tau + Bd' * P * Bd;
    K = (Bd' * P * Ad) / S;
    Pn = Ad' * P * Ad - (Ad' * P * Bd) * K + Q;
    Pn = 0.5 * (Pn + Pn');
    if max(abs(Pn(:) - P(:))) < 1e-12
        P = Pn; break;
    end
    P = Pn;
end
K = (Bd' * P * Ad) / (r_tau + Bd' * P * Bd);
poles = eig(Ad - Bd * K);
rho = max(abs(poles));
lqr = struct('valid', all(isfinite(K)) && rho < 1.0, ...
    'k_position', K(1), 'k_velocity', K(2), 'spectral_radius', rho);
end

function export_candidate_json(out_path, r, csv_files, options)
Kt = 0.741;
doc = struct();
doc.schema_version = "3.0";
doc.axis = "small_yaw";
doc.parameter_domain = "nominal_current_command_effective_model";
doc.nominal_torque_constant_nm_per_a = Kt;
doc.source_files = cellstr(csv_files);
doc.published_model = char(r.published_model);
doc.effective_torque_parameters = struct( ...
    'j_kg_m2', r.J, 'b_nms_rad', r.B, 'tau_coulomb_nm', r.Fc, ...
    'coulomb_smooth_rad_s', r.omega_s, 'tau0_nm', r.tau0, 'k_stiffness_diag_nm_rad', r.K_diag);
doc.current_command_parameters = struct( ...
    'beta_J', r.J / Kt, 'beta_B', r.B / Kt, 'beta_c', r.Fc / Kt);
doc.lqr_reference_zoh = struct( ...
    'dt_s', options.LqrDt, 'q', options.LqrQ, 'r', options.LqrR, ...
    'k_theta', r.lqr.k_position, 'k_omega', r.lqr.k_velocity, 'spectral_radius', r.lqr.spectral_radius);
doc.diagnostics = struct( ...
    'windows', r.windows, 'sat_fraction', r.sat_fraction, 'vaf_percent', r.VAF, ...
    'frf_match_err_pct', r.frf_match_err_pct, 'coherence_mean', r.stage2.coherence_mean, ...
    'gyro_scale', r.stage2.gyro_scale, 'gyro_corr', r.stage2.gyro_corr, ...
    'best_lag_ms', r.lag_scan.best_lag_ms);
doc.offline_validation_passed = logical(r.gates.passed);
doc.hardware_validation_passed = false;
doc.approved_for_deployment = false;
txt = jsonencode(doc, PrettyPrint=true);
fid = fopen(out_path, 'w');
assert(fid > 0, 'Cannot open ExportJson path: %s', out_path);
fwrite(fid, txt, 'char'); fclose(fid);
fprintf('[Export ] Saved candidate JSON: %s\n', out_path);
end

function plot_diagnostics(r, wd)
figure('Name', 'GM6020 Small-Yaw 3-Stage Identification');
tiledlayout(2, 2);
nexttile;
plot(r.window_tau, r.prediction, '.'); hold on; plot(xlim, xlim, 'k--');
xlabel('Recorded window avg torque (N*m)'); ylabel('Predicted torque (N*m)');
title(sprintf('%s (VAF=%.2f%%)', r.published_model, r.VAF)); grid on;

nexttile;
plot(r.prediction - r.window_tau);
xlabel('ISID window'); ylabel('Residual (N*m)');
title(sprintf('Residuals (RMSE=%.4g N*m, K_{diag}=%.3f)', r.RMSE, r.K_diag)); grid on;

nexttile;
if r.stage2.frf_ready
    yyaxis left; semilogx(r.stage2.freq_hz, 20*log10(max(1e-6, r.stage2.frf_mag)), 'o-');
    ylabel('|G(jw)| (dB)');
    yyaxis right; semilogx(r.stage2.freq_hz, r.stage2.coherence, 's--');
    ylabel('Coherence \gamma^2'); ylim([0 1.05]);
    xlabel('Frequency (Hz)'); title('Stage 2 Welch-Hann FRF & Coherence'); grid on;
else
    plot(wd.iw ./ wd.T, r.window_tau, '.');
    xlabel('\omega (rad/s)'); ylabel('\tau (N*m)'); title('Torque vs Velocity'); grid on;
end

nexttile;
yyaxis left; plot(r.lag_scan.lag_ms, r.lag_scan.B3, 'o-', r.lag_scan.lag_ms, r.lag_scan.B4, 'x--');
ylabel('Estimated B (N*m*s/rad)');
yyaxis right; plot(r.lag_scan.lag_ms, r.lag_scan.VAF4, 's:');
ylabel('VAF4 (%)');
xlabel('Applied Lag \Delta t (ms)'); title('Delta-t Lag Sensitivity Scan'); grid on;
legend('B (3p)', 'B (4p)', 'VAF4', 'Location', 'best');
end

function [coeff, cond_norm] = qr_normalized_solve(Phi, y)
col_norm = vecnorm(Phi);
col_norm(col_norm < 1e-12) = 1.0;
Pn = Phi ./ col_norm;
cond_norm = cond(Pn);
[Q, R] = qr(Pn, 0);
cn = R \ (Q' * y);
coeff = cn ./ col_norm(:);
end

function vaf = compute_vaf(y, yhat)
vy = var(y);
if vy <= 1e-18, vaf = 0; else, vaf = 100 * (1 - var(y - yhat) / vy); end
end

function out = safe_div(a, b)
if abs(b) > 1e-18, out = a / b; else, out = NaN; end
end

function valid = frame_crc_ok(d)
[~, ~, endian] = computer;
assert(endian == 'L', 'This decoder expects a little-endian host.');
byte_count = (size(d, 2) - 1) * 4;
bytes = reshape(typecast(reshape(single(d(:, 1:end-1))', [], 1), 'uint8'), byte_count, []);
crc = repmat(uint32(hex2dec('FFFFFFFF')), 1, size(d, 1));
for index = 1:byte_count
    crc = bitxor(crc, uint32(bytes(index, :)));
    for bit = 1:8
        crc = bitxor(bitshift(crc, -1), uint32(hex2dec('EDB88320')) .* bitand(crc, uint32(1)));
    end
end
valid = (double(bitand(bitcmp(crc), uint32(hex2dec('FFFFFF'))))' == d(:, end));
end
