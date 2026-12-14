% Run from the project root after: python tests/make_fit_fixture.py
root = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(root, 'tools'));

% 1) Backward compatibility with Schema 5 / 4 / 3 and VOFA I0..I9 export
r5 = identify_yaw_6020(fullfile(root, 'build', 'host_tests', 'synthetic.csv'), Plot=false, TrimSeconds=3);
assert(abs(r5.model4.J / 0.012 - 1) < 0.05, 'Schema 5 J mismatch');
assert(abs(r5.model4.B / 0.02 - 1) < 0.15, 'Schema 5 B mismatch');
assert(abs(r5.model4.Fc / 0.06 - 1) < 0.15, 'Schema 5 Fc mismatch');
assert(r5.crc_rejected == 0 && r5.imu_duplicate_frames_rejected > 0);

r3 = identify_yaw_6020(fullfile(root, 'build', 'host_tests', 'synthetic_schema3.csv'), Plot=false, TrimSeconds=3);
r4 = identify_yaw_6020(fullfile(root, 'build', 'host_tests', 'synthetic_schema4.csv'), Plot=false, TrimSeconds=3);
assert(abs(r3.model4.J - r4.model4.J) < 1e-8 && abs(r3.model4.B - r4.model4.B) < 1e-8);

T5 = readtable(fullfile(root, 'build', 'host_tests', 'synthetic.csv'));
T5.Properties.VariableNames = cellstr("I" + string(0:9));
T5 = addvars(T5, (1000 + (0:height(T5)-1)' * 0.1), 'Before', 1, 'NewVariableNames', 'Time');
vofa5_file = fullfile(root, 'build', 'host_tests', 'vofa_export.csv');
writetable(T5, vofa5_file);
vofa5 = identify_yaw_6020(vofa5_file, Plot=false, VerifyCRC=false, TrimSeconds=3);
assert(abs(vofa5.model4.J - r5.model4.J) < 1e-6 && ~vofa5.crc_verified);

% 2) Full Schema 6 3-stage pipeline: 2 PRBS train + held-out PRBS val + speed scan + JSON export
prbs1 = fullfile(root, 'build', 'host_tests', 'synthetic_schema6_prbs1.csv');
prbs2 = fullfile(root, 'build', 'host_tests', 'synthetic_schema6_prbs2.csv');
prbs_val = fullfile(root, 'build', 'host_tests', 'synthetic_schema6_val.csv');
speed_csv = fullfile(root, 'build', 'host_tests', 'synthetic_schema6_speed.csv');
cand_json = fullfile(root, 'build', 'host_tests', 'candidate_test.json');

r6 = identify_yaw_6020([string(prbs1), string(prbs2)], ValFiles=string(prbs_val), SpeedScanFiles=string(speed_csv), ...
    ExportJson=string(cand_json), Plot=false, TrimSeconds=0.5);
assert(r6.schema == 6 && r6.crc_rejected == 0);
assert(r6.stage2.frf_ready && r6.stage2.coherence_mean > 0.95);
assert(abs(r6.stage2.gyro_scale - 1.0) < 0.01 && r6.stage2.gyro_corr > 0.999);
assert(abs(r6.J / 0.015 - 1) < 0.03, 'Schema 6 J mismatch');
assert(abs(r6.B / 0.035 - 1) < 0.08, 'Schema 6 B mismatch');
assert(r6.model_iv.available && abs(r6.model_iv.J / 0.015 - 1) < 0.05);
assert(r6.speed_scan.available && abs(r6.speed_scan.Fc / 0.06 - 1) < 0.15);
assert(r6.validation.time_available && r6.validation.VAF3 > 98.0);
assert(r6.frf_match_err_pct < 10.0);
assert(r6.gates.passed, 'Expected clean Schema 6 fixture to pass all 6 quality gates');
assert(r6.lqr.valid && r6.lqr.k_position > 0 && r6.lqr.k_velocity > 0);
assert(isfile(cand_json));
doc = jsondecode(fileread(cand_json));
assert(doc.offline_validation_passed && ~doc.approved_for_deployment);

% 3) VOFA I0..I15 column mapping for Schema 6
T6 = readtable(prbs1);
T6.Properties.VariableNames = cellstr("I" + string(0:15));
vofa6_file = fullfile(root, 'build', 'host_tests', 'vofa_schema6_export.csv');
writetable(T6, vofa6_file);
vofa6 = identify_yaw_6020(vofa6_file, Plot=false, VerifyCRC=false, TrimSeconds=0.5);
assert(vofa6.schema == 6 && abs(vofa6.J / 0.015 - 1) < 0.03);

% 4) Faulty fixture with elastic stiffness K=0.90 & tilted gyro_scale=0.88 MUST be caught & rejected
faulty_csv = fullfile(root, 'build', 'host_tests', 'synthetic_schema6_stiff_tilt.csv');
rf = identify_yaw_6020(faulty_csv, Plot=false, TrimSeconds=0.5);
assert(~rf.gates.passed, 'Faulty fixture must NOT pass quality gates');
assert(~rf.gates.g2_sensor, 'Gate 2 must reject gyro_scale=0.88');
assert(abs(rf.stage2.gyro_scale - 0.88) < 0.02);
assert(rf.model5.K > 0.70 && rf.model5.K < 1.15, '5-param diagnostic must detect K~0.90');

disp('MATLAB 3-STAGE FIT PASS');
