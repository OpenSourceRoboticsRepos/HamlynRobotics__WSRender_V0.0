% WSRender headless demo for GNU Octave (replication; not part of upstream).
% Reproduces UseCases/Ex1_SingleEvaluate sections 4 (dVRK vs Phantom Omni, paper Use Case 1) and
% 5 (Puma560-AKB vs Stanford arm) through the toolbox's own non-GUI functions
% (BuildRobot -> Global_One_Robot -> Generate_Joint / ReachableWS_Indices / GlobalEvaluate /
% Boundary_WS) and compares the global indices with the values the authors left in Ex1.
more off; page_screen_output(false);
save_default_options('-binary');
warning('off', 'all');
repo = getenv('WSRENDER_DIR'); if isempty(repo), repo = '/opt/WSRender'; end
shims = getenv('WSRENDER_SHIMS'); if isempty(shims), shims = fullfile(repo, 'docker', 'octave_shims'); end
addpath(fullfile(repo, 'Functions'));
addpath(fullfile(repo, 'UseCases', 'Extended_Functions'));
addpath('/opt/smtb_min');          % tb_optparse.m from Peter Corke's spatial-math toolbox
addpath(shims);                    % minimal RTB kinematics port + MATLAB-only builtins (front of path)
work = getenv('WSRENDER_WORK'); if isempty(work), work = '/tmp/wsrender_work'; end
if ~exist(fullfile(work, 'Data'), 'dir'), mkdir(fullfile(work, 'Data')); end
if ~exist(fullfile(work, 'Config'), 'dir'), copyfile(fullfile(repo, 'Config'), fullfile(work, 'Config')); end
cd(work);
N1 = str2double(getenv('WSR_N_UC1')); if isnan(N1), N1 = 60; end   % Ex1 section 4 uses 60
N2 = str2double(getenv('WSR_N_UC5')); if isnan(N2), N2 = 40; end   % Ex1 section 5 uses 40
tol = str2double(getenv('WSR_TOL')); if isnan(tol), tol = 0.02; end
fprintf('[demo] Octave %s, joint samples: UC1 N=%d (N^3=%d poses), UC5 N=%d\n', version, N1, N1^3, N2);

%% 0) sanity check of the kinematics port: analytic jacob0 vs finite differences of fkine
mdl_stanford; R = stanf; q = [0.3 -0.4 0.5 0.2 0.7 -0.1];
J = jacob0(R, q); T0 = R.fkine(q).T; Jn = zeros(3, 6); h = 1e-7;
for i = 1:6, dq = q; dq(i) += h; Jn(:, i) = (R.fkine(dq).T(1:3,4) - T0(1:3,4)) / h; end
errJ = max(abs(J(1:3,:)(:) - Jn(:)));
fprintf('[demo] kinematics check (Stanford, translational Jacobian vs finite diff): max err %.2e\n', errJ);

idx6 = {'Manipulability','Inverse Condition Number','Minimum Singular Value', ...
        'Order-Independent Manipulability','Harmonic Mean Manipulability Index','Isotropic Index'};
P.Couple = 0; P.Joint_Limit = 0; P.Monte_Carlo = 0; P.Iteration = 0;
P.Precision = 0.02; P.Error = 0.0001; P.Indice = idx6;
% Ex1 section 5 is "Global Dynamic Indices Evaluation": its reference values are the six dynamic
% indices (Y*M based, M = joint-space inertia). All 12 indices of Config/All_Indices.txt are
% evaluated there (columns 1-6 kinematic, 7-12 dynamic) and the dynamic ones are compared.
idx12 = [idx6, cellfun(@(x) ['Dynamic ' x], idx6, 'UniformOutput', false)];

% reference values written by the authors in UseCases/Ex1_SingleEvaluate/Ex1_SingleEvaluate.m
ref.dVRK       = [0.5583 0.4660 0.4758 0.8680 0.5238 0.8596];
ref.Omni       = [0.5534 0.5240 0.5250 0.8550 0.2733 0.8604];
ref.puma560akb = [0.0527878825329903,0.0289504172077885,0.0361803927683084,0.604602820468743,0.634255176322526,0.655213778423893];
ref.stanford   = [0.0614400708784671,0.0697103885766886,0.0719156799750894,0.618690731171898,0.591835489504051,0.722303248557853];

cases = {'dVRK', N1; 'Omni', N1; 'puma560akb', N2; 'stanford', N2};
only = getenv('WSR_CASES'); if isempty(only), only = 'dVRK,Omni'; end  % UC5 opt-in: WSR_CASES=dVRK,Omni,puma560akb,stanford
if ~isempty(only), cases = cases(ismember(cases(:,1), strsplit(only, ',')), :); end
allok = errJ < 1e-5;
fprintf('[demo] indices (dVRK/Omni: kinematic; puma560akb/stanford: Dynamic ...): %s\n', strjoin(idx6, ' | '));
for c = 1:size(cases, 1)
  name = cases{c,1}; P.Joint_Num = cases{c,2};
  switch name
    case {'dVRK','Omni'}, [~, Robot] = BuildRobot(name);
    case 'puma560akb', mdl_puma560akb; Robot = p560m;
    case 'stanford',   mdl_stanford;   Robot = stanf;
  end
  if any(strcmp(name, {'dVRK','Omni'})), P.Indice = idx6; sel = 1:6; else, P.Indice = idx12; sel = 7:12; end
  t0 = tic;
  [Dex, V, G] = Global_One_Robot(0, Robot, name, P, 'Off');
  dt = toc(t0);
  if c > 2, fprintf('[demo] %-11s kinematic = [%s]\n', name, sprintf(' %.4f', G(1:6))); end
  G = G(sel);
  d = abs(G - ref.(name));
  ok = all(d <= tol);
  allok = allok && ok;
  fprintf('[demo] %-11s poses=%d time=%.1fs  volume(boundary s=1)=%.4g m^3\n', name, size(Dex,1), dt, V);
  fprintf('[demo] %-11s ours = [%s]\n', name, sprintf(' %.4f', G));
  fprintf('[demo] %-11s ref  = [%s]\n', name, sprintf(' %.4f', ref.(name)));
  fprintf('[demo] %-11s max |diff| = %.4f  -> %s\n', name, max(d), merge(ok, 'MATCH', 'MISMATCH'));
end
fprintf('[demo] RESULT: %s\n', merge(allok, 'PASS', 'FAIL'));
if ~allok, exit(1); end
