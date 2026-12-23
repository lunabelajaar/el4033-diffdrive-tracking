function hasil = simulasi_wheel_slip()
% SIMULASI_WHEEL_SLIP  Trajectory tracking robot differential-drive + wheel slip
%
% Cara pakai: buka folder ini di MATLAB, lalu tekan Run atau ketik
%     hasil = simulasi_wheel_slip;
%
% Butuh dua file data di folder yang sama:
%     data_offset.csv    offset posisi awal, 10 seed
%     data_slip_S4.csv   nilai slip acak skenario S4, 10 seed
%
% Urutan: 1) cek model slip  2) simulasi S0-S4  3) tabel metrik  4) grafik

close all; clc;

%% PARAMETER (Bagian 8)
p.r     = 0.05;      % radius roda [m]
p.b     = 0.30;      % jarak antar roda [m]
p.wmax  = 15;        % batas kecepatan roda [rad/s]
p.Ts    = 0.02;      % waktu sampling [s]
p.nLap  = 2;         % durasi simulasi = 2T
p.nSeed = 10;        % jumlah seed

% Trajektori (Bagian 5)
p.R = 1.0;  p.Wc = 0.30;               % lingkaran
p.A = 1.5;  p.B = 0.75;  p.W8 = 0.20;  % angka 8

% Gain kontroler Lyapunov (Kanayama)
p.kx = 2;  p.ky = 16;  p.kth = 8;

folder   = fileparts(mfilename('fullpath'));
p.offset = csvread(fullfile(folder, 'data_offset.csv'));    % 10 x 3: dx, dy, dtheta
p.slipS4 = csvread(fullfile(folder, 'data_slip_S4.csv'));   % 64 x 20: iR, iL tiap seed

%% 1) CEK MODEL SLIP (Bagian 3 dan 4)
cek_model(p);

%% 2) SIMULASI DAN 3) METRIK
% Untuk menambah kontroler (misalnya NMPC), tambahkan satu baris di sini.
% Bentuk fungsinya: [vc, wc] = nama_fungsi(t, pose, traj, p)
kontroler = {'Open loop', @kontrol_openloop
             'Lyapunov',  @kontrol_lyapunov};
trajektori = {'lingkaran', 'angka8'};
skenario   = {'S0', 'S1', 'S2', 'S3', 'S4'};

hasil = [];
fprintf('\nHASIL SIMULASI (rata-rata +- simpangan baku, %d seed)\n', p.nSeed);
fprintf('%-10s %-4s %-10s %17s %11s %11s %9s %8s %10s %10s\n', 'Trajektori', 'Skn', ...
        'Kontroler', 'RMSE posisi [cm]', 'RMSE th[rad]', 'E_max [cm]', 'J_u', 'sat [%]', 'tc [us]', 'tc max[us]');
for i = 1:numel(trajektori)
    for j = 1:numel(skenario)
        for k = 1:size(kontroler, 1)
            m = zeros(p.nSeed, 7);
            for s = 1:p.nSeed
                m(s,:) = hitung_metrik(simulasi(kontroler{k,2}, trajektori{i}, skenario{j}, s, p), p);
            end
            rata = mean(m, 1);  sd = std(m, 0, 1);
            fprintf('%-10s %-4s %-10s %8.2f +- %5.2f %11.4f %11.2f %9.1f %8.2f %10.1f %10.1f\n', ...
                trajektori{i}, skenario{j}, kontroler{k,1}, ...
                100*rata(1), 100*sd(1), rata(2), 100*rata(3), rata(4), rata(5), 1e6*rata(6), 1e6*rata(7));
            h = struct('trajektori', trajektori{i}, 'skenario', skenario{j}, ...
                       'kontroler', kontroler{k,1}, 'rata', rata, 'sd', sd);
            hasil = [hasil, h]; %#ok<AGROW>
        end
    end
end

%% 4) GRAFIK
grafik_lintasan(p);
grafik_error(p);
end


%% ======================= MODEL (Bagian 2 dan 3) =======================
function [wR, wL] = perintah_ke_roda(vc, wc, p)
% (vc, wc) -> kecepatan putar roda kanan dan kiri [rad/s]
wR = (vc + p.b*wc/2) / p.r;
wL = (vc - p.b*wc/2) / p.r;
end

function [v, w] = roda_ke_robot(wR, wL, iR, iL, p)
% Kecepatan roda + slip -> kecepatan robot yang sebenarnya
vR = p.r*wR*(1 - iR);
vL = p.r*wL*(1 - iL);
v  = (vR + vL)/2;
w  = (vR - vL)/p.b;
end

function pose = langkah(pose, v, w, dt)
% Satu langkah model unicycle: solusi eksak untuk v dan w konstan selama dt
h = w*dt/2;                                 % setengah sudut belok
d = v*dt;                                   % panjang tali busur
if abs(h) > 1e-9, d = d*sin(h)/h; end
th = pose(3);
pose = [pose(1) + d*cos(th + h), pose(2) + d*sin(th + h), bungkus(th + 2*h)];
end

function a = bungkus(a)
% Bungkus sudut ke [-pi, pi)
a = mod(a + pi, 2*pi) - pi;
end


%% ================= TRAJEKTORI REFERENSI (Bagian 5) =================
function T = periode(traj, p)
if strcmp(traj, 'lingkaran'), T = 2*pi/p.Wc; else, T = 2*pi/p.W8; end
end

function ref = referensi(t, traj, p)
% ref = [x_r, y_r, theta_r, v_r, w_r]
if strcmp(traj, 'lingkaran')
    R = p.R;  W = p.Wc;
    x   = R*sin(W*t);         y   = R*(1 - cos(W*t));
    dx  = R*W*cos(W*t);       dy  = R*W*sin(W*t);
    ddx = -R*W^2*sin(W*t);    ddy = R*W^2*cos(W*t);
else
    A = p.A;  B = p.B;  W = p.W8;
    x   = A*sin(W*t);         y   = B*sin(2*W*t);
    dx  = A*W*cos(W*t);       dy  = 2*B*W*cos(2*W*t);
    ddx = -A*W^2*sin(W*t);    ddy = -4*B*W^2*sin(2*W*t);
end
vr  = sqrt(dx^2 + dy^2);
ref = [x, y, atan2(dy, dx), vr, (dx*ddy - dy*ddx)/vr^2];
end


%% ==================== SKENARIO SLIP (Bagian 7) ====================
function [iR, iL] = slip(t, skn, T, seed, p)
iR = 0;  iL = 0;
switch skn
    case 'S1', iR = 0.10;  iL = 0.10;                    % slip sama
    case 'S2', iR = 0.20;                                % slip tidak sama
    case 'S3', if t >= T/3 && t <= 2*T/3, iR = 0.20; end % area licin, putaran 1
    case 'S4'                                            % acak, ganti tiap 1 s
        baris = floor(t + 1e-9) + 1;
        iR = p.slipS4(baris, 2*seed - 1);
        iL = p.slipS4(baris, 2*seed);
end
end


%% ================= ERROR DAN KONTROLER (Bagian 6) =================
function e = error_tracking(pose, ref)
% Error [e_x, e_y, e_theta] dalam kerangka robot
dx = ref(1) - pose(1);  dy = ref(2) - pose(2);
c  = cos(pose(3));      s  = sin(pose(3));
e  = [c*dx + s*dy, -s*dx + c*dy, bungkus(ref(3) - pose(3))];
end

function [vc, wc] = kontrol_openloop(t, ~, traj, p)
% Pembanding: kirim v_r dan w_r langsung, tanpa koreksi
ref = referensi(t, traj, p);
vc  = ref(4);  wc = ref(5);
end

function [vc, wc] = kontrol_lyapunov(t, pose, traj, p)
% Kontroler Kanayama
ref = referensi(t, traj, p);
e   = error_tracking(pose, ref);
vc  = ref(4)*cos(e(3)) + p.kx*e(1);
wc  = ref(5) + ref(4)*(p.ky*e(2) + p.kth*sin(e(3)));
end


%% ========================= SIMULATOR UTAMA =========================
function L = simulasi(kontrol, traj, skn, seed, p)
% Satu kali simulasi. Kontroler tidak menerima nilai slip.
T = periode(traj, p);
N = round(p.nLap*T/p.Ts);
ref0 = referensi(0, traj, p);
pose = ref0(1:3) + p.offset(seed, :);
pose(3) = bungkus(pose(3));

L.t = (0:N-1)'*p.Ts;
L.pose = zeros(N,3);  L.ref = zeros(N,5);  L.e = zeros(N,3);
L.wcmd = zeros(N,2);  L.wroda = zeros(N,2);  L.tc = zeros(N,1);
for k = 1:N
    t   = L.t(k);
    ref = referensi(t, traj, p);
    mulai = tic;
    [vc, wc] = kontrol(t, pose, traj, p);
    L.tc(k) = toc(mulai);                          % waktu komputasi kontroler [s]
    [aR, aL] = perintah_ke_roda(vc, wc, p);        % perintah, belum dibatasi
    wR = max(-p.wmax, min(p.wmax, aR));            % batas kecepatan roda
    wL = max(-p.wmax, min(p.wmax, aL));
    [iR, iL] = slip(t, skn, T, seed, p);
    [v, w]   = roda_ke_robot(wR, wL, iR, iL, p);   % gerak sebenarnya

    L.pose(k,:) = pose;      L.ref(k,:)   = ref;
    L.e(k,:)    = error_tracking(pose, ref);
    L.wcmd(k,:) = [aR, aL];  L.wroda(k,:) = [wR, wL];
    pose = langkah(pose, v, w, p.Ts);
end
end

function m = hitung_metrik(L, p)
% m = [E_p, E_theta, E_max, J_u, eta_sat, tc rata-rata, tc maksimum]
d2  = L.e(:,1).^2 + L.e(:,2).^2;
sat = abs(L.wcmd(:,1)) > p.wmax | abs(L.wcmd(:,2)) > p.wmax;  % sebelum dibatasi
m = [sqrt(mean(d2)), sqrt(mean(L.e(:,3).^2)), sqrt(max(d2)), ...
     mean(sum(L.wroda.^2, 2)), 100*mean(sat), mean(L.tc), max(L.tc)];
end


%% ==================== CEK MODEL (Bagian 3 dan 4) ====================
function cek_model(p)
% Bandingkan model roda dengan matriks G, lalu cetak tabel Bagian 4
vc = 0.30;  wc = 0.30;
kasus = [0 0; 0.10 0.10; 0.10 0; 0.20 0; 0 0.20];
fprintf('CEK MODEL SLIP (vc = 0.30 m/s, wc = 0.30 rad/s)\n');
fprintf('%6s %6s %9s %11s %11s %9s\n', 'iR', 'iL', 'v [m/s]', 'w [rad/s]', 'radius [m]', 'det G');
for k = 1:size(kasus, 1)
    iR = kasus(k,1);  iL = kasus(k,2);
    [wR, wL] = perintah_ke_roda(vc, wc, p);
    [v, w]   = roda_ke_robot(wR, wL, iR, iL, p);
    s = (iR + iL)/2;  d = (iR - iL)/2;
    G = [1-s, -p.b*d/2; -2*d/p.b, 1-s];
    selisih = norm(G*[vc; wc] - [v; w]);
    if selisih > 1e-12 || abs(det(G) - (1-iR)*(1-iL)) > 1e-12
        error('Model roda dan matriks G tidak cocok.');
    end
    fprintf('%6.2f %6.2f %9.4f %11.4f %11.2f %9.3f\n', iR, iL, v, w, v/w, det(G));
end
fprintf('Model roda cocok dengan matriks G.\n');
end


%% ============================= GRAFIK =============================
function grafik_lintasan(p)
warnaOL = [0.92 0.41 0.20];  warnaLy = [0.15 0.49 0.88];
kasus = {'lingkaran','S2','Lingkaran, S2 (slip tidak sama)'
         'lingkaran','S4','Lingkaran, S4 (slip acak)'
         'angka8',   'S2','Angka 8, S2 (slip tidak sama)'
         'angka8',   'S4','Angka 8, S4 (slip acak)'};
figure('Name', 'Lintasan', 'Color', 'w', 'Position', [80 80 820 700]);
for k = 1:4
    a = simulasi(@kontrol_openloop, kasus{k,1}, kasus{k,2}, 1, p);
    b = simulasi(@kontrol_lyapunov, kasus{k,1}, kasus{k,2}, 1, p);
    subplot(2,2,k);  hold on;  grid on;
    plot(a.pose(:,1), a.pose(:,2), 'Color', warnaOL, 'LineWidth', 1.8);
    plot(b.pose(:,1), b.pose(:,2), 'Color', warnaLy, 'LineWidth', 1.8);
    plot(b.ref(:,1),  b.ref(:,2),  'k--', 'LineWidth', 1.1);
    axis equal;  xlabel('x (m)');  ylabel('y (m)');  title(kasus{k,3});
    if k == 1
        legend('Open loop', 'Lyapunov', 'Referensi', 'Location', 'northwest');
    end
end
end

function grafik_error(p)
skn = {'S0','S1','S2','S3','S4'};
figure('Name', 'Error posisi Lyapunov', 'Color', 'w', 'Position', [120 120 1150 300]);
for k = 1:5
    subplot(1,5,k);  hold on;  grid on;
    for s = 1:p.nSeed
        L = simulasi(@kontrol_lyapunov, 'lingkaran', skn{k}, s, p);
        plot(L.t, 100*sqrt(L.e(:,1).^2 + L.e(:,2).^2), 'Color', [0.15 0.49 0.88]);
    end
    ylim([0 12]);  xlim([0 L.t(end)]);  title(skn{k});  xlabel('t (s)');
    if k == 1, ylabel('Error posisi (cm)'); end
end
end
