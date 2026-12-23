"""Parameter robot dan simulasi (Bagian 8 draft). Ubah di sini saja."""
R_WHEEL = 0.05     # radius roda r [m]
B = 0.30           # jarak antar roda b [m]
W_MAX = 15.0       # batas kecepatan roda [rad/s]
TS = 0.02          # waktu sampling [s]
N_LAPS = 2         # durasi simulasi = 2T
OFFSET_XY = 0.10   # offset posisi awal, acak di [-0.10, 0.10] m
OFFSET_TH = 0.17   # offset arah awal, acak di [-0.17, 0.17] rad
