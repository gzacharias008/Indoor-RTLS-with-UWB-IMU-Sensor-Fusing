
"""

 * Copyright (c) 2026 [Georgio Zacharias]
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program. If not, see <https://www.gnu.org/licenses/>.
 
UWB + IMU BNO055 sensor fusion - Extended Kalman Filter.


  * PREDICT  με το IMU (100 Hz): η γραμμική επιτάχυνση του BNO055, στο σύστημα του δωματίου,
    "σπρώχνει" θέση και ταχύτητα ανάμεσα στις μετρήσεις UWB.
  * Η γωνία IMU  δωμάτιο βρίσκεται ΜΟΝΗ της από τα πρώτα δευτερόλεπτα κίνησης
    Μέχρι τότε το IMU δίνει την κατακόρυφη επιτάχυνση az και το
    πόσο κινείται. Αν η γωνία χαθεί το φίλτρο το καταλαβαίνει και την ξαναβρίσκει.
  * UPDATE   με το UWB: όταν είναι ακίνητο με τη γκρι θέση (median αποστάσεις με μέσο όρο),
    όταν κινείται και με κάθε raw απόσταση. Raw αποστάσεις πολύ μεγαλύτερες από την πρόβλεψη
    ανακλάσεις μετράνε πολύ λιγότερο.
  * Το φίλτρο εκτιμά μόνο του και το σφάλμα bias της επιτάχυνσης και την ολίσθηση της γωνίας.

Κατάσταση (10): [x, y, z, vx, vy, vz, bias_ax, bias_ay, bias_az, psi]   (cm, cm/s, cm/s^2, rad)

Πακέτα από το tag (main_tag_UDP.ino με BNO055):
  UWB: {"tag_id":10,"upd":2,"t":<us>,"anchors":{"A1":{"distance":..,"raw":..,"rssi":..,"fp_rssi":..},...}}
  IMU: {"tag_id":10,"imu":[[t_us,qw,qx,qy,qz,ax,ay,az],...],"cal":[S,G,A,M]}
Και τα δύο έχουν timestamps από το ΙΔΙΟ ρολόι micros του tag οπότε μπαίνουν στο φίλτρο
με τη σωστή σειρά.


         python uwb_imu_fusion.py            (προαιρετικά --log test1, --imu-check, --replay test1_events.csv)
 
"""

import argparse
import csv
import heapq
import json
import math
import os
import socket
import threading
import time
from collections import deque

import numpy as np
from scipy.optimize import least_squares

# SETUP VALUES
NETWORK_CONFIG = {"host": "0.0.0.0", "port": 7007}

ENVIRONMENT = {"width": 693, "height": 700, "depth": 270}   # cm Μήκος, Πλάτος, Ύψος 

# Θέσεις αγκυρών cm
ANCHOR_COORDS = {
    1: [74.4, 24.32, 50.0],     # A1
    2: [52.4, 368.3, 198.5],   # A2
    3: [306.8, 576.0, 84.4],   # A3
    4: [649.6, 188.3, 154.7],    # A4
}
# Διόρθωση αποστάσεων: αν υπάρχει το uwb_calibration.json (από το uwb_calibrate.py) φορτώνεται
# αυτόματα και έχει προτεραιότητα. Αλλιώς χρησιμοποιείται το απλό σταθερό RANGE_BIAS_CM.
CALIBRATION_FILE = "uwb_calibration.json"
RANGE_BIAS_CM = {1: -14.2, 2: -12.1, 3: -21.7, 4: -14.6}

# Όρια ύψους του tag cm
TAG_Z_MIN_CM = -5.0
TAG_Z_MAX_CM = 250.0 # Max of supposed tag placement on Z axis. Should be less than max Env Depth
INNER_SOLUTION_MAX_RMS_CM = 8.0  # λύση μέσα στον χώρο προτιμάται από λύση στο όριο ύψους αν rms < τόσο
GLOBAL_RETRY_RMS_CM = 6.0      # αν η λύση κοντά στην τρέχουσα θέση δεν ταιριαζε ψάξε παντού
ALT_CHECK_PERIOD_S = 0.5       # κάθε τόσο ελέγχεται και η άλλη λύση 
ALT_BETTER_RATIO = 0.8         # ... αν ταιριάζει καλύτερα (rms < 0.8 x) ...
ALT_VOTES = 3                  # ... τόσες συνεχόμενες φορές (1.5 s) -> περνάμε σε αυτήν λυση
INIT_WAIT_S = 1.0              # αρχικοποίηση όταν το median του firmware έχει γεμίσει
GLOBAL_RETRY_PERIOD_S = 2.0    

# ΟΔΗΓΟΣ ΤΗΣ ΘΕΣΗΣ
# Ακολουθούμε το UWB. Το IMU είναι βοηθητικο μόνο εκεί που το UWB
UWB_POS_SIGMA_CM = 3.0         # εμπιστοσύνη στη median θέση όταν όλα είναι καλά
UWB_POS_RATE_HZ = 10.0         # πόσο συχνά μπαίνει στο φίλτρο
MEDIAN_LAG_S = 0.55            # καθυστέρηση του median 30 δειγμάτων (~27 μετρήσεις/s ανά άγκυρα)
LAG_DECAY = 0.7                # πόσο γρήγορα ξεχνιέται η καθυστέρηση (ανά median ενημέρωση, 10 Hz)
# Οι ανακλάσεις κάνουν τις αποστάσεις μόνο ΜΕΓΑΛΥΤΕΡΕΣ. Με την πλήρη χρήση του IMU η πρόβλεψη είναι
# αρκετά καλή ώστε μια raw απόσταση πολύ μεγαλύτερη από την αναμενόμενη να θεωρείται ανάκλαση:
RAW_LONG_FACTOR = 6.0          # ... μετράει τόσες φορές λιγότερο (σε sigma)  (1 = όχι)
RAW_LONG_K = 0.5               # ... "πολύ μεγαλύτερη" = πάνω από τόσα sigma (0.5 = πιο επιθετικό)
RAW_RANGE_SIGMA_FACTOR = 2.0   # σε κίνηση: x θόρυβο των raw αποστάσεων (μεγαλύτερο = λιγότερο βάρος)
# Κακό LOS (rssi - fp_rssi > LOS_BAD_DB) σε μια άγκυρα:
NLOS_MEMORY_S = 1.2            # η median της θεωρείται χαλασμένη και τόσο μετά (παράθυρο του median)
UWB_POS_LOS_FACTOR = 3.0       # ... με τόσο μικρότερη εμπιστοσύνη στη median θέση
POS_DISAGREE_NIS = 9.0         # ακίνητο: median θέση "μακριά" από το φίλτρο ...
POS_DISAGREE_COUNT = 3         # ... τόσες συνεχόμενες φορές (0.3 s) -> το φίλτρο πηγαίνει σε αυτήν
STILL_HOLDOFF_S = 2.0          # ... και για τόσο χρόνο δεν θεωρείται ακίνητο
POS_GATE_NIS_MOVING = 25.0     # κίνηση: median θέση που "πετάγεται" τόσο μακριά αγνοείται


# Στην αρχή το IMU δίνει μόνο την κατακόρυφη επιτάχυνση (για το z) και το
#   "πόσο κινείται". Μόλις το tag κινηθεί λίγο, η γωνία IMU <-> δωμάτιο βρίσκεται ΜΟΝΗ της (μέσα σε
#   λίγα δευτερόλεπτα κίνησης) και από εκεί και πέρα χρησιμοποιείται ΟΛΗ η επιτάχυνση με κατεύθυνση.
#   Αν η γωνία χαθεί (π.χ. ολίσθηση του BNO055), το φίλτρο το καταλαβαίνει και την ξαναβρίσκει.
HEADING_WINDOW_S = 3.0         # παράθυρο κίνησης για την εύρεση της γωνίας
HEADING_TRY_PERIOD_S = 0.5     # κάθε πόσο δοκιμάζει
HEADING_LAGS_S = (0.0, 0.05, 0.1, 0.15, 0.2)   # πιθανή καθυστέρηση της θέσης ως προς το IMU
HEADING_MIN_EXCITATION_CM = 4.0  # αρκετή αλλαγή ταχύτητας μέσα στο παράθυρο
HEADING_BIAS_PRIOR_CM_S2 = 15.0  # αναμενόμενο μέγεθος του bias της επιτάχυνσης
HEADING_MAX_RESID_CM = 6.0     # πόσο καλά πρέπει να ταιριάζουν διαδρομή UWB και IMU
HEADING_AGREE_N = 3            # τόσα παράθυρα να συμφωνούν ...
HEADING_AGREE_DEG = 12.0       # ... μέσα σε τόσες μοίρες
HEADING_AGREE_SPACING_S = 1.5  # ... και να απέχουν τουλάχιστον τόσο (λιγότερα κοινά δεδομένα)
HEADING_HEALTH_NIS = 8.0       # σε κίνηση: μέση απόκλιση UWB/φίλτρου πάνω από αυτό ...
HEADING_HEALTH_COUNT = 20      # ... στις τελευταίες τόσες ενημερώσεις (2 s) -> η γωνία ξαναψάχνεται
HEADING_HEALTH_RAW_NIS = 5.0   # ή: μέσο NIS των raw αποστάσεων σε κίνηση πάνω από αυτό ...
HEADING_MAX_DRIFT_DEG = 20.0   # η γωνία άλλαξε τόσο από τότε που βρέθηκε -> ήταν λάθος, ξαναψάξε
HEADING_RESUME_S = 2.0         # μετά από "χάσιμο": ξαναδοκίμασε την ίδια γωνία σε τόσα s ...
HEADING_RESUME_TRIES = 2       # ... έως τόσες φορές στη σειρά, μετά ψάξε από την αρχή
HEADING_HEALTH_RAW_N = 60      # ... στις τελευταίες τόσες (~0.4 s)
# Θόρυβος κίνησης όταν κινείται. 
MOTION_ACC_NOISE_BASE_CM_S2 = 30.0   # όταν μόλις κινείται
MOTION_ACC_NOISE_GAIN = 1.5          # + τόσες φορές η μετρημένη επιτάχυνση (cm/s^2)
MOTION_ACC_NOISE_MAX_CM_S2 = 1000.0
VERTICAL_ACC_NOISE_MAX_CM_S2 = 150.0  # ανώτατος θόρυβος κίνησης στο z (κατακόρυφα κινείται λιγότερο)

# Έλεγχος αλλοιωμένων δειγμάτων IMU
IMU_MAX_ACC_MS2 = 40.0
IMU_QUAT_NORM_TOL = 0.05

# ---- Θόρυβοι (tuning) ----
RANGE_SIGMA_CM = 8.0           # θόρυβος μίας raw απόστασης UWB (αρχική τιμή, μετά αυτόματα ανά άγκυρα)
# Βάρος ανάλογα με την ποιότητα της ευθείας διαδρομής (rssi - fp_rssi, σε dB):
#   <= LOS_GOOD_DB  -> καθαρή ευθεία διαδρομή: πλήρες βάρος
#   >= LOS_BAD_DB   -> μάλλον εμπόδιο/ανάκλαση: θόρυβος x NLOS_SIGMA_FACTOR (πολύ λιγότερο βάρος)
#   ενδιάμεσα       -> σταδιακά
LOS_GOOD_DB = 3.0
LOS_BAD_DB = 8.0
NLOS_SIGMA_FACTOR = 4.0
# Σε κίνηση, με την κατεύθυνση του IMU ενεργή: πόσο τραβάει το UWB το z. 
Z_UWB_GAIN_MOVING = 1.0        # 1 = κανονικά, 0.5 = το UWB διορθώνει το z 2 φορές πιο αργά
Z_MEDIAN_SIGMA_FACTOR_MOVING = 1.0 
Z_TRUST_AFTER_S = 5.0          # ... μόνο αφού η κατεύθυνση είναι ενεργή τόσα s
ACC_NOISE_Z_CM_S2 = 40.0       # το ίδιο για τον κατακόρυφο άξονα (μικρότερο = εμπιστοσύνη στο IMU για το z)
ACC_NOISE_CM_S2 = 40.0         # θόρυβος της επιτάχυνσης του BNO055 (με IMU)
NO_IMU_ACC_NOISE_CM_S2 = 500.0 # αν δεν έρχονται δεδομένα IMU: απλό μοντέλο σταθερής ταχύτητας
BIAS_RW_CM_S2 = 2.0            # πόσο γρήγορα αλλάζει το bias της επιτάχυνσης (ανά sqrt(s))
HEADING_RW_DEG = 0.5           # πόσο γρήγορα αλλάζει το heading offset (ανά sqrt(s))
NIS_GATE = 9.0                 # απόρριψη απόστασης πάνω από 3 sigma
REJECT_REANCHOR_COUNT = 8      # τόσες απορριφθείσες στη σειρά -> το φίλτρο ξαναπιάνει τις μετρήσεις
MAX_CONSECUTIVE_REJECTS = 25   # μετά από τόσες -> νέα αρχικοποίηση
MAX_GAP_S = 1.0                # χωρίς δεδομένα για τόσο -> νέα αρχικοποίηση
IMU_STALE_S = 0.2              # πιο παλιό IMU δείγμα από αυτό -> πρόβλεψη χωρίς IMU
REBOOT_JUMP_S = 5.0            # χρόνος του tag πίσω κατά περισσότερο από αυτό -> το tag έκανε reboot

# ---- Ακινησία (το IMU αποφασίζει πότε το tag είναι ακίνητο) ----
# Ακίνητο: η ταχύτητα κλειδώνει στο 0, το IMU δεν σπρώχνει τη θέση, και η θέση βγαίνει
# ως μέσος όρος πολλών μετρήσεων UWB -> χωρίς jitter. Μόλις κινηθεί, το IMU αναλαμβάνει.
# Κρίνεται από το πόσο ΜΕΤΑΒΑΛΛΕΤΑΙ η επιτάχυνση 
# Τα όρια είναι ανεκτικά σε μικρή δόνηση (tag πάνω σε άνθρωπο ή αντικείμενο).
# ΕΝΑΣ συντελεστής για όλα: μεγαλύτερος = "ακίνητο" πιο εύκολα 
# μικρότερος = πιο ευαίσθητο στην κίνηση. 
STILL_THRESHOLD_SCALE = 1.0
STILL_ACC_STD_MS2 = 0.10       # τυπική απόκλιση της επιτάχυνσης (ανά άξονα) στο παράθυρο ...
STILL_ACC_DEV_MS2 = 0.40       # ... καμία τιμή πιο μακριά από τον μέσο όρο από αυτό ...
STILL_GYRO_DPS = 10.0          # ... και περιστροφή κάτω από αυτό (μοίρες/s, σε όλο το παράθυρο)
STILL_ACC_MEAN_MS2 = 0.10      # ... και η μέση επιτάχυνση δεν απέχει από το αργό "υπόβαθρο" της
ACC_BASELINE_TAU_S = 5.0       # πόσο αργά προσαρμόζεται το "υπόβαθρο" (σταθερή μετατόπιση του BNO055)
STILL_WINDOW_S = 0.5           # πόση ώρα ήρεμο για να θεωρηθεί ακίνητο
# Αν ενώ είναι ακίνητο οι αποστάσεις UWB διαφωνούν ΣΤΑΘΕΡΑ με τη θέση το φίλτρο ξαναεμπιστεύεται το UWB: ανοίγει την
# αβεβαιότητα της θέσης ώστε οι μετρήσεις να γίνουν δεκτές και η θέση να πάει στον μέσο όρο τους.
STILL_REANCHOR_SIGMA_CM = 10.0 # πόσο ανοίγει η αβεβαιότητα της θέσης σε αυτή την περίπτωση
ZUPT_SIGMA_CM_S = 1.0          # πόσο σφιχτά κλειδώνει η ταχύτητα στο 0
STILL_ACC_NOISE_CM_S2 = 2.0    # θόρυβος κίνησης όταν είναι ακίνητο (μικρό = πιο σταθερή θέση)
STILL_AVERAGING_S = 0.6

# ---- Εμφάνιση ----
DISPLAY_SMOOTHING_S = 0.0      # εξομάλυνση ΜΟΝΟ της κουκίδας στο γράφημα (0 = καμία)
FRAME_INTERVAL_MS = 33         # κάθε πόσα ms ξανασχεδιάζεται το γράφημα (~30 εικόνες/s)

# ---- Αυτόματο βάρος ανά άγκυρα ----
# Κάθε άγκυρα αποκτά τον δικό της θόρυβο από το πόσο πηδάνε οι μετρήσεις της:
# μια θορυβώδης άγκυρα μετράει λιγότερο, μια καθαρή περισσότερο.
RANGE_SIGMA_MIN_CM = 3.0
RANGE_SIGMA_MAX_CM = 40.0

REORDER_DELAY_S = 0.10         # αναμονή ώστε IMU/UWB να μπαίνουν με σωστή χρονική σειρά
STATUS_PERIOD_S = 2.0
TRAIL_LENGTH = 100
# ========================================================= #


RANGE_CAL = {}   # anchor -> (scale, offset), από το uwb_calibration.json


def load_range_calibration():
    """Φορτώνει το uwb_calibration.json αν υπαρχει στο RANGE_CAL."""
    path = CALIBRATION_FILE
    if not os.path.isabs(path):
        path = os.path.join(os.path.dirname(os.path.abspath(__file__)), path)
    try:
        with open(path) as f:
            data = json.load(f)
    except (OSError, ValueError):
        return False
    RANGE_CAL.clear()
    for a, v in data.get("anchors", {}).items():
        RANGE_CAL[int(a)] = (float(v["scale"]), float(v["offset"]))
    saved = {int(k): [float(x) for x in v] for k, v in data.get("anchor_coords", {}).items()}
    if saved and saved != {k: [float(x) for x in v] for k, v in ANCHOR_COORDS.items()}:
        print("[WARN] uwb_calibration.json was made with DIFFERENT anchor coordinates - "
              "run uwb_calibrate.py again.")
    print(f"[CAL] Loaded {path} ({data.get('created', '?')}): " +
          ", ".join(f"A{a} x{s:.3f} {c:+.1f}cm" for a, (s, c) in sorted(RANGE_CAL.items())))
    return True


def valid_range(d):
    #Αποτυχημένη μέτρηση του tag 
    w, h, z = ENVIRONMENT["width"], ENVIRONMENT["height"], ENVIRONMENT["depth"]
    return 0.0 < d < math.sqrt(w * w + h * h + z * z) + 200.0


def correct_range(anchor_id, d):
    """Μετρημένη -> διορθωμένη απόσταση (βαθμονόμηση πολλών σημείων, αλλιώς σταθερό bias)."""
    if anchor_id in RANGE_CAL:
        s, c = RANGE_CAL[anchor_id]
        return s * d + c
    return d - RANGE_BIAS_CM.get(anchor_id, 0.0)


def wrap_angle(a):
    """Γωνία (rad) στο διάστημα [-pi, pi)."""
    return (a + math.pi) % (2 * math.pi) - math.pi


def quat_to_matrix(w, x, y, z):
    """Πίνακας περιστροφής: διάνυσμα στους άξονες του αισθητήρα -> σύστημα του BNO055 (γη)."""
    n = math.sqrt(w * w + x * x + y * y + z * z) or 1.0
    w, x, y, z = w / n, x / n, y / n, z / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
    ])


def imu_to_level_frame(q, acc_ms2):
    """Επιτάχυνση αισθητήρα (m/s^2) -> οριζόντιο σύστημα του BNO055 σε cm/s^2:
    z κατακόρυφος (ανεξάρτητα από το πώς είναι στραμμένο το tag), x/y οριζόντια με τυχαία γωνία
    ως προς το δωμάτιο. Η γωνία psi (και το πιθανό καθρέφτισμα) εφαρμόζονται στο φίλτρο."""
    a = quat_to_matrix(*q) @ np.asarray(acc_ms2, dtype=float) * 100.0
    return a


def apply_mirror(a, mirror):
    """Αν το σύστημα του δωματίου είναι καθρέφτης του IMU 
    αλλάζει το πρόσημο του y της επιτάχυνσης. Αλλιώς την επιστρέφει όπως είναι."""
    if mirror:
        a = a.copy()
        a[1] = -a[1]
    return a

#pos =  η θέση από το solve_position πάνω στις median αποστάσεις.
#psi0 , sigma psi = απο το last_psi 
class FusionEKF:
    def __init__(self, pos, psi0, sigma_psi):
        """Νέο φίλτρο: θέση = pos, ταχύτητα και bias 0, γωνία psi0.
        P = αρχική αβεβαιότητα: 25 cm θέση, 30 cm/s ταχύτητα, 30 cm/s^2 bias, sigma_psi γωνία."""
        self.x = np.zeros(10)
        self.x[0:3] = pos
        self.x[9] = psi0
        self.P = np.diag([25.0**2] * 3 + [30.0**2] * 3 + [30.0**2] * 3 + [sigma_psi**2])

    """Είναι ο δισδιάστατος πίνακας περιστροφής: παίρνει την επιτάχυνση από το οριζόντιο σύστημα του IMU
    και τη στρέφει κατά psi γύρω από τον κατακόρυφο άξονα ώστε να βρεθεί στους άξονες του δωματίου. 
    Το z δεν αλλάζει γιατί είναι ήδη κατακόρυφο."""
    
    def room_accel(self, a_level):
        """Επιτάχυνση από το οριζόντιο σύστημα του IMU στο σύστημα του δωματίου (με το τρέχον psi)."""
        psi = self.x[9]
        c, s = math.cos(psi), math.sin(psi)
        ax, ay, az = a_level
        return np.array([c * ax - s * ay, s * ax + c * ay, az])

    def predict(self, dt, a_level, still=False, acc_noise=None):
        """a_level: επιτάχυνση στο οριζόντιο σύστημα IMU (cm/s^2) για ολοκλήρωση, ή None.
        still: το tag είναι ακίνητο -> δεν ολοκληρώνουμε την επιτάχυνση (μόνο θόρυβος θα ήταν).
        acc_noise: θόρυβος κίνησης όταν δεν ολοκληρώνουμε επιτάχυνση (προεπιλογή: χωρίς IMU).
        Τρεις περιπτώσεις: ακίνητο / χωρίς επιτάχυνση (σταθερή ταχύτητα, πριν βρεθεί η γωνία)
        / πλήρης χρήση του IMU (γωνία psi γνωστή). Στο τέλος μεγαλώνει η αβεβαιότητα P."""
        if dt <= 0:
            return
        I3 = np.eye(3)
        F = np.eye(10)  #Ο F περιγράφει πώς ένα μικρό σφάλμα σε κάθε μέγεθος περνάει στα υπόλοιπα μετά από dt.
        F[0:3, 3:6] = dt * I3
        G = np.vstack([0.5 * dt * dt * I3, dt * I3])
        Q = np.zeros((10, 10))

        if still:
            self.x[0:3] += self.x[3:6] * dt
            Q[0:6, 0:6] = G @ G.T * STILL_ACC_NOISE_CM_S2**2
        elif a_level is None:
            # Σταθερή ταχύτητα με θόρυβο κίνησης (από το IMU ή, χωρίς IMU, σταθερό).
            # Κατακόρυφα ο άνθρωπος/αντικείμενο κινείται πολύ λιγότερο -> μικρότερος θόρυβος στο z,
            # ώστε τα "πηδήματα" του UWB στο z  να μην περνάνε στη θέση.
            self.x[0:3] += self.x[3:6] * dt
            sigma_a = acc_noise if acc_noise is not None else NO_IMU_ACC_NOISE_CM_S2
            sig = np.array([sigma_a, sigma_a, min(sigma_a, VERTICAL_ACC_NOISE_MAX_CM_S2)])
            g = np.array([0.5 * dt * dt, dt])
            for i in range(3):
                Q[np.ix_([i, i + 3], [i, i + 3])] = np.outer(g, g) * sig[i]**2
        else:                   #πλήρης χρήση IMU
            psi = self.x[9]
            c, s = math.cos(psi), math.sin(psi)
            ax, ay, az = a_level
            a_room = np.array([c * ax - s * ay, s * ax + c * ay, az])
            da_dpsi = np.array([-s * ax - c * ay, c * ax - s * ay, 0.0])
            a = a_room - self.x[6:9]

            self.x[0:3] += self.x[3:6] * dt + 0.5 * a * dt * dt
            self.x[3:6] += a * dt

            F[0:3, 6:9] = -0.5 * dt * dt * I3
            F[3:6, 6:9] = -dt * I3
            F[0:3, 9] = 0.5 * dt * dt * da_dpsi
            F[3:6, 9] = dt * da_dpsi
            g = np.array([0.5 * dt * dt, dt])
            for i, sa in ((0, ACC_NOISE_CM_S2), (1, ACC_NOISE_CM_S2), (2, ACC_NOISE_Z_CM_S2)):
                Q[np.ix_([i, i + 3], [i, i + 3])] = np.outer(g, g) * sa**2

        Q[6:9, 6:9] = I3 * BIAS_RW_CM_S2**2 * dt
        Q[9, 9] = math.radians(HEADING_RW_DEG)**2 * dt
        self.P = F @ self.P @ F.T + Q
        self.x[9] = wrap_angle(self.x[9])

    def _linear_update(self, H, y, R):
        """Κοινό βήμα Kalman για γραμμικές μετρήσεις (θέση, ταχύτητα 0, bias).
        H: ποια μεγέθη της κατάστασης "βλέπει" η μέτρηση, y: μέτρηση - πρόβλεψη, R: θόρυβος μέτρησης."""
        S = H @ self.P @ H.T + R                # αναμενόμενη διασπορά της innovation
        K = self.P @ H.T @ np.linalg.inv(S)     # κέρδος Kalman
        self.x += K @ y                         # διόρθωση (y = μέτρηση − πρόβλεψη)
        self.x[9] = wrap_angle(self.x[9])
        I_KH = np.eye(10) - K @ H
        self.P = I_KH @ self.P @ I_KH.T + K @ R @ K.T       # νέα αβεβαιότητα (μορφή Joseph)

    def update_zero_velocity(self, sigma):
        """ZUPT: το tag είναι ακίνητο -> ταχύτητα = 0."""
        H = np.zeros((3, 10))
        H[:, 3:6] = np.eye(3)
        self._linear_update(H, -self.x[3:6], np.eye(3) * sigma**2)

    def update_position(self, pos, sigma):
        """Μέτρηση θέσης (x, y, z) από τις median αποστάσεις."""
        H = np.zeros((3, 10))
        H[:, 0:3] = np.eye(3)
        sig = np.broadcast_to(np.asarray(sigma, float), (3,))   # ένα sigma ή [sx, sy, sz]
        self._linear_update(H, np.asarray(pos, float) - self.x[0:3], np.diag(sig**2))

    def update_accel_bias(self, a_level, sigma):
        """Ακίνητο: ό,τι επιτάχυνση μετράει το IMU είναι σφάλμα (bias) -> το μαθαίνουμε.
        Καλείται μόνο όταν η γωνία psi είναι γνωστή (η επιτάχυνση στρέφεται στο δωμάτιο)."""
        H = np.zeros((3, 10))
        H[:, 6:9] = np.eye(3)
        y = self.room_accel(a_level) - self.x[6:9]
        self._linear_update(H, y, np.eye(3) * sigma**2)

    def update_range(self, anchor, z, sigma, long_factor=1.0, z_gain=1.0):
        """Μία raw απόσταση z (cm) από την άγκυρα anchor (θέση [x, y, z]) με θόρυβο sigma.
        Επιστρέφει (δεκτή ή όχι, NIS). Απορρίπτεται αν NIS > NIS_GATE (πολύ μακριά από την πρόβλεψη).
        z_gain < 1: το z διορθώνεται λιγότερο (βλ. Z_UWB_GAIN_MOVING).
        long_factor: οι ανακλάσεις κάνουν τις αποστάσεις μόνο ΜΕΓΑΛΥΤΕΡΕΣ. Μια απόσταση αρκετά
        μεγαλύτερη από την αναμενόμενη μετράει long_factor φορές λιγότερο (σε sigma)."""
        diff = self.x[0:3] - anchor
        r = float(np.linalg.norm(diff))
        if r < 1e-6:
            return False, float("inf")
        H = np.zeros((1, 10))
        H[0, 0:3] = diff / r
        y = z - r
        hph = (H @ self.P @ H.T).item()
        S = hph + sigma**2
        if long_factor > 1.0 and y > RAW_LONG_K * math.sqrt(S):
            sigma *= long_factor
            S = hph + sigma**2
        nis = y * y / S
        if nis > NIS_GATE:
            return False, nis
        K = (self.P @ H.T) / S
        if z_gain < 1.0:
            # το z (η "αδύναμη" κατεύθυνση του UWB) διορθώνεται λιγότερο: το κρατάει το IMU
            # (η μορφή Joseph παρακάτω μένει σωστή για οποιοδήποτε K)
            K[[2, 5, 8], 0] *= z_gain
        self.x += (K * y).ravel()
        self.x[9] = wrap_angle(self.x[9])
        I_KH = np.eye(10) - K @ H
        self.P = I_KH @ self.P @ I_KH.T + (K @ K.T) * sigma**2
        return True, nis


def _solve_from(start, A, d, sw, lb, ub):
    """Ένα least squares από την αρχική θέση start μέσα στα όρια lb..ub.
    A: θέσεις αγκυρών, d: αποστάσεις, sw: sqrt τα βάρη. Επιστρέφει την θέση και το αθροισμα των τετραγωνων."""
    res = least_squares(lambda p: (np.linalg.norm(A - p, axis=1) - d) * sw,
                        np.clip(start, lb, ub), bounds=(lb, ub))
    return res.x, float(np.sum(res.fun**2))


def solve_position(ranges, anchors, env, weights=None, x0=None, allow_global=True):
    """Θέση από μία απόσταση ανά άγκυρα.
    Όταν οι άγκυρες είναι σχεδόν σε ένα επίπεδο υπάρχει και δεύτερη λύση στην
    άλλη πλευρά. Γι' αυτό z μέσα στο TAG_Z_MIN/MAX_CM και, αν δεν
    δοθεί καλή αρχική θέση x0, δοκιμάζονται πολλές αρχικές θέσεις και κρατιέται η καλύτερη.
    Επιστρέφει θέση και το  rms των υπολοίπων σε cm."""
    ids = list(ranges)
    A = np.array([anchors[i] for i in ids], float)
    d = np.array([ranges[i] for i in ids], float)
    w = np.ones(len(ids)) if weights is None else np.array([weights[i] for i in ids], float)
    sw = np.sqrt(w / w.mean())
    lb = [-50, -50, TAG_Z_MIN_CM]
    ub = [env["width"] + 50, env["height"] + 50, min(TAG_Z_MAX_CM, env["depth"] + 50)]

    def rms_of(p):
        r = np.linalg.norm(A - p, axis=1) - d
        return float(np.sqrt(np.sum(w * r**2) / np.sum(w)))

    def at_bound(p):
        # λύση κολλημένη στο όριο ύψους = η πραγματική λύση των αποστάσεων είναι έξω από τον χώρο
        # (π.χ. η λάθος, ψηλή λύση όταν μια άγκυρα έχει εμπόδιο) -> ύποπτη
        return p[2] >= ub[2] - 1.0 or p[2] <= lb[2] + 1.0

    best = None
    if x0 is not None:
        # x0: μία αρχική θέση ή λίστα από αρχικές θέσεις (κρατιέται η καλύτερη)
        x0s = [x0] if np.ndim(x0) == 1 else x0
        for st in x0s:
            if st is None:
                continue
            cand = _solve_from(np.asarray(st, float), A, d, sw, lb, ub)
            if best is None or cand[1] < best[1] - 1e-6:
                best = cand
        if best is not None and ((rms_of(best[0]) <= GLOBAL_RETRY_RMS_CM and not at_bound(best[0]))
                                 or not allow_global):
            return best[0], rms_of(best[0])
    starts = [np.array([fx * env["width"], fy * env["height"], lb[2] + fz * (ub[2] - lb[2])], float)
              for fx in (0.25, 0.5, 0.75) for fy in (0.25, 0.75) for fz in (0.1, 0.4, 0.7, 0.95)]
    if len(ids) >= 4:
        # γραμμική (κλειστή) λύση ως επιπλέον αρχή: δεν έχει τοπικά ελάχιστα
        M = 2.0 * (A[1:] - A[0])
        b = (d[0]**2 - d[1:]**2) + np.sum(A[1:]**2, axis=1) - np.sum(A[0]**2)
        starts.insert(0, np.linalg.lstsq(M, b, rcond=None)[0])
    cands = [best] if best is not None else []
    cands += [_solve_from(st, A, d, sw, lb, ub) for st in starts]
    best = min(cands, key=lambda c: c[1])
    if at_bound(best[0]):
        # προτίμησε λύση μέσα στον χώρο, αν ταιριάζει λογικά καλά
        inner = [c for c in cands if not at_bound(c[0]) and rms_of(c[0]) <= INNER_SOLUTION_MAX_RMS_CM]
        if inner:
            best = min(inner, key=lambda c: c[1])
    return best[0], rms_of(best[0])


class TimeUnwrapper:
    """micros() του tag uint32, μηδενίζει κάθε ~71 λεπτά, συνεχής χρόνος σε s.
    Δέχεται και πακέτα εκτός σειράς. Αν το tag κάνει reboot, το micros() ξεκινά πάλι από ~0:
    ο χρόνος συνεχίζει 2 s μετά το τελευταίο πακέτο (κενό > MAX_GAP_S -> νέα αρχικοποίηση)."""
    def __init__(self):
        self.ref_us = None
        self.ref_s = 0.0
        self.restarted = False     # έγινε reboot του tag (το διαβάζει το Fusion._reset)
#Αν το t είναι παλαιότερο από εκεί που έχει φτάσει ήδη το φίλτρο, πετιέται («late»)
    def __call__(self, t_us):
        """micros() -> s από το πρώτο πακέτο. delta = διαφορά από το νεότερο πακέτο ως τώρα,
        σωστή και όταν το micros() "γύρισε" από 0xFFFFFFFF σε 0 (αριθμητική mod 2^32)."""
        t_us = int(t_us) & 0xFFFFFFFF
        if self.ref_us is None:
            self.ref_us = t_us
            return 0.0
        delta = ((t_us - self.ref_us + 0x80000000) & 0xFFFFFFFF) - 0x80000000
        if delta < -REBOOT_JUMP_S * 1e6:
            # πολύ πιο παλιό από ότι έχει ήδη έρθει: δεν είναι πακέτο που άργησε, είναι reboot.
            # Χωρίς αυτό όλα τα νέα πακέτα θα πετιόντουσαν ως late για όσο ήταν αναμμένο το tag.
            self.ref_us, self.ref_s = t_us, self.ref_s + 2.0
            print("[FUSION] Tag restarted (its clock went back) - starting again")
            self.restarted = True
            return self.ref_s
        t = self.ref_s + delta / 1e6
        if delta > 0:
            self.ref_us, self.ref_s = t_us, t
        return t


class HeadingAcquirer:
    """Κλαση που βρισκει  τη γωνία  ανάμεσα στο οριζόντιο σύστημα του
    BNO055 και στο δωμάτιο από την κίνηση
    Σε ένα παράθυρο 1.5 s κίνησης συγκρίνει τη διαδρομή του UWB με τη διπλή ολοκλήρωση της
    επιτάχυνσης του IMU  p(t) = p0 + v0*t + b*t^2/2 + R(psi) * M * D(t)
    όπου D = διπλό ολοκλήρωμα της επιτάχυνσης με μηδενική αρχική ταχύτητα, R = στροφή κατά psi,
    M = καθρέφτισμα ή όχι, b = σφάλμα της επιτάχυνσης. Για δεδομένο M το πρόβλημα είναι
    ΓΡΑΜΜΙΚΟ ως προς (p0, v0, b, cos psi, sin psi) και λύνεται αμέσως. Δοκιμάζονται και μικρές
    καθυστερήσεις της θέσης. Όταν HEADING_AGREE_N παράθυρα συμφωνούν, η γωνία δίνεται στο φίλτρο."""

    def __init__(self):
        self.imu = deque()      # (t, ax, ay) στο οριζόντιο σύστημα του BNO055, cm/s^2
        self.pos = deque()      # (t, x, y) του φίλτρου
        self.results = []       # (psi, mirror, b_xy, quality)
        self.last_try = None
        self.last_pos_t = None

    def reset(self):
        """Ξεχνάει τις υποψήφιες γωνίες (π.χ. όταν η γωνία χάθηκε)."""
        self.results.clear()

    def add_imu(self, t, a_xy):
        """Κρατάει την οριζόντια επιτάχυνση των τελευταίων 3.5 s."""
        self.imu.append((t, float(a_xy[0]), float(a_xy[1])))
        while self.imu and self.imu[0][0] < t - HEADING_WINDOW_S - 0.5:
            self.imu.popleft()

    def add_pos(self, t, xy):
        """Κρατάει τη θέση x, y του φίλτρου το πολύ 25 φορες ανα s των τελευταίων ~3.5 s."""
        if self.last_pos_t is not None and t - self.last_pos_t < 0.04:
            return
        self.last_pos_t = t
        self.pos.append((t, float(xy[0]), float(xy[1])))
        while self.pos and self.pos[0][0] < t - HEADING_WINDOW_S - 0.5:
            self.pos.popleft()

    def _fit_window(self):
        """παράθυρο HEADING_WINDOW_S opoy δοκιμάζει κάθε καθυστέρηση και καθρέφτισμα και κρατάει
        την καλύτερη προσαρμογή. Επιστρέφει rms, psi, mirror, scale, b_xy, excite ή None αν
        λείπουν δεδομένα ή η κίνηση είναι πολύ λίγη."""
        P = np.array(self.pos)
        I = np.array(self.imu)
        t1 = P[-1, 0]
        t0 = t1 - HEADING_WINDOW_S
        P = P[P[:, 0] >= t0]
        I = I[I[:, 0] >= t0 - 0.3]
        if len(P) < 20 or len(I) < 50 or I[0, 0] > t0 - 0.25:
            return None
        # διπλή ολοκλήρωση της επιτάχυνσης 
        ti = I[:, 0]
        dt = np.diff(ti)
        V = np.vstack([np.zeros(2), np.cumsum(0.5 * (I[1:, 1:3] + I[:-1, 1:3]) * dt[:, None], axis=0)])
        D = np.vstack([np.zeros(2), np.cumsum(0.5 * (V[1:] + V[:-1]) * dt[:, None], axis=0)])
        best = None
        for lag in HEADING_LAGS_S:
            tq = P[:, 0] - lag
            if tq[0] < ti[0]:
                continue
            Dx = np.interp(tq, ti, D[:, 0])
            Dy = np.interp(tq, ti, D[:, 1])
            tau = P[:, 0] - P[0, 0]
            poly = np.vstack([np.ones_like(tau), tau, 0.5 * tau**2]).T
            # πόση πληροφορία έχει η επιτάχυνση πέρα από ό,τι εξηγεί ένα πολυώνυμο 
            proj = poly @ np.linalg.lstsq(poly, np.vstack([Dx, Dy]).T, rcond=None)[0]
            excite = float(np.sqrt(np.mean((np.vstack([Dx, Dy]).T - proj) ** 2)))
            if excite < HEADING_MIN_EXCITATION_CM:
                return None
            for mirror in (False, True):
                ex, ey = Dx, (-Dy if mirror else Dy)
                n = len(tau)
                Z = np.zeros((2 * n, 8))
                Z[:n, 0:3] = poly
                Z[n:, 3:6] = poly
                Z[:n, 6], Z[:n, 7] = ex, -ey
                Z[n:, 6], Z[n:, 7] = ey, ex
                obs = np.concatenate([P[:, 1], P[:, 2]])
                # το bias της επιτάχυνσης είναι μικρό (λίγα cm/s^2): "ήπια" προτίμηση για b ~ 0,
                # αλλιώς ο όρος b*t^2/2 εξηγεί σχεδόν τα πάντα σε αργές κινήσεις
                lam = math.sqrt(n) * 3.0 / HEADING_BIAS_PRIOR_CM_S2
                Zp = np.zeros((2, 8))
                Zp[0, 2] = Zp[1, 5] = lam
                u, *_ = np.linalg.lstsq(np.vstack([Z, Zp]), np.concatenate([obs, np.zeros(2)]), rcond=None)
                rms = float(np.sqrt(np.mean((Z @ u - obs) ** 2)))
                scale = math.hypot(u[6], u[7])
                if best is None or rms < best[0]:
                    best = (rms, math.atan2(u[7], u[6]), mirror, scale, np.array([u[2], u[5]]), excite)
        return best

    def step(self, t):
        """Καλείται συχνά. Επιστρέφει (psi, sigma_psi, mirror, b_xy) όταν η γωνία βρεθεί, αλλιώς None."""
        if self.last_try is not None and t - self.last_try < HEADING_TRY_PERIOD_S:
            return None
        self.last_try = t
        if len(self.pos) < 20 or len(self.imu) < 50:
            return None
        fit = self._fit_window()
        if fit is None:
            return None
        rms, psi, mirror, scale, b, excite = fit
        if rms > HEADING_MAX_RESID_CM or not (0.7 <= scale <= 1.4) or np.linalg.norm(b) > 60.0:
            return None
        if self.results and t - self.results[-1][3] < HEADING_AGREE_SPACING_S:
            # παράθυρα 0.5 s μετά το προηγούμενο έχουν σχεδόν τα ίδια δεδομένα: η συμφωνίατους
            # δεν λέει τίποτα. Κρατάμε μόνο παράθυρα που απέχουν αρκετά.
            return None
        self.results.append((psi, mirror, b, t))
        self.results = [r for r in self.results if t - r[3] < 30.0][-8:]
        same = [r for r in self.results if r[1] == mirror]
        if len(same) < HEADING_AGREE_N:
            return None
        angs = np.array([r[0] for r in same[-HEADING_AGREE_N:]])
        mean = math.atan2(np.mean(np.sin(angs)), np.mean(np.cos(angs)))
        spread = np.degrees(np.abs([wrap_angle(a - mean) for a in angs])).max()
        if spread > HEADING_AGREE_DEG:
            return None
        sigma = math.radians(max(3.0, spread))
        b_mean = np.mean([r[2] for r in same[-HEADING_AGREE_N:]], axis=0)
        self.results.clear()
        return mean, sigma, mirror, b_mean

#ΝΗΜΑ 2
class Fusion:
    """Δέχεται γεγονότα (IMU/UWB), τα βάζει σε χρονική σειρά και τρέχει το EKF."""
    def __init__(self):
        self.anchors = {k: np.array(v, float) for k, v in ANCHOR_COORDS.items()}
        self.lock = threading.Lock()
        self.queue = []          # heap: (t, seq, kind, payload)
        self.seq = 0
        self.unwrap = TimeUnwrapper()
        self.newest_t = None
        self.ekf = None
        self.t_filter = None
        self.last_imu = None     # (t, a_level)
        self.latest_median = {}  # anchor φιλτραρισμένη απόσταση 
        self.rejects_in_row = 0
        self.imu_cal = None
        self.stats = {"imu": 0, "uwb": 0, "rej": 0, "resets": 0, "late": 0}
        # ανίχνευση ακινησίας
        self.motion_window = deque()   # (t, επιτάχυνση αισθητήρα m/s^2, quaternion)
        self.acc_baseline = None       # αργός μέσος όρος της επιτάχυνσης (σταθερή μετατόπιση)
        self.last_imu_t = None
        self.still = False
        self.calm_since = None
        self.motion_level = 0.0        # πόσο έντονη είναι η κίνηση τώρα (m/s^2, ανεξάρτητο κατεύθυνσης)
        self.still_metrics = {}        # για το --imu-check
        self.imu_bad = {"tag": 0, "pc": 0}
        # αυτόματο βάρος ανά άγκυρα: πρόσφατες αποκλίσεις (μέτρηση - πρόβλεψη)
        self.innov = {a: deque(maxlen=80) for a in self.anchors}
        self.last_uwb_t = None
        self.uwb_dt = 1.0 / 140.0      # εκτίμηση του χρόνου ανάμεσα σε μετρήσεις UWB
        self.last_pos_update_t = None
        self.median_pos_sigma = None   # για την οθόνη / κονσόλα
        self.ref_pos = None            # τελευταία median θέση
        self.pos_disagree = 0
        self.nlos_until = {}           # anchor -> μέχρι πότε θεωρείται η median απόστασή της χαλασμένη
        self.latest_raw = {}           # anchor -> τελευταία raw απόσταση (διορθωμένη)
        self.lag_cm = 0.0              # πόσο μένει πίσω το median (raw - median), δείχνει κίνηση
        # χρήση της κατεύθυνσης της επιτάχυνσης
        self.heading = HeadingAcquirer()
        self.dir_active = False        # γνωστή γωνία IMU <-> δωμάτιο
        self.mirror = False
        self.health = deque(maxlen=HEADING_HEALTH_COUNT)
        self.raw_health = deque(maxlen=HEADING_HEALTH_RAW_N)
        self.suspended = None          # τελευταία γωνία όταν χάθηκε 
        self.activated_t = None        # πότε ενεργοποιήθηκε η κατεύθυνση 
        self.activated_psi = None      # η γωνία τη στιγμή της ενεργοποίησης
        self.gray_prev = None          # τελευταία γκρι θέση 
        self.medians_since = None      # από πότε έρχονται median και από τις 4 άγκυρες
        self.last_alt_t = None         # έλεγχος της άλλης λύσης
        self.alt_votes = 0
        self.last_gray_t = None
        self.gray_rms = 0.0
        self.last_global_t = {}

    # ---------- είσοδος από το δίκτυο ----------
    def push(self, t_us, kind, payload):
        """Νήμα δικτύου: ένα γεγονός ("imu" ή "uwb") μπαίνει στην ουρά με τον χρόνο του tag.
        Δεν επεξεργάζεται τίποτα εδώ, το κάνει το process_ready στο νήμα του φίλτρου."""
        with self.lock:
            t = self.unwrap(t_us)  #τα μικροδευτερόλεπτα του tag γίνονται δευτερόλεπτα
            if self.t_filter is not None and t < self.t_filter:
                self.stats["late"] += 1          # ήρθε πολύ αργά, το φίλτρο έχει προχωρήσει
                return
            heapq.heappush(self.queue, (t, self.seq, kind, payload))  #το δείγμα μπαίνει στην ουρά. Η heapq κρατάει πάντα το παλαιότερο δείγμα πρώτο.
            self.seq += 1
            self.newest_t = t if self.newest_t is None else max(self.newest_t, t)

    def set_medians(self, med):
        """Οι median αποστάσεις του firmware όπως ήρθαν στο τελευταίο πακέτο UWB."""
        with self.lock:
            self.latest_median = med

    # ---------- επεξεργασία ----------
    def process_ready(self, flush=False):  #καλειτε απο το νημα 2 και τσεκαρει αν εχει γινει η επεξεργασια απο το νημα 1 
        """Επεξεργάζεται με χρονική σειρά τα γεγονότα που είναι παλαιότερα από το νεότερο κατά
        REORDER_DELAY_S 
        flush=True: όλα"""
        with self.lock:
            while self.queue and (flush or self.queue[0][0] <= self.newest_t - REORDER_DELAY_S):
                t, _, kind, payload = heapq.heappop(self.queue)
                self._process(t, kind, payload)

    @staticmethod
    def _quat_angle_deg(q1, q2):
        """Γωνία περιστροφής  ανάμεσα σε δύο quaternion."""
        dot = abs(sum(a * b for a, b in zip(q1, q2)))
        dot /= (math.sqrt(sum(a * a for a in q1)) * math.sqrt(sum(b * b for b in q2))) or 1.0
        return math.degrees(2 * math.acos(min(1.0, dot)))

    def _update_stillness(self, t, q, acc):
        """Ακίνητο = η επιτάχυνση σχεδόν δεν μεταβάλλεται ΚΑΙ δεν γυρίζει, για STILL_WINDOW_S.
        Μόλις φανεί κίνηση, το tag θεωρείται αμέσως "σε κίνηση"."""
        a = np.asarray(acc, float)
        if self.acc_baseline is None:
            self.acc_baseline = a.copy()
        elif self.last_imu_t is not None and t > self.last_imu_t:
            alpha = min(1.0, (t - self.last_imu_t) / ACC_BASELINE_TAU_S)
            self.acc_baseline += alpha * (a - self.acc_baseline)
        self.last_imu_t = t

        self.motion_window.append((t, a, q))
        while self.motion_window and self.motion_window[0][0] < t - STILL_WINDOW_S:
            self.motion_window.popleft()
        if len(self.motion_window) < 5:
            return

        accs = np.array([w[1] for w in self.motion_window])
        mean = accs.mean(axis=0)
        span = self.motion_window[-1][0] - self.motion_window[0][0]
        rot_rate = self._quat_angle_deg(self.motion_window[0][2], q) / span if span > 0 else 0.0
        m = {"acc_std": float(accs.std(axis=0).max()),      #τυπική απόκλιση στο παράθυρο των 0,5 s
             "acc_dev": float(np.abs(accs - mean).max()),   #η μεγαλύτερη απόσταση ενός δείγματος από τον μέσο όρο
             "acc_mean_shift": float(np.linalg.norm(mean - self.acc_baseline)),     
             "rot_dps": float(rot_rate)}                    #γωνία ανάμεσα στο πρώτο και το τελευταίο quaternion του παραθύρου, διά τη διάρκεια
        self.still_metrics = m
        self.motion_level = float(np.linalg.norm(accs - self.acc_baseline, axis=1).max())
        k = STILL_THRESHOLD_SCALE
        calm = (m["acc_std"] < k * STILL_ACC_STD_MS2 and m["acc_dev"] < k * STILL_ACC_DEV_MS2
                and m["acc_mean_shift"] < k * STILL_ACC_MEAN_MS2 and m["rot_dps"] < k * STILL_GYRO_DPS)
        if not calm:
            self.calm_since = None
            self.still = False
        else:
            if self.calm_since is None:
                self.calm_since = t
            self.still = (t - self.calm_since) >= STILL_WINDOW_S

    def _process(self, t, kind, payload):
        """Ένα γεγονός στο φίλτρο σε χρονικη σειρα .
        IMU: ακινησία, πρόβλεψη ως τη στιγμή t ZUPT και bias όταν είναι ακίνητο.
        UWB:  αρχικοποίηση/reset πρόβλεψ  ενημέρωση με την απόσταση και τη median θέση,
        όρια ύψους και αναζήτηση της γωνίας IMU αναλογος τις ρυθμισεις του δωματιου."""
        if self.ekf is not None and t - self.t_filter > MAX_GAP_S:
            self._reset("no data for too long")
        if kind == "imu": #πακετο IMU 
            self.stats["imu"] += 1
            q, acc = payload
            self._update_stillness(t, q, acc)  #τσεκαρε την ακινισια
            a_level = imu_to_level_frame(q, acc) #μεσα καλεί την quat_to_matrix και επιστρέφει την επιτάχυνση με τον z κατακόρυφο,
            if not self.dir_active:
                self.heading.add_imu(t, a_level)  #ψαχνουμε γωνια του IMU 
            if self.ekf is not None: # τσεκαρε αν υπαρχει το καλμαν 
                self._predict_to(t) # Υπολογίζει dt = t − self.t_filter, δηλαδή πόσος χρόνος πέρασε από το προηγούμενο γεγονός.
                if self.still:
                    self.ekf.update_zero_velocity(ZUPT_SIGMA_CM_S)
                    if self.dir_active:
                        # ακίνητο: ό,τι επιτάχυνση δείχνει το IMU είναι σφάλμα -> το μαθαίνουμε
                        self.ekf.update_accel_bias(apply_mirror(a_level, self.mirror), 5.0)
            self.last_imu = (t, a_level)
            return

        # kind == "uwb"
        anchor_id, d_raw, nlos_db = payload
        if anchor_id not in self.anchors:
            return
        self.stats["uwb"] += 1
        z = correct_range(anchor_id, d_raw) #Διορθώνει τη σταθερή απόκλιση της άγκυρας
        self.latest_raw[anchor_id] = z
        self._update_gray(t)

        if self.ekf is None:
            self._try_init(t)
            return

        self._predict_to(t)

        if nlos_db is not None and nlos_db > LOS_BAD_DB:
            # το median 30 δειγμάτων του firmware κραταει το εμπόδιο για λίγο ακόμα
            self.nlos_until[anchor_id] = t + NLOS_MEMORY_S
        los_factor = self._los_factor(nlos_db)

        # ρυθμός μετρήσεων UWB για τον κινούμενο μέσο όρο όταν είναι ακίνητο
        if self.last_uwb_t is not None and t > self.last_uwb_t:
            self.uwb_dt = 0.95 * self.uwb_dt + 0.05 * (t - self.last_uwb_t)
        self.last_uwb_t = t

        self._uwb_first_range(t, anchor_id, z, los_factor)
        if self.ekf is not None:
            # ορια του Ζ για το tag --> TAG_Z_MAX_CM
            e = self.ekf
            if e.x[2] > TAG_Z_MAX_CM or e.x[2] < TAG_Z_MIN_CM:
                e.x[2] = min(max(e.x[2], TAG_Z_MIN_CM), TAG_Z_MAX_CM)
                e.x[5] = 0.0
        if self.ekf is not None and not self.dir_active:
            self.heading.add_pos(t, self.ekf.x[0:2])
            found = self.heading.step(t)
            if found is not None:
                self.suspended = None
                self._activate_direction(*found)
            elif (self.suspended is not None and t - self.suspended["t"] >= HEADING_RESUME_S
                  and self.suspended["tries"] < HEADING_RESUME_TRIES):
                # Η γωνία είχε χαθεί
                # Η γωνία του BNO055 δεν αλλάζει απότομα οπότε ξαναδοκιμάζουμε την ίδια. Αν χαθεί
                # ξανά αρκετές φορές, ψάχνουμε από την αρχή.
                sp = self.suspended
                sp["tries"] += 1
                self._activate_direction(sp["psi"], math.radians(10.0), sp["mirror"], np.zeros(2), resumed=True)

    def _activate_direction(self, psi, sigma, mirror, b_xy, resumed=False):
        """Η γωνία IMU <-> και χωρου βρέθηκ από εδώ και πέρα ολοκληρώνεται όλη η επιτάχυνση."""
        e = self.ekf
        e.x[9] = psi
        e.P[9, :] = 0.0
        e.P[:, 9] = 0.0
        e.P[9, 9] = sigma**2
        # το b του HeadingAcquirer είναι ό,τι επιτάχυνση ΛΕΙΠΕΙ από το IMU (αληθινή = IMU + b),
        # ενώ το φίλτρο αφαιρεί το bias (αληθινή = IMU - bias) -> bias = -b
        e.x[6:8] = -b_xy
        for i in (6, 7):
            e.P[i, :] = 0.0
            e.P[:, i] = 0.0
            e.P[i, i] = 10.0**2
        self.mirror = mirror
        self.dir_active = True
        self.health.clear()
        self.raw_health.clear()
        self.activated_t = self.t_filter
        self.activated_psi = psi
        if resumed:
            self.stats["heading_resumed"] = self.stats.get("heading_resumed", 0) + 1
            print(f"[IMU] Heading resumed: {math.degrees(psi):.1f} deg")
            return
        self.stats["heading_found"] = self.stats.get("heading_found", 0) + 1
        print(f"[IMU] Heading found: {math.degrees(psi):.1f} deg ±{math.degrees(sigma):.0f}"
              f"{' (mirrored room axes)' if mirror else ''} - using full IMU acceleration")

    def _z_trust_imu(self):
        """Περισσότερη εμπιστοσύνη στο IMU για το z μόνο όταν η κατεύθυνση είναι ενεργή και σταθερή
        για λίγο."""
        return (self.dir_active and self.t_filter is not None and self.activated_t is not None
                and self.t_filter - self.activated_t >= Z_TRUST_AFTER_S)
    
    def _deactivate_direction(self, reason):
        """Η γωνία IMU <-> δωμάτιο θεωρείται λάθος: τέλος η πλήρης χρήση του IMU η θέση ξεκινά ξανά
        από τη γκρι και η γωνία κρατιέται στο self.suspended για επανάληψη με τα δεδομενα. Γίνεται όταν:
        raw_health: μέσος όρος πάνω από 5 στις 60 τελευταίες μετρήσεις.
        health: μέσος όρος πάνω από 8 στις 20 τελευταίες median ενημερώσεις.
        Το ψ απομακρύνθηκε πάνω από 20° από το activated_psi."""
        e = self.ekf
        if e is not None:
            tries = self.suspended["tries"] if self.suspended else 0
            # αν χάθηκε αμέσως μετά από επανάληψη, μετράει ως αποτυχημένη προσπάθεια
            if self.suspended is None or self.activated_t is None or self.t_filter - self.activated_t > 10.0:
                tries = 0
            self.suspended = {"t": self.t_filter, "psi": float(e.x[9]), "mirror": self.mirror, "tries": tries}
        self.dir_active = False
        self.heading.reset()
        self.health.clear()
        self.raw_health.clear()
        e = self.ekf
        if e is not None:
            # η λάθος επιτάχυνση έχει χαλάσει ταχύτητα και θέση, ξεκίνα από τη θέση του UWB
            if self.gray_prev is not None:
                e.x[0:3] = self.gray_prev
            e.x[3:6] = 0.0
            e.x[6:8] = 0.0
            for i in range(9):
                e.P[i, :] = 0.0
                e.P[:, i] = 0.0
            for i, v in ((0, 20.0), (1, 20.0), (2, 20.0), (3, 60.0), (4, 60.0), (5, 60.0), (6, 30.0), (7, 30.0), (8, 30.0)):
                e.P[i, i] = v**2
        self.stats["heading_lost"] = self.stats.get("heading_lost", 0) + 1
        print(f"[IMU] Heading lost ({reason}) - will retry the same angle and keep searching")

    # ---------- βοηθητικά για τις άγκυρες ----------
    @staticmethod
    def _los_factor(nlos_db):
        """Καθαρή ευθεία διαδρομή -> 1, εμπόδιο -> σταδιακά έως NLOS_SIGMA_FACTOR."""
        if nlos_db is None:
            return 1.0
        frac = min(1.0, max(0.0, (nlos_db - LOS_GOOD_DB) / (LOS_BAD_DB - LOS_GOOD_DB)))
        return 1.0 + (NLOS_SIGMA_FACTOR - 1.0) * frac

    def _anchor_sigma(self, a):
        """Θόρυβος της άγκυρας από τις πρόσφατες αποκλίσεις της. υπολογίζει δυναμικά τον θόρυβο 
        της μέτρησης για μια συγκεκριμένη άγκυρα a, επιτρέποντας στο Extended Kalman Filter  να προσαρμόζει
        σε πραγματικό χρόνο το πόσο την εμπιστεύεται. """
        hist = self.innov[a] # δες το ιστορικο των αποκλισεων για την κεραια 
        if len(hist) >= 20:
            return float(np.clip(1.4826 * np.median(hist), RANGE_SIGMA_MIN_CM, RANGE_SIGMA_MAX_CM))
        return RANGE_SIGMA_CM

    def _count_reject(self, ok):
        """Μετράει τις συνεχόμενες απορριφθείσες raw αποστάσεις: στις REJECT_REANCHOR_COUNT
        ανοίγει η αβεβαιότητα της θέσης, πάνω από MAX_CONSECUTIVE_REJECTS γίνεται reset."""
        if ok:
            self.rejects_in_row = 0
        else:
            self.stats["rej"] += 1
            self.rejects_in_row += 1
            if self.rejects_in_row == REJECT_REANCHOR_COUNT and self.ekf is not None:
                # οι αποστάσεις διαφωνούν συνεχώς με τη θέση: το φίλτρο "ξέφυγε" -> άνοιξε την
                # αβεβαιότητα ώστε να ξαναπιάσει τις μετρήσεις (πριν φτάσει σε πλήρη reset)
                self._reanchor(STILL_REANCHOR_SIGMA_CM * 2)
            if self.rejects_in_row > MAX_CONSECUTIVE_REJECTS:
                self._reset("too many rejected ranges")

    # ---------- η median θέση οδηγεί ----------
    def _uwb_first_range(self, t, anchor_id, z, los_factor):
        """Μία raw απόσταση  από την άγκυρα anchor_id.
        Ακίνητο: μόνο μαθαίνει τον θόρυβο της άγκυρας. Κίνηση: μπαίνει στο φίλτρο και ελέγχεται
        η υγεία της γωνίας. Μετά, σε κάθε περίπτωση, η median θέση (το πολύ 10 φορές/s)."""
        anchor = self.anchors[anchor_id]
        if self.still and self.ref_pos is not None:
            # Ακίνητο: μάθε τον θόρυβο της άγκυρας γύρω από τη σταθερή  θέση. Δεν
            # μετράμε ενώ κινείται, γιατί τότε η καθυστέρηση θα έμοιαζε με θόρυβο.
            predicted = float(np.linalg.norm(self.ref_pos - anchor))
            self.innov[anchor_id].append(min(abs(z - predicted), 3 * RANGE_SIGMA_MAX_CM))
        if not self.still:
            # Σε κίνηση οι γρήγορες raw αποστάσεις βοηθούν .
            # Ακίνητο: μόνο το median που αγνοεί τις ουρές των ανακλάσεων.
            sigma = self._anchor_sigma(anchor_id) * los_factor * RAW_RANGE_SIGMA_FACTOR
            ok, nis = self.ekf.update_range(anchor, z, sigma,
                                            long_factor=RAW_LONG_FACTOR if self.dir_active else 1.0,
                                            z_gain=Z_UWB_GAIN_MOVING if self._z_trust_imu() else 1.0)
            if (self.dir_active
                    and abs(wrap_angle(self.ekf.x[9] - self.activated_psi)) > math.radians(HEADING_MAX_DRIFT_DEG)):
                # η γωνία του BNO055 ολισθαίνει αργά  - μια μεγάλη αλλαγή σημαίνει  ότι η γωνία που χρησιμοποιούμε ήταν λάθος (π.χ. άλμα του BNO055)
                self._deactivate_direction("heading changed too much")
                if self.ekf is None:
                    return
            if self.dir_active:
                # υγεία της γωνίας: με σωστή γωνία οι αποστάσεις ταιριάζουν (μέσο NIS ~1)
                self.raw_health.append(min(nis, 25.0))
                if (len(self.raw_health) == self.raw_health.maxlen
                        and np.mean(self.raw_health) > HEADING_HEALTH_RAW_NIS):
                    self._deactivate_direction("ranges disagree while moving")
            self._count_reject(ok)
            if self.ekf is None:
                return
        self._median_position_update(t)

    def _median_position_update(self, t):
        """Η median θέση ως μέτρηση, με αβεβαιότητα που μεγαλώνει
        με την ταχύτητα . Αν διαφωνεί σταθερά με τη θέση του φίλτρου
         το φίλτρο πηγαίνει σε αυτήν."""
        if self.last_pos_update_t is not None and t - self.last_pos_update_t < 1.0 / UWB_POS_RATE_HZ:
            return
        med = {a: correct_range(a, d) for a, d in self.latest_median.items() if d > 0}
        if len(med) < len(self.anchors) or self.gray_prev is None:
            return
        self.last_pos_update_t = t
        # άγκυρες με πρόσφατο κακό LOS 
        blocked = [a for a in med if t < self.nlos_until.get(a, -1.0)]
        if self.dir_active:
            # Με την κατεύθυνση του IMU ενεργή, το φίλτρο ξέρει από ποια μεριά ήρθε το tag: από τις
            # δύο πιθανές λύσεις παίρνουμε αυτή που συνεχίζει τη διαδρομή του Έτσι η κόκκινη δεν πηδάει στη λάθος λύση όταν το tag σταματήσει.
            pos, rms = solve_position(med, self.anchors, ENVIRONMENT, x0=self.ekf.x[0:3], allow_global=False)
            at_b = pos[2] >= TAG_Z_MAX_CM - 1.0 or pos[2] <= TAG_Z_MIN_CM + 1.0
            if at_b or rms > GLOBAL_RETRY_RMS_CM:
                pos, rms = self.gray_prev.copy(), self.gray_rms
        else:
            pos, rms = self.gray_prev.copy(), self.gray_rms
        self.ref_pos = pos

        # Καθυστέρηση του median: από την ταχύτητα του φίλτρου, ή  από το πόσο
        # διαφέρουν οι raw από τις median αποστάσεις. Ακίνητο -> μόνο ο θόρυβος.
        speed = float(np.linalg.norm(self.ekf.x[3:6]))
        lag = speed * MEDIAN_LAG_S
        if not self.still:
            diffs = [abs(self.latest_raw[a] - med[a]) for a in med if a in self.latest_raw]
            raw_lag = float(np.median(diffs)) if diffs else 0.0
            self.lag_cm = max(raw_lag, LAG_DECAY * self.lag_cm)
            lag = max(lag, self.lag_cm)
        else:
            self.lag_cm = 0.0
        sigma = math.sqrt(UWB_POS_SIGMA_CM**2 + lag**2 + rms**2)
        if len(blocked) >= 2:
            sigma *= UWB_POS_LOS_FACTOR     # κακό LOS: κράτα περισσότερο αυτό που ξέρει το IMU
        self.median_pos_sigma = sigma

        sig = np.array([sigma, sigma, sigma])
        if self._z_trust_imu() and not self.still:
            sig[2] *= Z_MEDIAN_SIGMA_FACTOR_MOVING   # σε κίνηση το z το κρατάει κυρίως το IMU
        y = pos - self.ekf.x[0:3]
        S = self.ekf.P[0:3, 0:3] + np.diag(sig**2)
        nis = float(y @ np.linalg.solve(S, y))
        if self.dir_active and not self.still:
            # υγεία της γωνίας: με λάθος γωνία η επιτάχυνση "σπρώχνει" λάθος και το UWB διαφωνεί σταθερά
            self.health.append(min(nis, 50.0))
            if len(self.health) == self.health.maxlen and np.mean(self.health) > HEADING_HEALTH_NIS:
                self._deactivate_direction("UWB disagrees while moving")
        if self.still:
            # Ακίνητο αλλά η median θέση διαφωνεί σταθερά: η θέση "κόλλησε" λάθος ή κινείται αργά
            # χωρίς να το βλέπει το IMU -> πήγαινε στη θέση του UWB και άσε το "ακίνητο" για λίγο.
            self.pos_disagree = self.pos_disagree + 1 if nis > POS_DISAGREE_NIS else 0
            if self.pos_disagree >= POS_DISAGREE_COUNT:
                self._reanchor(sigma + STILL_REANCHOR_SIGMA_CM)
                self.still = False
                self.calm_since = t + STILL_HOLDOFF_S
                self.pos_disagree = 0
        else:
            # Σε κίνηση οδηγούν οι raw αποστάσεις. Μια median θέση που "πετάγεται" μακριά είναι συνήθως
            # μια άγκυρα που μόλις χάλασε (εμπόδιο) -> αγνόησέ την, οι raw την έχουν ήδη υπόψη.
            self.pos_disagree = 0
            if nis > POS_GATE_NIS_MOVING:
                self.stats["pos_gate"] = self.stats.get("pos_gate", 0) + 1
                return
        self.ekf.update_position(pos, sig)
        if self.still:
            n_avg = max(1.0, STILL_AVERAGING_S * UWB_POS_RATE_HZ)
            for i in range(3):
                if self.ekf.P[i, i] < sig[i]**2 / n_avg:
                    self.ekf.P[i, i] = sig[i]**2 / n_avg

    def _global_allowed(self, t, key):
        """True το πολύ μία φορά ανά GLOBAL_RETRY_PERIOD_S (για το αργό "ψάξε παντού")."""
        last = self.last_global_t.get(key)
        if last is None or t - last >= GLOBAL_RETRY_PERIOD_S:
            self.last_global_t[key] = t
            return True
        return False

    def _update_gray(self, t):
        """Η "γκρι" θέση μόνο UWB χωρίς βάρη για την οθόνη υπολογίζεται εδ στο νήμα του
        φίλτρου, 20 φορες/σεκοντ οχι στο νήμα του γραφήματος, ώστε το γράφημα να μην "κολλάει"."""
        if self.last_gray_t is not None and t - self.last_gray_t < 0.05:
            return
        med = {a: correct_range(a, d) for a, d in self.latest_median.items() if d > 0}
        if len(med) < len(self.anchors):
            return
        self.last_gray_t = t
        pos, rms = solve_position(med, self.anchors, ENVIRONMENT, x0=self.gray_prev,
                                  allow_global=self.gray_prev is None or self._global_allowed(t, "gray"))
        # Με άγκυρες σχεδόν σε ένα επίπεδο υπάρχουν ΔΥΟ λύσεις (η λάθος συνήθως πιο ψηλά). Η θέση
        # ακολουθεί συνεχώς όποια βρήκε πρώτη, οπότε κάθε λίγο ελέγχουμε και την άλλη: αν ταιριάζει
        # σταθερά καλύτερα στις αποστάσεις, περνάμε σε αυτήν.
        if self.last_alt_t is None or t - self.last_alt_t >= ALT_CHECK_PERIOD_S:
            self.last_alt_t = t
            lo, hi = TAG_Z_MIN_CM + 10.0, TAG_Z_MAX_CM - 10.0
            starts = [np.array([pos[0], pos[1], lo + f * (hi - lo)]) for f in (0.0, 0.33, 0.67, 1.0)]
            alts = [solve_position(med, self.anchors, ENVIRONMENT, x0=st, allow_global=False) for st in starts]
            alts = [c for c in alts if np.linalg.norm(c[0] - pos) > 20.0] or [(pos, rms)]
            alt, alt_rms = min(alts, key=lambda c: c[1])
            cur_at_bound = pos[2] >= TAG_Z_MAX_CM - 1.0 or pos[2] <= TAG_Z_MIN_CM + 1.0
            alt_inside = TAG_Z_MIN_CM + 1.0 < alt[2] < TAG_Z_MAX_CM - 1.0
            better = alt_rms < ALT_BETTER_RATIO * rms or (
                cur_at_bound and alt_inside and alt_rms <= INNER_SOLUTION_MAX_RMS_CM)
            if np.linalg.norm(alt - pos) > 20.0 and better:
                self.alt_votes += 1
            else:
                self.alt_votes = 0
            if self.alt_votes >= ALT_VOTES:
                pos, rms = alt, alt_rms
                self.alt_votes = 0
                self.stats["switch"] = self.stats.get("switch", 0) + 1
        self.gray_prev, self.gray_rms = pos, rms

    def _reanchor(self, sigma_cm):
        """Ανοίγει την αβεβαιότητα της θέσης σε τουλάχιστον sigma_cm, ώστε οι επόμενες μετρήσεις
        UWB να "τραβήξουν" γρήγορα το φίλτρο (χωρίς να χαθούν ταχύτητα, bias και γωνία)."""
        self.stats["reanchor"] = self.stats.get("reanchor", 0) + 1
        for i in range(3):
            self.ekf.P[i, i] = max(self.ekf.P[i, i], sigma_cm**2)

    def _predict_to(self, t):
        """Πρόβλεψη του φίλτρου ως τη στιγμή t με το πιο πρόσφατο δείγμα IMU:
        με κατεύθυνση (γωνία γνωστή), μόνο "πόσο κινείται" (πριν βρεθεί η γωνία) ή χωρίς IMU."""
        dt = t - self.t_filter
        if dt <= 0:
            return
        imu_fresh = self.last_imu is not None and t - self.last_imu[0] <= IMU_STALE_S
        still = self.still and imu_fresh
        if self.dir_active and imu_fresh:
            # πλήρης χρήση: επιτάχυνση με κατεύθυνση (γωνία psi μέσα στο φίλτρο)
            self.ekf.predict(dt, apply_mirror(self.last_imu[1], self.mirror), still=still)
        elif imu_fresh:
            # Το IMU λέει πόσο έντονη είναι η κίνηση -> τόσο πιο γρήγορα ακολουθούμε το UWB στα x, y.
            # Η κατακόρυφη επιτάχυνση δεν θέλει γωνία, οπότε το z την ολοκληρώνει ήδη.
            sigma_a = min(MOTION_ACC_NOISE_BASE_CM_S2 + MOTION_ACC_NOISE_GAIN * self.motion_level * 100.0,
                          MOTION_ACC_NOISE_MAX_CM_S2)
            self.ekf.predict(dt, None, still=still, acc_noise=sigma_a)
        else:
            self.ekf.predict(dt, None)   # χωρίς IMU
        self.t_filter = t

    def _try_init(self, t):
        """Ξεκινάει το φίλτρο όταν υπάρχουν median από όλες τις άγκυρες για INIT_WAIT_S.
        Η θέση από το solve_position. Η γωνία psi δεν είναι γνωστή ακόμα (τη βρίσκει ο HeadingAcquirer)."""
        med = {a: correct_range(a, d) for a, d in self.latest_median.items() if d > 0}
        if len(med) < len(self.anchors):
            self.medians_since = None
            return
        # περίμενε να γεμίσει το median του firmware (τα πρώτα δείγματα είναι λίγα και θορυβώδη)
        if self.medians_since is None:
            self.medians_since = t
        if t - self.medians_since < INIT_WAIT_S:
            return
        pos, rms = solve_position(med, self.anchors, ENVIRONMENT, x0=self.gray_prev)
        # πριν βρεθεί η γωνία δεν χρησιμοποιείται: 0 ± 15 μοίρες (αντικαθίσταται όταν βρεθεί)
        self.ekf = FusionEKF(pos, 0.0, math.radians(15.0))
        self.t_filter = t
        self.rejects_in_row = 0
        print(f"[FUSION] Initialized at x={pos[0]:.1f} y={pos[1]:.1f} z={pos[2]:.1f} (fit rms {rms:.1f} cm)")

    def _reset(self, reason):
        """Σβήνει το φίλτρο: στο επόμενο πακέτο UWB ξεκινάει από την αρχή (_try_init).
        Η κατεύθυνση του IMU σβήνει (το νέο φίλτρο δεν έχει ακόμα bias επιτάχυνσης):
        - μετά από κενό WiFi το BNO055 έχει την ίδια γωνία -> ξαναδοκιμάζεται σε HEADING_RESUME_S
        - μετά από reboot του tag το BNO055 ξεκινά με άλλη γωνία -> ψάχνεται από την αρχή."""
        print(f"[FUSION] Reset: {reason}")
        self.stats["resets"] += 1
        keep = None
        if self.ekf is not None and self.dir_active and not self.unwrap.restarted:
            keep = {"t": self.t_filter, "psi": float(self.ekf.x[9]), "mirror": self.mirror, "tries": 0}
        self.unwrap.restarted = False
        self.ekf = None
        for h in self.innov.values():
            h.clear()
        self.dir_active = False
        self.activated_t = None
        self.activated_psi = None
        self.suspended = keep
        self.heading.reset()
        self.health.clear()
        self.raw_health.clear()

    # ---------- για γράφημα / κονσόλα ----------
    def snapshot(self):
        """Για το γράφημα: αντίγραφο της κατάστασης του φίλτρου (ή None) και η γκρι θέση."""
        with self.lock:
            uwb_only = None if self.gray_prev is None else self.gray_prev.copy()
            if self.ekf is None:
                return None, uwb_only
            x, P = self.ekf.x.copy(), self.ekf.P
            return {"pos": x[0:3], "vel": x[3:6], "bias": x[6:9], "psi_deg": math.degrees(x[9]),
                    "sigma": np.sqrt(np.diag(P)[0:3]), "psi_sigma_deg": math.degrees(math.sqrt(P[9, 9])),
                    "cal": self.imu_cal, "still": self.still, "dir": self.dir_active}, uwb_only

    def status(self, period):
        """Η γραμμή κατάστασης της κονσόλας. Οι μετρητές (imu, uwb, rej, late) μηδενίζονται,
        οπότε οι ρυθμοί (Hz) είναι για τα τελευταία period δευτερόλεπτα."""
        with self.lock:
            s = dict(self.stats)
            for k in ("imu", "uwb", "rej", "late"):
                self.stats[k] = 0
        line = (f"{'STILL ' if self.still else 'MOVING'} | IMU {s['imu'] / period:5.1f} Hz | "
                f"UWB {s['uwb'] / period:5.1f} Hz | rejected {s['rej']} | resets {s['resets']} | "
                f"re-anchored {s.get('reanchor', 0)} | solution switches {s.get('switch', 0)} | "
                + (f"median pos σ {self.median_pos_sigma:4.1f} cm | " if self.median_pos_sigma else "") +
                f"IMU cal {self.imu_cal} | bad IMU samples tag/pc {self.imu_bad['tag']}/{self.imu_bad['pc']}")
        if self.ekf is not None:
            x = self.ekf.x
            if self.dir_active:
                line += (f" | IMU direction ON: heading {math.degrees(x[9]):6.1f}"
                         f"±{math.degrees(math.sqrt(self.ekf.P[9, 9])):.0f} deg{' mirrored' if self.mirror else ''}")
            else:
                line += " | IMU direction: searching (move the tag a bit)"
            line += f" | acc bias {x[6]:5.1f} {x[7]:5.1f} {x[8]:5.1f} cm/s2"
        sig = {a: self._anchor_sigma(a) for a in self.anchors}
        line += " | anchor noise " + " ".join(f"A{a}:{v:.0f}cm" for a, v in sig.items())
        return line

#ΝΗΜΑ 1 
class Receiver:
    """Λαμβάνει τα πακέτα UDP του tag, τα ελέγχει και τα δίνει στο Fusion.
    Με log_path (--log) γράφει και κάθε δείγμα IMU και κάθε raw απόσταση σε CSV (για το --replay)."""
    def __init__(self, fusion, log_path=None):
        self.fusion = fusion
        self.active = True             # False = σταμάτα (το listen τελειώνει μέσα σε 0.5 s)
        self.log = None
        if log_path:
            self.log_file = open(log_path, "w", newline="")
            self.log = csv.writer(self.log_file)
            self.log.writerow(["type", "t_us", "anchor", "d_raw", "rssi", "fp_rssi",
                               "qw", "qx", "qy", "qz", "ax", "ay", "az"])
#ακουει στο δικτυο μονιμα 
    def listen(self):
        """Βρόχος του νήματος δικτύου: κάθε πακέτο μπορεί να έχει πολλές γραμμές JSON."""
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 1 << 20)
            sock.bind((NETWORK_CONFIG["host"], NETWORK_CONFIG["port"]))
            sock.settimeout(0.5)
            print(f"[NETWORK] Listening on UDP port {NETWORK_CONFIG['port']}...")
            while self.active:
                try:
                    pkt, _ = sock.recvfrom(4096)
                except socket.timeout:
                    continue
                except OSError:
                    break
                for line in pkt.decode("utf-8", errors="ignore").splitlines():
                    self.handle(line.strip())
        if self.log:
            self.log_file.close()

    def _flush_log(self):
        # γράψε στον δίσκο κάθε 0.5 s: αν το πρόγραμμα κλείσει απότομα, η καταγραφή δεν χάνεται
        now = time.time()
        if now - getattr(self, "_last_flush", 0.0) > 0.5:
            self.log_file.flush()
            self._last_flush = now
    #
    def handle(self, line):
        """Μία γραμμή JSON: πακέτο IMU (πολλά δείγματα) ή πακέτο UWB (median όλων των αγκυρών +
        η raw απόσταση της άγκυρας που μόλις μετρήθηκε, "upd"). Χαλασμένα πακέτα αγνοούνται."""
        if not line:
            return
        try:
            msg = json.loads(line) #κειμενο γινεται python 
        except json.JSONDecodeError:
            return
        try:
            if "imu" in msg: #ελεγχος αν ηρθε IMU πακετο 
                if "cal" in msg:
                    self.fusion.imu_cal = tuple(msg["cal"])
                if "bad" in msg:
                    self.fusion.imu_bad["tag"] = int(msg["bad"])
                for s in msg["imu"]:            #βροχος που χωριζει το δειγμα σε t_us και σε q και σε acc 
                    t_us, q, acc = int(s[0]), (s[1], s[2], s[3], s[4]), (s[5], s[6], s[7])
                    qn = math.sqrt(sum(v * v for v in q))
                    an = math.sqrt(sum(v * v for v in acc))
                    if not (abs(qn - 1.0) <= IMU_QUAT_NORM_TOL and an <= IMU_MAX_ACC_MS2):
                        self.fusion.imu_bad["pc"] += 1      # αλλοιωμένο δείγμα: αγνόησέ το
                        continue
                    self.fusion.push(t_us, "imu", (q, acc)) #καλω την κλασση fusion 
                    if self.log:
                        self.log.writerow(["imu", t_us, "", "", "", "", *q, *acc])
                        self._flush_log()
            elif "anchors" in msg and "upd" in msg and "t" in msg:
                anchors = msg["anchors"]
                self.fusion.set_medians({int(k[1:]): float(v.get("distance", 0)) for k, v in anchors.items()}) #στειλε τα δεδομενα του median 
                a = int(msg["upd"])
                info = anchors.get(f"A{a}", {})
                if "raw" not in info:
                    return
                nlos = None
                if "rssi" in info and "fp_rssi" in info:
                    nlos = float(info["rssi"]) - float(info["fp_rssi"])
                if valid_range(float(info["raw"])):     # αποτυχημένη μέτρηση: δεν μπαίνει στο φίλτρο
                    self.fusion.push(int(msg["t"]), "uwb", (a, float(info["raw"]), nlos))   #στειλε τα δεδομενα του raw , rssi fp_rssi
                if self.log:
                    self.log.writerow(["uwb", msg["t"], a, info["raw"], info.get("rssi"), info.get("fp_rssi"),
                                       "", "", "", "", "", "", ""])
                    self._flush_log()
        except (ValueError, KeyError, TypeError, IndexError):
            pass


def run_replay(path, out_path=None, quiet=False):
    """Ξανατρέχει το fusion πάνω σε μια καταγραφή --log (NAME_events.csv), χωρίς tag.
    Το median 30 δειγμάτων του firmware ξαναϋπολογίζεται από τις raw αποστάσεις.
    Γράφει NAME_replay.csv: χρόνος, κόκκινη θέση, γκρι θέση, ακίνητο, IMU direction."""
    fusion = Fusion()
    hist = {a: deque(maxlen=30) for a in ANCHOR_COORDS}
    rows = []
    with open(path, newline="") as f:
        for r in csv.DictReader(f):
            try:
                t_us = int(r["t_us"])
                if r["type"] == "uwb":
                    a, d = int(r["anchor"]), float(r["d_raw"])
                    if a not in hist:
                        continue
                    nlos = None
                    if r.get("rssi") and r.get("fp_rssi"):
                        nlos = float(r["rssi"]) - float(r["fp_rssi"])
                    if not valid_range(d):
                        continue        # αποτυχημένη μέτρηση: ούτε στο median ούτε στο φίλτρο
                    hist[a].append(d)
                    if all(len(h) for h in hist.values()):
                        fusion.set_medians({k: float(np.median(h)) for k, h in hist.items()})
                    fusion.push(t_us, "uwb", (a, d, nlos))
                elif r["type"] == "imu":
                    q = tuple(float(r[k]) for k in ("qw", "qx", "qy", "qz"))
                    acc = tuple(float(r[k]) for k in ("ax", "ay", "az"))
                    fusion.push(t_us, "imu", (q, acc))
                else:
                    continue
            except (ValueError, KeyError, TypeError):
                continue
            fusion.process_ready()
            if fusion.ekf is not None and (not rows or fusion.t_filter - rows[-1][0] >= 0.02):
                g = fusion.gray_prev if fusion.gray_prev is not None else [np.nan] * 3
                rows.append((fusion.t_filter, *fusion.ekf.x[0:3], *g, int(fusion.still), int(fusion.dir_active),
                             math.degrees(fusion.ekf.x[9])))
    fusion.process_ready(flush=True)
    out_path = out_path or path.replace("_events.csv", "") + "_replay.csv"
    with open(out_path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t", "x", "y", "z", "gray_x", "gray_y", "gray_z", "still", "imu_direction", "heading_deg"])
        for r in rows:
            w.writerow([f"{v:.3f}" if isinstance(v, float) else v for v in r])
    if not quiet:
        print(f"[REPLAY] {len(rows)} positions -> {out_path}")
        print(f"[REPLAY] {fusion.status(1.0)}")
    return fusion, np.array(rows, float)


def run_imu_check(receiver, fusion):
    """Κάθε δευτερόλεπτο: ρυθμός IMU, καλιμπράρισμα, αλλοιωμένα δείγματα και τα κριτήρια
    ακινησίας με την τιμή τους. Όποιο κριτήριο αποτυγχάνει σημειώνεται με '<-- ΚΙΝΗΣΗ'."""
    print("\n=== IMU check (Ctrl+C to stop) ===")
    print("Leave the tag completely still for ~10 s: it should say STILL.")
    print("Then move it: it should say MOVING immediately.\n")
    k = STILL_THRESHOLD_SCALE
    limits = {"acc_std": k * STILL_ACC_STD_MS2, "acc_dev": k * STILL_ACC_DEV_MS2,
              "acc_mean_shift": k * STILL_ACC_MEAN_MS2, "rot_dps": k * STILL_GYRO_DPS}
    names = {"acc_std": "acc variation", "acc_dev": "acc spike", "acc_mean_shift": "acc vs baseline",
             "rot_dps": "rotation deg/s"}
    last_n = 0
    while True:
        time.sleep(1.0)
        fusion.process_ready()
        n = fusion.stats["imu"]
        rate, last_n = n - last_n, n
        m = dict(fusion.still_metrics)
        parts = []
        for k, lim in limits.items():
            if k in m:
                flag = "  <-- MOVING" if m[k] >= lim else ""
                parts.append(f"{names[k]} {m[k]:6.3f} (limit {lim}){flag}")
        print(f"{'STILL ' if fusion.still else 'MOVING'} | IMU {rate:3d} Hz | cal {fusion.imu_cal} | "
              f"bad tag/pc {fusion.imu_bad['tag']}/{fusion.imu_bad['pc']}")
        print("        " + " | ".join(parts) if parts else "        waiting for IMU data...")


class Dashboard2D:
    """Κάτοψη (X-Y) και πρόσοψη (X-Z). Με blitting ξανασχεδιάζονται μόνο οι κουκίδες και η
    διαδρομή, όχι οι άξονες, οπότε κάθε εικόνα κοστίζει λίγα ms και η κίνηση είναι ομαλή."""
    def __init__(self, fusion):
        import matplotlib.pyplot as plt
        self.plt = plt
        self.fusion = fusion
        W, H, D = ENVIRONMENT["width"], ENVIRONMENT["height"], ENVIRONMENT["depth"]
        self.fig, (self.top, self.front) = plt.subplots(
            2, 1, figsize=(10, 9), sharex=True, gridspec_kw={"height_ratios": [H, D]})
        self.trail = deque(maxlen=TRAIL_LENGTH)
        colors = ["g", "b", "m", "c", "y", "k"]
        for i, (aid, (x, y, z)) in enumerate(ANCHOR_COORDS.items()):
            c = colors[i % len(colors)]
            self.top.scatter(x, y, c=c, marker="^", s=90)
            self.top.annotate(f"A{aid}", (x, y), xytext=(5, 5), textcoords="offset points", color=c, fontweight="bold")
            self.front.scatter(x, z, c=c, marker="^", s=90)
            self.front.annotate(f"A{aid}", (x, z), xytext=(5, 5), textcoords="offset points", color=c, fontweight="bold")
        for ax, ylim, ylabel in ((self.top, H, "Y (cm)"), (self.front, D, "Z (cm)")):
            ax.set_xlim(-30, W + 30)
            ax.set_ylim(-30, ylim + 30)
            ax.set_aspect("equal")
            ax.set_ylabel(ylabel)
            ax.grid(True, alpha=0.3)
        self.front.set_xlabel("X (cm)")
        self.top.set_title("Top view (X-Y)")
        self.front.set_title("Front view (X-Z)")
        kw = dict(animated=True)
        self.path_top, = self.top.plot([], [], "b-", alpha=0.4, lw=2, **kw)
        self.path_front, = self.front.plot([], [], "b-", alpha=0.4, lw=2, **kw)
        self.gray_top, = self.top.plot([], [], "o", color="gray", ms=7, alpha=0.6, label="UWB only", **kw)
        self.gray_front, = self.front.plot([], [], "o", color="gray", ms=7, alpha=0.6, **kw)
        self.red_top, = self.top.plot([], [], "ro", ms=10, label="UWB + IMU", **kw)
        self.red_front, = self.front.plot([], [], "ro", ms=10, **kw)
        self.info = self.top.text(0.01, 0.99, "waiting for data...", transform=self.top.transAxes, fontsize=9,
                                  family="monospace", va="top",
                                  bbox=dict(facecolor="white", alpha=0.8, edgecolor="none"), **kw)
        self.top.legend(handles=[self.red_top, self.gray_top], loc="upper right")
        self.fig.tight_layout()
        self.artists = (self.path_top, self.path_front, self.gray_top, self.gray_front,
                        self.red_top, self.red_front, self.info)

    def update(self, _):
        """Μία εικόνα: παίρνει snapshot από το φίλτρο και μετακινεί κουκίδες, διαδρομή και κείμενο."""
        snap, uwb_only = self.fusion.snapshot()
        if uwb_only is not None:
            self.gray_top.set_data([uwb_only[0]], [uwb_only[1]])
            self.gray_front.set_data([uwb_only[0]], [uwb_only[2]])
        if snap is None:
            self.info.set_text("waiting for data / initializing...")
            return self.artists
        now = time.time()
        p = np.asarray(snap["pos"], float)
        if DISPLAY_SMOOTHING_S > 0 and getattr(self, "shown", None) is not None:
            alpha = 1.0 - math.exp(-(now - self.shown_t) / DISPLAY_SMOOTHING_S)
            p = self.shown + alpha * (p - self.shown)
        self.shown, self.shown_t = p, now
        x, y, z = p
        self.red_top.set_data([x], [y])
        self.red_front.set_data([x], [z])
        self.trail.append((x, y, z))
        tx, ty, tz = zip(*self.trail)
        self.path_top.set_data(tx, ty)
        self.path_front.set_data(tx, tz)
        sx, sy, sz = snap["sigma"]
        g = "" if uwb_only is None else f"gray  x {uwb_only[0]:6.1f} y {uwb_only[1]:6.1f} z {uwb_only[2]:6.1f}\n"
        self.info.set_text(f"x {x:6.1f} ±{sx:4.1f}  y {y:6.1f} ±{sy:4.1f}  z {z:6.1f} ±{sz:4.1f} cm\n" + g +
                           f"speed {np.linalg.norm(snap['vel']):5.1f} cm/s | IMU cal {snap['cal']} | "
                           f"{'STILL' if snap['still'] else 'MOVING'} | "
                           f"IMU direction {'ON' if snap['dir'] else 'searching'}")
        return self.artists

    def run(self):
        
        import matplotlib.animation as animation
        self.anim = animation.FuncAnimation(self.fig, self.update, interval=FRAME_INTERVAL_MS,
                                            blit=True, cache_frame_data=False)
        # Όταν κλείνει το παράθυρο, ο χρονοδιακόπτης του matplotlib μπορεί να "χτυπήσει" μία φορά
        # ακόμα πάνω σε κλειστό σχήμα -> σφάλμα του Tk. Το αγνοούμε και σταματάμε το animation.
        anim = self.anim
        step = anim._step

        def safe_step(*a):
            try:
                return step(*a)
            except AttributeError:
                if anim.event_source is not None:
                    anim.event_source.stop()
                return False
        anim._step = safe_step

        def on_close(_e):
            anim._blit = False
            if anim.event_source is not None:
                anim.event_source.stop()
        self.fig.canvas.mpl_connect("close_event", on_close)
        self.plt.show()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="UWB + BNO055 fusion")
    parser.add_argument("--imu-check", action="store_true",
                        help="live IMU diagnostics: calibration, bad samples, why STILL or MOVING")
    parser.add_argument("--log", metavar="NAME", help="record every IMU sample and UWB range to NAME_events.csv")
    parser.add_argument("--replay", metavar="FILE", help="run the fusion on a recorded NAME_events.csv (no tag needed)")
    args = parser.parse_args()

    has_cal = load_range_calibration()
    if not args.imu_check and not has_cal and all(v == 0.0 for v in RANGE_BIAS_CM.values()):
        print("[WARN] No range calibration - run 'python uwb_calibrate.py' (recommended).")

    if args.replay:
        run_replay(args.replay)
        raise SystemExit

    fusion = Fusion()   #αρχικοποιηση της κλασης fusion 
    receiver = Receiver(fusion, f"{args.log}_events.csv" if args.log else None)
    threading.Thread(target=receiver.listen, daemon=True).start()       # νήμα: δίκτυο

    if args.imu_check:
        try:
            run_imu_check(receiver, fusion)
        except KeyboardInterrupt:
            pass
        finally:
            receiver.active = False
        raise SystemExit

#Νημα 2 , kalman filter proccess
    def worker():
        """Νήμα φίλτρου: κάθε 5 ms επεξεργάζεται ό,τι έχει έρθει."""
        while receiver.active:
            fusion.process_ready()
            time.sleep(0.005)
#Νημα 3 εκτυπωση
    def status_loop():
        """Νήμα κονσόλας: γραμμή κατάστασης κάθε STATUS_PERIOD_S."""
        while receiver.active:
            time.sleep(STATUS_PERIOD_S)
            print(fusion.status(STATUS_PERIOD_S))

    threading.Thread(target=worker, daemon=True).start()        # νήμα: φίλτρο
    threading.Thread(target=status_loop, daemon=True).start()   # νήμα: κονσόλα


    try:
        Dashboard2D(fusion).run()     # κύριο νήμα: γράφημα
    except KeyboardInterrupt:
        pass
    finally:
        receiver.active = False
        if receiver.log:
            try:
                receiver.log_file.flush()
                print(f"[LOG] saved {args.log}_events.csv")
            except ValueError:
                pass
        print("\n[SYSTEM] Shutdown complete.")
