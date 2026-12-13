import csv
import json
import math
import queue
import random
import tkinter as tk
from datetime import datetime
from tkinter import filedialog, messagebox, ttk
import paho.mqtt.client as mqtt

BROKER, PORT = 'localhost', 1883
TOPIC_ALERTE = 'mission/alerte'
TOPIC_CONFIRMATION = 'mission/confirmation'
TOPIC_SWARM_TEL = 'swarm/+/telemetry'
TOPIC_SWARM_DET = 'swarm/+/detections'
TOPIC_IOT_ALERT = 'iot/sensors/+/alert'

X_MIN, X_MAX = 0.0, 50.0
Y_MIN, Y_MAX = -30.0, 30.0
Y_SPLIT = 0.0  # y < 0 -> zone gauche (autorisée) | y >= 0 -> zone droite (interdite)

SLICES_5G = {
    'URLLC': {'latency_ms': 12.0, 'jitter_ms': 3.0, 'packet_loss': 0.001, 'bandwidth_mbps': 50.0},
    'eMBB': {'latency_ms': 35.0, 'jitter_ms': 10.0, 'packet_loss': 0.01, 'bandwidth_mbps': 300.0},
    'DEGRADED': {'latency_ms': 55.0, 'jitter_ms': 12.0, 'packet_loss': 0.04, 'bandwidth_mbps': 15.0},
}
G5_DEGRADED_MS = 40.0

messages = queue.Queue()
alertes, confirmations = {}, {}
historique = []  # (tag, id_, valeurs_affichees, meta_5g)
positions_entites = {
    'drone_1': None,
    'drone_2': None,
    'iot': (48.0, -1.0),
}

BG, NAVY, BLUE = '#0b1220', '#111d2e', '#38bdf8'
PANEL, TEXT, MUTED = '#152337', '#f1f5f9', '#94a3b8'
RED, GREEN, ORANGE = '#f87171', '#4ade80', '#fbbf24'

stats_5g = {
    'slice': 'URLLC',
    'latency_ms': 0.0,
    'bandwidth_mbps': SLICES_5G['URLLC']['bandwidth_mbps'],
    'loss_rate': SLICES_5G['URLLC']['packet_loss'],
    'status': 'ACTIF',
    'packets': 0,
    'latencies': [],
}


def _normaliser_nom_drone(nom_brut: str) -> str:
    s = str(nom_brut or '').strip().lower().replace(' ', '_').replace('-', '_')
    if s in ('drone1', 'drone_1'):
        return 'drone_1'
    if s in ('drone2', 'drone_2'):
        return 'drone_2'
    return str(nom_brut or 'drone').strip() or 'drone'


def _extraire_xy(pos_brut) -> tuple[float, float]:
    if isinstance(pos_brut, dict):
        x = float(pos_brut.get('x', 0.0))
        y = float(pos_brut.get('y', 0.0))
    elif isinstance(pos_brut, (list, tuple)):
        x = float(pos_brut[0]) if len(pos_brut) > 0 else 0.0
        y = float(pos_brut[1]) if len(pos_brut) > 1 else 0.0
    else:
        x, y = 0.0, 0.0
    if not math.isfinite(x):
        x = 0.0
    if not math.isfinite(y):
        y = 0.0
    return x, y


def _normaliser_etat_lien(statut_brut: str, lat_ms: float) -> str:
    s = str(statut_brut or '').strip().upper()
    if s in ('DEGRADED', 'DÉGRADÉ', 'DEGRADE', 'PACKET_LOST'):
        return 'DEGRADED'
    if lat_ms > G5_DEGRADED_MS:
        return 'DEGRADED'
    return 'ACTIF'


def evaluer_canal_5g(data: dict, slice_defaut: str = 'URLLC', mode_force: str = 'AUTO') -> dict:
    g5 = data.get('g5') if isinstance(data.get('g5'), dict) else {}

    if mode_force in SLICES_5G:
        slice_name = mode_force
        profil = SLICES_5G[slice_name]
        lat = max(
            1.0,
            profil['latency_ms'] + random.uniform(-profil['jitter_ms'], profil['jitter_ms']),
        )
        debit = profil['bandwidth_mbps']
        perte = profil['packet_loss']
        etat_lien = 'DEGRADED' if slice_name == 'DEGRADED' or lat > G5_DEGRADED_MS else 'ACTIF'
        statut_aff = 'DÉGRADÉ' if etat_lien == 'DEGRADED' else 'ACTIF'
        return {
            'slice': slice_name,
            'latency_ms': round(lat, 1),
            'bandwidth_mbps': debit,
            'loss_rate': perte,
            'status': statut_aff,
            'link_state': etat_lien,
        }

    slice_name = str(g5.get('slice') or g5.get('last_slice') or slice_defaut)
    profil = SLICES_5G.get(slice_name, SLICES_5G['URLLC'])

    raw_lat = g5.get('latency_ms', g5.get('last_latency_ms'))
    if raw_lat is not None and math.isfinite(float(raw_lat)):
        lat = max(0.5, float(raw_lat))
    else:
        lat = max(
            1.0,
            profil['latency_ms'] + random.uniform(-profil['jitter_ms'], profil['jitter_ms']),
        )

    debit = float(g5.get('bandwidth_mbps', profil['bandwidth_mbps']))
    perte = float(g5.get('packet_loss_rate', profil['packet_loss']))

    raw_status = g5.get('status', g5.get('last_status'))
    etat_lien = _normaliser_etat_lien(str(raw_status or ''), lat)
    if raw_status is not None and str(raw_status).strip():
        statut_aff = str(raw_status)
    else:
        statut_aff = 'DÉGRADÉ' if etat_lien == 'DEGRADED' else 'ACTIF'

    return {
        'slice': slice_name,
        'latency_ms': round(lat, 1),
        'bandwidth_mbps': debit,
        'loss_rate': perte,
        'status': statut_aff,
        'link_state': etat_lien,
    }


def _formater_source(source_brute: str, tag: str) -> tuple[str, str]:
    s = str(source_brute or 'source')
    s_low = s.lower()
    if 'parking_meter' in s_low or 'iot' in s_low or 'sensor' in s_low:
        return f'[IoT] {s}', 'iot'
    if 'drone' in s_low:
        return f'[DRONE] {s}', tag
    return s, tag


def on_connect(client, userdata, flags, reason_code, properties):
    if reason_code == 0:
        client.subscribe([
            (TOPIC_ALERTE, 1),
            (TOPIC_CONFIRMATION, 1),
            (TOPIC_SWARM_TEL, 0),
            (TOPIC_SWARM_DET, 1),
            (TOPIC_IOT_ALERT, 1),
        ])
    else:
        messages.put(('connexion', 'Connexion refusée'))


def on_subscribe(client, userdata, mid, reason_codes, properties):
    messages.put(('connexion', 'MQTT connecté' if all(not c.is_failure for c in reason_codes) else 'Erreur d’abonnement'))


def on_disconnect(client, userdata, flags, reason_code, properties):
    messages.put(('connexion', 'MQTT déconnecté'))


def on_message(client, userdata, msg):
    try:
        payload = json.loads(msg.payload.decode('utf-8'))
        messages.put((msg.topic, payload))
    except (ValueError, UnicodeError):
        messages.put(('erreur', 'Message JSON invalide ignoré'))


fenetre = tk.Tk()
fenetre.title('Drone Surveillance — Supervision 5G & IoT V3')
w, h = fenetre.winfo_screenwidth(), fenetre.winfo_screenheight()
fenetre.geometry(f'{min(1180, max(640, w - 30))}x{min(740, max(480, h - 60))}')
fenetre.configure(bg=BG)
style = ttk.Style(fenetre)
style.theme_use('clam')
style.configure('.', background=PANEL, foreground=TEXT, fieldbackground=PANEL)
style.configure('Treeview', background=PANEL, fieldbackground=PANEL, foreground=TEXT, borderwidth=0)
style.map('Treeview', background=[('selected', '#164e63')])
style.configure('TButton', padding=6, background='#164e63', foreground=TEXT)
style.map('TButton', background=[('active', '#075985')])
style.configure(
    'Filtre.TCombobox',
    padding=4,
    fieldbackground=NAVY,
    background=PANEL,
    foreground=TEXT,
    selectbackground='#164e63',
    selectforeground=TEXT,
)
style.map(
    'Filtre.TCombobox',
    fieldbackground=[('readonly', NAVY)],
    foreground=[('readonly', TEXT)],
    selectbackground=[('readonly', NAVY)],
    selectforeground=[('readonly', TEXT)],
)
style.configure('Treeview', rowheight=23, font=('Arial', 10))
style.configure('Treeview.Heading', font=('Arial', 10, 'bold'))

mode_5g_var = tk.StringVar(value='AUTO')
filtre_var = tk.StringVar(value='Toutes')

entete = tk.Frame(fenetre, bg=NAVY)
entete.pack(fill='x')
logo_5g = tk.Canvas(entete, width=112, height=42, bg=NAVY, highlightthickness=0, bd=0)
logo_5g.place(relx=.97, rely=.5, anchor='e')
for i, hauteur in enumerate((9, 17, 25, 33)):
    x = 4 + i * 14
    logo_5g.create_rectangle(x, 38 - hauteur, x + 9, 38, fill=BLUE, outline='')
logo_5g.create_text(65, 22, text='5G', anchor='w', font=('Arial', 22, 'bold'), fill=BLUE)
tk.Label(entete, text='DRONE SURVEILLANCE', font=('Arial', 20, 'bold'), bg=NAVY, fg='white').pack(pady=(8, 0))
tk.Label(entete, text='Station de supervision • 5G & IoT', font=('Arial', 11), bg=NAVY, fg='#cbd5e1').pack(pady=(0, 8))

connexion = tk.Label(fenetre, text='Connexion MQTT en cours…', bg=BG, fg=TEXT, font=('Arial', 10, 'bold'))
connexion.pack(pady=3)

reseau = tk.Frame(fenetre, bg=BG)
reseau.pack(fill='x', padx=15, pady=(0, 5))

bloc_g5_etat = tk.Frame(reseau, bg=PANEL)
bloc_g5_etat.pack(side='left', expand=True, fill='both', padx=3)
lbl_5g_titre = tk.Label(bloc_g5_etat, text='5G — Slice URLLC (Actif)', bg=PANEL, fg=GREEN, font=('Arial', 10, 'bold'))
lbl_5g_titre.pack(pady=(4, 0))
lbl_5g_lat = tk.Label(bloc_g5_etat, text='Latence 5G : N/D   |   Trames : 0', bg=PANEL, fg=MUTED, font=('Arial', 9))
lbl_5g_lat.pack(pady=(0, 4))

bloc_g5_perf = tk.Frame(reseau, bg=PANEL)
bloc_g5_perf.pack(side='left', expand=True, fill='both', padx=3)
tk.Label(bloc_g5_perf, text='Performances réseau 5G', bg=PANEL, fg=BLUE, font=('Arial', 10, 'bold')).pack(pady=(4, 0))
lbl_5g_perf = tk.Label(bloc_g5_perf, text='Débit : N/D   |   Pertes : N/D', bg=PANEL, fg=MUTED, font=('Arial', 9))
lbl_5g_perf.pack(pady=(0, 4))

indicateurs = tk.Frame(fenetre, bg=BG)
indicateurs.pack(fill='x', padx=12)


def indicateur(titre, couleur, initial='0'):
    cadre = tk.Frame(indicateurs, bg=PANEL)
    cadre.pack(side='left', expand=True, fill='both', padx=3)
    tk.Label(cadre, text=titre, bg=PANEL, fg=TEXT, font=('Arial', 10)).pack(pady=(5, 0))
    v = tk.Label(cadre, text=initial, bg=PANEL, fg=couleur, font=('Arial', 21, 'bold'))
    v.pack(pady=(0, 5))
    return v


nb_alertes = indicateur('Alertes reçues', RED)
nb_confirmations = indicateur('Confirmées', GREEN)
nb_attente = indicateur('En attente', ORANGE)
latence = indicateur('Délai moyen MQTT', '#c084fc', '—')

cadre_drones = tk.Frame(fenetre, bg=BG)
cadre_drones.pack(fill='x', padx=15, pady=5)
etat_d1 = tk.Label(cadre_drones, text='Drone 1 — Maître : Aucun message', bg=PANEL, fg=TEXT, font=('Arial', 10), pady=6)
etat_d2 = tk.Label(cadre_drones, text='Drone 2 — Esclave : Aucun message', bg=PANEL, fg=TEXT, font=('Arial', 10), pady=6)
for e in (etat_d1, etat_d2):
    e.pack(side='left', expand=True, fill='x', padx=3)

carte = tk.Canvas(fenetre, height=140, bg=PANEL, highlightthickness=0)
carte.pack(fill='x', padx=15)


def _projeter_coord(ex: float, ey: float):
    y_clamped = max(Y_MIN, min(Y_MAX, float(ey)))
    if y_clamped < Y_SPLIT:
        frac_g = (y_clamped - Y_MIN) / (Y_SPLIT - Y_MIN)
        nx = 0.025 + frac_g * (0.485 - 0.025)
    else:
        frac_d = (y_clamped - Y_SPLIT) / (Y_MAX - Y_SPLIT)
        nx = 0.515 + frac_d * (0.975 - 0.515)

    x_clamped = max(X_MIN, min(X_MAX, float(ex)))
    frac_x = (x_clamped - X_MIN) / (X_MAX - X_MIN)
    ny = 0.80 - frac_x * (0.80 - 0.30)
    return max(0.03, min(0.97, nx)), max(0.28, min(0.82, ny))


def dessiner(event=None):
    carte.delete('all')
    cw = max(carte.winfo_width(), 1)
    ch = max(carte.winfo_height(), 1)

    def rect(x, y, x2, y2, **kw):
        return carte.create_rectangle(x * cw, y * ch, x2 * cw, y2 * ch, **kw)

    def texte(x, y, t, **kw):
        return carte.create_text(x * cw, y * ch, text=t, **kw)

    for xg in range(0, int(cw), 24):
        carte.create_line(xg, 0, xg, ch, fill='#223047')
    for yg in range(0, int(ch), 24):
        carte.create_line(0, yg, cw, yg, fill='#223047')

    rect(.015, .05, .49, .95, fill='#12372e', outline=GREEN)
    rect(.51, .05, .985, .95, fill='#39212c', outline=RED)
    texte(.25, .13, 'ZONE AUTORISÉE (y < 0)', fill='#86efac', font=('Arial', 10, 'bold'))
    texte(.75, .13, 'ZONE INTERDITE (y ≥ 0)', fill='#fca5a5', font=('Arial', 10, 'bold'))

    iot_pos = positions_entites.get('iot')
    if iot_pos is not None:
        ix, iy = _projeter_coord(iot_pos[0], iot_pos[1])
        icx, icy = ix * cw, iy * ch
        carte.create_rectangle(icx - 7, icy - 7, icx + 7, icy + 7, fill=ORANGE, outline='#fef08a', width=2)
        carte.create_text(icx, icy + 15, text=f'[IoT] ({iot_pos[0]:g}, {iot_pos[1]:g})', fill=ORANGE, font=('Arial', 8, 'bold'))

    for idx, (cle, label, coul) in enumerate((
        ('drone_1', 'DRONE 1', BLUE),
        ('drone_2', 'DRONE 2', '#7dd3fc'),
    )):
        p_entite = positions_entites.get(cle)
        if p_entite is not None:
            ex, ey = p_entite
            nx, ny = _projeter_coord(ex, ey)
            coord_txt = f' ({ex:.1f}, {ey:.1f})'
        else:
            nx, ny = (0.72, 0.50) if cle == 'drone_1' else (0.28, 0.56)
            coord_txt = ''
        cx, cy = nx * cw, ny * ch
        carte.create_line(cx - 11, cy - 11, cx + 11, cy + 11, fill=coul, width=3)
        carte.create_line(cx - 11, cy + 11, cx + 11, cy - 11, fill=coul, width=3)
        for dx, dy in ((-11, -11), (11, -11), (-11, 11), (11, 11)):
            carte.create_oval(cx + dx - 5, cy + dy - 5, cx + dx + 5, cy + dy + 5, outline=coul, width=2, fill='#164e63')
        carte.create_rectangle(cx - 5, cy - 7, cx + 5, cy + 7, fill=coul, outline=coul)
        decalage_y = -0.15 if idx == 0 else 0.16
        texte(nx, ny + decalage_y, f'{label}{coord_txt}', fill=coul, font=('Arial', 8, 'bold'))


carte.bind('<Configure>', dessiner)

pied = tk.Label(
    fenetre,
    text='Mode réel MQTT | x:[0..50], y:[-30..30] (gauche y<0 autorisée / droite y≥0 interdite) | 5G + MQTT',
    bg=NAVY, fg='white', font=('Arial', 9), pady=4,
)
pied.pack(side='bottom', fill='x')
barre = tk.Frame(fenetre, bg=BG)
barre.pack(side='bottom', fill='x', padx=15, pady=(4, 4))
info = tk.Label(barre, text='', bg=BG, fg=MUTED, font=('Arial', 9))
info.pack(side='left')

barre_controle = tk.Frame(fenetre, bg=BG)
barre_controle.pack(fill='x', padx=15, pady=(4, 2))
tk.Label(barre_controle, text='Historique des événements', bg=BG, fg=TEXT, font=('Arial', 12, 'bold')).pack(side='left')

cadre_filtres = tk.Frame(barre_controle, bg=BG)
cadre_filtres.pack(side='right')
tk.Label(cadre_filtres, text='Profil 5G :', bg=BG, fg=MUTED, font=('Arial', 9, 'bold')).pack(side='left', padx=(0, 3))
for m_label, m_val in (('Auto', 'AUTO'), ('URLLC', 'URLLC'), ('eMBB', 'eMBB'), ('DEGRADED', 'DEGRADED')):
    tk.Radiobutton(
        cadre_filtres,
        text=m_label,
        variable=mode_5g_var,
        value=m_val,
        bg=BG,
        fg=TEXT,
        selectcolor=NAVY,
        activebackground=BG,
        activeforeground=BLUE,
        font=('Arial', 9),
    ).pack(side='left', padx=2)

tk.Label(cadre_filtres, text='  Filtre :', bg=BG, fg=MUTED, font=('Arial', 9, 'bold')).pack(side='left', padx=(6, 3))
combo_filtre = ttk.Combobox(
    cadre_filtres,
    textvariable=filtre_var,
    values=('Toutes', 'Drones', 'IoT', 'Confirmations'),
    state='readonly',
    width=13,
    style='Filtre.TCombobox',
)
combo_filtre.pack(side='left')

cadre_table = tk.Frame(fenetre, bg=BG)
cadre_table.pack(fill='both', expand=True, padx=15, pady=(2, 6))
colonnes = ('heure', 'id', 'source', 'position', 'slice_5g', 'statut', 'delai')
tableau = ttk.Treeview(cadre_table, columns=colonnes, show='headings', height=4)
for col, titre, largeur in zip(
    colonnes,
    ('Heure', 'Alerte', 'Source', 'Position', 'Lien 5G', 'Statut', 'Délai (ms)'),
    (85, 120, 145, 115, 125, 250, 85),
):
    tableau.heading(col, text=titre)
    tableau.column(col, width=largeur, minwidth=45, anchor='center')
scroll = ttk.Scrollbar(cadre_table, orient='vertical', command=tableau.yview)
tableau.configure(yscrollcommand=scroll.set)
scroll.pack(side='right', fill='y')
tableau.pack(side='left', fill='both', expand=True)
tableau.tag_configure('alerte', foreground=RED)
tableau.tag_configure('confirmation', foreground=GREEN)
tableau.tag_configure('iot', foreground=ORANGE)


def _ligne_correspond_filtre(tag: str, source_aff: str) -> bool:
    f = filtre_var.get()
    if f == 'Drones':
        return tag == 'alerte' and source_aff.startswith('[DRONE]')
    if f == 'IoT':
        return source_aff.startswith('[IoT]')
    if f == 'Confirmations':
        return tag == 'confirmation'
    return True


def reconstruire_tableau():
    for iid in tableau.get_children():
        tableau.delete(iid)
    for tag, id_, valeurs, _ in historique:
        source_aff = valeurs[2]
        if not _ligne_correspond_filtre(tag, source_aff):
            continue
        iid = f'{tag}:{id_}'
        if not tableau.exists(iid):
            tableau.insert('', 0, iid=iid, values=valeurs, tags=(tag,))


combo_filtre.bind('<<ComboboxSelected>>', lambda _e: reconstruire_tableau())


def delai(id_):
    if id_ not in alertes or id_ not in confirmations:
        return None
    d = (confirmations[id_]['timestamp'] - alertes[id_]['timestamp']) * 1000
    if not math.isfinite(d):
        return None
    return max(0.0, d)


def maj_affichage_5g(m5g: dict):
    stats_5g['slice'] = m5g['slice']
    stats_5g['latency_ms'] = m5g['latency_ms']
    stats_5g['bandwidth_mbps'] = m5g['bandwidth_mbps']
    stats_5g['loss_rate'] = m5g['loss_rate']
    stats_5g['status'] = m5g['status']
    stats_5g['packets'] += 1
    stats_5g['latencies'].append(m5g['latency_ms'])

    moy_5g = sum(stats_5g['latencies']) / len(stats_5g['latencies'])
    coul_etat = GREEN if m5g['link_state'] == 'ACTIF' else ORANGE

    lbl_5g_titre.config(text=f"5G — Slice {m5g['slice']} ({m5g['status']})", fg=coul_etat)
    lbl_5g_lat.config(
        text=f"Latence 5G : {m5g['latency_ms']:.1f} ms (moy. {moy_5g:.1f} ms)   |   Trames : {stats_5g['packets']}",
        fg=TEXT,
    )
    lbl_5g_perf.config(
        text=f"Débit : {m5g['bandwidth_mbps']:.0f} Mbps   |   Pertes : {m5g['loss_rate'] * 100:.1f} %",
        fg=TEXT,
    )


def rafraichir():
    commun = alertes.keys() & confirmations.keys()
    nb_alertes.config(text=len(alertes))
    nb_confirmations.config(text=len(commun))
    nb_attente.config(text=max(0, len(alertes) - len(commun)))
    valeurs = [d for i in commun if (d := delai(i)) is not None]
    latence.config(text=f'{sum(valeurs)/len(valeurs):.2f} ms' if valeurs else '—')
    for id_ in commun:
        d = delai(id_)
        iid = 'confirmation:' + id_
        if tableau.exists(iid):
            tableau.set(iid, 'delai', f'{d:.2f}' if d is not None else '0.00')


def _ajouter_evenement(tag: str, id_: str, valeurs: tuple, m5g: dict):
    historique.append((tag, id_, valeurs, m5g))
    if _ligne_correspond_filtre(tag, valeurs[2]):
        iid = f'{tag}:{id_}'
        if not tableau.exists(iid):
            tableau.insert('', 0, iid=iid, values=valeurs, tags=(tag,))


def actualiser():
    carte_dirty = False
    mode_force = mode_5g_var.get()

    for _ in range(200):
        try:
            topic, data = messages.get_nowait()
        except queue.Empty:
            break
        if topic == 'connexion':
            connexion.config(text=data, fg=GREEN if data == 'MQTT connecté' else RED)
            continue
        if topic == 'erreur':
            info.config(text=data)
            continue
        if not isinstance(data, dict):
            continue

        if topic == TOPIC_CONFIRMATION:
            try:
                id_ = str(data['id_alerte'])
                x, y = _extraire_xy(data.get('position_voiture'))
                ts_raw = float(data.get('timestamp') or datetime.now().timestamp())
                if not all(map(math.isfinite, (x, y, ts_raw))) or not id_.strip():
                    raise ValueError()
                m5g = evaluer_canal_5g(data, slice_defaut='URLLC', mode_force=mode_force)
                if id_ in alertes and ts_raw < alertes[id_]['timestamp']:
                    ts = alertes[id_]['timestamp'] + (m5g['latency_ms'] / 1000.0)
                else:
                    ts = ts_raw
                heure = datetime.fromtimestamp(ts).strftime('%H:%M:%S.%f')[:-3]
            except (KeyError, TypeError, ValueError, OverflowError, OSError):
                info.config(text='Confirmation incomplète ou invalide ignorée')
                continue

            if id_ in confirmations:
                continue
            confirmations[id_] = {'timestamp': ts}

            maj_affichage_5g(m5g)

            conf_par = _normaliser_nom_drone(str(data.get('confirmateur', 'drone_2')))
            if conf_par == 'drone_1':
                etat_d1.config(text=f"Drone 1 : Confirmation {id_} [{m5g['slice']} · {m5g['latency_ms']} ms]", fg=GREEN)
            else:
                etat_d2.config(text=f"Drone 2 : Confirmation {id_} [{m5g['slice']} · {m5g['latency_ms']} ms]", fg=GREEN)

            source_aff, _ = _formater_source(conf_par, 'confirmation')
            d = delai(id_)
            valeurs = (
                heure,
                id_,
                source_aff,
                f'({x:g}, {y:g})',
                f"{m5g['slice']} ({m5g['latency_ms']} ms)",
                'Confirmation reçue',
                f'{d:.2f}' if d is not None else '0.00',
            )
            _ajouter_evenement('confirmation', id_, valeurs, m5g)
            rafraichir()
            continue

        if topic == TOPIC_ALERTE:
            try:
                id_ = str(data['id_alerte'])
                x, y = _extraire_xy(data.get('position_voiture'))
                ts = float(data['timestamp'])
                if not all(map(math.isfinite, (x, y, ts))) or not id_.strip():
                    raise ValueError()
                heure = datetime.fromtimestamp(ts).strftime('%H:%M:%S.%f')[:-3]
            except (KeyError, TypeError, ValueError, OverflowError, OSError):
                info.config(text='Alerte incomplète ou invalide ignorée')
                continue

            if id_ in alertes:
                continue
            alertes[id_] = {'timestamp': ts}

            m5g = evaluer_canal_5g(data, slice_defaut='URLLC', mode_force=mode_force)
            maj_affichage_5g(m5g)

            src_drone = _normaliser_nom_drone(str(data.get('source') or data.get('drone') or 'drone_1'))
            if src_drone == 'drone_2':
                etat_d2.config(text=f"Drone 2 : Alerte {id_} [{m5g['slice']} · {m5g['latency_ms']} ms]", fg=RED)
            else:
                etat_d1.config(text=f"Drone 1 : Alerte {id_} [{m5g['slice']} · {m5g['latency_ms']} ms]", fg=RED)

            source_aff, _ = _formater_source(str(data.get('source') or 'drone_1'), 'alerte')
            valeurs = (heure, id_, source_aff, f'({x:g}, {y:g})', f"{m5g['slice']} ({m5g['latency_ms']} ms)", str(data.get('alerte', 'Alerte')), '—')
            _ajouter_evenement('alerte', id_, valeurs, m5g)
            rafraichir()
            continue

        if '/alert' in topic and topic.startswith('iot/sensors/'):
            sensor_id = str(data.get('sensor_id') or topic.split('/')[2])
            x, y = _extraire_xy(data.get('pos'))
            ts = float(data.get('t') or datetime.now().timestamp())
            heure = datetime.fromtimestamp(ts).strftime('%H:%M:%S.%f')[:-3]
            id_ = str(data.get('id_alerte') or f"{sensor_id}-{int(round(ts * 1000))}")

            positions_entites['iot'] = (x, y)
            carte_dirty = True

            if id_ not in alertes:
                alertes[id_] = {'timestamp': ts}

            m5g = evaluer_canal_5g(data, slice_defaut='URLLC', mode_force=mode_force)
            maj_affichage_5g(m5g)

            source_aff, _ = _formater_source(sensor_id, 'iot')
            statut = str(data.get('message') or data.get('event') or 'Alerte IoT')
            valeurs = (heure, id_, source_aff, f'({x:g}, {y:g})', f"{m5g['slice']} ({m5g['latency_ms']} ms)", statut, '—')
            _ajouter_evenement('iot', id_, valeurs, m5g)
            rafraichir()
            continue

        if topic.endswith('/telemetry') or topic.endswith('/detections'):
            parties_topic = topic.split('/')
            drone_source = data.get('drone') or (parties_topic[1] if len(parties_topic) > 1 else 'drone')
            drone = _normaliser_nom_drone(str(drone_source))
            x, y = _extraire_xy(data.get('pos'))

            if drone in ('drone_1', 'drone_2'):
                positions_entites[drone] = (x, y)
                carte_dirty = True

            est_det = topic.endswith('/detections')
            m5g = evaluer_canal_5g(data, slice_defaut='eMBB' if est_det else 'URLLC', mode_force=mode_force)
            maj_affichage_5g(m5g)

            if not est_det:
                wp = data.get('wp', '-')
                texte = f"{drone} | wp={wp} | ({x:.2f}, {y:.2f}) | {m5g['slice']} {m5g['latency_ms']}ms"
                if drone == 'drone_1':
                    etat_d1.config(text=texte, fg=TEXT)
                elif drone == 'drone_2':
                    etat_d2.config(text=texte, fg=TEXT)
            else:
                dets = data.get('detections', [])
                resume = ', '.join(f"{d.get('label')} ({float(d.get('conf', 0.0)):.2f})" for d in dets) or 'Détection'
                if drone == 'drone_1':
                    etat_d1.config(text=f"Drone 1 : {resume} [{m5g['slice']} {m5g['latency_ms']}ms]", fg=RED)
                elif drone == 'drone_2':
                    etat_d2.config(text=f"Drone 2 : {resume} [{m5g['slice']} {m5g['latency_ms']}ms]", fg=RED)

    if carte_dirty:
        dessiner()

    fenetre.after(100, actualiser)


def exporter():
    chemin = filedialog.asksaveasfilename(defaultextension='.csv', filetypes=[('CSV', '*.csv')], initialfile='resultats_iot.csv')
    if not chemin:
        return
    try:
        with open(chemin, 'w', encoding='utf-8-sig', newline='') as f:
            writer = csv.writer(f, delimiter=';')
            writer.writerow([
                'Heure',
                'ID',
                'Source',
                'Position',
                'Lien_5G',
                'Statut',
                'Slice_5G',
                'Latence_5G_ms',
                'Etat_Lien_5G',
                'Delai_confirmation_ms',
            ])
            for tag, id_, valeurs, m5g in historique:
                d = delai(id_) if tag == 'confirmation' else None
                writer.writerow([
                    valeurs[0],
                    valeurs[1],
                    valeurs[2],
                    valeurs[3],
                    valeurs[4],
                    valeurs[5],
                    m5g.get('slice', ''),
                    f"{float(m5g.get('latency_ms', 0.0)):.1f}",
                    m5g.get('link_state', 'ACTIF'),
                    f'{d:.3f}' if d is not None else '',
                ])
        info.config(text='Export CSV enrichi réussi')
    except OSError as exc:
        messagebox.showerror('Export impossible', str(exc))


def reinitialiser():
    if not messagebox.askyesno('Réinitialisation', 'Effacer les résultats de cette session ?'):
        return
    alertes.clear()
    confirmations.clear()
    historique.clear()
    stats_5g['packets'] = 0
    stats_5g['latencies'].clear()
    positions_entites['drone_1'] = None
    positions_entites['drone_2'] = None
    positions_entites['iot'] = (48.0, -1.0)
    for iid in tableau.get_children():
        tableau.delete(iid)
    etat_d1.config(text='Drone 1 — Maître : Aucun message', fg=TEXT)
    etat_d2.config(text='Drone 2 — Esclave : Aucun message', fg=TEXT)
    lbl_5g_titre.config(text='5G — Slice URLLC (Actif)', fg=GREEN)
    lbl_5g_lat.config(text='Latence 5G : N/D   |   Trames : 0', fg=MUTED)
    lbl_5g_perf.config(text='Débit : N/D   |   Pertes : N/D', fg=MUTED)
    rafraichir()
    dessiner()
    info.config(text='Session réinitialisée')


ttk.Button(barre, text='Exporter CSV', command=exporter).pack(side='right', padx=4)
ttk.Button(barre, text='Réinitialiser', command=reinitialiser).pack(side='right', padx=4)
client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id='interface_graphique_v3')
client.on_connect = on_connect
client.on_subscribe = on_subscribe
client.on_disconnect = on_disconnect
client.on_message = on_message
client.connect_async(BROKER, PORT, 60)
client.loop_start()


def fermer():
    try:
        client.loop_stop()
        client.disconnect()
    except Exception:
        pass
    try:
        fenetre.destroy()
    except Exception:
        pass


fenetre.protocol("WM_DELETE_WINDOW", fermer)
fenetre.after(100, actualiser)
fenetre.mainloop()