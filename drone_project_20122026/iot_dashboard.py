import csv
import json
import math
import queue
from collections import deque
import tkinter as tk
from datetime import datetime
from tkinter import filedialog, messagebox, ttk
import paho.mqtt.client as mqtt

import config
import time

BROKER, PORT = config.MQTT_BROKER, config.MQTT_PORT
objets = {}
etats_drones = {}
missions = {}
seen_events = set()
last_rx = {}
link_states = {}
health_drones = {}
health_rx = {}
health_signatures = {}
network_drones = {}
fusion_signatures = {}
replay_ids = set()
coord_counts = {"assistance": 0, "cross_check": 0, "resync": 0, "replay": 0}

TOPIC_ALERTE = 'mission/alerte'
TOPIC_CONFIRMATION = 'mission/confirmation'
TOPIC_SWARM_TEL = 'swarm/+/telemetry'
TOPIC_SWARM_DET = 'swarm/+/detections'
TOPIC_IOT_ALERT = 'iot/sensors/+/alert'

X_MIN, X_MAX = 0.0, 50.0
Y_MIN, Y_MAX = -30.0, 30.0
Y_SPLIT = 0.0  # y < 0 -> zone gauche (autorisée) | y >= 0 -> zone droite (interdite)

SLICES_5G = config.SLICES_5G
G5_DEGRADED_MS = config.G5_DEGRADED_LATENCY_MS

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
    'latencies': deque(maxlen=2000),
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


def _finite_number(value):
    try:
        value = float(value)
        return value if math.isfinite(value) else None
    except (TypeError, ValueError, OverflowError):
        return None


def _normaliser_etat_lien(statut_brut, lat_ms):
    s = str(statut_brut or '').strip().upper()
    if s in ('LOST', 'DISCONNECTED'):
        return 'LOST'
    if s in ('SIM_OFF', 'OFF'):
        return 'SIM_OFF'
    if s in ('DEGRADED', 'DÉGRADÉ', 'DEGRADE', 'PACKET_LOST'):
        return 'DEGRADED'
    if lat_ms is not None and lat_ms > G5_DEGRADED_MS:
        return 'DEGRADED'
    if s in ('ACTIVE', 'ACTIF', 'NORMAL'):
        return 'NORMAL'
    return 'UNKNOWN'


def evaluer_canal_5g(data: dict, slice_defaut='URLLC', mode_force='AUTO') -> dict:
    """Afficher les mesures simulees recues, sans en inventer."""
    g5 = data.get('g5')
    if not isinstance(g5, dict):
        g5 = {}
    lat = _finite_number(g5.get('latency_ms', g5.get('last_latency_ms')))
    debit = _finite_number(g5.get('bandwidth_mbps'))
    perte = _finite_number(g5.get('packet_loss_rate'))
    status = str(g5.get('status') or g5.get('last_status') or 'N/D')
    link = str(g5.get('link_state') or '').upper()
    if link not in ('NORMAL', 'DEGRADED', 'LOST', 'SIM_OFF'):
        link = _normaliser_etat_lien(status, lat)
    if status == 'SIM_OFF':
        link = 'SIM_OFF'
    return {
        'slice': str(g5.get('slice') or g5.get('last_slice') or 'N/D'),
        'latency_ms': lat if lat is not None and lat >= 0 else None,
        'bandwidth_mbps': debit if debit is not None and debit >= 0 else None,
        'loss_rate': perte if perte is not None and 0 <= perte <= 1 else None,
        'status': status,
        'link_state': link,
    }


def _format_5g(m):
    lat = m.get('latency_ms')
    return f"{m['slice']} ({lat:.1f} ms)" if lat is not None else m['slice']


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
            ('iot/sensors/+/status', 0),
            ('swarm/+/objects', 0),
            ('swarm/+/heartbeat', 0),
            ('swarm/+/health', 1),
            ('mission/command/+', 1),
            ('mission/status/+', 1),
            ('mission/result/+', 1),
            ('mission/handover', 1),
            ('mission/assistance', 1),
            ('mission/cross_check', 1),
            ('mission/resync/+', 1),
            ('swarm/+/observation_replay', 1),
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
fenetre.title('Drone Surveillance — Supervision 5G & IoT V5')
w, h = fenetre.winfo_screenwidth(), fenetre.winfo_screenheight()
fenetre.geometry(f'{min(1180, max(640, w - 30))}x{min(900, max(480, h - 60))}')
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
lbl_5g_titre = tk.Label(bloc_g5_etat, text='5G — En attente de données', bg=PANEL, fg=GREEN, font=('Arial', 10, 'bold'))
lbl_5g_titre.pack(pady=(4, 0))
lbl_5g_lat = tk.Label(bloc_g5_etat, text='Latence simulée : N/D   |   Trames : 0', bg=PANEL, fg=MUTED, font=('Arial', 9))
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
nb_confirmations = indicateur('ACK reçus', GREEN)
nb_attente = indicateur('En attente', ORANGE)
latence = indicateur('Délai moyen ACK', '#c084fc', '—')

cadre_drones = tk.Frame(fenetre, bg=BG)
cadre_drones.pack(fill='x', padx=15, pady=5)
etat_d1 = tk.Label(cadre_drones, text='Drone 1 — Maître : Aucun message', bg=PANEL, fg=TEXT, font=('Arial', 10), pady=6)
etat_d2 = tk.Label(cadre_drones, text='Drone 2 — Esclave : Aucun message', bg=PANEL, fg=TEXT, font=('Arial', 10), pady=6)
for e in (etat_d1, etat_d2):
    e.configure(justify='left', anchor='w', padx=10, wraplength=500)
    e.pack(side='left', expand=True, fill='both', padx=3)

carte = tk.Canvas(fenetre, height=200, bg=PANEL, highlightthickness=0)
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
            continue
        if link_states.get(cle) == 'LOST':
            coul = MUTED
            coord_txt += ' (dernière position)'
        cx, cy = nx * cw, ny * ch
        carte.create_line(cx - 11, cy - 11, cx + 11, cy + 11, fill=coul, width=3)
        carte.create_line(cx - 11, cy + 11, cx + 11, cy - 11, fill=coul, width=3)
        for dx, dy in ((-11, -11), (11, -11), (-11, 11), (11, 11)):
            carte.create_oval(cx + dx - 5, cy + dy - 5, cx + dx + 5, cy + dy + 5, outline=coul, width=2, fill='#164e63')
        carte.create_rectangle(cx - 5, cy - 7, cx + 5, cy + 7, fill=coul, outline=coul)
        decalage_y = -0.15 if idx == 0 else 0.16
        texte(nx, ny + decalage_y, f'{label}{coord_txt}', fill=coul, font=('Arial', 8, 'bold'))


    # Limites de vol individuelles et objets localisés.
    for drone, bounds in config.DRONE_FLIGHT_BOUNDS.items():
        a, b = _projeter_coord(bounds['x'][0], bounds['y'][0])
        c, d = _projeter_coord(bounds['x'][1], bounds['y'][1])
        rect(min(a,c), min(b,d), max(a,c), max(b,d), outline=BLUE, dash=(4,3))
    for oid, obj in objets.items():
        if time.monotonic() - obj['_rx'] > 5:
            continue
        x, y = _extraire_xy(obj.get('position'))
        nx, ny = _projeter_coord(x, y)
        level = obj.get('risk_level', 'UNKNOWN')
        color = {'NORMAL': GREEN, 'VIGILANCE': ORANGE, 'RISK': RED, 'INTRUSION': RED}.get(level, MUTED)
        cx, cy = nx*cw, ny*ch
        carte.create_rectangle(cx-5, cy-5, cx+5, cy+5, fill=color, outline=TEXT)
        score = _finite_number(obj.get('fusion_confidence'))
        suffix = f' | F={score:.2f}' if score is not None else ''
        texte(nx, ny+.09, f'{oid} | {level}{suffix}', fill=color, font=('Arial', 8, 'bold'))

carte.bind('<Configure>', dessiner)

resume_missions = tk.Label(fenetre, text='Missions : aucune information', bg=PANEL, fg=TEXT, wraplength=1050)
resume_missions.pack(fill='x', padx=15, pady=3)
resume_iot = tk.Label(fenetre, text='IoT : aucun état reçu', bg=PANEL, fg=TEXT)
resume_iot.pack(fill='x', padx=15)
resume_cooperation = tk.Label(fenetre, text='Coopération : aucun événement', bg=PANEL, fg=BLUE, wraplength=1050)
resume_cooperation.pack(fill='x', padx=15)
resume_fusion = tk.Label(fenetre, text='Fusion : aucune observation reçue', bg=PANEL, fg=BLUE, wraplength=1050)
resume_fusion.pack(fill='x', padx=15, pady=(2, 0))


pied = tk.Label(
    fenetre,
    text='MQTT réel / 5G simulée | x:[0..50], y:[-30..30] (gauche y<0 autorisée / droite y≥0 interdite) | 5G + MQTT',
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
tk.Label(cadre_filtres, text='  Filtre :', bg=BG, fg=MUTED, font=('Arial', 9, 'bold')).pack(side='left', padx=(6, 3))
combo_filtre = ttk.Combobox(
    cadre_filtres,
    textvariable=filtre_var,
    values=('Toutes', 'Drones', 'IoT', 'Confirmations', 'Missions', 'Relais', 'Détections', 'Coopération', 'Reconnexion', 'Santé', 'Fusion'),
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
tableau.tag_configure('health', foreground=ORANGE)
tableau.tag_configure('fusion', foreground=BLUE)


def _ligne_correspond_filtre(tag: str, source_aff: str) -> bool:
    f = filtre_var.get()
    if f == 'Santé':
        return tag == 'health'
    if f == 'Fusion':
        return tag == 'fusion'
    if f == 'Coopération':
        return tag in ('assistance', 'cross_check')
    if f == 'Reconnexion':
        return tag in ('resync', 'replay', 'link')
    if f == 'Drones':
        return source_aff.startswith('[DRONE]')
    if f in ('Missions', 'Relais', 'Détections'):
        return tag == {'Missions':'mission', 'Relais':'handover', 'Détections':'detection'}[f]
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
    if not math.isfinite(d) or d < 0:
        return None
    return d


def maj_affichage_5g(m5g: dict):
    if m5g['slice'] == 'N/D' and m5g['latency_ms'] is None:
        return
    for key in ('slice', 'latency_ms', 'bandwidth_mbps', 'loss_rate', 'status'):
        stats_5g[key] = m5g[key]
    stats_5g['packets'] += 1
    lat = m5g['latency_ms']
    if lat is not None:
        stats_5g['latencies'].append(lat)
    values = stats_5g['latencies']
    avg = f'{sum(values)/len(values):.1f} ms' if values else 'N/D'
    state = m5g['link_state']
    color = GREEN if state == 'NORMAL' else RED if state == 'LOST' else ORANGE if state == 'DEGRADED' else MUTED
    lbl_5g_titre.config(text=f"5G — {m5g['slice']} | {state} ({m5g['status']})", fg=color)
    current = f'{lat:.1f} ms' if lat is not None else 'N/D'
    bw = m5g['bandwidth_mbps']
    loss = m5g['loss_rate']
    bw_txt = f'{bw:.0f} Mbps' if bw is not None else 'N/D'
    loss_txt = f'{100*loss:.2f} %' if loss is not None else 'N/D'
    lbl_5g_lat.config(text=f"Latence simulée : {current} | Moy. récente : {avg} | Trames reçues : {stats_5g['packets']}", fg=TEXT)
    lbl_5g_perf.config(text=f"Débit du profil : {bw_txt} | Probabilité de perte : {loss_txt}", fg=TEXT)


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
            tableau.set(iid, 'delai', f'{d:.2f}' if d is not None else '—')


def _ajouter_evenement(tag: str, id_: str, valeurs: tuple, m5g: dict):
    historique.append((tag, id_, valeurs, m5g))
    if _ligne_correspond_filtre(tag, valeurs[2]):
        iid = f'{tag}:{id_}'
        if not tableau.exists(iid):
            tableau.insert('', 0, iid=iid, values=valeurs, tags=(tag,))


def journal_coordination(tag, topic, data, m5g):
    source = data.get('sender') or data.get('drone') or data.get('source') or data.get('sensor_id') or topic
    ident = str(data.get('mission_id') or data.get('object_id') or data.get('id_alerte') or '-')
    state = data.get('status') or data.get('state') or data.get('mission_state') or data.get('handover_state') or data.get('event') or data.get('cross_check_status') or data.get('verification_status') or ''
    command = data.get('command') or data.get('mission_type') or data.get('type') or ''
    description = (str(data.get('event', '')) if tag in ('health', 'fusion') else
                   ' '.join(str(v) for v in (command, state, data.get('reason', '')) if v))
    signature = (tag, ident, str(source), description, str(data.get('receiver', '')))
    if tag not in ('detection', 'link', 'replay', 'resync', 'health', 'fusion') and signature in seen_events:
        return
    seen_events.add(signature)
    pos = data.get('target_position') or data.get('position') or data.get('pos')
    xy = str(_extraire_xy(pos)) if pos is not None else '—'
    values = (datetime.now().strftime('%H:%M:%S'), ident, _formater_source(source, tag)[0], xy,
              _format_5g(m5g), description or topic, '—')
    metadata = dict(m5g)
    for k in ('health_state', 'battery_percent', 'faults', 'available', 'fusion_confidence',
              'fusion_sources', 'fusion_observers', 'fusion_corroborated', 'origin'):
        if k in data:
            metadata[k] = data[k]
    _ajouter_evenement(tag, str(len(historique)), values, metadata)


def maj_cooperation():
    resume_cooperation.config(text=(f"Coopération | Assistance : {coord_counts['assistance']} | "
        f"Vérifications : {coord_counts['cross_check']} | Échanges resync : {coord_counts['resync']} | "
        f"Observations retransmises : {coord_counts['replay']}"))


def traiter_cooperation(topic, data, mode_force):
    m5g = evaluer_canal_5g(data, mode_force=mode_force)
    maj_affichage_5g(m5g)
    if topic.endswith('/observation_replay'):
        sender = topic.split('/')[1]
        for item in data.get('observations', []):
            if not isinstance(item, dict) or not item.get('id'):
                continue
            key = (sender, str(item['id']))
            if key in replay_ids:
                continue
            replay_ids.add(key)
            payload = item.get('payload', {})
            if not isinstance(payload, dict):
                payload = {}
            coord_counts['replay'] += 1
            journal_coordination('replay', topic, dict(payload, sender=sender,
                event=f"Historique retransmis : {item.get('flux', '?')} (t={payload.get('t', '?')})"), m5g)
        # Les observations historiques ne modifient pas les positions courantes.
    else:
        tag = 'resync' if topic.startswith('mission/resync/') else topic.split('/')[-1]
        coord_counts[tag] += 1
        journal_coordination(tag, topic, data, m5g)
    maj_cooperation()


def _memoriser_reseau(drone, m5g):
    if drone in config.DRONE_NAMES and m5g['link_state'] != 'UNKNOWN':
        network_drones[drone] = dict(m5g, _rx=time.monotonic())


def traiter_sante(drone, topic, data, m5g):
    previous = health_drones.get(drone, {})
    # Ignorer un état retardé pendant la même session en cas d'arrivée désordonnée.
    old_t, new_t = _finite_number(previous.get('t')), _finite_number(data.get('t'))
    if (old_t is not None and new_t is not None and new_t < old_t
            and time.monotonic() - health_rx.get(drone, 0) < config.HEALTH_TIMEOUT_S):
        return
    health_drones[drone] = dict(data)
    health_rx[drone] = time.monotonic()
    faults = data.get('faults', [])
    faults = faults if isinstance(faults, list) else []
    battery = _finite_number(data.get('battery_percent'))
    # Journaliser les changements d'état et les paliers de batterie de 5 %.
    sig = (data.get('health_state'), tuple(map(str, faults)), data.get('available'),
           int(battery//5) if battery is not None else None)
    if sig != health_signatures.get(drone):
        health_signatures[drone] = sig
        batt = f'{battery:.1f}%' if battery is not None else 'N/D'
        event = f"Santé {data.get('health_state', 'UNKNOWN')} | Batterie {batt}"
        if faults:
            event += ' | ' + ', '.join(map(str, faults))
        journal_coordination('health', topic, dict(data, sender=drone, event=event), m5g)


def afficher_drones():
    now = time.monotonic()
    for drone, label in [('drone_1', etat_d1), ('drone_2', etat_d2)]:
        role = 'Maître' if drone == config.MASTER_DRONE else 'Esclave'
        if drone not in last_rx:
            label.config(text=f'{drone} — {role} : aucun message', fg=MUTED)
            continue
        state = link_states.get(drone, 'UNKNOWN')
        health = health_drones.get(drone, {})
        fresh = now - health_rx.get(drone, -float('inf')) <= config.HEALTH_TIMEOUT_S
        health_state = health.get('health_state', 'UNKNOWN') if fresh else 'INCONNU / périmé'
        battery = _finite_number(health.get('battery_percent')) if fresh else None
        battery_txt = f'{battery:.1f}%' if battery is not None else 'N/D'
        network = network_drones.get(drone, {})
        # La liaison station est observee par les receptions, distincte du profil 5G.
        profile = network.get('link_state', 'UNKNOWN') if state == 'CONNECTED' else 'N/D'
        telem = etats_drones.get(drone, {})
        mission = telem.get('mission_state', 'N/D')
        mid = telem.get('mission_id')
        origin = missions.get(mid, {}).get('origin') if mid else None
        autonomy = mission == 'AUTONOMOUS' or origin == 'LOCAL_AUTONOMY'
        pos = positions_entites.get(drone)
        pos_txt = f'({pos[0]:.1f}, {pos[1]:.1f})' if pos is not None else 'N/D'
        faults = health.get('faults', []) if fresh else []
        fault_txt = ', '.join(map(str, faults)) if isinstance(faults, list) and faults else ''
        color = RED if state == 'LOST' or health_state == 'UNAVAILABLE' else GREEN if state == 'CONNECTED' and health_state == 'NORMAL' else ORANGE
        label.config(text=f"{drone} — {role} | Station : {state} | 5G : {profile}\n"
                          f"Santé : {health_state} | Batterie : {battery_txt}\n"
                          f"Mission : {mission}{' (autonome)' if autonomy else ''} | Pos : {pos_txt}"
                          + (f"\nDéfauts : {fault_txt}" if fault_txt else ''), fg=color)


def afficher_fusion():
    now = time.monotonic()
    recent = [o for o in objets.values() if now - o.get('_rx', 0) <= 5]
    fused = [o for o in recent if _finite_number(o.get('fusion_confidence')) is not None]
    confirmed = sum(bool(o.get('fusion_corroborated')) for o in fused)
    context = sum(bool(o.get('iot_context_ids')) for o in fused)
    resume_fusion.config(text=f"Fusion | Objets suivis : {len(recent)} | Scores reçus : {len(fused)} | "
                             f"Corroborés : {confirmed} | Contexte IoT : {context}")


def traiter_coordination(topic, data, mode_force):
    m5g = evaluer_canal_5g(data, mode_force=mode_force)
    maj_affichage_5g(m5g)
    parts = topic.split('/')
    if topic.startswith('swarm/'):
        drone = parts[1]
        last_rx[drone] = time.monotonic()
        _memoriser_reseau(drone, m5g)
        if topic.endswith('/health'):
            traiter_sante(drone, topic, data, m5g)
        elif topic.endswith('/objects'):
            risks = {r.get('object_id'): r for r in data.get('risks', []) if isinstance(r, dict)}
            for obj in data.get('objects', []):
                if not isinstance(obj, dict) or not obj.get('object_id') or not obj.get('position'):
                    continue
                oid = obj['object_id']
                item = dict(obj)
                item.update(risks.get(oid, {}))
                item['_rx'] = time.monotonic()
                # Journaliser un changement de sources ou de corroboration.
                score = _finite_number(item.get('fusion_confidence'))
                if score is not None:
                    sig = (tuple(sorted(map(str, item.get('fusion_sources') or []))),
                           bool(item.get('fusion_corroborated')),
                           bool(item.get('iot_context_ids')))
                    key = (drone, oid)
                    if sig != fusion_signatures.get(key):
                        fusion_signatures[key] = sig
                        journal_coordination('fusion', topic, dict(item, sender=drone,
                            event=f"Fusion {score:.2f} | sources : {', '.join(sig[0]) or 'aucune'} | corroboré : {sig[1]}"), m5g)
                objets[oid] = item
        else:
            etats_drones.setdefault(drone, {}).update(data)
    elif topic.startswith('iot/'):
        resume_iot.config(text=f"IoT : {data.get('state', 'UNKNOWN')} | Alertes : {data.get('alert_count', 0)} | ACK : {data.get('confirmation_count', 0)} | En attente : {data.get('pending_alerts', 0)}")
        if data.get('pos') is not None:
            positions_entites['iot'] = _extraire_xy(data['pos'])
    else:
        tag = 'handover' if topic == 'mission/handover' else 'mission'
        journal_coordination(tag, topic, data, m5g)
        if tag == 'mission' and data.get('mission_id'):
            ident = data['mission_id']
            missions.setdefault(ident, {}).update(data)
            recent = list(missions.items())[-3:]
            resume_missions.config(text='Missions : ' + ' | '.join(f"{i}: {m.get('command', '')} {m.get('status', m.get('state', m.get('mission_state', '')))}" for i,m in recent))


def _actualiser():
    carte_dirty = False
    mode_force = 'AUTO'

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

        if topic in ('mission/assistance', 'mission/cross_check') or topic.startswith('mission/resync/') or topic.endswith('/observation_replay'):
            traiter_cooperation(topic, data, mode_force)
            continue

        if topic.endswith(('/objects', '/heartbeat', '/status', '/health')) or topic.startswith(('mission/command/', 'mission/status/', 'mission/result/')) or topic == 'mission/handover':
            traiter_coordination(topic, data, mode_force)
            carte_dirty = True
            continue

        if topic == TOPIC_CONFIRMATION:
            try:
                id_ = str(data['id_alerte'])
                x, y = _extraire_xy(data.get('position_voiture'))
                ts_raw = float(data.get('timestamp') or datetime.now().timestamp())
                if not all(map(math.isfinite, (x, y, ts_raw))) or not id_.strip():
                    raise ValueError()
                m5g = evaluer_canal_5g(data, slice_defaut='URLLC', mode_force=mode_force)
                ts = ts_raw
                heure = datetime.fromtimestamp(ts).strftime('%H:%M:%S.%f')[:-3]
            except (KeyError, TypeError, ValueError, OverflowError, OSError):
                info.config(text='Confirmation incomplète ou invalide ignorée')
                continue

            if data.get('confirmation_type', 'ACK_RECEPTION') != 'ACK_RECEPTION':
                journal_coordination('confirmation_visuelle', topic, data, m5g)
                continue
            if id_ in confirmations:
                continue
            confirmations[id_] = {'timestamp': ts}

            maj_affichage_5g(m5g)

            conf_par = _normaliser_nom_drone(str(data.get('confirmateur', 'drone_2')))
            source_aff, _ = _formater_source(conf_par, 'confirmation')
            d = delai(id_)
            valeurs = (
                heure,
                id_,
                source_aff,
                f'({x:g}, {y:g})',
                _format_5g(m5g),
                'ACK réception (pas validation visuelle)',
                f'{d:.2f}' if d is not None else '—',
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
            source_aff, _ = _formater_source(str(data.get('source') or 'drone_1'), 'alerte')
            valeurs = (heure, id_, source_aff, f'({x:g}, {y:g})', _format_5g(m5g), str(data.get('alerte', 'Alerte')), '—')
            _ajouter_evenement('alerte', id_, valeurs, m5g)
            rafraichir()
            continue

        if '/alert' in topic and topic.startswith('iot/sensors/'):
            sensor_id = str(data.get('sensor_id') or topic.split('/')[2])
            x, y = _extraire_xy(data.get('pos'))
            ts = float(data.get('timestamp') or data.get('ts_unix') or datetime.now().timestamp())
            heure = datetime.fromtimestamp(ts).strftime('%H:%M:%S.%f')[:-3]
            id_ = str(data.get('id_alerte') or f"{sensor_id}-{int(round(ts * 1000))}")

            positions_entites['iot'] = (x, y)
            carte_dirty = True

            if id_ in alertes:
                continue
            alertes[id_] = {'timestamp': ts}

            m5g = evaluer_canal_5g(data, slice_defaut='URLLC', mode_force=mode_force)
            maj_affichage_5g(m5g)

            source_aff, _ = _formater_source(sensor_id, 'iot')
            statut = str(data.get('message') or data.get('event') or 'Alerte IoT')
            valeurs = (heure, id_, source_aff, f'({x:g}, {y:g})', _format_5g(m5g), statut, '—')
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
            _memoriser_reseau(drone, m5g)

            last_rx[drone] = time.monotonic()
            if not est_det:
                etats_drones.setdefault(drone, {}).update(data)
            else:
                dets = data.get('detections', [])
                resume = ', '.join(f"{d.get('label')} ({float(d.get('conf', 0.0)):.2f})" for d in dets) or 'Détection'
                if dets:
                    event = dict(data, event=resume)
                    journal_coordination('detection', topic, event, m5g)

    for drone, label in [('drone_1', etat_d1), ('drone_2', etat_d2)]:
        if drone not in last_rx:
            continue
        age = time.monotonic() - last_rx[drone]
        state = ('LOST' if age >= config.COMMUNICATION_LOST_TIMEOUT_S else
                 'DEGRADED' if age >= config.COMMUNICATION_DEGRADED_TIMEOUT_S else 'CONNECTED')
        previous = link_states.get(drone)
        link_states[drone] = state
        if previous is not None and previous != state:
            carte_dirty = True
            journal_coordination('link', 'communication', {'sender': drone, 'event': f'{previous} -> {state}'},
                                 evaluer_canal_5g({}))
    for oid in list(objets):
        if time.monotonic() - objets[oid]['_rx'] > 5:
            del objets[oid]
            carte_dirty = True

    afficher_drones()
    afficher_fusion()
    if carte_dirty:
        dessiner()



def actualiser():
    try:
        _actualiser()
    except (ValueError, TypeError, KeyError, IndexError, OverflowError) as exc:
        info.config(text=f"Message invalide : {exc}")
    finally:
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
                'Type_evenement',
                'ID',
                'Source',
                'Position',
                'Lien_5G',
                'Statut',
                'Slice_5G',
                'Latence_5G_ms',
                'Etat_Lien_5G',
                'Delai_confirmation_ms',
                'Sante', 'Batterie_pct', 'Defauts', 'Disponible',
                'Fusion_score', 'Fusion_sources', 'Fusion_observateurs',
                'Fusion_corroboration', 'Origine_mission',
            ])
            for tag, id_, valeurs, m5g in historique:
                d = delai(id_) if tag == 'confirmation' else None
                writer.writerow([
                    valeurs[0],
                    tag,
                    valeurs[1],
                    valeurs[2],
                    valeurs[3],
                    valeurs[4],
                    valeurs[5],
                    m5g.get('slice', ''),
                    f"{m5g['latency_ms']:.1f}" if m5g.get('latency_ms') is not None else '',
                    m5g.get('link_state', 'ACTIF'),
                    f'{d:.3f}' if d is not None else '',
                    m5g.get('health_state', ''),
                    m5g.get('battery_percent', ''),
                    ', '.join(map(str, m5g.get('faults') or [])),
                    m5g.get('available', ''),
                    m5g.get('fusion_confidence', ''),
                    ', '.join(map(str, m5g.get('fusion_sources') or [])),
                    ', '.join(map(str, m5g.get('fusion_observers') or [])),
                    m5g.get('fusion_corroborated', ''),
                    m5g.get('origin', ''),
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
    objets.clear()
    missions.clear()
    etats_drones.clear()
    last_rx.clear()
    seen_events.clear()
    link_states.clear()
    health_drones.clear()
    health_rx.clear()
    health_signatures.clear()
    network_drones.clear()
    fusion_signatures.clear()
    resume_fusion.config(text='Fusion : aucune observation reçue')
    replay_ids.clear()
    for key in coord_counts:
        coord_counts[key] = 0
    maj_cooperation()
    resume_missions.config(text='Missions : aucune information')
    resume_iot.config(text='IoT : aucun état reçu')
    stats_5g['packets'] = 0
    stats_5g['latencies'].clear()
    positions_entites['drone_1'] = None
    positions_entites['drone_2'] = None
    positions_entites['iot'] = (48.0, -1.0)
    for iid in tableau.get_children():
        tableau.delete(iid)
    etat_d1.config(text='Drone 1 — Maître : Aucun message', fg=TEXT)
    etat_d2.config(text='Drone 2 — Esclave : Aucun message', fg=TEXT)
    lbl_5g_titre.config(text='5G — En attente de données', fg=MUTED)
    lbl_5g_lat.config(text='Latence simulée : N/D   |   Trames : 0', fg=MUTED)
    lbl_5g_perf.config(text='Débit : N/D   |   Pertes : N/D', fg=MUTED)
    rafraichir()
    dessiner()
    info.config(text='Session réinitialisée')


ttk.Button(barre, text='Exporter CSV', command=exporter).pack(side='right', padx=4)
ttk.Button(barre, text='Réinitialiser', command=reinitialiser).pack(side='right', padx=4)
client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id='interface_graphique_v5')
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