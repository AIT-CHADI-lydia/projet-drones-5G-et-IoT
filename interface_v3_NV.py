import tkinter as tk
from tkinter import ttk, filedialog, messagebox
import csv
import json
import queue
import math
from datetime import datetime
import paho.mqtt.client as mqtt

BROKER, PORT = 'localhost', 1883
TOPIC_ALERTE = 'mission/alerte'
TOPIC_CONFIRMATION = 'mission/confirmation'
messages = queue.Queue()
alertes, confirmations = {}, {}
historique = []
voiture = None
BG, NAVY, BLUE = '#0b1220', '#111d2e', '#38bdf8'
PANEL, TEXT, MUTED = '#152337', '#f1f5f9', '#94a3b8'
RED, GREEN, ORANGE = '#f87171', '#4ade80', '#fbbf24'

def on_connect(client, userdata, flags, reason_code, properties):
    if reason_code == 0:
        client.subscribe([(TOPIC_ALERTE, 1), (TOPIC_CONFIRMATION, 1)])
    else:
        messages.put(('connexion', 'Connexion refusée'))

def on_subscribe(client, userdata, mid, reason_codes, properties):
    messages.put(('connexion', 'MQTT connecté' if all(not c.is_failure for c in reason_codes) else 'Erreur d’abonnement'))

def on_disconnect(client, userdata, flags, reason_code, properties):
    messages.put(('connexion', 'MQTT déconnecté'))

def on_message(client, userdata, msg):
    try:
        messages.put((msg.topic, json.loads(msg.payload.decode('utf-8'))))
    except (ValueError, UnicodeError):
        messages.put(('erreur', 'Message JSON invalide ignoré'))

fenetre = tk.Tk()
fenetre.title('Drone Surveillance — Supervision 5G & IoT V3')
w, h = fenetre.winfo_screenwidth(), fenetre.winfo_screenheight()
fenetre.geometry(f'{min(1100,w-40)}x{min(740,h-100)}')
fenetre.configure(bg=BG)
style = ttk.Style(fenetre)
style.theme_use('clam')
style.configure('.', background=PANEL, foreground=TEXT, fieldbackground=PANEL)
style.configure('Treeview', background=PANEL, fieldbackground=PANEL, foreground=TEXT, borderwidth=0)
style.map('Treeview', background=[('selected','#164e63')])
style.configure('TButton', padding=6, background='#164e63', foreground=TEXT)
style.map('TButton', background=[('active','#075985')])
style.configure('Treeview', rowheight=23, font=('Arial', 10))
style.configure('Treeview.Heading', font=('Arial', 10, 'bold'))

entete = tk.Frame(fenetre, bg=NAVY)
entete.pack(fill='x')
# Logo 5G illustratif : quatre barres alignées, sans chevauchement.
logo_5g = tk.Canvas(entete, width=112, height=42, bg=NAVY, highlightthickness=0, bd=0)
logo_5g.place(relx=.97, rely=.5, anchor='e')
for i, hauteur in enumerate((9, 17, 25, 33)):
    x = 4 + i * 14
    logo_5g.create_rectangle(x, 38-hauteur, x+9, 38, fill=BLUE, outline='')
logo_5g.create_text(65, 22, text='5G', anchor='w', font=('Arial',22,'bold'), fill=BLUE)
tk.Label(entete, text='DRONE SURVEILLANCE', font=('Arial',20,'bold'), bg=NAVY, fg='white').pack(pady=(8,0))
tk.Label(entete, text='Station de supervision • 5G & IoT', font=('Arial',11), bg=NAVY, fg='#cbd5e1').pack(pady=(0,8))
connexion = tk.Label(fenetre, text='Connexion MQTT en cours…', bg=BG, fg=TEXT, font=('Arial',10,'bold'))
connexion.pack(pady=3)
reseau=tk.Frame(fenetre,bg=BG)
reseau.pack(fill='x',padx=15,pady=(0,5))
for titre,detail in [('5G — En attente d’intégration','Latence 5G : N/D'),('Performances réseau 5G','Débit : N/D   |   Pertes : N/D')]:
    bloc=tk.Frame(reseau,bg=PANEL)
    bloc.pack(side='left',expand=True,fill='both',padx=3)
    tk.Label(bloc,text=titre,bg=PANEL,fg=BLUE,font=('Arial',10,'bold')).pack(pady=(4,0))
    tk.Label(bloc,text=detail,bg=PANEL,fg=MUTED,font=('Arial',9)).pack(pady=(0,4))
indicateurs = tk.Frame(fenetre,bg=BG)
indicateurs.pack(fill='x',padx=12)
def indicateur(titre,couleur,initial='0'):
    cadre=tk.Frame(indicateurs,bg=PANEL)
    cadre.pack(side='left',expand=True,fill='both',padx=3)
    tk.Label(cadre,text=titre,bg=PANEL,fg=TEXT,font=('Arial',10)).pack(pady=(5,0))
    v=tk.Label(cadre,text=initial,bg=PANEL,fg=couleur,font=('Arial',21,'bold'))
    v.pack(pady=(0,5))
    return v
nb_alertes=indicateur('Alertes reçues',RED)
nb_confirmations=indicateur('Confirmées',GREEN)
nb_attente=indicateur('En attente',ORANGE)
latence=indicateur('Délai moyen MQTT','#c084fc','—')
cadre_drones=tk.Frame(fenetre,bg=BG)
cadre_drones.pack(fill='x',padx=15,pady=5)
etat_d1=tk.Label(cadre_drones,text='Drone 1 — Maître : Aucun message',bg=PANEL,fg=TEXT,font=('Arial',10),pady=6)
etat_d2=tk.Label(cadre_drones,text='Drone 2 — Esclave : Aucun message',bg=PANEL,fg=TEXT,font=('Arial',10),pady=6)
for e in (etat_d1,etat_d2): e.pack(side='left',expand=True,fill='x',padx=3)
carte=tk.Canvas(fenetre,height=130,bg=PANEL,highlightthickness=0)
carte.pack(fill='x',padx=15)
def dessiner(event=None):
    carte.delete('all')
    w=max(carte.winfo_width(),1); h=max(carte.winfo_height(),1)
    def rect(x,y,x2,y2,**kw): return carte.create_rectangle(x*w,y*h,x2*w,y2*h,**kw)
    def texte(x,y,t,**kw): return carte.create_text(x*w,y*h,text=t,**kw)
    for xg in range(0,int(w),24): carte.create_line(xg,0,xg,h,fill='#223047')
    for yg in range(0,int(h),24): carte.create_line(0,yg,w,yg,fill='#223047')
    rect(.015,.05,.49,.95,fill='#12372e',outline=GREEN)
    rect(.51,.05,.985,.95,fill='#39212c',outline=RED)
    texte(.25,.16,'ZONE AUTORISÉE',fill='#86efac',font=('Arial',10,'bold'))
    texte(.75,.16,'ZONE INTERDITE',fill='#fca5a5',font=('Arial',10,'bold'))
    for i,(x,y) in enumerate(((.25,.48),(.87,.64)),1):
        cx,cy=x*w,y*h
        carte.create_line(cx-13,cy-13,cx+13,cy+13,fill=BLUE,width=3)
        carte.create_line(cx-13,cy+13,cx+13,cy-13,fill=BLUE,width=3)
        for dx,dy in ((-13,-13),(13,-13),(-13,13),(13,13)):
            carte.create_oval(cx+dx-7,cy+dy-7,cx+dx+7,cy+dy+7,outline=BLUE,width=2,fill='#164e63')
        carte.create_rectangle(cx-7,cy-9,cx+7,cy+9,fill=BLUE,outline=BLUE)
        texte(x,y+.22,f'DRONE {i}',fill=BLUE,font=('Arial',10,'bold'))
    if voiture:
        x,y,zone=voiture
        cx,cy=(.70 if zone=='interdite' else .39)*w,.48*h
        couleur=RED if zone=='interdite' else GREEN
        carte.create_rectangle(cx-24,cy-11,cx+24,cy+11,fill=couleur,outline=couleur)
        carte.create_rectangle(cx-10,cy-8,cx+10,cy+8,fill='#cbd5e1',outline='')
        for dx in (-18,12):
            for dy in (-14,10): carte.create_rectangle(cx+dx,cy+dy,cx+dx+6,cy+dy+4,fill=NAVY)
        carte.create_text(cx,cy+25,text=f'Voiture ({x:g}, {y:g})',fill=TEXT,font=('Arial',9))
carte.bind('<Configure>',dessiner)

# Le pied et les boutons sont réservés avant le tableau extensible.
pied=tk.Label(fenetre,text='Mode simulation | MQTT local | 5G non intégrée | Carte illustrative',bg=NAVY,fg='white',font=('Arial',9),pady=4)
pied.pack(side='bottom',fill='x')
barre=tk.Frame(fenetre,bg=BG)
barre.pack(side='bottom',fill='x',padx=15,pady=4)
info=tk.Label(barre,text='',bg=BG,fg=MUTED,font=('Arial',9))
info.pack(side='left')
tk.Label(fenetre,text='Historique des événements',bg=BG,fg=TEXT,font=('Arial',12,'bold')).pack(pady=4)
cadre_table=tk.Frame(fenetre,bg=BG)
cadre_table.pack(fill='both',expand=True,padx=15)
colonnes=('heure','id','source','position','statut','delai')
tableau=ttk.Treeview(cadre_table,columns=colonnes,show='headings',height=4)
for col,titre,largeur in zip(colonnes,('Heure','Alerte','Source','Position','Statut','Délai (ms)'),(85,65,85,110,180,90)):
    tableau.heading(col,text=titre); tableau.column(col,width=largeur,minwidth=45,anchor='center')
scroll=ttk.Scrollbar(cadre_table,orient='vertical',command=tableau.yview)
tableau.configure(yscrollcommand=scroll.set)
scroll.pack(side='right',fill='y'); tableau.pack(side='left',fill='both',expand=True)
tableau.tag_configure('alerte',foreground=RED)
tableau.tag_configure('confirmation',foreground=GREEN)

def delai(id_):
    if id_ not in alertes or id_ not in confirmations: return None
    d=(confirmations[id_]['timestamp']-alertes[id_]['timestamp'])*1000
    return d if math.isfinite(d) and d>=0 else None

def rafraichir():
    commun=alertes.keys() & confirmations.keys()
    nb_alertes.config(text=len(alertes)); nb_confirmations.config(text=len(commun)); nb_attente.config(text=len(alertes.keys()-confirmations.keys()))
    valeurs=[d for i in commun if (d:=delai(i)) is not None]
    latence.config(text=f'{sum(valeurs)/len(valeurs):.2f} ms' if valeurs else '—')
    for id_ in commun:
        d=delai(id_)
        iid='confirmation:'+id_
        if tableau.exists(iid): tableau.set(iid,'delai',f'{d:.2f}' if d is not None else 'N/D')

def actualiser():
    global voiture
    for _ in range(200):
        try: topic,data=messages.get_nowait()
        except queue.Empty: break
        if topic=='connexion':
            connexion.config(text=data,fg=GREEN if data=='MQTT connecté' else RED); continue
        if topic=='erreur': info.config(text=data); continue
        if topic not in (TOPIC_ALERTE,TOPIC_CONFIRMATION): continue
        try:
            id_=str(data['id_alerte']); p=data['position_voiture']; x=float(p['x']); y=float(p['y']); ts=float(data['timestamp']); zone=str(data['zone'])
            if not all(map(math.isfinite,(x,y,ts))) or not id_.strip(): raise ValueError()
            heure=datetime.fromtimestamp(ts).strftime('%H:%M:%S.%f')[:-3]
        except (KeyError,TypeError,ValueError,OverflowError,OSError):
            info.config(text='Message incomplet ou invalide ignoré'); continue
        est_alerte=topic==TOPIC_ALERTE
        registre=alertes if est_alerte else confirmations
        if id_ in registre: continue
        registre[id_]={'timestamp':ts}
        tag='alerte' if est_alerte else 'confirmation'
        source='Drone 1' if est_alerte else 'Drone 2'
        statut=str(data.get('alerte','Alerte')) if est_alerte else ('Confirmation simulée' if data.get('mode')=='simulation' else 'Confirmation reçue')
        if est_alerte:
            etat_d1.config(text='Drone 1 : Alerte transmise',fg=RED); voiture=(x,y,zone); dessiner()
        else: etat_d2.config(text='Drone 2 : Confirmation transmise',fg=GREEN)
        valeurs=(heure,id_,source,f'({x:g}, {y:g})',statut,'—')
        tableau.insert('',0,iid=tag+':'+id_,values=valeurs,tags=(tag,))
        historique.append((tag,id_,valeurs))
        rafraichir()
    fenetre.after(100,actualiser)

def exporter():
    chemin=filedialog.asksaveasfilename(defaultextension='.csv',filetypes=[('CSV','*.csv')],initialfile='resultats_iot.csv')
    if not chemin: return
    try:
        with open(chemin,'w',encoding='utf-8-sig',newline='') as f:
            writer=csv.writer(f,delimiter=';'); writer.writerow(['Heure','ID','Source','Position','Statut','Delai_confirmation_ms'])
            for tag,id_,valeurs in historique:
                d=delai(id_) if tag=='confirmation' else None
                writer.writerow((*valeurs[:-1],f'{d:.3f}' if d is not None else ''))
        info.config(text='Export CSV réussi')
    except OSError as exc: messagebox.showerror('Export impossible',str(exc))

def reinitialiser():
    global voiture
    if not messagebox.askyesno('Réinitialisation','Effacer les résultats de cette session ?'): return
    alertes.clear(); confirmations.clear(); historique.clear(); voiture=None
    for iid in tableau.get_children(): tableau.delete(iid)
    etat_d1.config(text='Drone 1 — Maître : Aucun message',fg=MUTED)
    etat_d2.config(text='Drone 2 — Esclave : Aucun message',fg=MUTED)
    rafraichir(); dessiner(); info.config(text='Session réinitialisée')

ttk.Button(barre,text='Exporter CSV',command=exporter).pack(side='right',padx=4)
ttk.Button(barre,text='Réinitialiser',command=reinitialiser).pack(side='right',padx=4)
client=mqtt.Client(mqtt.CallbackAPIVersion.VERSION2,client_id='interface_graphique_v3')
client.on_connect=on_connect; client.on_subscribe=on_subscribe; client.on_disconnect=on_disconnect; client.on_message=on_message
client.connect_async(BROKER,PORT,60); client.loop_start()
def fermer():
    client.disconnect(); client.loop_stop(); fenetre.destroy()
fenetre.protocol('WM_DELETE_WINDOW',fermer)
actualiser(); fenetre.mainloop()
