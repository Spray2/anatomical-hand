# Mano anatomica

Tappa 1: mano comandata dai muscoli. Tappa 2: lesioni (in fondo al file).

Pagina: `public/index.html` (configurazione `hand-web`, porta 8776). Prova del solo motore: `public/probe.html`.
Il server è `tools/serve.py`: chiede al browser di rivalidare pagina, script e modello (`Cache-Control: no-cache`),
mentre il WASM (11 MB) e le mesh restano in cache. Con il server semplice il browser teneva la vecchia `index.html`
(e quindi il vecchio `main.js`) anche dopo le modifiche; con `no-cache` su tutto il WASM si riscaricava ogni volta
(10 s).

## Pila
| Parte | Cosa | Licenza |
|---|---|---|
| Fisica | MuJoCo 3.17.0: Python nel venv `.venv` (mujoco, numpy) e WebAssembly ufficiale `@mujoco/mujoco` 3.17.0 in `public/vendor/mujoco`. La 4.0.0 esiste, ma MyoSim richiede la 3.x; le due versioni restano allineate, così Python e browser danno gli stessi numeri | Apache-2.0 |
| Modello | MyoHand di MyoSim (`vendor/myo_sim`, clonato): avambraccio e mano, 23 articolazioni, 39 muscoli di tipo Hill con tendini che si avvolgono sulle ossa (derivato da Holzbaur 2005 e dal modello 2nd-Hand) | Apache-2.0 |
| Grafica | three.js 0.186.0 da CDN | MIT |

## Come si costruisce il modello
`tools/compose_hand.py` (solo il pacchetto `mujoco`). Il codice Python di MyoSim non viene eseguito: il classificatore
dei permessi lo ha bloccato come codice esterno, quindi il montaggio è riscritto qui leggendo solo i loro XML.
1. **Montaggio del braccio destro** dai quattro componenti XML (asset, tendini, muscoli, catena). Vengono tolti i
   loro `<compiler>`, `<size>` e `<option>`, come fa MyoSim, altrimenti i percorsi delle mesh non si risolvono.
2. **Potatura**, prima di compilare (i tendini della spalla usano punti del torace, che qui non c'è):
   - restano i 39 muscoli di polso e mano;
   - si tolgono i tendini non usati e le geometrie di avvolgimento inutilizzate;
   - si fissa la posa con l'avambraccio in avanti, poi si eliminano le articolazioni di spalla e gomito.
3. **Aggiunte**:
   - la radice del braccio diventa un corpo `mocap`, che la pagina alza, abbassa e ruota;
   - pavimento, tavolo e manubrio;
   - **cuscinetti del palmo**: eminenza tenar, eminenza ipotenar, base del palmo e teste dei metacarpi. MyoSim ha
     volumi di contatto solo lungo le ossa (capsule da 1 cm) e nessuno sul carpo, quindi un oggetto scivolava sotto
     il palmo fino al polso.
4. **Elasticità passiva.** In MyoHand la rigidezza articolare è zero e i muscoli non danno forza passiva nel loro
   campo di lavoro: rilasciato FDS5, il mignolo restava flesso a 88–90° per secondi (la forza passiva di EDC5 col
   dito tutto piegato era 0 N). Ora ogni articolazione ha una molla lineare verso la posa della mano rilassata:

   | Articolazione | k (N·m/rad) | Riposo | Fonte |
   |---|---|---|---|
   | Nocche (MCP), flessione | 0,04 | 40° indice, 45° medio, 50° anulare, 55° mignolo | Shi et al. 2020: MCP dell'indice sano 0,033–0,047 N·m/rad, riposo 40–58°; testi clinici: MCP 45–75° nella mano rilassata |
   | Nocche, abduzione | 0,03 | 0° | stima |
   | Falange media (PIP) | 0,03 | 15° | stima; riposo dai testi clinici (0–20°) |
   | Falange distale (DIP) | 0,015 | 5° | stima; riposo dai testi clinici (0–10°) |
   | Pollice CMC (flessione / abduzione), MP, IP | 0,05 / 0,05, 0,03, 0,015 | 0° / 15°, −10°, −5° | stima |
   | Polso, flessione | 0,4 | 0° | stima |
   | Polso, deviazione | 0,8 | 0° | stima: Formica et al. 2012 la trovano più rigida della flessione |
   | Prono-supinazione | 0,15 | 0° | stima |

   **Smorzamento** (N·m·s/rad): con lo 0,05 di MyoSim un dito rilasciato impiegava circa 4 s (costante di tempo
   1,7 s alla falange media). Valori scelti: 0,01 alle nocche, 0,008 alla falange media, 0,004 alla distale, 0,01
   al pollice, con costanti di tempo di 0,25–0,3 s. Non sono misurati; polso e avambraccio restano come in MyoSim.

   **Risultato**:
   - rilasciato FDS5 dal 100%, il mignolo torna da 92° alla posa di riposo (55° la nocca, 15° la falange media) in
     circa 1 s, senza oscillazioni. I primi 0,1 s sono il rilassamento del muscolo;
   - con tutti i muscoli a zero la mano si mette in posa rilassata (indice 42/13°, mignolo 52/13°);
   - il gesto "Rilassata" coincide con questa posa (errore medio 0,8°, solo 3 muscoli del polso attivi);
   - manubrio: 0,5 kg sale di 17 cm, 1 kg di 16, 2 kg di 13. 3 kg ora richiede la presa al 100% (sale di 12,6 cm),
     all'80% scivola. 5 kg no.
5. **Uscita**: un XML autosufficiente, `public/model/myohand_r.xml`, più 33 mesh (6,9 MB).

Altri strumenti:
- `tools/check_hand.py`: controlli in Python;
- `tools/muscle_map.py`: cosa muove ogni muscolo da solo;
- `tools/inspect_hand.py` e `tools/palm_geometry.py`: geometrie del modello.

## Come si comanda
- **Postura**: un gesto è un insieme di angoli articolari. Ogni 10 ms il controllore:
  1. calcola la coppia necessaria a ogni articolazione: un controllo proporzionale-derivativo moltiplicato per la
     matrice delle masse, più gravità e Coriolis, meno le forze passive;
  2. aggiunge una **rigidezza in N·m/rad** (1 per le dita, 8 per il polso). Il termine moltiplicato per la massa
     muove bene un dito libero, ma contro un oggetto non dà quasi nulla, perché un dito pesa circa 10 g. Senza questa
     rigidezza la presa si fermava a 6 N;
  3. nei gesti di presa (Pugno, Presa) aggiunge una **forza di presa**: a ogni articolazione di flessione una coppia
     fino a 0,8 N·m (nocche), 0,5 (falangi medie), 0,25 (distali), 0,6 e 0,3 per il pollice;
  4. trova le attivazioni muscolari: minimizza |R(a) − τ|² + λ|a|² con 0 ≤ a ≤ limite, dove R(a) = Σ braccio di
     leva × (guadagno · a + forza passiva). Il guadagno di ogni muscolo (`mju_muscleGain`, curve forza-lunghezza e
     forza-velocità) è calcolato in quell'istante, e il sistema si risolve con 30 passate di Gauss-Seidel proiettato.

  Si attivano quindi i muscoli che possono farlo, con i loro bracci di leva e la loro forza reali.
- **Muscoli**: le attivazioni vengono dai cursori, uno per muscolo, più alcuni preset per gruppi.
- **Braccio**: altezza da −7,5 a +12 cm. In più l'avambraccio è ruotato di −25° attorno al proprio asse, passando per
  il polso. Serve perché MyoHand non ha supinatori (né supinatore né bicipite): col palmo in giù la linea delle
  nocche è inclinata di 24° verso il mignolo, e un'impugnatura orizzontale toccava solo anulare e mignolo. Con −25° è
  in piano (0,5° misurati). Nella realtà lo farebbe la rotazione della spalla.

## Risultati (pagina, MuJoCo WASM, passo 2 ms)
- **Gesti**, dopo 1,5 s:

  | Gesto | Errore medio | Errore massimo |
  |---|---|---|
  | Rilassata | 3,4° | 10° |
  | Aperta | 1,9° | 19° (abduzione del pollice) |
  | Pugno | 6,6° | 21° |
  | Pinza | 7,9° | 20° |
  | Indica | 4,5° | 22° |
  | Pollice su | 3,8° | 23° |
  | Polso flesso / esteso | 7,3° / 3,9° | 39° / 10° |
- **Muscoli da soli** (`muscle_map.py`):
  - i flessori profondi chiudono le tre articolazioni del dito a circa 92°;
  - l'opponente porta il pollice in opposizione (CMC −46°, abduzione +41°);
  - i pronatori ruotano l'avambraccio di 55–60°;
  - gli estensori del polso lo estendono di 63°.
- **Sollevamento del manubrio** (impugnatura da 25 mm, sequenza Abbassa → Presa → Alza):

  | Peso | Presa 80% | Presa 100% |
  |---|---|---|
  | 0,5 kg | sale di 17,3 cm | sale di 17,4 cm |
  | 1 kg | 14,8 cm | 16,2 cm |
  | 2 kg | 12,7 cm | 14,7 cm |
  | 3 kg | 12,7 cm | 12,6 cm |
  | 5 kg | resta sul tavolo | resta sul tavolo |

  Arrivano al 100% il flessore profondo e il lombricale del mignolo, gli estensori del polso (ECRB, ECU) e a volte
  l'estensore comune. Gli estensori del polso che si co-attivano durante la presa sono un comportamento reale.
- **Velocità**: 21–29 volte il tempo reale senza controllore, circa 8,5 volte con il controllore attivo.

**La sequenza "Solleva il manubrio" prepara da sola lo stato di partenza.**

| Cosa fa | Perché |
|---|---|
| Passa in modalità Postura | in modalità Muscoli non succedeva nulla, perché la sequenza comanda gesti |
| Riporta il braccio all'altezza iniziale | se era già abbassato, la mano riscendeva prima di aprirsi |
| Aspetta che la mano aperta sia ferma (velocità media sotto 0,05 rad/s per 0,3 s) | dopo "Polso flesso" il pollice non era ancora assestato, toccava l'impugnatura dall'alto e la presa falliva |
| Rimette sempre il manubrio al suo posto prima di scendere | premendo due volte, il manubrio cadeva dalla mano aperta e restava spostato |
| Alla fine scrive l'esito tra le misure | sollevato di quanti centimetri, oppure scivolato e perché |

Provata dopo ogni gesto, in modalità Muscoli, col braccio abbassato e premendo tre volte di fila: sempre sollevato
(1 kg, 15 cm).

## Cosa non ha funzionato (ed è utile saperlo)
- **Palla presa dall'alto col palmo in giù**: il palmo si appoggia sulla sfera, le dita restano sopra l'equatore e il
  pollice non si oppone, quindi la palla scivola. Per questo l'oggetto è diventato un manubrio.
- **Manubrio con dischi tondi**: rotola via dalle dita; con piastre quadrate no.
- **Impugnatura da 28 mm**: le dita di questo modello la avvolgono male e regge al massimo 1 kg; con 25 mm arriva a
  3 kg.

## Limiti noti (da affrontare nelle prossime tappe)
- **Mancano i supinatori**: la supinazione attiva è impossibile, compensata con la rotazione della spalla.
- **Niente meccanismo estensore**: lombricali e interossei agiscono solo sulle nocche. Nella mano vera estendono anche
  le falangi.
- **Escursioni del modello più strette di quelle reali**: il polso va da −45° a +45° (reale: 70–80°) e la
  deviazione da −10° a +25° (dal 2026-12-25 da −30° a +20°: vedi "Limiti di deviazione del polso").
- **Elasticità passiva lineare**: le rigidezze delle falangi, del pollice, del polso e dell'avambraccio sono stime. I
  tessuti veri sono non lineari e più rigidi vicino ai limiti articolari (Esteki e Mansour 1996).
- **Tessuti molli rigidi**: polpastrelli e palmo sono capsule ed ellissoidi rigidi, senza deformazione né pressione
  di contatto (tappa 3).
- **5 kg non si sollevano**, mentre una persona li solleva: limiti del controllore (nessun riflesso che aumenti la
  presa quando l'oggetto scivola) e dei contatti rigidi. Va rivisto con i tessuti molli.
- **Niente lesioni**: le soglie di rottura di tendini, legamenti e ossa arrivano alla tappa 2.

---

# Tappa 2: lesioni

Sezione "Traumi" nel riquadro di sinistra, scheda "Lesioni" a destra. "Guarisci" annulla le lesioni; "Ripristina"
annulla le lesioni e riporta tutto all'inizio.

## Cosa si misura (a ogni passo di 2 ms)
- **Ossa delle dita e metacarpi**: la forza di contatto esterna su ciascun osso (oggetto, tavolo, pavimento), cioè lo
  schiacciamento o il colpo.
- **Radio distale**: la forza che il radio riceve dal carpo (`cfrc_int` dei suoi figli dopo `mj_rnePostConstraint`).
- **Placche volari** (metacarpofalangea e interfalangea prossimale): la coppia sul fermo di estensione (forza del
  vincolo di limite articolare), meno la parte spinta dai muscoli della mano stessa. Senza il meccanismo estensore,
  l'estensore comune preme le interfalangee sui loro fermi ogni volta che si raddrizza la nocca: è un artefatto del
  modello e non deve rompere tessuti.
- **Inserzione del flessore profondo**: la forza del muscolo-tendine.
- **Polpastrelli**: la forza di contatto esterna sulla falange distale.
- **Media**: su 4 ms (due passi) contro i picchi di un singolo passo del risolutore.

## Soglie
| Tessuto | Soglia | Fonte |
|---|---|---|
| Radio distale, caduta sulla mano tesa | 2,27 kN (dal 25/12 dipende dalla direzione, vedi in fondo) | Chiu & Robinovitch 1998, J Biomech (dati raccolti da Frykman, Spadaro, Myers: 2,27 ± 0,88 kN); Burkhart 2012: 2,14 kN dinamico |
| Metacarpo, flessione a tre punti | 800 N | media di due serie su cadavere: 442 ± 328 N (AAHS 2020, età 19–49) e 1152 ± 521 N (Pianta 2013) |
| Falangi, schiacciamento | 500 N | Hohendorff 2012, Injury: 500 N di chiusura danno fratture (2013: media 1485 N, minimo 467 N) |
| Polpastrello, contusione | 300 N | Hohendorff 2012: a 300 N contusione cutanea e lesioni superficiali |
| Inserzione del flessore profondo | 400 N | Felder 2013, J Hand Microsurg: 263–548 N |
| Placca volare interfalangea prossimale | 0,7 N·m | STIMA: nessun valore per la placca integra; circa 140 N (collaterale 80–180 N, Kubota 2025) a 5 mm dall'asse |
| Placca volare metacarpofalangea | 1,0 N·m | STIMA: circa 170 N (collaterali del pollice 170–187 N) a 6 mm |

Quasi tutti i donatori avevano tra 50 e 90 anni, quindi per un giovane sono limiti inferiori. I valori dipendono anche
dalla velocità di carico.

## Conseguenze
| Lesione | Effetto |
|---|---|
| Tendine rotto | il muscolo non trasmette più forza (guadagno e forza passiva a zero); il percorso diventa grigio |
| Placca volare rotta | l'articolazione perde il fermo di estensione (fino a −60°) e si iperestende sotto carico; anello rosso sull'articolazione |
| Frattura | l'osso diventa rosso; il dolore limita i muscoli di quel raggio al 20% (tutta la mano al 30% per il polso) |
| Contusione | il tessuto molle del polpastrello diventa viola |

## Modifiche al modello per i traumi (`compose_hand.py`)
- **Braccio**: non è più un corpo mocap, cioè di massa infinita. È un corpo con massa su una guida verticale,
  comandata da un attuatore di posizione (`arm_lift`), con 3 kg in più al gomito. Ha anche una rotazione attorno al
  gomito (`arm_tilt`); la rotazione di −25° dell'avambraccio è ora dentro il modello. Nella caduta l'attuatore della
  guida si spegne e il braccio cade col suo peso.
- **Martello** (testa 0,45 kg più manico 0,15 kg) e **pallone da basket** (0,6 kg, 12 cm di raggio), parcheggiati sul
  pavimento finché non servono.
- **Rigidezza dei contatti**: quella predefinita di MuJoCo (costante di tempo 0,02 s) equivale a circa 1,7 N/mm
  contro un martello da 0,6 kg (320 N a 10 m/s, misurati). Dita, tavolo, manubrio e martello passano a 0,005 s
  (circa 24 N/mm, l'ordine di pelle e polpastrello sopra l'osso). I cuscinetti del palmo restano morbidi (0,02 s):
  con 0,005 una caduta da 10 cm rompeva il radio (3,4 kN).
- **Fermi di iperestensione**: metacarpofalangea a −30° (la mano reale si iperestende di 20–45°). Interfalangee a 0°
  come in MyoSim: con −10° e −15° il gesto "Aperta" si appoggiava ai fermi, per l'estensore senza muscoli intrinseci.
- **Capsule dell'avambraccio** accorciate dal lato del polso: arrivavano oltre il palmo, e cadendo sulla mano toccava
  terra l'avambraccio.

## Gli scenari e cosa danno (pagina, MuJoCo WASM)
**Caduta sulla mano tesa**
- Preparazione: avambraccio inclinato di 50° verso il basso, polso esteso di 40° (gesto "Parata"). Il braccio
  scende finché il palmo tocca, risale dell'altezza scelta e cade col suo peso e con la massa aggiunta (la quota di
  peso corporeo).
- La tabella qui sotto è della tappa 2. Dal 14/11 il pollice della Parata è raccolto: i valori attuali sono nella
  sezione "Soglia della caduta" in fondo.

| Caduta | Massa sul braccio | Impatto | Forza al radio | Esito |
|---|---|---|---|---|
| 6 cm | 7,6 kg | 1,0 m/s | 1,1 kN | nessuna lesione (49%) |
| 10 cm | 7,6 kg | 1,4 m/s | 1,5 kN | nessuna (63%) |
| 20 cm | 7,6 kg | 1,9 m/s | 1,5 kN | nessuna (70%) |
| 20 cm | 14,6 kg | 2,0 m/s | 2,5 kN | frattura del radio distale |
| 33 cm | 24,6 kg | 2,5 m/s | 3,7 kN | frattura |

  Le cadute reali da in piedi danno 2–4 kN alla mano, con impatti a 2–3 m/s.

**Martellata**
- La mano rilassata è appoggiata al tavolo e un martello da 0,6 kg colpisce di faccia (3,2 × 3,2 cm) la falange
  media dell'indice; con dita curve la faccia prende indice e medio.

| Velocità del colpo | Esito |
|---|---|
| 2 m/s | nessuna lesione (polpastrello del medio al 50%) |
| 4 m/s | al limite della contusione (99%) |
| 6 m/s | contusione del polpastrello |
| 9 m/s | falange prossimale dell'indice al 95% |
| 12 m/s | frattura della falange prossimale dell'indice, rottura della placca volare dell'interfalangea prossimale |

**Pallonata**
- Il braccio sale di 6 cm e un pallone da 0,6 kg colpisce il polpastrello dell'indice teso, da davanti e appena dal
  basso.

| Velocità | Esito |
|---|---|
| 3 m/s | nessuna lesione |
| 6 m/s | contusione del polpastrello |
| 10 m/s (36 km/h) | frattura della falange distale, rottura della placca volare della metacarpofalangea, contusione |
| 15–20 m/s | le stesse lesioni, con carichi maggiori |

Gesti e manubrio sono invariati dopo le modifiche (1 kg sale di 18 cm, 3 kg di 16 cm con presa al 100%), senza
lesioni spurie.

## Cosa non si può ancora simulare (e perché)
- **Frammenti mobili**: una frattura segna l'osso e inibisce i muscoli, ma l'osso non si divide in due pezzi (servirebbe
  dividere mesh e corpi nel modello).
- **Dito a martello e lesione della bandelletta centrale**: MyoHand non ha il meccanismo estensore; la bandelletta
  centrale regge 156 N (Maslow 2022).
- **Scafoide**: nei cadaveri si frattura con il polso esteso a 95–100°, ma il polso del modello arriva a 45°.
- **Legamento collaterale ulnare del pollice** (pollice dello sciatore, 169–189 N): manca il grado di libertà di
  abduzione della metacarpofalangea del pollice.
- **Distacco del flessore profondo**: la forza di un muscolo di Hill in allungamento arriva a 1,2 volte la massima
  (fino a circa 285 N), sotto i 400 N della soglia. La barra c'è, ma resta bassa.
- **Le rigidezze dei contatti** (0,005 / 0,02 s) e la massa equivalente nella caduta decidono i picchi: sono scelte,
  confrontate con gli ordini di grandezza della letteratura ma non tarate su una prova specifica.
- **Placche volari**: le soglie sono stime.

## Stress test della tappa 2 (11/11/2026)

| Prova | Esito |
|---|---|
| Tre traumi di fila senza guarire (pallone 10 m/s, martello 12 m/s, caduta 20 cm con 10 kg) | regge: nessun valore non finito, nessun avviso di MuJoCo, articolazioni dentro i limiti |
| Mano ferita: flessore profondo dell'indice rotto, poi pugno | la falange distale resta a 5° (sana: 90°), corretto perché è l'unico flessore di quell'articolazione |
| Mano ferita: placca volare dell'interfalangea prossimale rotta, poi mano aperta | l'articolazione si iperestende di 15° (instabile) |
| Manubrio da 1 kg con indice e medio senza flessore profondo | si solleva (lavorano i flessori superficiali) |
| Manubrio da 1 kg con il radio rotto | prima si sollevava (inibizione al 30%); ora scivola, con il messaggio "il dolore limita i muscoli" |
| Valori estremi: pallone 25 m/s, martello 1,5 kg a 12 m/s (108 J), caduta 33 cm con 34,6 kg | regge; velocità articolari fino a 150 rad/s solo durante l'urto, nessun avviso |
| Passo dimezzato (2 → 1 ms), lesioni disattivate | carichi su ossa e polso: da −11% a +4% (pollice nella caduta −21%); placche volari: da +19% a +44% |
| Placche volari con fermo articolare più rigido (solref 0,005) | variazione col passo ±16–18%, ma carichi 3–6 volte più alti: dipendono da una rigidezza che non conosciamo |
| Ripetibilità (stesso trauma due volte) | picchi identici, stesse lesioni |
| 12 s a riposo, poi 12 s di pugno | nessuna lesione spuria (carico massimo: radio al 28% col pugno) |
| Velocità nel pannello del browser | 1,9× il tempo reale con tutto attivo, 2,7× senza lesioni, 4,8× senza controllore |

**Difetti trovati e corretti**
- Il riepilogo di un trauma elencava anche le lesioni dei traumi precedenti; ora mostra solo quelle che ha causato.
- Il picco smetteva di aggiornarsi appena un tessuto si rompeva; ora continua.
- La media contro i picchi era "due passi", quindi variava col passo di calcolo. Ora vale 4 ms per tutti e 10 ms
  per i legamenti, il cui carico è impulsivo.
- Il periodo del controllore era "5 passi"; ora è 10 ms fissi.
- Inibizione da dolore portata dal 20–30% al 10%: con il 30% la mano sollevava 1 kg col radio rotto. È una scelta,
  non una misura.
- Le placche volari sono segnate "(stima)" nella scheda Lesioni.
- API di MuJoCo per il browser: `data.warning` è un riferimento interno. Chiamare `.delete()` su di esso manda in
  crash il WASM; va letto senza liberarlo.

**Cosa resta aperto**
- **Placche volari**: la previsione meno affidabile. Il carico dipende dalla rigidezza del fermo articolare e dal
  passo, e la soglia è stimata. Le ossa invece sono solide.
- **Velocità**: lo stesso calcolo JavaScript gira 3,8 volte più lento nel pannello del browser che in Node sullo
  stesso computer (1605 ms contro 423 ms), e il modello in Python nativo va a 32 volte il tempo reale. Il pannello
  è rallentato dal sistema, e in un browser normale la pagina dovrebbe andare circa 4 volte più veloce. Il
  controllo delle lesioni costa comunque il 30%, soprattutto per la lettura dei contatti (81 µs per passo con 14
  contatti): è il primo punto da ottimizzare se servirà margine.

# Tappa 3: tessuti molli (polpastrelli deformabili)

I cinque polpastrelli sono ora solidi deformabili: un `flexcomp` di MuJoCo per dito (ellissoide 3×3×3 nodi,
`dof="trilinear"`, cioè 8 nodi che muovono 27 vertici). Le dita toccano il mondo solo con i polpastrelli; le capsule
rigide delle falangi distali sono state accorciate di 2 mm e il polpastrello sporge 4 mm oltre la punta. Il palmo
resta un contatto rigido "morbido" (solref 0,02): un secondo solido deformabile costerebbe altrettanto e la caduta
è già nell'ordine di grandezza dei dati (vedi sotto).

## Come è fatto (`compose_hand.py`, sezione 3b)
- Ogni polpastrello è un ellissoide di semiassi 14 × 7 × 3 mm per l'indice (lungo il dito, di traverso, spessore). Il
  centro sta 5,8 mm sul lato palmare dell'asse dell'osso. Massa 1,5 g, E = 1e5 Pa, ν = 0,45, smorzamento 0,002.
  E e spessore si cambiano con le variabili d'ambiente `PULP_E` e `PULP_T`.
- I 4 nodi dorsali sono fissati all'osso con `<pin id="1 3 5 7"/>`. I nodi palmari sono liberi.
- Ogni flex sta dentro un corpo `pulpframe_<osso>` con `childclass="main"`. Senza, la classe `myoarm` rendeva
  limitati i giunti dei nodi e la compilazione falliva ("range[0] should be smaller than range[1]").
- Gruppi di contatto: le capsule della mano hanno contype 1 e conaffinity 0, i polpastrelli contype 2 e
  conaffinity 0, oggetti e superfici conaffinity 3. I polpastrelli quindi non toccano le ossa né si toccano tra loro.
- Opzioni obbligate dal flex trilineare: `integrator="discrete"` (con implicit/implicitfast l'elasticità del flex
  non è più integrata implicitamente e il modello esplode) e `solver="CG"` (Newton non supporta i nodi
  interpolati). Gesti e sollevamento sono identici con i nuovi integratore e solutore.
- Un flex con elasticità non si può attaccare a un mocap: i banchi di prova usano un giunto prismatico con
  attuatore di posizione.

## Taratura con la letteratura
Banco: `tools/flex_probe.py --dofs trilinear --count "3 3 3" --mass 0.0015 --spacing "0.014 0.007 0.003" --pos "0 0 -0.0058"`.
È lo stesso polpastrello dell'indice, premuto su un piano.

| Affondamento | Modello (E = 1e5) | Dallard 2018, in vivo, RM, n=5 | Wu 2003, carico rapido, n=4 |
|---|---|---|---|
| 0,9 mm | 0,7 N | – | ≈ 0,2 N a 1 mm |
| 1,8 mm | 2,0 N | **2 N** (1,8 ± 0,3 mm) | ≈ 1,0–1,3 N a 2 mm |
| 2,7 mm | 3,5 N | – | 4,0 N a 3 mm |
| 3,1 mm | 4,8 N | **4 N** (3,1 ± 0,2 mm) | – |

- Il modello ricalca Dallard 2018 (J Biomech 67:166): è esatto a 2 N e più rigido del 19% a 4 N. Rispetto a Wu
  2003 è più rigido. Gli studi differiscono tra loro di diverse volte a 1 mm (Wu ≈ 0,2 N; Pawluk & Howe 1999 e
  Jindrich 2003 0,65–1,1 N). Ho tarato su Dallard e considero gli altri come banda.
- Lo spessore del polpastrello (6 mm, di cui 4,8 mm sotto l'osso) corrisponde a quello misurato: 6,4 ± 0,8 mm
  (Dallard 2018).
- **E conta poco.** Da 1e5 a 3e4 Pa la forza a 2 mm scende solo da 2,0 a 1,7 N. Gran parte della cedevolezza viene
  dalla penetrazione del contatto morbido di MuJoCo sui vertici leggeri del flex. La taratura vale quindi per la
  coppia "flex + contatto" (solref 0,005), non per il modulo da solo.
- **Caduta sulla mano** (5–6 cm, 7,7 kg sul braccio, impatto a 1,0 m/s): forza mano-tavolo 675 N. Choi &
  Robinovitch 2011 misurano 356–590 N in cadute da 5 cm rilasciando il busto (n=13). Il palmo del modello è quindi
  un po' rigido (+14% sul limite alto). Resta così perché le soglie della tappa 2 sono state verificate con questa
  rigidezza.

## Risultati con i polpastrelli
- **Costo**: 186 µs per passo in Python nativo (10,7× il tempo reale), contro 62 µs senza polpastrelli. Ogni
  polpastrello in contatto costa circa 50 µs. Nel pannello del browser, con la pagina visibile, i gesti vanno a
  2,2–3,2× il tempo reale.
- **Gesti** (errore medio/massimo in gradi dopo 1,5 s): riposo 2,2/5,1, pugno 6,4/20,6, aperta 2,2/11,6, pinza
  12,1/27,3, presa 7,3/22,9. La pinza è peggiorata e la causa non è stata indagata. I polpastrelli non collidono
  tra loro (contype 2, conaffinity 0): nella pinza pollice e indice si compenetrano invece di schiacciarsi. Per
  vedere due polpastrelli che si premono a vicenda serve dare ai flex conaffinity 2, al prezzo di altri contatti.
- **Manubrio**: 1 kg sale di 17 cm, 2 kg e 3 kg di 16 cm, senza lesioni.
- **Traumi**: la caduta (fino alla frattura del radio a 20 cm con 10 kg, 2,5 kN) e il pallone (3/6/10 m/s)
  danno gli stessi esiti della tappa 2.
- **Martellata**: con la mano appoggiata sui polpastrelli morbidi, la nocca interfalangea prossimale del medio sta
  6 mm più in alto di quella dell'indice. La faccia da 3,2 cm la prendeva in pieno: frattura del medio già a 4 m/s
  (1 kN). Ora il martello si sposta verso il pollice quanto basta perché la faccia non tocchi il medio (raggio 8 mm
  + mezza faccia 16 mm).

| Martello 0,6 kg | Tappa 2 | Tappa 3 |
|---|---|---|
| 2 m/s | nessuna | nessuna |
| 4 m/s | contusione al 99% | nessuna (placca volare IFP al 60%) |
| 6 m/s | contusione del polpastrello | rottura della placca volare IFP dell'indice (stima) |
| 9 m/s | falange prossimale al 95% | frattura della falange prossimale dell'indice, placca volare, contusione |
| 12 m/s | frattura della falange prossimale, placca volare | come a 9 m/s, più la falange distale |

  Ora il colpo cade tutto sull'indice. Prima era diviso tra due dita, perciò i carichi sono più alti.

## Cosa non è stato fatto, e perché
- **Contusione da pressione**: la letteratura non dà una soglia di contusione in kPa. Le soglie di pressione
  disponibili sono di dolore: polpastrello 676 ± 410 kPa (Behrens & Pliske 2019), tenar 257–290 kPa (Pan 2024).
  L'area di contatto con 9 vertici sulla faccia palmare è troppo grossolana: a 1–2 N l'area reale è di
  124–188 mm² (Delhaye 2014). La contusione resta sulla forza (300 N, tappa 2).
- **Viscoelasticità**: il polpastrello reale dissipa l'80–86% dell'energia a ogni colpetto (Jindrich 2003) e la sua
  forza di picco cresce del 50–75% con la velocità (Wu 2003). Qui c'è solo lo smorzamento del contatto e del flex.
  Non è stato tarato.
- **Palmo deformabile**: rimandato. I moduli del palmo e dell'eminenza ipotenar sono una lacuna della letteratura
  (solo Spartacus 2021 sul trapezio: 0,16–0,26 N/mm con un indentatore da 3 mm).
- **Attrito**: resta 1 (MuJoCo). I dati vanno da 0,23 (primo contatto su vetro) a 1,3–2,4 (strisciamento su vetro).
  Variano molto con il sudore e la forza (Adams 2013, Seo & Armstrong 2009, Delhaye 2014).

# Tappa 4: rete del sangue

Arterie, vene e capillari della mano formano un circuito pulsante di resistenze e capacità (modello a parametri
concentrati, "0D/1D"). È accoppiato alla meccanica in tre punti:
- la posizione dei vasi, che segue le ossa, determina la gravità;
- i contatti schiacciano i letti capillari;
- lacci e compressioni schiacciano i vasi.

In cambio il circuito restituisce il colore dei tessuti, il polso e il sanguinamento. Costo: circa 5% del passo di
MuJoCo (il circuito avanza ogni 4 ms).

## La rete (`tools/compose_vessels.py` → `public/model/vessels.json`)
- **Dimensioni**: 109 nodi fissati alle ossa (coordinate locali del corpo, calcolate nella posa di riposo), 98 vasi e
  18 letti capillari: 5 polpastrelli, 9 falangi, tenar, ipotenar, palmo, dorso.
- **Anatomia (schema classico)**:
  - l'arteria ulnare forma l'arcata palmare superficiale, chiusa dal ramo palmare superficiale della radiale;
  - la radiale passa nella tabacchiera anatomica e forma l'arcata profonda, chiusa dal ramo profondo dell'ulnare;
  - tre digitali palmari comuni, raggiunte dalle metacarpali palmari, si dividono nelle digitali proprie, due per
    dito, che si uniscono in un'arcata nel polpastrello;
  - il pollice ha la principale del pollice, il lato radiale dell'indice la radiale dell'indice;
  - le vene sono dorsali: digitali dorsali, metacarpali dorsali, arcata venosa dorsale, cefalica e basilica.
- **Semplificazioni**:
  - le vene comitanti e le vene palmari non sono disegnate;
  - il raggio delle vene digitali è quello equivalente al fascio di vene in parallelo di un dito: una sola vena da
    0,6 mm farebbe cadere 17 mmHg per falange e porterebbe i capillari a 37 mmHg;
  - l'arcata superficiale è completa, come nel 72–86% delle mani.

| Vaso | Diametro nel modello | Letteratura |
|---|---|---|
| Radiale al polso | 2,5 mm | 2,0–3,2 mm (ecografia, n=105 e n=565; RM 3,05 mm) |
| Ulnare al polso | 2,6 mm | 1,9–2,7 mm |
| Arcata palmare superficiale | 1,9–1,2 mm | 1,86 ± 0,08 mm (calchi, 40 mani; Simić 2024) |
| Digitali palmari comuni | 1,7 mm | 1,72 ± 0,08 mm (Simić 2024) |
| Ramo profondo dell'ulnare | 1,9 mm | 1,90 ± 0,36 mm (Dawani 2022) |
| Metacarpali palmari | 1,1 mm | 1,09–1,18 mm (Dawani 2022) |
| Principale del pollice | 1,24 mm | 1,24 mm (fonte secondaria) |
| Digitali proprie | 1,2–1,0 mm | 0,70 mm (ecografia) – 1,38 mm (RM) |
| Rami del polpastrello | 0,6 mm | 0,3–0,7 mm (Venkatramani 2011) |
| Cefalica / basilica al polso | 3,6 / 2,9 mm | 3,6 / 2,9 mm (Araujo 2009) |

## Il circuito (`public/blood.js`)
- **Vasi**:
  - resistenza di Poiseuille (viscosità apparente 3,5 mPa·s: Pries, 3,1–3,2 volte il plasma nei vasi da 0,5–1 mm);
  - capacità dalla distensibilità di volume: 0,002/mmHg per le arterie, 0,03/mmHg per le vene. Sono stime, perché
    la distensibilità delle digitali e la cedevolezza venosa non sono state trovate in numeri.
- **Letti capillari**: arteriole → nodo del letto (il sangue capillare del tessuto) → venule.
  - Le resistenze sono tarate in modo che ogni letto porti la sua quota del flusso della mano.
  - La pressione capillare sta al 15% tra vene e arterie, circa 20 mmHg. Nella plica ungueale l'apice misura
    10,5–22,5 mmHg (Shore 2000); il dato del 1942 è 30 mmHg sul ramo arterioso e 22 sul venoso.
  - La capacità dà il tempo di riempimento.
- **Compressione**: un vaso schiacciato segue una "legge del tubo" e resta aperto finché la pressione all'ingresso
  supera quella esterna (resistore di Starling). Così:
  - premendo un polpastrello, il sangue esce dalle venule;
  - al rilascio, le arteriole lo riempiono subito;
  - un laccio venoso lascia salire le vene solo fino alla pressione del laccio.
- **Pressione sui tessuti**: forza di contatto divisa per l'area di contatto.
  - Polpastrello: area di Delhaye 2014, 124–151 mm² a 1 N, proporzionale a F^0,45.
  - Falangi: 1,5 cm²; palmo: 4 cm² (stime).
- **Gravità**: lungo ogni vaso conta p_a − p_b + ρg(z_a − z_b), circa 0,78 mmHg per cm. Le pressioni al contorno
  dell'avambraccio seguono l'altezza della mano rispetto al cuore (cursore "Mano sul cuore").
- **Contorno**: onda arteriosa 120/80 a 72 battiti/min, pressione venosa 6 mmHg (vena della mano a livello del cuore
  ≈ 5,3 mmHg).
- **Calcolo**: passo implicito (Eulero all'indietro); il sistema di 105 incognite si risolve con Cholesky a profilo
  dopo un riordino Cuthill-McKee inverso (banda 19).
- **Iperemia reattiva**: un letto rimasto senza flusso accumula un "debito" che dilata le arteriole per minuti. Il
  debito si conta una volta per battito sul flusso medio del battito; il flusso sopra il riposo lo ripaga al 10%, e
  svanisce con costante di 100 s (corretto il 14/11, vedi "Sangue: accumuli corretti" in fondo).
- **Volume del letto**: funzione della pressione transmurale (l'integrale della cedevolezza usata dal calcolo), non
  una somma passo per passo.
- **Ferita**: una perdita verso l'esterno dal nodo reciso.
  - Vasospasmo: il lume scende al 25% con costante di 30 s; nell'arteria dell'orecchio di coniglio arriva al 15–20%
    per 10–20 min (Wadström 1990).
  - Coagulazione: costante di 150 s, 40 s sotto pressione; il tempo di emorragia di Ivy è 5 min, da 2,5 a 7,5
    (Zeigler 1990).
  - Premere sulla ferita (150 mmHg) la chiude.

## Risultati (pagina, mano a riposo a livello del cuore)
| Grandezza | Modello | Letteratura |
|---|---|---|
| Flusso alla mano | 42 ml/min | radiale 18,7 + ulnare 22,9 ml/min (Kaplanoglu 2018, n=105); 4–8 ml/100 ml/min (Caldwell 2014) |
| Radiale / ulnare | 13 / 19 ml/min | 18,7 / 22,9: l'ulnare prevale |
| Polso radiale | 117/79 mmHg | radiale ≈ brachiale + 8 mmHg di sistolica nei giovani |
| Arteria digitale | 112/76 mmHg | vicina alla sistolica del braccio con un manicotto da 24–27 mm (Hirai 1976) |
| Capillare del polpastrello | 20 mmHg | apice 10,5–22,5 mmHg |
| Riempimento capillare (polpastrello premuto 5 s) | 1,9 s (era 1,6; 1,5 alla seconda prova) | limite normale 3,5 s, intervallo 0,8–6,1 s (Anderson 2008, circa 1000 adulti) |
| Test di Allen (riperfusione con la sola ulnare) | 1,3 s (era 1,4) | < 3 s nel 70–78% delle mani (Agarwal 2020, 1800 mani); media 2,3 s |
| Mano 50 cm sopra il cuore | pressioni −39 mmHg, flusso 25 ml/min, polpastrelli al 76% | idrostatica 0,78 mmHg/cm |
| Mano 50 cm sotto il cuore | +39 mmHg, polpastrelli al 255% | – |
| Laccio a 40 mmHg (occlusione venosa) | vene a 40 mmHg, polpastrelli congesti (236% dopo 1 min) | cuffia da pletismografia a 40 mmHg |
| Laccio a 250 mmHg (occlusione arteriosa) | flusso 1 ml/min, tessuti cianotici | cuffia al polso 200–300 mmHg |
| Rilascio dopo 2 min di ischemia | picco 2,7× il flusso, 1,2× dopo 5 min (prima del 14/11). Dal 14/11, senza gravità: picco 3,0×, entro il 10% dopo 250 s; flusso in più 1,8 volte quello mancato | polpastrello: picco 44 ml/min/100 g, circa 4 min (Rendell & Wells 1998) |
| Mano appoggiata sul tavolo | polpastrelli che premono a 60–141 mmHg: 14–25% del sangue (prima del 14/11; ora più pallidi, non rimisurato: il pollice 36%, il mignolo 29%) | il colore dell'unghia satura tra 2 e 3 N (Mascaro 2002) |
| Taglio dell'arteria digitale propria | 245 ml/min all'inizio, 27 dopo 1 min, 2 dopo 5 min; 98 ml persi in 5 min | flusso non trovato; un taglio completo spesso si ferma con una medicazione compressiva |

## Limiti
- **Temperatura e simpatico**: il flusso della mano varia più di 10 volte con la temperatura e il tono simpatico, e
  qui è fisso a mano termoneutra. In ambiente caldo, l'80% del flusso del polpastrello passa per le anastomosi
  artero-venose; non sono separate dai capillari.
- **Riflesso venoarteriolare**: manca. Con la mano sotto il cuore le arteriole si dovrebbero stringere (−40% di
  flusso cutaneo a 34 cm), e il modello invece congestiona troppo.
- **Iperemia**: il picco (2,7×) è basso rispetto ai dati. La limitano le resistenze delle arterie a monte.
- **Sanguinamento**: il flusso iniziale è una previsione della rete e non ha un riscontro diretto. Le gocce non
  urtano gli oggetti e cadono dritte sul tavolo. Il sangue perso non riduce la pressione: manca il resto del corpo.
- **Ossigeno**: il colore cianotico è una regola (volume presente con flusso basso), non un calcolo della saturazione.
- **Muscoli**: l'ischemia non indebolisce ancora i muscoli intrinseci, e i muscoli che lavorano non chiedono più
  sangue (stanno quasi tutti nell'avambraccio, fuori dalla rete).
- **Ematoma**: una contusione non produce ancora un ematoma chiuso.

# Tappa 4b: pelle visiva

È una superficie chiusa e continua dall'avambraccio alla punta delle dita, deformata dalle ossa (skinning sulla
scheda grafica) e colorata zona per zona dal sangue dei capillari. È solo visiva: i contatti restano quelli delle
capsule del modello, dei polpastrelli deformabili e dei cuscinetti del palmo.

## Come si costruisce (quattro script, in ordine)
1. **`tools/skin_primitives.py`** raccoglie i volumi da avvolgere nella posa di riposo e li salva in
   `build/skin_prims.json`:
   - avambraccio: 12 sezioni ellittiche che si assottigliano da 6,6 × 5 cm a 5,6 × 3,6 cm al polso; la capsula di
     collisione del modello, tonda da 6 cm, farebbe un cilindro;
   - carpo;
   - metacarpi e cuscinetti del palmo (ridotti al 90%);
   - dita con raggi "da pelle" (8,4–5,6 mm), più sottili delle capsule di collisione, che a riposo si toccano tra
     dita vicine;
   - i polpastrelli (ellissoide adattato ai vertici del flex);
   - membrane interdigitali e della prima commissura;
   - un riempimento alla base del pollice;
   - i tendini come cordoni da 1,6 mm, solo i tratti entro 4 mm dalla superficie, perché tra un punto di
     avvolgimento e l'altro i percorsi del modello possono tirare dritti lontano dall'osso.

   Salva anche i 21 segmenti delle ossa e i loro vicini nella catena cinematica.
2. **`tools/skin_surface.py`** costruisce la superficie con numpy:
   - distanza con segno di ogni volume su una griglia da 0,8 mm;
   - unione morbida (smooth-min) dentro ogni gruppo: 8 mm nel palmo, 4 mm nelle dita;
   - ogni dito si fonde con il palmo, ma le dita tra loro solo con un minimo netto, così non si incollano;
   - estrazione con "surface nets" e lisciatura di Taubin, che non restringe la forma;
   - circa 120 mila vertici in 45 s.

   Prima avevo provato le metaball di Blender, ma in modalità headless la mesh convertita esce vuota.
3. **`tools/skin_blender.py --mesh`** usa Blender 5.2 in modalità headless per unire i vertici doppi, rendere
   coerenti le normali e decimare a 40 mila triangoli, più tre anteprime. Il primo tentativo, con il remesh a voxel
   delle forme, lasciava giunture a gradino.
4. **`tools/skin_weights.py`** lega la pelle alle ossa e scrive `public/model/skin.json` + `skin.bin` (1,2 MB):
   - ogni vertice segue il segmento più vicino e si sfuma solo con i segmenti vicini nella catena, con peso
     exp(−Δd/1,5 mm) e al massimo 4 ossa. Così le articolazioni si piegano morbide e il lato di un dito non viene
     tirato dal dito accanto;
   - ogni vertice riceve anche la zona di circolazione: polpastrello, falange media o prossimale di ogni dito, tenar,
     ipotenar, palmo (lato palmare) o dorso.

`tools/compose_vessels.py` usa la stessa funzione distanza (`tools/skin_sdf.py`) per portare i vasi sotto la pelle:
vene 1,5 mm, arterie 2,5 mm. Su 109 nodi ne ha spostati 58, al massimo di 9 mm.

## Nella pagina
- `THREE.SkinnedMesh` con un osso per segmento. La matrice di ogni osso è la posa del corpo MuJoCo; la pelle è
  calcolata come posa(t) · riposo⁻¹ in modalità "detached", così le ossa restano in coordinate MuJoCo.
- **Colore**: il colore di base della pelle, modificato dal letto capillare della zona come per i tessuti della
  tappa 4 (pallore, congestione, cianosi). Un livido del polpastrello lo tinge di viola, un taglio scurisce la pelle
  entro 6 mm dal vaso reciso.
- **Comandi in Vista**:
  - "Pelle" mostra e nasconde la pelle;
  - "Opacità pelle" parte da 55%; al 100% la pelle è opaca e mostra la mano come apparirebbe;
  - "Volumi" ora mostra solo le capsule del modello; i polpastrelli restano visibili.
- **Costo**: nessuno misurabile (2,5 ms a fotogramma con o senza pelle).

## Limiti
- Tendini e vasi uscivano dalla pelle (fino a 10–15 mm): risolto nel disegno il 2026-11-15, vedi "Tendini e vasi
  sotto la pelle". Sull'avambraccio, oltre il bordo aperto della pelle, restano scoperti per scelta.
- La pelle segue le ossa, non i polpastrelli che si schiacciano: su un oggetto la punta della pelle lo attraversa di
  qualche mm.
- Non ci sono pieghe di flessione né rughe sopra le nocche. Lo skinning lineare assottiglia un po' le articolazioni
  molto flesse.
- La forma dipende dalle ossa di MyoHand: è una mano media, non la tua. Per il gemello digitale andrà adattata alle
  misure della mano vera.

# Tappa 5: gemello dalla webcam

La mano simulata segue la mano dell'utente ripresa dalla webcam. La segue con i propri muscoli: gli angoli letti
diventano il bersaglio del controllore della tappa 1, non vengono copiati sulle ossa. Seguono le dita, il pollice e
il polso. Così una lesione si vede: con
il flessore profondo del medio rotto, il dito vero si chiude e quello simulato no.

## Pipeline (`public/hand-worker.js`, `public/twin.js`, sezione "stage 5" di `main.js`)
1. **Webcam** a 640×480 (`getUserMedia`, solo su localhost o HTTPS). Si analizza un fotogramma alla volta: il
   successivo parte al disegno dopo il risultato, non appena arriva il risultato.
2. **MediaPipe Hand Landmarker** (`@mediapipe/tasks-vision` 0.10.14 da jsDelivr, modello float16 in
   `public/vendor/mediapipe/hand_landmarker.task`, 7,8 MB) in un Web Worker su CPU. Restituisce 21 punti in metri
   attorno al centro della mano ("world landmarks") e l'etichetta destra/sinistra. Il caricamento del bundle via blob,
   il worker su CPU e "un fotogramma in volo" vengono dalle misure di un banco di prova precedente per la webcam.
3. **Cinematica inversa (`HandIK`)**. Le 23 articolazioni di MyoHand sono tutte cerniere, senza vincoli tra loro,
   quindi ogni dito è una catena esatta di 4 rotazioni attorno agli assi della posa di riposo (prodotto di
   esponenziali). I 21 punti non contengono l'avambraccio. Per questo tutto si confronta in un sistema del palmo,
   costruito allo stesso modo sui due lati: polso, MCP di indice, medio e mignolo. Si confrontano solo le direzioni
   delle ossa, quindi la taglia della mano non conta.
   - Per ogni catena: Gauss-Newton su |direzioni del modello − direzioni lette|² + 0,02 |θ − θ precedente|², dentro i
     limiti delle articolazioni, più un debole legame DIP ≈ 0,7 PIP nelle dita lunghe.
   - Prova di esattezza con punti generati dal modello stesso in 4 pose, polso compreso: errore massimo 0,01°.
   - Costo: 0,06 ms per mano intera.
4. **Filtro One Euro** su ogni angolo: liscio da fermo, poco ritardo nei movimenti veloci.
5. **Controllore**: ogni 10 ms gli angoli diventano il bersaglio.
   - Il bersaglio si muove fino a 12 rad/s invece di 3, perché un pugno vero si chiude in circa 0,2 s; il limite
     vero lo danno i muscoli.
   - La forza di presa cresce quando la media di MCP e PIP passa da 55° a 80°.
   - Senza mano inquadrata la posa resta ferma.
7. **Polso** (aggiunto dopo la prima prova sulla webcam, in cui le dita seguivano bene ma il polso restava rigido).
   - I 21 punti "world" ruotano con la mano rispetto alla telecamera. Con l'avambraccio tenuto fermo, la rotazione
     del palmo da un riferimento a polso dritto è quella del polso e della prono-supinazione.
   - Riferimento: "Calibra aperta", oppure, finché non la si preme, il 6° fotogramma dopo che la mano entra in vista.
   - `HandIK.solveWrist`: le tre cerniere del modello (prono-supinazione nel radio, deviazione e flessione nel
     semilunare) ruotano il palmo come R1 R2 R3 attorno agli assi di riposo. Si risolve con Gauss-Newton sulle
     immagini dei tre assi del palmo, dentro i limiti del modello: flessione ±45°, deviazione −10/+25° (ora −30/+20°),
     prono-supinazione ±90°.
   - Esattezza sui punti del modello stesso, 4 pose combinate anche con dita flesse: errore 0,00°.
   - Pulsante "Segui il polso" per spegnerlo.
8. **Gomito** (pulsante "Usa il gomito", acceso di default). Senza, l'avambraccio è supposto fermo e muovere tutto
   il braccio si legge come polso.
   - Un secondo worker fa girare il Pose Landmarker lite (`pose_landmarker_lite.task`, 5,8 MB). Lavora su una copia
     del fotogramma a 320 px, al massimo 10 volte al secondo, così la mano ha la precedenza.
   - `pickArm` sceglie il braccio il cui polso, nell'immagine, è più vicino al polso della mano. Servono gomito e
     polso visibili (visibilità ≥ 0,5).
   - Dal braccio ricava due cose:
     - l'asse dell'avambraccio (gomito → polso);
     - con la spalla visibile, il piano del gomito (braccio × avambraccio), che fissa la rotazione dell'avambraccio
       su se stesso.
   - `forearmInverse` toglie dalla rotazione del palmo quella dell'avambraccio dal riferimento:
     - prima lo spostamento più corto da un asse all'altro;
     - poi la torsione che riporta il piano del gomito, pesata da 0 a 20° di flessione del gomito fino a 1 a 40°. A
       braccio teso il piano non è definito.
   - La prono-supinazione resta letta dal palmo: il polso del Pose quasi non si sposta quando ruota il radio.
   - Prova sulla matematica: tutto il braccio ruotato di circa 60° con il polso fermo dà 0,0°; braccio ruotato e polso
     a 30° di flessione dà 30,0°. Senza gomito lo stesso caso dava 35–48° di polso falso.
   - Con un'immagine di sola mano e avambraccio, il Pose Landmarker trova lo stesso un "braccio" con visibilità
     sufficiente. La spalla inventata dà un piano del gomito sbagliato: va guardato sulla webcam.
   - Riferimento: con "Calibra aperta" polso dritto, gomito piegato e inquadrato. Quello automatico si riprende una
     volta quando il gomito compare dopo.
   - Coordinate: si assume che i punti "world" del corpo e quelli della mano abbiano gli assi della telecamera. Non è
     verificato su immagini vere.
6. **Mano sinistra**: viene specchiata sulla destra del modello. La documentazione dice che l'etichetta presume
   un'immagine specchiata, ma con la 0.10.14 la mano destra del modello, ripresa non specchiata, è uscita "Right".
   L'etichetta però può scambiarsi su singoli fotogrammi: 2 viste del palmo su 6 inclinate di 35° sono uscite
   "Left". Per questo il lato si decide a maggioranza sui primi 8 fotogrammi e poi resta fisso finché la mano è in
   vista. Si può anche forzare dal menu.

9. **Contatti** (aggiunti dopo la seconda prova: dita accostate e pinza non si chiudevano). Confrontare le ossa una
   per una lascia sommare piccoli errori sulle punte, e le dita a riposo del modello sono più divaricate di quelle
   vere: due dita che si toccano restavano a 1–2 cm.
   - Coppie che possono toccarsi: pollice con ogni polpastrello, e le punte delle dita vicine.
   - Peso di ogni coppia: dipende dalla distanza letta da MediaPipe divisa per la larghezza del palmo (MCP
     indice–mignolo).
   - Coppie attive: le catene coinvolte si risolvono di nuovo insieme, chiedendo che le pelli del modello si tocchino
     (somma dei raggi della pelle; 6 mm tra le punte nella pinza). Il metodo è Levenberg-Marquardt:
     - Gauss-Newton semplice si fermava a 16 mm in una pinza raggiungibile, costo 9,96 invece di 0,46;
     - costo: 2,7 ms per soluzione nel pannello di Claude.
   - Soglie dalla prova sintetica: MediaPipe vede più distanti punti che si toccano.
     - Indice e medio a contatto: 0,37–0,47 della larghezza del palmo.
     - A riposo: 0,59 o più.
     - Pinza: 0,40–0,44.
     - Pugno: 0,55–0,80, perché il pollice sta sulle dita e non su una punta.
     - Anulare e mignolo hanno soglie più basse.
   - Risultati (punte, mm):
     - pinza pollice-indice: 26 senza i contatti, 6 con, vista dal palmo; dal dorso il pollice è nascosto e non
       viene trovata;
     - indice-medio accostati: da 18–21 a 13–14 (pelli a contatto);
     - errore medio degli angoli invariato: 13,5° → 13,8°.
   - Nella pagina, il messaggio del gemello elenca i contatti attivi.
   - **Simulazione**:
     - con gli angoli letti dalle dita accostate, indice e medio simulati arrivano a 12 mm;
     - con quelli della pinza il pollice resta a 19 mm: la MP del pollice non si flette (−17° chiesti, −2°
       ottenuti) e la IP si flette troppo (−39° invece di −26°).

   **La pinza mancava nel modello, non nella lettura.** MyoHand ha per il pollice solo EPL, EPB, FPL, APL e OP.
   - Mancavano adduttore del pollice, flessore breve e abduttore breve.
   - Le ossa ci arrivano (distanza minima tra le punte 0 mm, cercando negli angoli permessi).
   - Ma su 486 combinazioni dei muscoli di pollice e indice (OP, FPL, APL, FDS2, FDP2, lombricale) la punta del
     pollice non scendeva sotto i 26 mm dall'indice. Il solo FPL flette la IP più della MP.

   Aggiunti (vedi "Muscoli corti del pollice" sotto). Con loro:
   - la ricerca sui muscoli (120 tentativi casuali più rifinitura, 12 muscoli) porta le punte a 5,2 mm;
   - la pinza letta dal gemello porta i polpastrelli di pollice e indice a 1,4–2,0 mm (nodi della superficie: si
     toccano). Le punte delle ossa restano a 26–28 mm, perché è una pinza polpastrello contro polpastrello;
   - il gemello aggiunge una forza tra le due punte solo nell'ultimo centimetro: 150 N/m più 1,5 N di stretta,
     attraverso Jᵀ sulle catene del modello. Da 2–3 cm tirava fino a 9 N, piegava all'indietro la MP del pollice
     (+40°) e lo faceva oscillare.
   - I polpastrelli ora si urtano tra loro: quello del pollice ha conaffinity 2 contro il contype 2 degli altri. Era
     un problema lasciato aperto dalla tappa 3: nella pinza si compenetravano.

10. **Mano in aria** (dopo la terza prova sulla webcam: la pinza si allargava a ogni ripetizione e le dita
    diventavano blu "senza urti").
    - La mano vera è in aria, quella simulata partiva all'altezza del tavolo con il manubrio sotto le dita. Seguendo
      polso e dita, le dita lo urtavano:
      - il polpastrello dell'indice al 33% di flusso, da cui il blu;
      - le dita spinte via;
      - 1,17 kN letti al radio senza traumi.
    - Ora "Avvia webcam" alza il braccio di 12 cm e posa il manubrio a terra. Lo rimette sotto la mano quando il
      gemello si ferma (anche con un gesto, un reset o la dimostrazione).
    - Controlli sulla deriva, nessuno la riproduce:
      - fisica: 8 cicli chiudi/apri con angoli rumorosi (±5°). I polpastrelli si deformano fino a 5,5 mm sotto la
        stretta e tornano a 0,01–0,02 mm da aperti;
      - lettura: 40 cicli di pinza con tremolio di 2 mm sui punti. La pinza letta resta a 6 mm; gli angoli del
        pollice aperto oscillano (MP fino a 30°), ma è sensibilità al rumore, non accumulo.
      - Un richiamo debole verso la posa di riposo peggiorava: pinza 6–13 mm, pose esatte sbagliate fino a 8,5°.
        Non tenuto.
    - **Prova completa**: video sintetico di pinze ripetute dato al gemello, 17 s simulati. I polpastrelli di pollice
      e indice restano a 1,1–2,6 mm in ogni pinza, senza deriva; i flussi dei polpastrelli sono al 95–104%.
    - **Da sapere**: il carico al radio (forze interne dal radio al carpo) arriva a ~900 N anche senza urti, per la
      compressione dei muscoli che attraversano il polso durante i movimenti veloci e la stretta. La soglia di
      frattura (2,27 kN) viene da urti in caduta e questo indicatore somma anche la compressione muscolare. Finora
      non ha dato fratture finte, ma è da separare se succedesse.

## Muscoli corti del pollice (`compose_hand.py`, sezione 2b)
- **APB, FPB, ADPo, ADPt** sono muscoli di Hill come quelli di MyoSim (stessi parametri della classe
  `myoarm_forearm_muscle`), su tendini a punti.
- **Punti d'attacco.** Le origini sono in coordinate del mondo nella posa di riposo:
  - APB: tubercolo dello scafoide e cresta del trapezio;
  - FPB: retinacolo e trapezio;
  - ADPo: capitato e basi del 2° e 3° metacarpo;
  - ADPt: diafisi palmare del 3° metacarpo.

  Sul pollice i punti stanno nel sistema dell'articolazione che attraversano: lungo l'osso, verso il polpastrello e
  verso il bordo radiale. Vicino alla MP i tendini aderiscono all'articolazione. Un primo tentativo, con un punto di
  passaggio 1 cm prima, dava −20 mm di braccio sulla MP e si invertiva a +19 mm con la MP flessa.
- **Forze.** Dalle sezioni fisiologiche di Jacobson et al. 1992, come le riporta Valero-Cuevas et al. 2003 (J Biomech
  36:1019): APB 0,68, FPB 0,66, OP 1,02, adduttore 1,94 cm². Sono scalate sull'OP di MyoHand (180 N):
  - APB 120 N;
  - FPB 116 N;
  - adduttore 342 N, divisi a metà fra i due capi.

  Incertezze:
  - Valero-Cuevas riporta 4,0 cm² per l'adduttore;
  - la divisione fra i capi è discussa: Stamenkovic 2014 trova più grande il capo obliquo, il modello ARMS
    (McFarland et al. 2023, che usa Wohlman & Murray 2013) quello trasverso;
  - MyoSim usa forze circa 2–3,5 volte quelle del modello ARMS: le ho tenute nella sua scala.
- **Escursione** (lengthrange): calcolata sugli angoli permessi delle quattro articolazioni del pollice, a griglia.
  Quella automatica del compilatore, con tutte le articolazioni libere, dava 19–79 mm.
- **Bracci di leva** a riposo, in mm, confrontati con Smutz et al. 1998 (presa laterale). In MyoHand la flessione è
  negativa. Versione del 12/11 sera, dopo la correzione delle origini (vedi sotto):

  | Muscolo | flessione CMC | abduzione CMC | flessione MP | Smutz (fless./abd. CMC, fless. MP) |
  |---|---|---|---|---|
  | APB | −3,9 | +16,6 | 0,0 (−2,0 in pinza) | −3,9 / +16,5 / −0,7 |
  | FPB | −13,5 | +10,4 | −6,5 | −13,5 / +10,5 / −5,3 |
  | ADPo | −12,0 | −9,8 | −4,5 | adduttore intero −32 / −18,8 / −4,9 |
  | ADPt | −18,9 | −18,4 | −4,5 | |
  | APL (MyoSim, percorso corretto) | +5,2 | +9,0 | – | +7,2 / +10,5 / – |

  - **Errore corretto.** Le origini sul carpo erano date in coordinate del modello finito, ma convertite prima della
    rotazione di −25° dell'avambraccio: stavano 6–12 mm verso l'ulna rispetto al voluto. Ora vengono riportate
    indietro di quella rotazione prima della conversione.
  - **APB e FPB.** Hanno poi un punto di passaggio sul lato tenare del metacarpo al 30% della lunghezza, cercato a
    griglia sui bracci di Smutz; le origini si sono spostate di 6–10 mm sul retinacolo dei flessori.
  - **La flessione dell'adduttore resta più bassa** di quella misurata.

## Mobilità del pollice (12/11 sera)
L'utente: "il problema è in generale la mobilità del pollice". Tre misure, tre correzioni.

1. **Muscoli: quali pose del pollice si possono tenere.** Griglia 7×7×6×6 delle quattro articolazioni; per ogni posa,
   minimi quadrati limitati (attivazioni 0–1) sulla coppia che serve contro molle e gravità.
   - **Prima.**
     - Base del pollice (CMC): flessione 11,5 N·m, estensione 1,1 N·m.
     - L'APL di MyoHand dava 0,006 N·m di estensione: andava dritto dal radio alla base del metacarpo, con bracci di
       0,1 mm (estensione) e 2,7 mm (abduzione).
     - Smutz: APL estende di 7,2 ± 3,4 mm e abduce di 10,5 ± 3,3 mm.
     - Pose non tenibili: 15%, quasi tutte con la base estesa.
   - **Correzione.** Il tendine dell'APL ora gira attorno al bordo radiale del carpo, come nel primo compartimento
     dorsale: un punto di passaggio sul trapezio, e l'attacco spostato sulla base del metacarpo. Le posizioni sono
     cercate a griglia; un solo attacco spostato arrivava al massimo a 7,7/5,0 mm. L'escursione dell'APL è ricalcolata
     sulle articolazioni che attraversa.
   - **Dopo.**
     - Estensione CMC 1,6 N·m contro flessione 10,1 (1:6). Li & Goitz 2003 misurano 1:4 come forza in punta.
     - Abduzione 4,4 N·m (era 2,9).
     - Pose non tenibili: 7%, ora con la MP fino a −60°.
2. **Escursione della MP del pollice.** MyoHand si fermava a 45° di flessione; la norma clinica è 50–60° (30–90 tra
   persone). Ora il limite è −60°.
3. **Lettura (MediaPipe sulla pelle sintetica)**, 48 pose del pollice con le altre dita rilassate.
   - Punta del pollice: errore mediano 19–20 mm (90% sotto i 41 mm) dal palmo inclinato, 39 mm dal dorso.
   - Abduzione: 0/20/40° letti −5/5/11° (compressa 2,5 volte).
   - Flessione della MP: −10 e −40° letti −17 e −20°.
   - Già i punti di MediaPipe sono così: la piega della MP vista da MediaPipe va da 20° a 26° per una vera da 11° a
     40°, quella della IP da 20° a 36° per una da 1° a 49°.
   - Provato senza successo: posizioni dei punti del pollice rispetto al palmo (25 mm), CMC presa dal modello
     (24 mm), calibrazione del pollice con mano aperta e pugno (21 → 25 mm), solo spostamento della mano aperta
     (19 → 20 mm). Resta il confronto delle direzioni delle ossa.
4. **Risultato in simulazione.** 30 pose casuali in tutto il campo del pollice (CMC −40…35, abduzione −20…40, MP
   −55…5, IP −70…10), date come bersaglio al controllore, 2 s ciascuna:

   | | pose mancate di oltre 15° | errore medio CMC fless. / abd. / MP / IP |
   |---|---|---|
   | modello del mattino | 14 su 30 | 3,9 / 5,0 / 16,2 / 12,0° (MP valutata fino a −45°) |
   | modello attuale | 1 su 30 | 1,4 / 0,6 / 1,6 / 0,3° |

   - L'unica posa mancata è CMC estesa con MP molto flessa (18/31/−54/−57).
5. **Opposizione nel gemello.** Immagini sintetiche del pollice che tocca ciascun polpastrello, lette dal gemello
   (MediaPipe, cinematica inversa con contatti) e simulate 2 s; misura sulle superfici dei polpastrelli:
   - indice: 4 e 2 mm (due viste); medio: 2 mm in una vista, 53 mm nell'altra; anulare: 4 mm in una vista, 43 mm
     nell'altra; mignolo: 1 mm (nell'altra vista la mano non viene trovata);
   - nei due fallimenti MediaPipe non vede il contatto e legge il pollice altrove: è la lettura, non i muscoli.
   - Una ricerca casuale sulle attivazioni, misurata tra le punte delle ossa, non serve a confrontare col modello
     vecchio: lì i polpastrelli si compenetrano e le punte si avvicinano di più. Interrotta.
   - Nella mano aperta il pollice arriva a 24/30/12/4 (bersaglio 25/30/10/5; prima 18/25/21/−4).
   - "Pollice su" ora è esatto.
   - Gesti, manubrio (1 e 3 kg) e traumi danno gli stessi esiti di prima.
- **Controlli nella pagina.**
  - Gesti invariati: pugno 5,4°/20,6°, presa 6,2°/20,2°. Nel pugno la MP del pollice ora arriva a −40°.
  - Manubrio sollevato con 1, 2 e 3 kg.
  - Caduta, martello e pallone danno gli stessi esiti di prima, senza NaN.
- **Costo.** Passo nativo uguale al modello di prima: 540 µs contro 541, misurati alternandoli. Oggi il computer era
  più carico che nella tappa 3.
- **Limiti.**
  - La pelle non è stata rigenerata: i cordoni dei tendini sotto la pelle non includono i nuovi muscoli.
  - L'APL di MyoHand quasi non estende la CMC (+0,1 mm): una posa con CMC estesa e MP flessa resta impossibile
    (FPB ed EPB hanno rapporti di braccio incompatibili).
  - Manca il meccanismo estensore: i muscoli corti agiscono solo fino alla falange prossimale.

## Mobilità delle dita lunghe (13/11): stesso test del pollice
L'utente: "fai una prova singola su ognuna delle altre dita". Bersagli al controllore, 2 s ciascuno, altre dita
rilassate, braccio alzato; mancata = un'articolazione a più di 15° dal bersaglio.

| | indice | medio | anulare | mignolo |
|---|---|---|---|---|
| 30 pose casuali (DIP indipendente) | 22 mancate | 24 | 26 | 23 |
| 16 pose realistiche (DIP ≈ 0,7·PIP ± 10°) | 12 | 12 | 11 | 11 |
| di cui a uncino (MCP < 30°, PIP > 40°) | 8 su 8 | 6 su 6 | 4 su 4 | 5 su 5 |
| scarto medio MCP / PIP / DIP (realistiche) | +37 / −31 / −25° | +24 / −16 / −24° | +26 / −19 / −17° | +31 / −23 / −23° |

- Il dito si piega troppo alla nocca e troppo poco alle falangi. Nelle pose a uncino resta nella posa passiva: con le
  attivazioni dei muscoli del dito a zero.
- Non è un contatto (nella posa bersaglio il dito non tocca nulla) né un trauma (nessuna lesione registrata).
- Prima ipotesi: bracci di leva. Letti nella posa rilassata sembravano sbagliati (indice FDS 8,6/4,8 mm, EDC 8,7/5,2),
  ma la misura giusta è la media su tutta l'escursione (sotto): per l'indice coincide già con la letteratura.
- **Analisi statica** (griglia 5×3×5×5, minimi quadrati limitati, come per il pollice). Pose non tenibili: indice 5%,
  medio 62%, anulare 58%, mignolo 34%, quasi tutte per la DIP.
- Nei gesti (pugno, indicare, presa) MCP e PIP si piegano insieme, per questo funzionano e sulla webcam "le dita si
  muovono bene".

### Correzione dei percorsi (13/11, l'utente: "Sì, correggili")
- **Riferimento.** Lee et al. 2015, PLoS ONE 10:e0121712, tabelle 3–6: bracci medi di FDP, FDS, EDC, lombricali e
  interossei per le quattro dita (modello OpenSim validato su An et al. 1983). Le tabelle sono immagini, lette
  direttamente.
- **Confronto.** Braccio medio = escursione del tendine / angolo, su MCP 0–90°, abduzione ±15°, PIP 0–90°, DIP 0–50°.
  - L'indice di MyoHand è già vicino: FDP 11,9/9,2/5,3 contro 11,4/8,5/5,0 mm; EDC −7,6/−3,7/−3,2 contro
    −7,4/−3,6/−3,1.
  - Scarti veri:
    - FDP3 alla PIP 11,1 contro 7,9 e alla DIP 3,6 contro 5,2;
    - EDC4 alla DIP −4,9 contro −1,7;
    - EDC5 alla MCP −5,7 contro −2,2;
    - interossei ulnari: estendono la PIP di 2,4–2,6 mm contro 0,2–0,8;
    - RI2 cambia segno alla MCP vicino a 0°.
- **Metodo** (`tools/fit_finger_paths.py`, risultato in `tools/finger_paths.json`, applicato da `compose_hand.py`
  sezione 2c):
  - si spostano i siti del percorso che stanno sulle ossa del dito, nel sistema locale dell'osso, al massimo di 6 mm;
  - si confrontano sia la media sia la curva punto per punto: si tiene la forma di MyoHand e si sposta il livello
    sulla media di Lee (adattando solo la media, RI2 si capovolgeva ed EDM saltava a +116 mm a PIP 90°);
  - i bracci al polso restano quelli di prima;
  - EIP prende i valori di EDC2; EDM tiene la sua MCP e alle interfalangee prende quelli di EDC5 (Lee non ha EDM);
  - lengthrange: entrambi gli estremi si spostano della variazione della lunghezza media su una griglia di dita e
    polso, così la larghezza (la lunghezza ottimale delle fibre) resta quella di MyoSim. Spostando min e max
    separatamente due interossei del mignolo avevano larghezza negativa; senza spostamento l'indice peggiorava al
    56% di pose non tenibili.
- **Risultato.**
  - Bracci medi uguali a Lee entro 0,1–0,3 mm, tranne RI2 (abduzione 2,9 contro 5,6) e LU_RB5 (PIP −2,0 contro −0,4).
  - Pose non tenibili: indice 5 → 7%, medio 62 → 25%, anulare 58 → 27%, mignolo 34 → 33%.
  - Test dinamico (16 pose realistiche): mancate 12/12/11/11 → 11/13/11/9. L'indice ora segue la PIP (scarto
    +2° contro −31°), ma la DIP resta indietro (−29°) e le pose a uncino falliscono ancora (22 su 23).
  - Gesti uguali o migliori (pugno 5,0/20,3°, presa 6,0/20,1°, indica 2,7/16,8°, pollice su 2,9/16,9°; la pinza
    11,2/27,6° era 11,3/27,3° già prima). Manubrio sollevato con 1, 2 e 3 kg. Caduta, martello e pallone danno gli
    stessi esiti, senza NaN.
  - Modello precedente in `build/myohand_r.before_fingers.xml`.

### Perché l'uncino resta impossibile: l'estensore, non il controllore
- Per distendere la MCP piegando la PIP servono FDP ed EDC insieme, in un rapporto stretto. Con le forze vere (FDP3
  206 N, EDC3 85 N per unità di attivazione) quella combinazione dà al massimo circa 0,02 N·m alla MCP con EDC al
  100%. Per tenere la MCP a −20° la sola molla articolare chiede 0,045 N·m.
- Il controllore non c'entra (vero per il tendine unico; sul modello attuale no: vedi "Controllore esatto").
  Provate, senza alcun effetto sulle pose finali (identiche al grado):
  - un termine integrale;
  - una penalità 10 e 100 volte più bassa con 600 iterazioni;
  - pesi per articolazione (1/kt²);
  - uno "schema di tenuta" calcolato nella posa bersaglio su un secondo MjData, anche come unico comando, con il
    bersaglio anticipato.

  Tutte tolte.
- Nella mano vera l'estensore lavora attraverso il meccanismo estensore: quanta tensione arriva alla PIP dipende
  dalla posa della MCP e dai muscoli corti. Con un tendine unico a bracci quasi costanti, come in MyoHand e in Lee
  2015, la MCP distesa con PIP piegata resta al limite. Lee stesso riporta per EDC alla PIP errori del 33–76% rispetto
  alle misure.
- Possibili passi: modellare il meccanismo estensore (bande sagittali e bandelletta centrale con ripartizione della
  tensione), oppure rinforzare l'estensore entro l'incertezza delle sezioni fisiologiche.

### Meccanismo estensore (13/11, l'utente: "Sì, modellalo")
- **Modello** (`compose_hand.py` sezione 2d). Ogni estensore (EDC2–5, EIP, EDM) diventa una rete di tendini con le
  pulegge di MuJoCo.
  - **Tronco.** Il percorso di prima fino al cappuccio, cioè l'ultimo sito sulla falange prossimale. Porta tutta la
    tensione: alla MCP non cambia nulla.
  - **Bandelletta centrale.** Dal cappuccio, attraverso l'avvolgimento della PIP, al primo sito della falange media.
    Porta metà della tensione.
  - **Bande laterali → tendine terminale.** Dal cappuccio a un punto accanto alla PIP sulla falange prossimale (4 mm
    prima dell'articolazione, 1,5 mm dorsale all'asse, 3 mm di lato), poi a un punto analogo sulla falange media (5 mm
    dopo), poi al sito distale della falange media (per EDM quello di EDC5), all'avvolgimento della DIP e alla falange
    distale. Porta l'altra metà. Dalla sera del 13/11 EDM segue anche il tendine terminale di EDC5 (vedi sotto).
  - La divisione a metà è un'ipotesi: nella mano vera dipende dalla posa e dalla trazione dei muscoli corti. La
    dipendenza dalla posa che resta qui è geometrica: le bande laterali passano vicino all'asse della PIP e il loro
    braccio cala con la flessione, come la migrazione palmare.
  - lengthrange ricentrati sulla nuova lunghezza media, come in 2c (sostituito la sera stessa: vedi sotto).
- **Bracci risultanti.**
  - EDC3 alla PIP: −3,6 mm in estensione, −0,5 a 90° (prima da −5,8 a −3,2).
  - Alla DIP: circa −1,5 (prima −3).
  - Alla MCP: invariato.
- **Fattibilità statica** (375 pose per dito): non tenibili 0 / 4 / 0 / 3 (prima 7 / 25 / 27 / 33%). L'uncino si tiene
  con EDC al 14–48%.
- **Test dinamico**, stesse 16 pose realistiche per dito, controllore invariato:

  | | indice | medio | anulare | mignolo |
  |---|---|---|---|---|
  | mancate, tendine unico | 11 | 13 | 11 | 9 |
  | mancate, rete estensoria | 3 | 5 | 4 | 2 |
  | uncino mancato | 3 su 8 | 3 su 6 | 2 su 4 | 1 su 5 |
  | errore medio MCP / PIP / DIP | 2 / 4 / 9° | 4 / 7 / 6° | 6 / 10 / 9° | 6 / 6 / 2° |

  Le mancate rimaste sono soprattutto la DIP che resta indietro con la MCP iperestesa, e alcune pose di anulare e
  mignolo.
- **Segno dell'artiglio** (solo estensori, flessori al 5%, a comando fisso). L'anulare va in artiglio (MCP −30°, PIP
  90°, DIP 73°); col tendine unico faceva MCP −30°, PIP 64° e DIP 0°, con la distale distesa a forza. A comando fisso
  le altre dita sono bistabili (polso a fine corsa): la prova non è pulita.
- **Gesti, tutti uguali o migliori.**
  - Pinza: 11,2 → 5,1° di errore medio.
  - Indica: 2,7 → 1,4°.
  - Pollice su: 2,9 → 1,4°.
  - Pugno: 4,9°.
  - Presa: 5,9°.
  - Aperta: 0,5°.
- **Manubrio.** Sollevato con 1, 2 e 3 kg.
- **Traumi.**
  - Martello e pallone: stessi esiti di prima.
  - Caduta: ora frattura la falange distale del pollice, con 558 N contro una soglia di 500. Col modello di prima il
    carico era già 459 N (92%): era un caso al limite, e la postura delle dita nella "parata" (più distese) lo sposta
    di poco oltre. Il radio riceve meno carico: 1307 N contro 1592.
- **Costo.** 424 µs per passo nativo contro 416 (+1,7%).
- **Modelli precedenti.** `build/myohand_r.fingers_v1.xml` (senza rete) e `build/myohand_r.before_fingers.xml`
  (prima dei percorsi).
- **Non fatto.**
  - I muscoli corti non entrano ancora nelle bande laterali: nella mano vera estendono anche la DIP tramite il tendine
    terminale.
  - La pelle non è rigenerata.

### Review indipendente e prime correzioni (13/11 sera)
Review di sola lettura con un agente Fable 5.2, su richiesta dell'utente. I difetti principali, ricontrollati:
- **Intervalli di lunghezza sbagliati** (verificato). In MuJoCo il lengthrange di un muscolo corrisponde alle
  lunghezze normalizzate 0,75–1,05: lì il muscolo è forte. La forza attiva si annulla a 0,5 e a 1,6.
  - Per 17 muscoli delle dita su 25 il lengthrange di MyoSim è il minimo e il massimo della lunghezza
    muscolo-tendine sulle escursioni articolari, e coincide con questo modello entro pochi mm.
  - Gli altri 8 erano sbagliati già sui percorsi originali di MyoSim, prima delle modifiche di oggi:

    | Muscoli | Errore | Effetto |
    |---|---|---|
    | FDS4, FDP5, LU_RB4, UI_UB4 | 6–8 mm troppo lunghi | nel pugno a 0,57–0,60: FDS4 il 4% di 171 N, FDP5 il 4% di 237 N |
    | RI5, LU_RB5 | larghi 3,4–3,8 mm, ma la loro lunghezza cambia di 11–15 mm | RI5 arrivava a −0,4: nessuna forza |
    | RI2, UI_UB3, UI_UB5 | larghezza sbagliata di un fattore 0,65–1,9 | |

  - Lo spostamento fatto in 2c e 2d conservava quegli errori, e RI5 era peggiorato. È per questo che nel
    manubrio FDP5 arrivava al 100%.
- **Correzione** (`compose_hand.py` sezione 2e, nuova).
  - I 28 muscoli delle dita lunghe (FDS, FDP, EDC, RI, LU_RB, UI_UB, più EIP ed EDM) prendono come lengthrange il
    minimo e il massimo su una griglia delle articolazioni del dito (escursione completa) e del polso: 7×5×7×6×5×5.
  - È la stessa regola di MyoSim e di 2b per il pollice. Ora ogni muscolo sta tra 0,75 e 1,05 su tutta la griglia,
    e gli spostamenti di 2c e 2d sono stati tolti.
- **EDM saltava di 4 mm** a 60° di flessione della DIP del mignolo (verificato).
  - L'ultimo sito, EDM-P9, sta sulla superficie del cilindro della DIP, quindi il percorso cambiava lato. Lì la spinta
    di EDM cambiava segno, e nel pugno EDM piegava la DIP.
  - Correzione: il ramo laterale di EDM segue il tendine terminale di EDC5 dopo il suo sito sulla falange media, come
    nella mano, dove lo condividono.
  - Ora il passo più grande è 0,01 mm per mezzo grado.
  - **Controllo aggiunto in compose**:
    - ogni articolazione delle dita viene percorsa a passi di 0,5° da tre pose di partenza;
    - se un muscolo cambia lunghezza di più di 0,5 mm in un passo, la composizione si ferma con un errore;
    - il braccio più grande, FDP alla MCP, dà circa 0,13 mm per passo.
- **Risultati.**
  - Fattibilità statica: non tenibili 0 / 4 / 0 / 6 su 375 (prima 0 / 4 / 0 / 3). Le 6 del mignolo sono tutte a DIP 80°
    (fine corsa) e mancano di 0,010–0,015 N·m.
  - Coppia massima di flessione a riposo:
    - anulare MCP 1,6 → 2,7 N·m, PIP 1,1 → 1,5;
    - mignolo MCP 1,3 → 2,3, PIP 0,8 → 1,7, DIP 0,4 → 1,0.
  - Test dinamico (stesse 16 pose): mancate 3 / 5 / 1 / 2 (prima 3 / 5 / 4 / 2). Uncino mancato: 3 su 8, 3 su 6,
    0 su 4, 1 su 5.
  - Gesti (errore medio): pugno 4,7°, presa 5,5°, indica 0,3°, pollice su 0,3°, aperta 0,3°, pinza 5,6° (era 5,1°).
  - Manubrio: 1, 2, 3 e 4 kg sollevati (16–17 cm, 4 kg 15 cm); 5 kg scivola. Il messaggio della pagina ora indica
    circa 4 kg (`main.js`, v=59).
  - Traumi:
    - caduta: falange distale del pollice 562 N contro una soglia di 500 (prima 558), radio 1385 N;
    - martello a 4 m/s: nessuna lesione;
    - pallone: placca volare della MCP dell'indice e polpastrello;
    - nessun NaN.
- **Ancora aperti, dalla review:**
  - ~~le bande laterali diventano flessori della PIP oltre circa 30°~~ e ~~il fit di 2c ha tolto agli interossei
    l'estensione della PIP~~: risolti dopo (sezione "Bande laterali e intrinseci");
  - ~~il controllore non converge con 30 passaggi~~: risolto subito dopo (sezione seguente);
  - ~~webcam: stop durante l'avvio e errore del worker lasciano la camera accesa~~: risolto (sezione "Webcam: camera
    lasciata accesa");
  - ~~sangue: il volume dei capillari e il debito di iperemia si accumulano~~: risolto (sezione "Sangue: accumuli
    corretti");
  - manca uno script di regressione.
- Modello prima di queste correzioni: `build/myohand_r.extensor_v1.xml`.

### Controllore esatto (13/11 sera, l'utente: "Il controllore")
- **Problema** (dalla review, confermato). Le attivazioni si calcolavano con 30 passaggi di Gauss-Seidel proiettato,
  che restavano fino a 0,35 unità di attivazione lontani dall'ottimo, e alcune pose cambiavano esito con il numero di
  passaggi. La conclusione di prima, "il controllore non c'entra" (sezione sull'uncino), valeva per il modello col
  tendine unico, non per quello attuale.
- **Soluzione** (`main.js`, `boxQP` e `control`).
  - Il problema dei 43 muscoli (minimi quadrati con penalità, attivazioni tra 0 e il massimo) si risolve esattamente
    con un Newton proiettato (Bertsekas 1982):
    - le variabili sul limite con gradiente verso l'esterno restano ferme;
    - le altre fanno il passo di Newton con Cholesky;
    - ricerca del passo di Armijo lungo il percorso proiettato.
  - Partenza dalle attivazioni precedenti. Ottimalità verificata: violazione KKT sotto 1e-14 (`__app.kkt()`).
  - Con la soluzione esatta la penalità può scendere di 10 volte: λ = 2e-4·traccia/nu, era 2e-3.
  - I buffer non si ricreano più a ogni chiamata.
- **Varianti provate** (stesse 64 pose dalla mano rilassata, mancate per indice / medio / anulare / mignolo):

  | Variante | Mancate | Gesti, pinza |
  |---|---|---|
  | Gauss-Seidel 30 passaggi (prima) | 3 / 5 / 1 / 2 | 5,6° |
  | esatto, λ 2e-3 | 3 / 4 / 1 / 1 | 3,2° |
  | esatto, righe pesate 1/kt, λ 2e-3 | 0 / 4 / 1 / 0 | 3,3° |
  | esatto, righe pesate 1/√kt | 0 / 4 / 1 / 0 | 2,0° |
  | esatto, righe pesate 1/kt^¼ | 2 / 4 / 1 / 1 | 2,0° |
  | **esatto, senza pesi, λ 2e-4 (scelto)** | **0 / 4 / 1 / 0** | 3,4° |
  | esatto, pesi 1/kt, λ 2e-4 | 0 / 5 / 1 / 0 | 3,5° |
  | esatto, pesi 1/kt, λ 1e-2 | 3 / 4 / 1 / 1 | 2,8° |

  - I pesi per articolazione aiutano le dita, ma fanno cedere il polso sotto il manubrio:
    - 1/kt: flessione 45° e deviazione 25°, cioè a fine corsa (allora);
    - 1/√kt: flessione 19°, e a 5 kg compare una frattura.
  - Per questo non sono usati.
- **Partenza dal pugno** (stesse pose, 1,5 s di pugno prima di ogni bersaglio): Gauss-Seidel 4 / 2 / 4 / 1, esatto
  1 / 2 / 4 / 0. L'esito dipende ancora dalla posa di partenza: l'anulare, partendo dal pugno, resta con la DIP piegata
  (errore medio 12°).
- **Risultati con la scelta finale.**
  - Pose: mancate 0 / 4 / 1 / 0 (uncino 0 su 8, 2 su 6, 0 su 4, 0 su 5). Il medio manca ancora le pose con MCP
    iperestesa (la DIP resta indietro) e due in cui la PIP si raddrizza: limiti del modello (bande laterali), non del
    risolutore.
  - Gesti (errore medio): pugno 4,2°, presa 5,2°, indica 0,1°, pinza 3,4° (era 5,6°), aperta 0,1°, pollice su 0,1°,
    rilassata 0,9°.
  - Manubrio: 1 kg sale di 17 cm, 2 kg di 16, 3 kg di 16, 4 kg di 14; 5 kg scivola. Il polso si piega fino a 14, 16, 23
    e 31°.
  - Traumi: caduta con frattura della falange distale del pollice (554 N contro 500); martello a 4 m/s senza lesioni;
    pallone con placca volare della MCP dell'indice e polpastrello; nessun NaN.
  - Costo, misurato col pannello nascosto, che è più lento del normale:
    - costruire il problema costa circa 1,5 ms per chiamata del controllore, ogni 10 ms simulati;
    - ogni iterazione del risolutore costa circa 0,15 ms;
    - iterazioni per chiamata: di solito 4, 25 nel 5% peggiore, al massimo 34; da zero, 26–32.
- Non provato sulla webcam vera: il gemello usa lo stesso controllore.

### Bande laterali e intrinseci (13/11 sera, l'utente: "Sì, le bande")
- **Problemi** (dalla review, confermati).
  - Le bande laterali di EDC andavano in linea retta da 1,5 mm dorsale 4 mm prima della PIP a 1,5 mm dorsale 5 mm
    dopo. Oltre circa 30° passavano sul lato palmare dell'asse e diventavano flessori della PIP (+2,2 mm a 90°): la
    "bottoniera", non la mano sana. In parte l'uncino riusciva per questo.
  - Il fit di 2c aveva fatto di UI_UB2 un debole flessore della PIP (+1,0 mm in estensione). An et al. 1983 misurano
    gli intrinseci come estensori della PIP, attraverso le bande laterali (posizione "intrinsic plus"). Nota: anche la
    tabella 3 di Lee 2015 dà +0,6 per UI(UB) dell'indice; la scelta qui segue l'anatomia e An.
- **Modifiche** (`compose_hand.py` sezione 2d).
  - **Cilindro sull'asse della PIP.** Un cilindro sottile, raggio 0,6 mm (`EXT_LBwrap_F`, lato dorsale), costringe le
    bande a restare dorsali all'asse. Il loro braccio va da 1,2–1,5 mm a dito disteso a 0,6 mm piegato: migrano verso
    l'asse ma non lo superano.
  - **Intrinseci nelle bande.** Lombricali (LU_RB, banda radiale) e interossei ulnari (UI_UB, banda ulnare, nuovi siti
    `EXT_LB1U/2U_F`) dopo l'ultimo sito sulla falange prossimale seguono la loro banda sul cilindro fino alla falange
    media.
- **Varianti provate.**
  - Raggio del cilindro:

    | Raggio | Braccio delle bande | Anulare non tenibile (su 375) |
    |---|---|---|
    | 1,2 mm | costante | 40 |
    | **0,6 mm (scelto)** | da 1,2–1,5 a 0,6 mm | 18 |
    | 0,3 mm | da 1,2–1,5 a 0,3 mm | 16 |

  - **Intrinseci fino al tendine terminale** (come nella mano), tutta la tensione o metà con una puleggia:
    - estendevano la DIP qualunque fosse la posa della PIP;
    - nella mano vera il tendine terminale si allenta quando la PIP si flette (le bande migrano palmari), ma le quote
      fisse delle pulegge non lo possono riprodurre;
    - effetto: l'anulare (FDP4 ha alla DIP un braccio di 1,9 mm a dito disteso, media 3,3 come Lee) non piegava più la
      DIP mentre il suo unico adduttore (UI_UB4) tirava;
    - test delle pose: 0 / 4 / 6 / 0 dalla mano rilassata e 0 / 0 / 5 / 0 dal pugno;
    - statica: 75 (tutta la tensione) o 40 (metà) pose dell'anulare non tenibili.

    **Scartato:** gli intrinseci finiscono sulla falange media e non estendono la DIP. EDC la estende ancora con metà
    della sua tensione.
- **Bracci finali** (medi, mm, flessione +):
  - EDC alla PIP: −2,1 / −2,4 / −1,8 / −1,9 per indice / medio / anulare / mignolo. Erano −1,5 / −1,8 / −1,3 / −1,3; Lee
    −3,6 / −4,2 / −2,9 / −3,0. Non diventa mai flessore: a 90° vale circa −1,7.
  - Intrinseci alla PIP: −0,7 su tutte le dita (da −1,2/−1,5 in estensione a −0,6). Lee: LU −2,6 / −1,1 / −0,4 / −0,4,
    UI +0,6 / −0,2 / −0,7 / −0,8.
  - MCP invariata.
- **Risultati.**
  - Fattibilità statica: non tenibili 0 / 0 / 13 / 1 (prima 0 / 4 / 0 / 6).
  - Test delle pose: dalla mano rilassata 0 / 4 / 1 / 0 (uguale a prima), dal pugno 0 / 0 / 1 / 0 (prima
    1 / 2 / 4 / 0). Tutti i 23 uncini riescono, da entrambe le partenze.
  - Le 4 mancate del medio sono pose con MCP 18–56° e PIP 33–50° in cui la PIP resta quasi distesa (10–29°).
  - Gesti (errore medio): pugno 4,4°, presa 5,3°, indica 0,3°, pinza 1,4° (era 3,4°), aperta 0,2°, pollice su 0,4°,
    rilassata 0,8°.
  - **Manubrio: 1, 2 e 3 kg sollevati (16 cm); 4 kg ora scivola, anche con la presa al 100%** (prima 14 cm). Nella
    presa le bande distendono la PIP invece di aiutare a fletterla, come facevano col difetto. Il messaggio della
    pagina torna a "circa 3 kg" (`main.js`, v=64).
  - Traumi:
    - caduta: falange distale del pollice 527 N contro una soglia di 500 (frattura, come prima);
    - martello a 4 m/s: nessuna lesione;
    - pallone: placca volare della MCP dell'indice e polpastrello;
    - nessun NaN.
- Modello: `build/myohand_r.bands_v1.xml`; quello di prima è `build/myohand_r.lr_v1.xml`.
- **Ancora aperti, dalla review:** nessuno. (Script di regressione, webcam, sangue e tendine terminale: sezioni
  seguenti.)

### Script di regressione (14/11, l'utente: "Script di regressione")
- **Comando unico** (nessun server da avviare a mano, niente da installare):
  `.venv\Scripts\python.exe tests\regress.py`. Circa 4 s per il modello e 3–4 minuti per la pagina.
  - `--skip-page` / `--skip-model`: una metà sola.
  - `--model build\myohand_r.xxx.xml`: prova un altro modello con la pagina attuale.
  - `--update`: accetta la corsa come nuovo riferimento (`tests/baseline.json`).
  - `--headed`: mostra la finestra del browser.
  - Esito riga per riga in console, tutto in `tests/last_report.json`; codice di uscita 1 se c'è almeno un FAIL.
- **Metà modello** (`tests/regress_model.py`, solo MuJoCo Python):
  - conteggi di corpi, giunti, tendini e attuatori;
  - lunghezza normalizzata delle fibre dei 43 muscoli su 600 pose casuali della mano (seme fisso). FAIL se un muscolo
    esce da 0,5–1,6 (forza attiva nulla) o raggiunge le zone deboli (<0,65, >1,45) dove prima non arrivava;
  - salti di percorso: ognuno dei 23 giunti spazzato a passi di 0,5° da tre pose; FAIL oltre 0,5 mm per passo (oggi
    il passo più grande è 0,30 mm, EPB sulla deviazione);
  - segni dei bracci fissati dall'anatomia: EDC e intrinseci estendono la PIP in ogni posa, FDS/FDP la flettono, FDP
    flette la DIP, intrinseci flettono la MCP, EDC/EIP/EDM la estendono. Più il braccio medio di EDC alla PIP (±0,3 mm);
  - pose statiche tenibili per dito (375 pose, minimi quadrati con limiti risolti in modo esatto, come `boxQP`).
- **Metà pagina** (`public/regress.js`, aperta con `index.html?regress`):
  - `regress.py` serve `public/` su una porta libera, apre `?regress=post` in Edge senza finestra (quello di Windows)
    e riceve il risultato via POST. Il renderer è fermo durante le prove;
  - test delle pose delle dita (16 per dito, dalla mano rilassata e dal pugno: 1,5 s di pugno, poi la posa), i 7
    gesti con il controllo del risolutore (KKT, iterazioni), il manubrio da 1 a 4 kg, caduta, martello e pallone,
    errori in console.
  - Tolleranze: pose mancate +1, uncini mancati 0, errore medio di un gesto +1°, massimo +5°, sollevamento −2 cm.
    Lesioni diverse da quelle di riferimento = CHANGED (da guardare), NaN = FAIL.
- **Riferimento registrato** (modello `bands_v1`):
  - **pagina**: identica a quanto misurato a mano nel pannello:
    - pose mancate 0/4/1/0 dalla mano rilassata e 0/0/1/0 dal pugno, nessun uncino mancato;
    - gesti: pugno 4,4°, presa 5,3°, indica 0,3°, pinza 1,4°, aperta 0,2°, pollice su 0,4°, rilassata 0,8°;
    - risolutore: KKT sotto 1e-14, 1–21 iterazioni;
    - manubrio: 1–3 kg sollevati di 16–17 cm, 4 kg scivola;
    - caduta: frattura della falange distale del pollice (559 N contro 500); martello: niente; pallone: placca volare
      della MCP e polpastrello dell'indice.
  - **modello**: nessun salto, nessun muscolo senza forza, non tenibili 0/0/11/1.
  - Ripetibilità: una seconda corsa ha dato numeri identici, non solo dentro le tolleranze.
- **Verifica che si accorga dei guasti**:
  - con `build/myohand_r.lr_v1.xml` (prima delle bande) dà 16 FAIL: UI_UB2/3 flettono la PIP, i bracci di EDC sono più
    deboli, 2–3 uncini mancati e il pugno a 1/2/4/0, la pinza 3,4°. Segnala come BETTER i 4 kg, che quel modello
    sollevava (13,9 cm);
  - con `build/myohand_r.extensor_v1.xml` (prima della review) trova il salto di 4 mm di EDM, RI5 senza forza in 451
    pose su 600, FDS4/FDP5/LU_RB4 a 0,51–0,54 della lunghezza ottimale.
- **Trovati scrivendolo**:
  - **UI_UB2 e UI_UB3 a MCP 90° estendono un poco la MCP** (−0,2 e −0,6 mm), invece di fletterla. È tra le eccezioni
    note del riferimento: se si correggono, la riga diventa BETTER.
  - **`resetAll()` non rimette la massa del manubrio.** Dopo una prova a 4 kg la caduta dà 488 N sul pollice invece di
    559, quindi niente frattura (il manubrio pesante resta sul tavolo). Lo script rimette la massa iniziale prima dei
    traumi. La caduta è comunque vicina alla soglia (559 contro 500).

### Webcam: camera lasciata accesa (14/11, l'utente: "Difetti della webcam")
- **Difetti** (dalla review, confermati leggendo il codice):
  - **stop durante l'avvio**: `Twin.start()` aspetta `getUserMedia` e poi `video.play()`. Uno stop in quel momento
    (pulsante, un gesto, un reset, un trauma) non trovava ancora lo stream da chiudere; quando la camera arrivava,
    `start()` proseguiva e la lasciava accesa, con il worker caricato e la pagina già tornata a "Avvia webcam".
    Restava anche l'elemento `<video>` nel documento (pure quando `getUserMedia` falliva);
  - **errore del worker**: metteva solo lo stato `error`, la camera restava accesa. Un worker che non si carica affatto
    (`onerror`) non era nemmeno ascoltato: la pagina restava su "carico il modello…" per sempre. Dopo un errore il
    manubrio restava parcheggiato a terra.
- **Correzione** (`twin.js` v=15, `main.js`):
  - ogni `stop()` incrementa `twin.gen`; `start()` controlla la generazione dopo ogni attesa e, se è cambiata, chiude da
    sé lo stream e il video aperti fin lì e restituisce `false`;
  - `twin.fail(msg)`: chiude camera, video e worker, tiene il messaggio e avvisa la pagina (`twin.onfail` →
    `twinFailed` in `main.js`, che fa come uno stop: mano rilassata, manubrio sotto la mano). La chiamano l'errore del
    worker della mano, `worker.onerror`/`onmessageerror`, e la fine della traccia video (camera scollegata o presa da
    un altro programma);
  - il worker del gomito, se fallisce, chiude solo sé stesso: la mano continua senza gomito;
  - `startStill()` (prova con la mano sintetica) ora fallisce con un errore invece di restare in attesa.
- **Verifica** nel pannello, con una camera finta (lo stream di un canvas dato dopo 0,8 s):
  - stop e gesto durante l'avvio: traccia chiusa, nessun `<video>` rimasto, stato `off`;
  - modello della mano mancante (404), script del worker mancante, traccia terminata: stato `error` con il messaggio,
    camera chiusa, nessun worker, manubrio di nuovo sul tavolo (z 0,035 → 1,08 m);
  - modello del gomito mancante: il gomito va in errore e si chiude, la mano resta `on`;
  - avvio e stop normali, video al posto della webcam e analisi di immagini singole funzionano come prima.
- **Nella regressione**: `regress.js` ha quattro prove nuove (`page.webcam.*`: stop e gesto durante l'avvio, worker
  mancante, traccia terminata) con la camera finta. Sono assolute (camera chiusa, niente rimasto), senza riferimento,
  e non caricano MediaPipe, quindi non dipendono dalla rete.
- **Regressione dopo la correzione**: modello 16 pass; pagina 61 pass, 0 FAIL (le 57 righe di prima identiche, più
  le 4 della webcam). Questa volta la pagina ha impiegato 13 minuti e il modello 10 s invece di 4: la macchina era circa
  2,5 volte più lenta di quando è stato registrato il riferimento. I risultati non dipendono dalla velocità, il tempo
  sì (il limite `--timeout` è 1500 s).
- Non provato su una webcam vera; non ho provato a far girare le quattro prove nuove sul `twin.js` di prima.

### Sangue: accumuli corretti (14/11, l'utente: "Sangue")
- **Difetti** (dalla review, riprodotti con la sua sonda Node sulla sola rete, senza gravità):
  - **debito di iperemia a riposo**: il debito si sommava sul flusso istantaneo, contando ogni diastole come flusso
    mancato e mai la sistole come surplus. La mano ferma arrivava a un debito di 2, arteriole dilatate del 21%, flusso
    al 113% dopo 5 minuti, polpastrelli al 108%;
  - **volume dei capillari**: si sommava passo per passo (V += dt·(entrata − uscita)), mentre la cedevolezza del letto
    cambia con lo schiacciamento, quindi il volume dipendeva dal percorso. Quattro riempimenti capillari di fila (5 s
    a 150 mmHg, 20 s di riposo): 20 s dopo il polpastrello era al 129, 150, 169 e 185% del sangue, il minimo saliva
    dal 22 al 52% e il riempimento scendeva da 1,37 a 0,44 s. Inoltre non c'era alcun rimborso: dopo 2 minuti di
    laccio il flusso non tornava entro il 10% (anche per la deriva);
  - `step(0)` rendeva NaN tutte le pressioni.
- **Correzione** (`blood.js` v=3):
  - volume del letto = funzione della pressione transmurale: l'integrale della stessa cedevolezza
    C0·(0,1 + 0,9·min(1, tubo)) che usa il calcolo. Sopra 18 mmHg è C0·p come prima; a 0 mmHg resta circa il 20% del
    sangue a riposo; vuoto sotto −41 mmHg;
  - debito contato una volta per battito sul flusso medio del battito; il flusso sopra il riposo lo ripaga al 10%
    (`repay: 0.1`), più la costante di 100 s di prima. Provati 0, 0,1, 0,2 e 0,3: entro il 10% dopo 393, 249, 184 e
    146 s. Con 0,1 la durata è quella dei dati (circa 4 min) e il flusso in più è 1,8 volte quello mancato (con 0 era
    2,6 volte);
  - `step(dt)` con dt ≤ 0 non fa nulla.
- **Risultati** (sonda, senza gravità):
  - riposo: flusso al 100,0% dopo 1, 5 e 10 minuti, dilatazione massima 1,001;
  - 4 riempimenti di fila: il minimo resta al 13% ogni volta; riempimento 1,78 → 1,23 s e volume 20 s dopo
    116 → 135%: è iperemia vera, dovuta al debito delle pressioni (3,3 → 7,9), e si stabilizza invece di crescere senza
    limite;
  - 2 minuti di laccio: picco 3,0× a 5 s, entro il 10% dopo 249 s;
  - laccio a ogni pressione, taglio dell'arteria, passi da 1 a 100 ms: come prima, senza NaN. Con il laccio tra 60 e
    100 mmHg i polpastrelli arrivano a 3,5–5 volte il sangue a riposo, come prima della correzione: il volume
    sopra 18 mmHg cresce senza limite (C0·p), e una vena occlusa porta i capillari vicino alla pressione arteriosa.
    È un limite rimasto;
  - nella pagina: riempimento capillare 1,9 s (prima 1,6) e 1,5 s alla seconda prova; Allen 1,3 s (prima 1,4); flusso
    a riposo 41,7 → 42,5 ml/min in 30 s. Il debito che resta a riposo (2,5) è del polpastrello del mignolo, che tocca
    il tavolo (29% del sangue).
- **Pollice viola col polso flesso** (segnalato dall'utente subito dopo, senza urti): era il riferimento del 100%,
  non il sangue. Il riferimento della mano a riposo si prende per un battito dopo 2,5 s, saltando i letti premuti, ma il
  controllo "premuto" guardava solo l'ultimo istante del battito. Il polpastrello del pollice, appoggiato al tavolo, ci
  entrava quando il suo contatto in quell'istante scendeva sotto 1 mmHg, e il suo 100% diventava il sangue di un
  polpastrello schiacciato (equivalente a 6 mmHg invece di circa 20). Col polso flesso il pollice si stacca, torna a
  26 mmHg e leggeva 421%. Ora un letto entra nel riferimento solo se non è stato premuto per tutto il battito
  (`main.js`, v=69); altrimenti tiene quello iniziale, calcolato senza contatti. Dopo: riferimenti 23–24 per tutti e
  cinque, polso flesso pollice 117–120% (la mano è più in basso). Il difetto c'era anche prima della correzione del
  volume, che però, svuotando di più i polpastrelli premuti (13% invece di 22%), lo ha reso più evidente.
- **Nella regressione**: `regress.js` fa le stesse prove su una copia della rete (riposo 2 min, 3 riempimenti,
  laccio 2 min e 400 s di recupero) e `regress.py` le giudica con intervalli fissi: flusso a riposo 100 ± 2%,
  dilatazione ≤ 1,02, minimo dei riempimenti con scarto ≤ 2 punti, riempimento 0,8–3,5 s, volume 20 s dopo ≤ 160%,
  picco 2–4,5×, ritorno entro il 10% in 150–400 s.

### Tendine terminale che si allenta (14/11, l'utente: "Tendine terminale")
- **Difetto** (dalla review). Nella mano, quando la PIP si flette, le bande laterali scivolano verso il palmo accanto
  all'articolazione: il loro percorso si accorcia mentre quello della bandelletta centrale si allunga sopra la PIP, e
  le bande si allentano. Con la PIP a 90° la DIP non si distende attivamente: è il test di Elson, ed è il motivo per cui
  non si riesce a piegare la sola PIP tenendo dritta la punta del dito. Le pulegge della rete estensoria (2d) dividono
  la tensione di EDC a metà in qualunque posa: con la PIP a 90° EDC distendeva la DIP con il 103–105% della coppia a
  dito disteso (misurato sul modello di prima).
- **Quanto si allentano** (prototipo con i due rami come tendini a parte). Rispetto al dito disteso, il ramo delle
  bande diventa più corto di quello della bandelletta centrale di 2–2,3 mm a PIP 30°, 2,4–4,2 a 60° e 3,5–5,5 a 90°
  (DIP 0°). Flettere la DIP le ritende: a PIP 90° e DIP 60° la differenza è 1,5–2,6 mm.
- **Modello** (`compose_hand.py` sezione 2f, `main.js` `updateSlack`/`applySlack`).
  - Due tendini passivi per dito copiano i due rami di EDC (`EXT_CS_F` e `EXT_LB_F`: nessuna rigidità, nessun
    attuatore, non disegnati). MuJoCo ne calcola lunghezze e bracci.
  - s = quanto il ramo delle bande si è accorciato rispetto a quello centrale dal dito disteso; quota delle bande
    w = ½·(1 + tanh(min(s, 0)/W)), W = 4 mm (nel modello come valore numerico `terminal_slack_w`). Con s positivo
    (DIP flessa, PIP distesa) resta ½: tocco solo l'allentamento, che è l'effetto documentato.
  - La tensione che le bande perdono resta sul cappuccio (falange prossimale), non passa alla bandelletta centrale.
    Ogni estensore del dito (EDC, più EIP sull'indice ed EDM sul mignolo, con la quota del suo EDC) ha la riga dei
    bracci cambiata di (w − ½)·J_bande: alla fisica con `qfrc_applied` (forza del muscolo del passo prima), al
    controllore nelle sue colonne. La lunghezza del muscolo resta quella della rete a metà.
- **Varianti provate** (pose statiche non tenibili su 375, indice / medio / anulare / mignolo; estensione della DIP da
  EDC a PIP 90° rispetto a PIP 0°):

  | Variante | Non tenibili | DIP a PIP 90° |
  |---|---|---|
  | prima (metà e metà fisse) | 0 / 0 / 11 / 1 | 103–105% |
  | quota persa alla bandelletta centrale, W 3 mm | 0 / 50 / 43 / 1 | 5–18% |
  | quota persa al cappuccio, W 2 mm | 0 / 0 / 6 / 1 | 1–7% |
  | quota persa al cappuccio, W 3 mm | 0 / 0 / 8 / 1 | 5–18% |
  | **quota persa al cappuccio, W 4 mm (scelta)** | **0 / 0 / 9 / 1** | **13–31%** |
  | quota persa al cappuccio, W 4,5 mm | 0 / 0 / 10 / 1 | 17–36% |
  | quota persa al cappuccio, W 5 mm | 0 / 0 / 10 / 1 | 21–41% |

  Con la quota alla bandelletta centrale EDC diventa un estensore della PIP proporzionalmente più forte: il suo
  rapporto MCP/PIP (2,5) diventa quello di FDS (2,8), i due si annullano e non resta modo di flettere la PIP con la MCP
  ferma (le pose cedute sono a PIP 60–80°, anche con la DIP flessa). Nella mano il cappuccio è legato alla falange
  prossimale e alla placca volare, per questo la scelta è difendibile; W non ha una misura diretta.
- **Perché 4 mm e non 3**: con 3 mm (e con 3,5) la pinza della pagina sbagliava. L'anulare, che nella pinza non
  lavora, chiudendosi piegava la DIP prima della PIP (mentre si chiude le bande sono lente) e restava a PIP 21° /
  DIP 37° invece di 45° / 25°: errore medio della pinza 2,9° (era 1,4°), massimo 23,8°. Con 4, 5 e 6 mm l'anulare
  arriva a 36–37 / 44 / 26 e la pinza fa 0,6–0,7°. È un effetto del percorso del controllore, non una posa impossibile
  (staticamente si tiene). 4 mm è vicino al bordo: un cambiamento futuro potrebbe far ricadere la pinza, e la
  regressione lo segnalerebbe.
- **Risultati con W 4 mm** (regressione completa):
  - test di Elson: EDC dà alla DIP a PIP 90° il 18 / 13 / 30 / 29% dell'estensione a dito disteso (prima 103–105%);
  - pose statiche non tenibili 0 / 0 / 9 / 1 (prima 0 / 0 / 11 / 1);
  - test delle dita invariato nelle pose mancate (0 / 4 / 1 / 0 dalla mano rilassata, 0 / 0 / 0 / 0 dal pugno, prima
    0 / 0 / 1 / 0);
  - gesti uguali, la pinza migliore: errore medio 0,7° (era 1,4°), massimo 4,6° (era 11,7°);
  - manubrio come prima (1–3 kg, 16 cm);
  - **caduta**: il pollice riceve 488 N invece di 559 (soglia 500), quindi niente frattura; il radio 1510 N invece di
    1074. La postura delle dita nella parata cambia un poco e il carico si sposta. Era già un caso al limite (vedi le
    sezioni precedenti: 527–562 N a seconda del modello);
  - martello e pallone come prima; nessun NaN.
- **Nella regressione**: `regress_model.py` applica la stessa correzione alle pose tenibili e fa il test di Elson
  (`model.terminal.*`). Il limite che avevo fissato prima, 30%, era a occhio, e l'anulare con 4 mm dà 30,5%: invece di
  spostarlo l'ho trasformato in una guardia. FAIL se le bande non sono chiaramente lente (oltre il 50%) o se il valore
  sale di più di 5 punti rispetto al riferimento. Sul modello di prima dà 4 FAIL (103–105%). Riferimento di prima
  salvato in `tests/baseline.before_terminal.json`; modello in `build/myohand_r.terminal_v1.xml` (quello di prima è
  `build/myohand_r.bands_v1.xml`).
- **Non fatto**: la lunghezza del muscolo resta quella della rete a metà (la quota cambia la forza, non la lunghezza);
  gli intrinseci non entrano nel tendine terminale; manca il legamento retinacolare obliquo, che con la PIP distesa
  tende passivamente la DIP.

### Interossei ulnari alla MCP (14/11, l'utente: "Interossei alla MCP")
- **Difetto** (trovato scrivendo lo script di regressione, era tra le eccezioni note del riferimento). A MCP 90°
  UI_UB2 e UI_UB3 estendevano un poco la MCP invece di fletterla; a passi più fini UI_UB2 −0,44 mm e UI_UB3 −1,23 mm,
  UI_UB5 appena positivo (+0,18). Nella mano gli interossei passano palmari all'asse della MCP e la flettono a ogni
  angolo.
- **Origine.** Il braccio cala con la flessione già in MyoHand originale (UI_UB3 −0,36 mm a 90°, UI_UB4 −0,43). Il fit
  dei percorsi (2c) ha conservato quella forma e l'ha abbassata verso le medie di Lee (1,7–2,2 mm), e lo zero si è
  spostato prima dei 90°. Il tratto dal metacarpo alla falange prossimale è una retta senza superficie di avvolgimento.
- **Provato e scartato**: un cilindro sottile (1–1,5 mm) sull'asse della MCP, come per le bande laterali. Su UI_UB2
  non cambiava niente (il percorso corre obliquo verso il lato ulnare: nel piano perpendicolare all'asse passa lontano
  dal cilindro anche se il braccio è quasi nullo); su UI_UB3 avvolgeva dalla parte sbagliata a dito disteso, con un
  salto di 7 mm.
- **Correzione** (`tools/fit_intrinsic_mcp.py`, nuovo; risultato nelle voci "to" di `tools/finger_paths.json`, che
  `compose_hand.py` 2c applica). Fit mirato di UI_UB2, UI_UB3 e UI_UB5, partendo dalle posizioni attuali (al massimo
  4 mm): braccio medio alla MCP uguale a Lee, abduzione, PIP e polso dove sono (l'estensione della PIP tramite le
  bande laterali non è quella di Lee ed è voluta), più una penalità se il braccio alla MCP scende sotto 0,5 mm a
  qualunque angolo da 0 a 90° (PIP a 0 e a 60°). I siti si spostano di 0,8 / 1,6 / 0,2 mm; nessun salto di percorso.

  | | MCP 0° | 30° | 60° | 75° | 90° | media 0–90° (Lee) |
  |---|---|---|---|---|---|---|
  | UI_UB2 prima | 3,0 | 2,7 | 1,5 | 0,6 | −0,4 | 1,9 (1,9) |
  | UI_UB2 dopo | 2,3 | 2,4 | 1,8 | 1,2 | 0,5 | 1,9 |
  | UI_UB3 prima | 4,2 | 3,5 | 1,5 | 0,1 | −1,2 | 2,2 (2,2) |
  | UI_UB3 dopo | 2,8 | 2,8 | 2,0 | 1,3 | 0,5 | 2,2 |
  | UI_UB5 prima | 2,3 | 2,2 | 1,5 | 0,9 | 0,2 | 1,7 (1,7) |
  | UI_UB5 dopo | 2,1 | 2,1 | 1,6 | 1,1 | 0,5 | 1,7 |

- **Risultati** (regressione completa): nessuna violazione dei segni dei bracci (le due eccezioni note sono sparite);
  pose statiche non tenibili 0 / 0 / 9 / 1 come prima; test delle dita, gesti, manubrio, martello e pallone uguali
  entro le tolleranze. La caduta torna a fratturare la falange distale del pollice: 553 N contro 500 (con il modello
  di poco prima 488, prima ancora 559). È il caso al limite già noto, che oscilla attorno alla soglia a ogni piccolo
  cambiamento delle dita.
- File: modello `build/myohand_r.intrinsic_v1.xml` (prima `build/myohand_r.terminal_v1.xml`), percorsi di prima in
  `tools/finger_paths.before_intrinsic_mcp.json`.

### Soglia della caduta (14/11, l'utente: "Soglia della caduta")
- **Problema.** La caduta di default (10–11 cm, 7,7 kg) fratturava o no la falange distale del pollice a seconda di
  piccoli cambiamenti delle dita: 527, 554, 559, 562, 488, 553 N contro una soglia di 500. Nella tappa 2 la stessa
  caduta non dava nessuna lesione.
- **Misura** (passo per passo, carico sul polpastrello del pollice). Non è un picco di un solo passo: è un urto di circa
  10 ms (597 N di picco, 553 N di media su 4 ms; col passo di 1 ms 554 e 506 N). Il pollice prendeva circa 4,5 N·s, il
  40% dell'impulso della caduta (7,7 kg × 1,4 m/s). Nella Parata il pollice era disteso e abdotto (20, 35, 5, 5) e la
  sua punta stava nel piano del palmo; i cuscinetti del palmo sono morbidi (contatto 0,02 s, 1–2 cm di grasso), il
  polpastrello del pollice no (0,005 s), e il raggio del pollice sporge appena il palmo cede. Nelle cadute vere sulla
  mano tesa il carico va sulle eminenze tenar e ipotenar; la frattura della punta del pollice non è una lesione tipica.
- **Varianti del pollice nella Parata** (falange distale del pollice / radio, % della soglia; caduta di default e
  20 cm con 14,7 kg):

  | Pollice (CMC fl., abd., MP, IP) | 10 cm, 7,7 kg | 20 cm, 14,7 kg |
  |---|---|---|
  | 20, 35, 5, 5 (prima) | 111% / 58%: frattura del pollice | pollice 180%, radio 116% |
  | 20, 35, −20, −30 | 76% / 53% | pollice 123%, falange prossimale 107%, radio 138% |
  | 0, 15, −10, −5 (come a riposo) | 77% / 71% | pollice 120%, radio 116% |
  | 0, 15, −20, −30 | 53% / 53% | pollice 100%, radio 127% |
  | −20, 30, −20, −30 | 16% / 56% | primo metacarpo 122%, falange prossimale 105% |
  | **5, 20, −25, −35 (scelta)** | **46% / 46%** (massimo: falange prossimale 50%) | **solo il radio, 119%** (pollice 72%) |

  Con qualunque postura il pollice prende una parte grande del carico (quando è molto flesso cede il primo
  metacarpo): il limite vero è il contrasto tra palmo morbido e pollice rigido, che qui non ho toccato.
- **Con la Parata nuova** (`main.js`, v=71): 7 cm nessuna lesione (radio 1,05 kN); 10 cm nessuna (radio 1,04 kN,
  pollice 228 N; col passo di 1 ms 245 N, quindi stabile); 20 cm con 7,7 kg nessuna (falange prossimale del pollice
  80%); 20 cm con 14,7 kg frattura del solo radio (2,7 kN); 33 cm con 24,7 kg frattura del radio (6,7 kN), della
  falange prossimale del pollice e contusione del polpastrello del mignolo. La Parata come gesto: errore medio 4,1°.
- **Nella regressione**: ogni trauma registra i tre tessuti più vicini alla soglia (`top`). Se l'esito è lo stesso del
  riferimento ma un tessuto è tra il 90 e il 110% della soglia, la riga è CHANGED con "fragile": un CHANGED lì va letto
  come fragilità, non come un cambiamento vero.
- **Non fatto**: le soglie restano quelle di prima (falangi 500 N, l'inizio delle fratture per schiacciamento nei
  cadaveri anziani; media 1485 N). Il polpastrello del pollice resta più rigido dei cuscinetti del palmo.

## Prova senza webcam (il pannello del browser di Claude la blocca)
- `__app.synthHand(angoli, {view, tilt})` disegna la sola pelle, opaca, a angoli noti, vista come da una webcam.
  MediaPipe la riconosce (punteggio 0,8–0,99), quindi c'è un riferimento vero con cui confrontare.
- Errore medio sulla flessione, 7 gesti (rilassata, aperta, pugno, pinza, indica, pollice su, presa):

  | Vista | MCP | PIP | DIP | abduzione | pollice |
  |---|---|---|---|---|---|
  | palmo inclinato di 35° | 31° | 15° | 24° | 11° | 18° |
  | dorso | 21° | 35° | 29° | 10° | 23° |
  | dorso inclinato di 35° | 17° | 38° | 30° | 14° | 21° |

  Telecamera a 20 cm. A 36 cm, il palmo inclinato dà 19°, 10°, 19°, 9° e 12°: i numeri cambiano anche con la
  distanza.

  La flessione forte esce schiacciata (−15/−20° in media; MCP tra −34° e −50° con il palmo frontale). È la
  profondità stimata da una sola immagine: un dito che si piega verso la telecamera cambia poco nell'immagine. Il
  palmo visto di fronte e il pugno visto dal palmo sono le viste peggiori, e a volte la mano non viene trovata.
- Questa pelle non è una mano fotografica: niente unghie, pieghe o texture. Sulla mano vera gli errori possono essere
  diversi, e vanno misurati sulla webcam.
- **Calibrazione** (pulsanti nella pagina):
  - "Calibra aperta": la mano aperta e piatta diventa flessione 0;
  - "Calibra pugno": il pugno diventa il pugno del modello, con un guadagno per articolazione tra 0,7 e 2,5.

  Sulla pelle sintetica la calibrazione a due punti ha portato l'errore delle flessioni da 15° a 12° nella vista del
  palmo inclinata, ma da 25° a 29° in quella del dorso: è da verificare sulla mano vera.
- **Prova completa con un video**: 2 s di mano sintetica che si apre e si chiude, registrata in webm e data al
  gemello al posto della webcam (`?twin=video` o `startTwin(url)`).
  - 13–19 analisi al secondo, 40 ms ciascuna, nel pannello di Claude (CPU emulata più lenta).
  - La MCP del medio letta arriva a circa 65° (vero 85°). Quella simulata arriva a 90°, perché la presa si attiva;
    segue il ciclo con 0,1–0,3 s di ritardo.
  - Con il flessore profondo del medio rotto, la DIP del medio simulata arriva a 43° invece di 78°, anche se la
    webcam legge 70°. Con il solo gesto Pugno resta a 2°: i 43° del gemello vengono dal colpo dei movimenti
    rapidi (la falange distale non è trattenuta da nessun muscolo).

- **Polso con MediaPipe** (`synthHand(..., {fixedCam: true})`: la telecamera resta ferma come l'avambraccio e la mano
  ruota nell'immagine). Riferimento a polso dritto, 8 pose:
  - singole rotazioni (flessione ±30°, deviazione +15°, prono-supinazione ±40°), combinazioni e gesti con il polso
    piegato;
  - errore medio: 6° con il palmo verso la telecamera inclinato di 35°, 10° dal dorso, 13° dal dorso inclinato;
  - dal dorso compare una prono-supinazione falsa fino a 35° in alcune pose;
  - **il pugno sposta la lettura**: un pugno con il polso a −20° esce +15° (palmo) o +33° (dorso), mentre la presa e
    la pinza escono entro 8°. È da verificare sulla mano vera;
  - con la mano spostata di 7 cm verso il bordo dell'immagine, senza ruotarla, la prospettiva aggiunge fino a 10°
    di flessione o 12° di prono-supinazione;
  - costruire il palmo in altri modi (piano per 5 punti, metà tra indice e mignolo) non cambia l'errore medio.

## Limiti
- Senza gomito inquadrato il polso suppone l'avambraccio fermo. Con il gomito servono due modelli insieme: la
  velocità sulla webcam vera è da misurare (nel pannello nascosto di Claude i numeri non valgono).
- La flessione forte è sottostimata (vedi sopra). La calibrazione a due punti aiuta solo in parte; un rimedio vero
  sarebbe usare i punti 2D, più precisi, insieme alla profondità.
- Una sola mano; la mano simulata è sempre una destra.
- La taglia della mano vera non adatta ancora il modello: le lunghezze lette dai 21 punti sono disponibili, ma ossa,
  muscoli e pelle restano quelli di MyoHand.
- Velocità su una webcam vera: da misurare nel Chrome dell'utente.

---

# Provenienza e licenza del modello (2026-11-14)

- I file di MyoSim (`vendor/myo_sim`, v0.2.4) dichiarano Apache-2.0, senza un file NOTICE né licenze per singolo modello.
- `myo_sim/models/arm/README_hand.md` però dice che MyoHand deriva dal modello MoBL upper-extremity (Holzbaur et al.
  2005, SimTK `upexdyn`) e da 2nd-Hand (SimTK `hand_muscle`). Su SimTK MoBL-ARMS è distribuito con un "Creative Commons
  ANC Use Agreement", che probabilmente vieta l'uso commerciale; 2nd-Hand ha un "MIT Use Agreement".
- Noi ridistribuiamo le mesh di MyoHand in `public/model/meshes`. I crediti in `index.html` ora citano anche MoBL-ARMS
  e 2nd-Hand.
- Per un gioco commerciale (tappa 6) il punto va chiarito prima: chiedere a MoBL-ARMS e a MyoHub, oppure ricostruire
  mesh e parametri da fonti aperte. Dettagli in `reports/Progetti simili alla mano digitale.md` (nella cartella BLender).

# Messaggio dei traumi ripetuti (2026-11-15)

- L'utente: "con le martellate non mi pare che funzionino più le lesioni". La fisica era a posto: a 6, 9 e 12 m/s gli
  esiti sono quelli della tabella della tappa 3 (6 m/s è al limite: placca volare IFP dell'indice al 101%).
- Il difetto era il messaggio. Contava solo le lesioni nuove, quindi un secondo colpo sulle stesse strutture, senza
  "Guarisci", diceva "nessuna lesione". A 4 m/s (il valore iniziale) non diceva quanto ci si era andati vicino.
- Ora ogni tessuto ha `tpeak`, il picco del trauma in corso (azzerato da `startTrauma` e da `healAll`). Il messaggio
  elenca le lesioni nuove, poi i tessuti già lesionati caricati di nuovo oltre la soglia, e se non c'è nulla il
  tessuto più vicino con la percentuale della soglia.
- Nei colpi deboli il più vicino può essere il radio (circa 30–50%): è la compressione dei muscoli, non il martello
  (vedi la nota "Da sapere" sul carico al radio nella tappa 5).

# Tendini e vasi sotto la pelle (2026-11-15)

- L'utente, con l'opacità della pelle al 100%: "vedo ancora muscoli e vasi". Una misura nella pagina (punti dei percorsi
  oltre il bordo della pelle, distanza con segno dai volumi della pelle) trovava 500–600 punti di tendine fuori, fino a
  10–11 mm, e vasi fino a 5,5 mm, in tutte le posture:
  - al polso anche a mano aperta: ECU 10 mm, APL 8, EPL 7, PL 6, gli estensori 4–5. I percorsi di MyoSim passano più
    larghi della sagoma del polso, che ha misure da adulto (5,6 × 3,6 cm);
  - a mano chiusa i flessori tirano dritti nel palmo e sopra le nocche (il modello non ha pulegge né retinacoli).
- Rigenerare la pelle con il modello attuale (stessa pipeline, copia della vecchia in `build/skin_v1/`) non cambiava
  quasi nulla: i cordoni dei tendini si aggiungono solo entro 4 mm dalla pelle, e nessuna pelle a riposo copre una
  corda che si tende in una postura.
- **Soluzione, solo nel disegno.** Con la pelle visibile, i tratti che escono si disegnano a pezzi di 4 mm spinti 0,6 mm
  sotto la pelle (oltre il raggio del tendine o del vaso). La fisica non cambia; con la pelle nascosta si vedono i
  percorsi veri.
  - "Dentro o fuori" si decide sui 46 volumi da cui nasce la pelle (senza i cordoni), ciascuno fissato al suo osso e
    fusi come in `tools/skin_sdf.py`. `skin_weights.py` li scrive in `skin.json` ("shell"). Il primo tentativo usava il
    vertice di pelle più vicino: nel pugno la pelle delle dita entra nel palmo e chiamava "fuori" punti dentro il palmo.
  - Costo: un controllo veloce salta i punti già dentro un volume; un tratto con estremi e quarti ben dentro si disegna
    intero; un tratto fermo riusa il calcolo precedente. Circa 1 ms a fotogramma in Chrome (4–6 ms nel pannello).
  - Risultato su 10 posture: tendini disegnati fuori in 10–27 punti su circa 4000, al massimo 2–4 mm; vasi al massimo
    2,2 mm.
- `vessels.json` non è stato ricomposto: la geometria della rete (e quindi l'emodinamica) è la stessa.
- **Polso piegato (stesso giorno).** L'utente vedeva ancora vasi e tendini nella piega del polso esteso. La pelle segue
  le ossa con pesi lineari: piegata, nella piega sprofonda di qualche mm sotto i volumi. Entro 35 mm dal polso ora si
  controlla anche la superficie vera: i vertici di avambraccio, carpo e palmo entro 40 mm dal polso (lì non entra
  nessun dito) si calcolano sulla CPU a ogni fotogramma, e un punto si spinge 0,5 mm in più sotto il vertice più vicino.
  Nella piega resta visibile solo un pezzetto chiaro: un osso del carpo che affiora (le ossa non si spostano).

# Muscoli e sangue: fatica e ischemia (2026-11-28)

`public/fatigue.js`, richiamato da `stepBlood` ogni 4 ms. La forza disponibile di ogni muscolo (1 − frazione affaticata,
per il tetto dei nervi) limita la sua attivazione nel controllore, come l'inibizione da dolore: un muscolo stanco o
senza sangue viene aiutato dagli altri finché possono.

- **Modello di fatica.** 3CC-r (Xia & Frey-Law 2008; Frey-Law, Looft & Heitsman 2012, J Biomech 45:1803; Looft,
  Herkert & Frey-Law 2018, J Biomech 77:16): tre compartimenti di unità motorie (attive, a riposo, affaticate). Valori
  per la presa (Frey-Law 2012, tabella 1): F = 0,0098 /s, R = 0,00064 /s, L = 10 /s; a riposo il recupero è r = 30
  volte più veloce (Looft 2018, mano), che gli autori attribuiscono alla riperfusione.
- **Il sangue (accoppiamento nostro: nessun modello 3CC pubblicato lega i tassi al flusso misurato).**
  - Il recupero scala con il sangue che arriva al muscolo: R × s, con s = flusso / flusso a riposo (massimo 2,5).
    Con il laccio stretto non c'è recupero (nessuna risintesi di fosfocreatina, Quistorff 1993; fatica periferica
    83 % con recupero occluso, Broxterman 2015); dopo il rilascio l'iperemia lo accelera (Pitcher & Miles 1997).
  - La fatica cresce come senza laccio: con e senza circolazione le curve sono uguali finché la forza resta sopra
    circa il 60 % (Royce 1958).
  - La contrazione schiaccia i propri vasi (flusso fermo al 50–64 % della forza massima, Sadamoto 1983; 64 % nella
    presa, Barnes 1980): non è aggiunta, perché F e R sono già misurati su contrazioni vere.
  - Nervi sotto il laccio: comando motorio pieno fino a 30 minuti di ischemia, nullo a 46 (risposta motoria persa a
    46 ± 6 min, Hofmeijer 2013); dopo il rilascio torna in pochi minuti. La sensibilità non è modellata.
- **Da dove arriva il sangue di ogni muscolo.** Avambraccio (estrinseci): il flusso arterioso radiale + ulnare al
  livello del laccio, rispetto al riposo; tenar (OP, APB, FPB): il letto tenar; adduttore, interossei, lombricali:
  il letto del palmo (premere il palmo su un oggetto lo riduce). Le compressioni di radiale e ulnare agiscono al polso,
  sotto i muscoli dell'avambraccio, e non li toccano.
- **Nella pagina.** "Prova di resistenza" (Circolazione) solleva il manubrio e lo tiene finché scivola; velocità 4× e
  10× per non aspettare minuti. Letture: sangue ai muscoli, forza disponibile (avambraccio · mano), nervi sotto il
  laccio. Un muscolo stanco vira verso il grigio-blu; il tooltip dà la forza disponibile.
- **Verifica del modulo da solo:** 50 % della forza tenuto 106 s con il sangue, 102 s col laccio; 10 % tenuto 23 min
  con il sangue, 15 min col laccio; 3 minuti dopo l'esaurimento la forza torna dal 50 al 98 % con il sangue, resta al
  50 % col laccio, torna al 100 % con l'iperemia; nervi pieni a 25 minuti di laccio, al 38 % a 40, a zero a 50.
- **Nella pagina:** laccio a 250 mmHg → sangue ai muscoli 5–7 % dopo 8 s; rilascio → 126–141 % (iperemia).
- **Da sapere.** Anche a riposo alcuni muscoli restano un po' attivi (con la mano "Rilassata" l'estensore radiale del
  carpo all'8 %, perché tiene la mano contro la gravità): in decine di minuti si affaticano, come tenere il braccio teso.
  "Guarisci" e "Ripristina" azzerano la fatica.
- **Prova di resistenza nella pagina (2,5 kg).** Prima presa: scivola dopo 146 s, con i flessori in media all'82 %
  (i più usati più stanchi). Poi 45 s di riposo: col laccio a 250 mmHg la forza resta al 79–80 % e il manubrio non
  si solleva più; senza laccio torna al 90 %, ma neanche così si solleva subito (sollevare chiede più forza che tenere,
  e i muscoli più usati sono ancora indietro). È l'esperimento di Broxterman 2015: con la circolazione bloccata dopo lo
  sforzo non si recupera.
- `resetAll` (ogni ripartenza, anche nella regressione) azzera la fatica: le 128 posture delle dita, eseguite di fila,
  accumulavano 7 minuti di lavoro e 4 controlli del pugno fallivano.

# Traumi più realistici (2026-12-25)

Tre punti aperti della roadmap: soglia del radio secondo la direzione, martello fino a 5 kg con i carichi dell'ultimo
colpo, lividi dove l'oggetto colpisce. Cambiano solo `main.js`, `index.html` e `regress.js`: il modello è lo stesso.

## Soglia del radio secondo la direzione
- Troy & Grabiner 2007 (J Biomech 40:1670, elementi finiti su un radio): 2752 N con il carico lungo l'asse, 1448 N con
  il carico [−0,139; 0,356; −0,924] (mediale, dorsale, assiale), cioè a 22,5° dall'asse. Prima la soglia era fissa a
  2270 N (Chiu & Robinovitch 1998).
- L'angolo è quello tra la forza che il radio riceve dal carpo e l'asse della capsula dell'osso (a 2,2° dalla linea
  gomito–semilunare). Forza e angolo sono mediati sugli stessi 4 ms.
- **Stime:** l'articolo calcola solo due direzioni. Il tratto lineare in mezzo, il valore costante oltre i 22,5° e lo
  stesso calo su tutti i lati (il carico dell'articolo è dorsale e laterale) sono scelte nostre.
- La forza comprende la compressione dei muscoli, che è quasi assiale (pugno: 875 N a 6°): i muscoli contratti
  raddrizzano il carico sull'osso, e una mano rilassata lo riceve più inclinato.
- Il picco mostrato è l'istante più vicino alla soglia, non quello di forza massima, con la soglia e l'angolo di
  quell'istante.

| Caduta | Radio | Angolo | Soglia | Esito |
|---|---|---|---|---|
| 10 cm, 3 kg in più | 0,97 kN | 20° | 1,59 kN | nessuna lesione, 61% (prima 44%) |
| 20 cm, 3 kg | 1,03 kN | 21° | 1,54 kN | nessuna lesione; falange prossimale del pollice all'84% |
| 33 cm, 3 kg | 1,01 kN | 20° | 1,61 kN | falange prossimale del pollice |
| 20 cm, 10 kg | 2,59 kN | 5° | 2,48 kN | radio, 104% (prima 119%): al limite |
| 33 cm, 20 kg | 6,75 kN | 2° | 2,62 kN | radio, falange prossimale del pollice, polpastrello del mignolo |

## Martello fino a 5 kg
- Sopra 0,6 kg cresce anche la testa, con la stessa forma e la stessa densità: a 5 kg la faccia è di 6,5 cm e la testa
  lunga 22 cm. Sotto 0,6 kg non cambia nulla. Il manico resta uguale. L'inerzia scala come massa × lunghezza².
- MuJoCo tiene i volumi di ingombro dei corpi in tabelle fisse (`geom_rbound`, `geom_aabb`, `bvh_aabb`): vanno
  aggiornate insieme alla misura.

| Colpo | Forza sulla mano | Esito |
|---|---|---|
| 0,6 kg, 4 m/s | 202 N | nessuna lesione |
| 0,6 kg, 6 m/s | 404 N | placca volare IFP dell'indice; livido all'81% |
| 0,6 kg, 9 m/s | 1,9 kN | livido e frattura della falange prossimale dell'indice, placca volare, polpastrello |
| 1,5 kg, 4 m/s | 740 N | lividi su indice e medio, due placche volari, polpastrello del medio |
| 5 kg, 1 m/s | 1,5 kN | lividi su indice e medio, falange prossimale e placca volare del medio |
| 5 kg, 4 m/s | 3,4 kN | 12–13 lesioni, radio compreso (livido della falange media al limite) |
| 5 kg, 12 m/s (360 J) | 10,2 kN | 24 lesioni; nessun valore non finito |

- La faccia larga prende indice e medio insieme, e il medio, più alto, riceve spesso il colpo peggiore.

## Lividi nel punto colpito
- Per ogni falange prossimale e media e per i metacarpi si misura la sola forza del martello o del pallone (non del
  tavolo). Soglia 300 N: quella della contusione da schiacciamento del dito (Hohendorff 2012), già usata per i
  polpastrelli. Sui metacarpi è una **stima**: per il dorso della mano ho trovato solo soglie del dolore (DGUV FP430:
  250–320 N), non del livido. Desmoulin 2007 dà 3,2 J sugli arti, ma senza l'area di contatto.
- Il livido sta nel punto di contatto al picco del colpo, riportato sulla pelle: pieno entro 5 mm, sfumato fino a
  8 mm (l'emoglobina di una raccolta di 10 mm si allarga da 5 a 8 mm nelle prime ore, Stam 2010). Appare subito.
- Con la pelle nascosta si tinge tutta la capsula di quell'osso. Colore e bordi rivisti lo stesso giorno, vedi sotto.

## Carichi dell'ultimo colpo
- In cima alla scheda "Lesioni": descrizione del colpo, forza massima sulla mano e i cinque tessuti più vicini alla
  soglia, con la percentuale. La lista sotto tiene i massimi da "Guarisci" in poi.

## Cosa non è stato fatto
- Il colore del livido non cambia nel tempo, e un livido non ha effetti sul movimento.
- La caduta ha sempre l'avambraccio a 50°: per esplorare la direzione servirebbe un comando per l'inclinazione.
- Le forze dei colpi dipendono dalla rigidezza dei contatti (0,005 s), che non è tarata sulle mazze pesanti.

## Regressione
- Metà pagina eseguita in Chromium su Linux, prima e dopo la modifica: 71 controlli superati e nessun FAIL in entrambi i
  casi; caduta, martello da 0,6 kg e pallone danno le stesse lesioni. L'unico CHANGED è lo scenario nuovo
  `hammer5kg` (5 kg a 4 m/s), aggiunto a mano in `baseline.json`; gli altri valori di riferimento sono quelli di prima.
- Metà Python non ripetuta: il modello non è cambiato (20 controlli superati lo stesso giorno, prima della modifica).

# Colore della pelle: contatto, sangue e lividi (2026-12-25)

L'utente, con l'opacità della pelle al 100%: "le punte delle dita diventano subito bianche come toccano una superficie",
e in generale colori di pelle e lividi gestiti male. Riprodotto anche su `main`. Le cause erano tre, tutte nel disegno:
- il circuito ha un solo volume di sangue per zona, e la pelle prendeva quel colore su tutta la zona. Un polpastrello
  appoggiato (14–25% del sangue) diventava chiaro anche sul dorso, con un bordo netto verso la falange media;
- il colore "senza sangue" era quasi bianco (f2e4da). La pelle senza sangue resta giallastra, per melanina e derma;
- congestione, cianosi e lividi erano mescole verso viola accesi, e la contusione tingeva tutto il polpastrello.

**Ora** (`main.js`, più `freeVolume` in `blood.js`; circuito e fisica non cambiano):
- **Colore come assorbimento** (Beer–Lambert): colore a riposo × exp(−k (v − 1)), con v il sangue rispetto al riposo. k
  viene dalla differenza tra il tono a riposo (CIELAB 73,5; 17; 21) e lo stesso senza sangue (77,5; 8; 21). Il sangue
  che ristagna assorbe di più nel rosso e la pelle vira al grigio-malva.
- **Pallore solo dove si preme.** Una maschera per vertice segna l'area di contatto (la stessa usata per la pressione,
  Delhaye 2014). Il resto della zona tiene il volume che il letto avrebbe senza pressione, con la sua costante di
  tempo. Al rilascio la chiazza resta finché il letto non si è riempito.
- **Zone sfumate** su circa 5 mm invece di bordi netti.
- **Lividi** come sangue fuori dai vasi: assorbimento in più, rosso-violaceo (CIELAB 45; 24; 6), bordo irregolare.
  Premere non li sbianca. Anche la contusione del polpastrello sta nel punto di contatto.
- Con la pelle opaca i polpastrelli deformabili non si disegnano: schiacciati, uscivano dalla pelle come macchie di un
  altro colore.

**Stime:** il colore senza sangue, l'assorbimento in più del sangue venoso e il colore del livido. Per la mano non ho
trovato valori misurati; lo studio su 21 lividi del Tohoku J Exp Med 220:171 dà solo i tempi (minimo di luminosità del livido a circa 39 ore, giallo a
circa 5 giorni).

**Costo:** la sincronizzazione del disegno passa da 0,9 a 2,5 ms a fotogramma (Chromium nel cloud, senza scheda grafica).

**Non fatto:** l'unghia (sbianca in punta e arrossa al centro quando si preme, come negli studi di Mascaro sulle immagini dell'unghia), il colore del livido nel
tempo, il gonfiore. La regressione non controlla i colori: giudicati su immagini.

# Danni della martellata sulla pelle (2026-12-25)

L'utente: "come è possibile che la martellata non genera danni sulla pelle?". Era una lacuna: l'unico danno della pelle
era il livido a 300 N, e il colpo predefinito (0,6 kg a 4 m/s) dà circa 135 N al dito. Le ferite aperte da impatto non
esistevano: sanguinava solo "Taglia".

**Ora** la pelle sopra ogni osso colpito dal martello ha un danno a gradi, dalla forza massima (media su 4 ms):

| | arrossamento | livido | escoriazione | pelle spaccata |
|---|---|---|---|---|
| dito | 78 N | 141 N | 300 N | 500 N |
| dorso della mano | 140 N | 249 N | 500 N | 1000 N |

- **Dorso, livido 249 N**: 25° percentile su volontari, cubo da 14 mm (Behrens 2023, J Biomech 151:111517). Gli altri tre
  valori del dorso sono stime.
- **Dito, 78 N**: primo sanguinamento sottocutaneo in un dito a elementi finiti (Results in Engineering 2025,
  S2590123025013842; per gli autori è prudente). Lo stesso studio dà 285 N per la lacerazione.
- **Dito, 300 e 500 N**: dita di cadavere schiacciate da un finestrino (Hohendorff 2012): a 300 N 16 su 20 lesionate, due
  con lesione superficiale della pelle; a 500 N anche schiacciamenti aperti e fratture.
- **Dito, livido 141 N: stima.** È il 25° percentile di una log-logistica che vale 80% a 300 N, con la forma 3,29 misurata
  da Behrens con il cuneo. Con la forma del cubo (10,3) verrebbe circa 236 N.
- **Sanguinamento: stima.** La spaccatura apre una perdita sulla vena della zona, dimensionata a circa 2 ml/min a 8 mmHg.
  Nel modello parte da 2,7 ml/min dopo il colpo (picco breve più alto durante l'urto), poi cala con il coagulo; alzare
  la mano la riduce. "Guarisci" la chiude. Non è tagliata nessuna arteria.
- Le misure disegnate (spaccatura 14 x 3 mm, larghezza del livido) sono scelte grafiche.
- Il pallone non dà più lividi: le soglie valgono per facce dure e piccole, e un corpo convesso da 40 mm richiede circa
  2,5 volte la forza (Behrens 2023).

**Velocità predefinita del martello: da 4 a 5 m/s.** A 4 m/s il dito, non appoggiato, cede e riceve
132–143 N a seconda dello stato di partenza: proprio sulla soglia del livido, quasi sempre solo arrossamento. Le soglie non sono state adattate per far comparire il livido.

| martello | forza sull'indice | pelle |
|---|---|---|
| 0,6 kg a 2 m/s | 71 N | niente |
| 0,6 kg a 4 m/s | 132–143 N | arrossamento, al limite del livido |
| 0,6 kg a 5 m/s | 184 N | livido |
| 0,6 kg a 7 m/s | 349 N | livido ed escoriazione |
| 0,6 kg a 9 m/s | 872 N | spaccata, sanguina |

Con la pelle al 100% di opacità gli anelli arancioni delle placche volari rotte non si disegnano più; la lesione resta
nell'elenco. "Ultimo colpo" mostra al massimo due righe di pelle.

**Colpi ripetuti.** Dopo un colpo leggero, quello da 5 kg poteva ferire anche il pollice. La massa e la misura della testa
cambiavano solo al momento del colpo, quindi durante la preparazione sul tavolo c'era ancora il martello precedente. Ora
cambiano all'inizio: tre colpi da 5 kg, con colpi leggeri in mezzo, danno le stesse 12 lesioni.

**Non fatto:** il livido non cambia nel tempo e non gonfia; niente avulsioni né ematoma sotto l'unghia. Il martello dopo
l'urto è libero: come primo colpo a pagina appena aperta, quello da 5 kg può ancora rimbalzare sul pollice.

**Regressione** (metà pagina, Chromium su Linux), primo giro: 71 superati, nessun FAIL, 2 CHANGED spiegati. Il colpo da 0,6 kg a
4 m/s dava il livido al 101% della soglia, quindi un esito fragile: lo scenario `hammer` ora usa 3 m/s (100 N, nessuna
lesione). È nuovo `hammer9ms` (9 m/s, pelle spaccata). I valori di riferimento di questi due sono aggiornati a mano,
e la metà pagina è stata ripetuta per intero sulla versione finale: 73 superati, nessun FAIL. Metà Python non ripetuta: il modello non è cambiato.

# Limiti di deviazione del polso (2026-12-25)

Errore trovato lavorando alle mani che suonano il pianoforte: MyoHand lascia piegare il polso 25° verso il pollice e 10°
verso il mignolo. In una persona è il contrario: 20° radiali e 30° ulnari (valori normali AAOS, di riferimento e non
medie di popolazione).

**Verificato sul modello.** Il positivo è verso il pollice: a +10° la nocca del medio va di 12 mm verso l'indice, a −10°
di 13 mm verso il mignolo. I muscoli concordano: accorciandosi ECRL (radiale, braccio 24 mm) porta il polso verso +, ECU
(ulnare, 28 mm) verso −. È sbagliato solo il limite, non l'asse. L'origine (un segno scambiato nella conversione da
MoBL-ARMS) è un'ipotesi.

**Correzione** (`tools/compose_hand.py`, `WRIST_DEV_RANGE`): da −10/+25° a −30/+20°. Prima della modifica lo script
rigenera il modello identico, quindi le differenze vengono solo da qui: il limite e il `lengthrange` di 15 muscoli (i 14
estrinseci delle dita e APL, calcolati su una griglia che comprende il polso), quasi tutti sotto 1,5 mm; di più EDM
(−5,5), EDC5 (−4,0), EDC4 (−3,1) e APL (+7,2 mm sul massimo). Modello precedente: `build/myohand_r.deviation_v1.xml`.

**Prova** (pagina, 2,5 s per posa, tenuta dai muscoli):

| obiettivo | raggiunto |
|---|---|
| −30° | −30,0° |
| −28° | −28,7° (oscilla di 1°) |
| −15° | −15,1° |
| +15° | 14,9° |
| +20° | 20,0° |
| −28° con flessione 30° | −27/−28°, flessione 26,7° |
| ±, con estensione 30° | entro 1° |

Con il polso flesso di 30° le dita e il pollice sbagliano di più (fino a 16–30°), ma succedeva già prima: +18° e 30° di
flessione davano 42° di errore al pollice nel modello vecchio, 28–30° ora.

**Non cambiato:** il `lengthrange` di ECU, ECRL e degli altri muscoli del polso viene da MyoSim. Ai nuovi estremi ECU ed
ECRL ne escono di pochi mm, ma tutti i muscoli restano tra 0,6 e 1,3 della lunghezza ottimale (forza presente), quindi
non l'ho allargato. La webcam (`twin.js`) legge i limiti dal modello; nessun gesto usa la deviazione. La flessione resta
±45°, più stretta di quella reale (70–80°).

**Regressione completa** (Windows): 92 superati, 3 CHANGED, nessun FAIL. Le tre righe sono l'effetto atteso di 20° in più
verso il mignolo, su muscoli che tengono le lunghezze di MyoSim:

| muscolo | lunghezza normalizzata prima | ora |
|---|---|---|
| ECRL | 0,788–1,118 | 0,795–1,190 |
| ECU | 0,762–1,040 | 0,670–1,018 |
| EPB | 0,776–1,045 | 0,790–1,107 |

ECU è il più toccato: nelle pose estreme combinate (verso il mignolo e in estensione) la sua forza attiva scende a circa
un quarto del massimo; la soglia di FAIL è 0,65. I tre valori di riferimento sono aggiornati a mano in `baseline.json`. Il
manubrio si solleva ancora fino a 3 kg; con 1 kg sale 16,5 cm invece di 17,3.

# Mani al pianoforte: studio di fattibilità (2026-12-25)

Domanda dell'utente: due mani che suonano spartiti su una tastiera fisica, con il suono che nasce dalla fisica. Prova sul
ramo `claude/project-thread-mu6kxm`, in `public/piano/` (pagina `/piano/`), senza toccare la pagina principale né
`myohand_r.xml`: per questo la regressione non è stata rilanciata.

- **Lavori esistenti.** RoboPianist (Zakka 2023, arXiv 2304.04150): mani robotiche in MuJoCo, F1 medio 0,79, un
  addestramento per brano. MUSIC (aprile 2026, arXiv 2604.23886): due mani a muscoli derivate da MyoHand, F1 medio 0,94
  su 15 brani, circa una settimana di GPU, suono solo acceso/spento; gli autori lasciano al futuro suono realistico e
  dinamica. Lo spazio libero è lì.
- **Modello** (`tools/compose_piano.py`, solo libreria standard → `duo.xml`, `keys.json`): 88 tasti a cerniera e due mani.
  La sinistra è la destra a specchio (lunghezze dei tendini uguali entro 0,014 mm dopo 1 s). Il braccio è un carrello su
  tre guide: spalla e gomito non ci sono. I polpastrelli deformabili sono ellissoidi rigidi con contatto morbido. Il
  tendine terminale che si allenta (`applySlack`) non è riportato.
- **Tasto e martelletto** (`action.js`). Corsa 10 mm, peso 52 g giù e 40 g su, attrito 6 g (US 8,865,989 B2). Il
  martelletto va a 5 volte la velocità del tasto (Askenfelt e Jansson, KTH) e vola libero dallo scappamento: un tasto
  premuto troppo piano non suona. **Stime:** massa vista al tasto 0,20 kg, bilico a 230 mm, corsa del martelletto 47 mm,
  scappamento a 1,5 mm.
- **Suono** (`sound.js`, nessun campione). Modi di una corda rigida con perdite (parametri Do2, Do4, Do7 di Bensa 2003,
  tab. I) colpita da un feltro non lineare (Bank 2003, tab. 1). Verifiche: altezza esatta (Do7 −0,3 %), contatto al Do4
  1,9–2,5 ms (circa 2 ms secondo KTH), suono più brillante se più forte. **Stime:** tensione 700 N, punto di battuta 0,12,
  smorzatore, tavola armonica. Mancano corde triple, risonanza per simpatia e pedale.
- **Controllo** (`player.js`). Spartito → percorso dei polpastrelli → cinematica inversa → coppie → attivazioni (lo stesso
  QP esatto). Dopo ogni esecuzione si correggono anticipo e velocità di ogni nota. Nessuna rete neurale.
- **Cosa ha contato.** Tenere conto del punto più basso del dito, non del centro del polpastrello; lasciare i tasti prima
  di spostare il braccio; una molla sul polpastrello al posto di quella rigida sui giunti, che saturava i muscoli
  (F1 0,81 → 0,96 sulle prime 34 note).

| Prova (`tests/piano_probe.mjs`) | Note giuste | Di troppo | Tempo (rms) | Intensità (rms) |
|---|---|---|---|---|
| Inno alla gioia, due mani, 78 note (terza esecuzione) | 78 | 2 | 20 ms | 1,8 dB |
| Cinque dita a due mani, 4 note/s (prima esecuzione) | 50 su 50 | 0 | 35 ms | 2,9 dB |
| Cinque dita a due mani, 8 note/s (prima esecuzione) | 48 su 50 | 0 | 31 ms | 4,0 dB |
| Per Elisa, inizio, 26 note a 4 al secondo (migliore di 5) | 23 | 17 | 43 ms | 4,4 dB |

- **Dinamica.** Martelletto da 0,4 a 2,3 m/s; il fortissimo umano arriva a 4–5 m/s. Il dito parte appoggiato al tasto e
  braccio e polso non danno slancio.
- **Le correzioni non convergono sempre:** migliorano il tempo, ma una nota può perdersi o aggiungersi da una esecuzione
  all'altra. Si tiene la migliore.
- **Limiti.** Per Elisa non è suonata bene: tasti neri, salti e diteggiatura passano da un percorso troppo semplice. Il
  mignolo apre solo 15°. Niente passaggio del pollice, diteggiatura a mano, niente MIDI.
- **Costo.** Circa 1× il tempo reale in Node nel cloud: la pagina calcola prima il brano, poi lo suona.

## Tasti neri e salti (2026-12-25, l'utente: "ok")

Prova: l'inizio di Per Elisa. Per le note di troppo si è guardato quale dito toccava il tasto: quasi sempre il pollice o il
mignolo appoggiato sul bordo (il polpastrello è largo 14 mm su un tasto di 22,5: bastano 4 mm di errore), con il braccio
in ritardo perché inseguiva ogni nota.

- **Braccio:** percorso più corto entro lo spazio che le dita coprono di lato (`ROOM`, stima: 3–12 mm), non più un
  punto esatto per nota; si alza sui salti; con poco tempo arriva durante il colpo, altrimenti prima.
- **Dita:** a riposo più alte, sopra i tasti neri se ne hanno uno sotto; lasciano prima il tasto se il successivo è un altro.
- **Studio (`learn`):** si corregge anche il punto di appoggio, e una nota vicina suonata per errore lo allontana. Prima le
  correzioni a volte peggioravano con le ripetizioni (Inno: 63 note su 78 alla sesta). Ora ogni nota tiene il suo risultato
  migliore; se una modifica peggiora si torna indietro con un passo dimezzato.
- **Diteggiatura:** corretti tre gruppi di Per Elisa (in uno, due note diverse di fila con lo stesso dito).

| Prova | Prima | Ora |
|---|---|---|
| Per Elisa, 26 note a 4 al secondo | 23 giuste, 17 di troppo (F1 0,70) | 25 giuste, 4 di troppo (F1 0,91), migliore di 9 esecuzioni |
| Inno alla gioia, 78 note | 78 giuste, 2 di troppo | 78 giuste, 0 di troppo, 17 ms, 2,4 dB (terza esecuzione) |
| Cinque dita, 8 note/s | 48 su 50 | 50 su 50, 10 ms (seconda esecuzione) |

- **Ripetibilità** (correzioni salvate, anticipi variati a caso di ±1 ms): Inno 78 + 0 in 6 prove su 6; Per Elisa 24–25
  giuste e 3–5 di troppo in 10 prove. La pagina dà gli stessi risultati di Node.
- **Cosa resta.** Il salto della sinistra Mi2–Mi3–Sol#3 (circa 107 mm di braccio in 0,25 s): il Sol#3 manca e il Mi3
  arriva 111 ms tardi. A 42 battute invece di 60 il risultato è lo stesso (F1 0,91): il limite è il gesto, non solo la
  velocità. Mancano rotazione dell'avambraccio, apertura vera del mignolo e pedale.
- La dinamica non cambia: massimo 2,3 m/s al martelletto.

## Il braccio (2026-12-25, l'utente: "se il limite è la mancanza delle altre parti del braccio procedi")

**Prima la verifica.** Con il carrello di prima, un braccio ideale (6–30 volte più rigido) non migliora Per Elisa: il
Sol#3 mancante era un errore del percorso, che non portava la mano abbastanza avanti per un pollice sui tasti neri
(corretto: 26 su 26, sempre con 4 tasti di troppo). Il fortissimo invece dipende dal braccio: con un colpo di 12 mm verso il
basso il martelletto passa da 2,3 a 2,8 m/s con il carrello morbido e a 4,5 con uno rigido.

- **Modello** (`tools/compose_piano.py`; il carrello è in `build/piano_duo.carriage_v1.xml`). Omero di MyoHand appeso a una
  spalla fissa: tre cerniere, più il gomito; la rotazione dell'avambraccio e il polso sono quelli di MyoHand, mossi dai
  suoi muscoli. Spalla e gomito sono motori limitati alla forza umana (Saul et al. 2015, tab. 2: gomito 57,0/40,4 N·m,
  spalla in abduzione 45,4) con 25 ms di ritardo. **Stime:** forza nelle altre direzioni della spalla, ritardo, spalle a
  19 cm dal centro, gomito che verso l'interno si ferma a 14° (c'è il busto).
- **Posto a sedere:** il busto si centra sulle due mani, brano per brano (`seat`). Con il busto fermo a metà tastiera il
  gomito destro finiva 12 cm dentro il petto.
- **Deviazione del polso, da verificare anche nella mano principale.** MyoHand concede 25° verso il pollice e 10° verso il
  mignolo; in una persona è il contrario (circa 20° e 30°, valori clinici AAOS). Misurato: +0,17 rad sposta il dito medio
  verso il pollice. Corretto solo nel modello del pianoforte; `myohand_r.xml` non è toccato.
- **Controllo** (`player.js`). Sette giunti (spalla 3, gomito, rotazione, polso 2) portano il palmo dove serve con
  l'assetto di prima (minimi quadrati smorzati). I motori ricevono la dinamica inversa, il peso sui tasti e un termine
  integrale lento: senza, il palmo restava 5 mm alto e il mignolo non arrivava al suo tasto (19 → 0–3 di troppo nell'Inno).
- **Fortissimo** (`strokeAt`): sopra 1 m/s il braccio si alza e cade con il colpo, fino a 6 mm; torna su in 0,4 s (con
  0,18 il tasto risuonava).

| Prova (`tests/piano_probe.mjs`) | Carrello | Braccio |
|---|---|---|
| Inno alla gioia, 78 note | 78, 0 di troppo, 17 ms, 2,4 dB | 78, 0 di troppo, 16 ms, 2,6 dB (seconda esecuzione) |
| Cinque dita, 8 note/s | 50 su 50, 10 ms | 50 su 50, 13 ms (seconda esecuzione) |
| Cinque dita, 4 note/s | 50 su 50 | 50 su 50, 7 ms (terza esecuzione) |
| Per Elisa, 26 note | 25, 4 di troppo (F1 0,91); con il percorso corretto 26 e 4 | 25, 5 di troppo (F1 0,89), migliore di 8 |
| Martelletto, chiesti 4 m/s | 2,3 m/s | 4,2 m/s, nessun tasto di troppo |

- **Ripetibilità** (±1 ms a caso): Per Elisa 24–25 giuste e 5–6 di troppo in 5 prove; Inno 78 giuste e 1–3 di troppo in 3
  prove (con il carrello 0: il braccio vero è un po' meno preciso). Le correzioni si salvano ora a precisione piena:
  arrotondate a 1e-8 davano una nota diversa in Per Elisa.
- **Cosa non è fatto.** Muscoli di spalla e gomito; i muscoli dell'avambraccio che partono dall'omero restano fissati
  all'avambraccio; scapola e busto fermi; pianissimo sotto 0,8 m/s impreciso (chiesti 0,4). La regressione della pagina
  principale non è stata eseguita: nessun suo file è cambiato.

## Per Elisa senza errori (2026-12-25, l'utente: "perché sbaglia le note?")

Per ogni nota sbagliata si è guardato quale dito toccava il tasto e dove volevano andare dito e braccio. Cause trovate:

- **Braccio in ritardo di 7–16 mm nei salti**, poi oltre il bersaglio: il controllo inseguiva il percorso senza anticiparne
  l'accelerazione. Ora la include (`ff`, `ffa`) e tiene conto del ritardo dei motori (`kta`, `lead`). Errore laterale del palmo
  in Per Elisa: rms da 1,3 a 0,6 mm, massimo da 8,3 a 2,8 mm (senza anticipo 2,4 e 13,8).
- **Dita puntate sul tasto prima che il braccio arrivasse:** si stiravano fuori portata e poi frustavano indietro sul tasto
  vicino. Ora aspettano entro l'apertura della mano (`REACH`, da una prova statica: pollice–mignolo circa 10 cm, meno di
  un'ottava). La nota successiva è sempre ammessa; senza questa eccezione l'Inno perdeva note.
- **Dita appena rilasciate che ricadevano:** il calcolo le voleva subito indietro e arricciate, e i flessori le riportavano giù.
  Ora salgono nella loro forma naturale (`lax`, `keep`). Il braccio parte 30 ms dopo il rilascio (`free`): l'estensore del
  mignolo impiega circa 100 ms a sollevarlo.
- **Muscoli comandati senza contare il loro ritardo** (circa 10 ms per attivarsi, 40 per spegnersi): `mlead`.
- **Rimbalzo dopo il fortissimo:** dito fermo più a lungo (`firm`) e caduta del braccio da 6 a 3 mm.

**Studio** (`tests/piano_practice.mjs`). Le correzioni nota per nota si fermavano a 2–5 tasti di troppo. Ora un tasto sbagliato
cambia una nota del dito che l'ha toccato (posizione, anticipo, rilascio, altezza, posto del braccio) e la modifica resta
solo se migliora la media di sei esecuzioni, cinque con gli attacchi spostati a caso di ±1 ms. Con tre sole esecuzioni
premiava la fortuna: 0 errori nello studio, 1–3 con disturbi nuovi. Per Elisa: circa 380 prove, 20 minuti con 4 processi.
Due pollici (La di Per Elisa, ultimo Do dell'Inno) toccavano sempre due tasti: posto del braccio (circa 15 mm) trovato con
una griglia a mano, scelto dentro una zona di valori vicini tutti senza errori.

| Prova | Prima | Ora |
|---|---|---|
| Per Elisa, 26 note | 25 giuste, 5 di troppo | 26 giuste, 0 di troppo, 15 ms, 2,0 dB |
| Per Elisa, ±1 ms mai visti in studio | 24–25 giuste, 5–6 di troppo (5 prove) | 13 perfette su 20; le altre 7 con un solo errore |
| Inno alla gioia, 78 note | 78, 0 di troppo | 78, 0 di troppo |
| Inno, ±1 ms | 78 giuste, 1–3 di troppo (3 prove) | 5 perfette su 9; 3 con una nota mancante, 1 con 2 di troppo |
| Cinque dita, 8 note/s | 50 su 50, 13 ms | 50 su 50, 25 ms (terza esecuzione) |
| Cinque dita, 4 note/s | 50 su 50, 7 ms | 50 su 50, 12 ms (prima esecuzione) |
| Martelletto, chiesti 4 m/s | 4,2 m/s | 3,7 m/s, 0 di troppo nella seconda esecuzione, 2 dalla quarta |

- **Peggiorati:** tempo degli esercizi a cinque dita e massimo del fortissimo.
- **Limite:** le correzioni valgono per questi due brani. Un brano nuovo va studiato da capo; un controllo che generalizza
  richiede apprendimento vero e proprio. Apertura della mano sotto l'ottava, niente passaggio del pollice, niente pedale.
- La correzione della deviazione del polso arriva ora da `myohand_r.xml` (unione con main): tolta da `compose_piano.py`.

## Pianoforte: applicazione dal vivo (2026-12-25, l'utente: prima l'app, poi il corso)

`/piano/` ora fa scegliere un brano o aprire un file MIDI, lo fa studiare alle mani e lo suona mentre lo calcola.

- **MIDI** (`midi.js`): formati 0 e 1, cambi di tempo, batteria esclusa. Provato con file scritti apposta (una e due tracce)
  e con BWV 846 dal progetto Tonejs/Midi: 6 tracce, 1269 note tenute, 13 tolte.
- **Mani e dita** (`arrange.js`). Due tracce: una per mano; altrimenti la divisione costa meno movimento possibile (sul solo
  elenco delle note ritrova la mano giusta in 78 note su 78 dell'Inno, 25 su 26 di Per Elisa). Le dita si scelgono con una ricerca
  a fascio: apertura misurata delle dita (`REACH`), tempo di spostamento del braccio, dito ancora occupato, pollice sui neri. I
  pesi sono STIME nostre. Nell'Inno coincide con la diteggiatura a mano in 69 note su 78, in Per Elisa in 13 su 26, dove però
  a prima vista va meglio: 26 giuste e 6 di troppo contro 25 e 7. Accordi oltre la sesta: restano la nota estrema e
  quelle a portata, le altre si tolgono e la pagina lo dice. Intensità minima 0,8 m/s (sotto, il colpo è inaffidabile).
- **Studio** (`study.js`). Il brano è diviso in passaggi di circa 1 s per mano; ogni esecuzione prova una modifica diversa in
  tutti i passaggi sbagliati insieme, si tengono le migliori di ciascuno, si risuona 4 volte con ±1 ms e restano solo quelle
  che migliorano la media. Prima si provava una modifica per volta su tutto il brano (380 prove di 6 esecuzioni per 26
  note): `tests/piano_practice.mjs` è sostituito da `tests/piano_study.mjs`, che usa lo stesso codice della pagina.
- **Dal vivo** (`worker.js`, `stage.js`). La fisica gira in un processo a parte; il suono parte quando, alla velocità appena
  misurata, il calcolo resterà avanti fino alla fine, e se non basta immagine e suono aspettano insieme. Nel cloud, con
  disegno senza scheda grafica: velocità 0,8–1,0 del reale, attesa 5–10 s, nessuna interruzione.
- **Voto:** 10 meno gli errori (metà note sbagliate = 0) e fino a mezzo punto ciascuno per tempo e intensità. È nostro.

| Brano mai visto (4 processi) | A prima vista | Dopo lo studio | Otto prove con ±1 ms nuovi |
|---|---|---|---|
| Petzold, Minuetto in sol, 101 note | 100 giuste, 10 di troppo | 101 giuste, 1 di troppo, 15 ms (8 min) | 0 perfette; in media 0,6 mancanti e 2,5 di troppo |
| Bach, Preludio in do (inizio), 66 note | 65 giuste, 5 di troppo | 66 giuste, 2 di troppo, 16 ms (6 min) | 1 perfetta; in media 0,1 mancanti e 1,4 di troppo |

- **Limiti.** Lo studio vale per quel brano a quella velocità e durata, e si salva solo nel browser. Quasi mai arriva a zero errori:
  1–3 per esecuzione resistono. Niente ottave, pedale o passaggio del pollice; oltre circa 8 attacchi al secondo per mano la
  pagina rallenta il file. Le trascrizioni di Petzold e Bach sono scritte a memoria, da confrontare con un'edizione.
  Regressione della pagina principale non eseguita: nessun suo file è cambiato.

## Corso di pianoforte e teoria (2026-12-25, l'utente: "training su esercizi musicali e teoria per renderlo più bravo")

- **Esercizi** (`exercises.js`): generati da un numero, senza limite: cinque dita, scale, accordi spezzati, cadenze, terze, note
  ribattute, salti, trilli, melodie accompagnate; 12 tonalità maggiori e minori, 1,8–5,8 attacchi al secondo, una o due mani.
- **Rete** (`course.js`, `tools/piano_course.mjs`): 39 numeri per nota (dito, tasto, posto nella mano, note prima e dopo), 32 nodi, 8
  uscite = le stesse correzioni dello studio. Ritmo, intensità e punto d'arrivo si imparano dall'errore misurato; il resto suonando ogni
  esercizio due volte con la stessa modifica casuale in più e in meno (Salimans et al. 2017, arXiv 1703.03864).
- **Primo corso (460 esercizi): ritmo e intensità migliori su musica mai vista, tasti sbagliati no.** Cercando perché:
  1. **Il pollice premeva due tasti.** Sta di traverso: con il tasto a meno di circa 52 mm dal centro della mano il suo fianco preme
     anche il bianco vicino. La prova di portata di prima non guardava i vicini. Rifatta ogni 6 mm, 5 tipi di tasto, 5 dita: finestre
     pulite in `HANDS[2]` (pollice sui bianchi 58–70 mm, prima 20–54), un po' più strette del misurato perché in movimento la mano arriva
     con qualche mm di errore. Il braccio si sposta di più (`smooth` 3, `early` 0).
  2. **Il braccio non arrivava** oltre circa 155 mm verso l'altro lato e 315 mm in fuori dalla spalla: ora il busto si
     inclina piano (`lean`), solo quando serve.
  3. **Errore nel corso:** le correzioni laterali non erano specchiate tra destra e sinistra e si annullavano.
- **Teoria** (`interpret.js`): tonalità (profili di Krumhansl e Kessler 1982, meno il tempo sulle note estranee; giusta in 232
  esercizi su 300, dichiarata solo se concorda con l'ultima nota del basso: 81 giuste su 92; l'Inno, in do, verrebbe letto in sol e resta
  senza), battute dal file, frasi di quattro battute, melodia = nota più alta. Regole del tipo KTH (Friberg, Bresin e Sundberg 2006): arco di frase, accento sul primo tempo, acuto più forte,
  rallentando finale. Grandezze STIMATE; la melodia supera il resto quanto misurato da Goebl 2001 (martelletto 1,28 contro 1,01 m/s). Si applica
  solo ai file con tutte le note uguali.
- **App:** lo studio si ritrova da solo (prima, riscegliendo il brano, durata e velocità tornavano a «tutto» e 100 % e lo studio di 20 s
  sembrava perso) e vale anche dentro il brano intero. Gli studi vecchi si suonano con le misure di allora (`HANDS[1]`): Per Elisa 26 su 26 e
  15,4 ms, come prima.

**Esame** a prima vista, 3 esecuzioni per brano (due con ±1 ms); errori = note mancanti + di troppo ogni 100 note.

| Brano mai studiato | Prima | Mano corretta | Mano corretta e corso (nell'app) | Corso con tutte le correzioni |
|---|---|---|---|---|
| Inno alla gioia | 3,8 | 0,0 | 0,4 | 9,8 |
| Per Elisa | 34,6 | 33,3 | 12,8 | 24,4 |
| Minuetto di Petzold | 12,2 | 8,3 | 6,9 | 10,9 |
| Preludio in do, inizio | 8,1 | 15,7 | 17,2 | 15,2 |
| BWV 846 da file, primi 20 s | 43,9 | 14,9 | 18,5 | 23,8 |
| Fuga BWV 846, primi 20 s | 19,7 | 12,5 | 16,2 | 17,7 |
| **Tutti** | **19,8** | **11,6** | **12,2** | **16,3** |
| Scarto di tempo / intensità | 28 ms / 4,3 dB | 26 ms / 4,6 dB | 20 ms / 2,7 dB | 21 ms / 2,9 dB |

- **Il corso ha insegnato ritmo e intensità, non a evitare i tasti sbagliati.** Quasi tutto il guadagno sugli errori viene dalle misure della mano. Con
  le altre sei correzioni (posizione, braccio, dita) la rete peggiora: 716 esercizi, circa 25.000 note, non bastano per un effetto così
  rumoroso. Nell'app (`course.json`) c'è la rete con le sole uscite di ritmo e intensità, dopo i primi 160 esercizi: con altri 716 non
  migliora (12,2 in entrambi i casi).
- **Attenzione:** le misure e i tempi della mano sono stati scelti guardando anche i primi cinque brani; solo la fuga non è mai stata
  guardata prima dell'esame. Il Preludio è peggiorato: il pollice della destra deve spostarsi di più a ogni gruppo.
- **Prossimo tentativo sensato:** far imparare alla rete dalle correzioni riuscite dello studio (che i tasti sbagliati li toglie) invece che da
  modifiche a caso; oppure molta più simulazione. Passaggio del pollice, ottave e pedale mancano ancora.
- Regressione della pagina principale non eseguita: nessun suo file è cambiato.

**Dopo lo studio la mano corretta non sbaglia meno.** 12 esecuzioni con gli stessi spostamenti di ±1 ms; mancanti + di troppo per esecuzione:

| Brano | Misure di prima | Misure nuove e corso | Nell'app |
|---|---|---|---|
| Inno alla gioia, 78 note | 0,08 + 0,67; 18 ms, 3,6 dB | 0,00 + 0,25; 15 ms, 2,5 dB | nuovo |
| Per Elisa, 26 note | 0,00 + 0,33; 16 ms, 2,1 dB | 0,17 + 1,00; 10 ms, 1,9 dB | di prima |
| Minuetto, 101 note | 0,75 + 2,42; 16 ms, 3,5 dB | 1,67 + 2,75; 14 ms, 2,3 dB | nuovo (ha il fraseggio) |
| Preludio in do, 66 note | 0,00 + 1,25; 16 ms, 3,2 dB | 0,33 + 3,08; 10 ms, 2,7 dB | di prima |
| BWV 846 da file, 20 s al 70 %, 101 note, 240 s di studio da zero | 0,00 + 6,58; 17 ms, 3,5 dB | 1,92 + 4,83; 12 ms, 2,0 dB | nuovo |

I tempi di studio dei primi quattro non sono identici (Per Elisa e Inno di prima avevano uno studio diverso, con molte più prove); nell'ultimo sì, ma è
un solo brano e un solo tentativo. Quindi: a prima vista meno errori, dopo lo studio stessi errori con ritmo e intensità migliori. I brani
pronti possono usare le une o le altre misure (`practice.json`, `id` con o senza `-2`); la pagina sceglie da sola.

## Imparare dalle correzioni: il pollice coricato (2026-12-25, l'utente: "procedi")

L'idea era insegnare alla rete le correzioni riuscite dello studio. `node tools/piano_course.mjs gather` suona ogni esercizio 4–5 volte con
correzioni casuali e scrive tutto; `python tools/piano_learn.py` impara da lì.

- **Schema trovato: il pollice.** Nei primi 48 esercizi (238 esecuzioni) il pollice sui tasti bianchi aveva 40 note di troppo ogni 100, più di
  metà del totale, e nessuna correzione di pochi millimetri cambiava molto. Causa, dai contatti: l'ultima falange stava a circa 45° di
  traverso e il polpastrello (ellissoide di 34 × 14 mm) copre allora 25 mm, più di un tasto (23,5). Ruotare tutto il polso peggiora.
- **Correzione (`HANDS[3]`):** la falange si orienta lungo il tasto (`along`, nel grado di libertà che la posizione della punta lascia al
  pollice); giunti del pollice 3 volte più rigidi e forza laterale 5 volte (`firmT`, `sideT`), sempre prodotte dai muscoli entro
  0–1; con la mano avanti per un tasto nero il pollice suona il bianco più in dentro (`deep`, prima atterrava 30–40 mm oltre il punto
  voluto); su un tasto nero il braccio avanza 2 cm in più (`inT`, prima il pollice restava corto di 25–30 mm). Valori trovati provando su esercizi
  diversi da quelli d'esame: STIME. Pollice sui bianchi: da 40,1 a 4,7 note di troppo ogni 100 note.
- **La rete non impara a evitare i tasti sbagliati, e ora si sa perché.** Su 32 esercizi tenuti da parte la situazione della nota spiega il 19 % della
  varianza degli errori; aggiungendo le correzioni della nota e delle vicine non si spiega niente di più (0,1778 contro 0,1762). Quello
  che lo studio trova vale per quel passaggio, non per il successivo. Le cause ripetute vanno cercate nella posa della mano.
- **Ritmo e intensità** riallenati sulla mano nuova dai valori misurati (162 esercizi, 19.161 note): 14 secondi di calcolo.

**Esame** a prima vista, 6 esecuzioni per brano con gli stessi ±1 ms; errori ogni 100 note. Tre esecuzioni non bastavano: la stessa fuga va da 8 a 32
errori da una volta all'altra.

| Brano | Versione 8d245aa | Pollice raddrizzato |
|---|---|---|
| Inno alla gioia | 2,6 | 0,0 |
| Per Elisa | 10,3 | 5,8 |
| Minuetto di Petzold | 6,3 | 7,6 |
| Preludio in do, inizio | 18,2 | 7,3 |
| BWV 846 da file, 0–20 s | 19,3 | 12,2 |
| BWV 846, 60–80 s (mai usato prima) | 12,3 | 8,3 |
| Fuga BWV 846, 111–131 s | 17,5 | 15,4 |
| Fuga BWV 846, 160–180 s (mai usato prima) | 41,7 | 24,9 |
| **Tutti (733 note)** | **18,5** | **12,1** |

- **Dove sbaglia ancora** (esercizi): accordi e terze, 15–30 note di troppo ogni 100 anche lenti: a mano aperta indice e mignolo sono al limite di
  abduzione del modello (±0,26 rad) e atterrano 6–13 mm verso il pollice. Poi i passaggi veloci del quarto dito e le scale, dove manca il
  passaggio del pollice.
- La pagina suona ancora gli studi fatti con `HANDS[1]` e `HANDS[2]`. Regressione della pagina principale non eseguita: nessun suo file è cambiato.

## Sessanta brani: perché lo studio migliora (2026-12-25, l'utente: "falli studiare e impara dallo studio … quale è il pattern di miglioramento")

75 file MIDI di brani per pianoforte (non nel repo): 60 da studiare, 15 messi da parte per l'esame prima di cominciare. Dei brani si
usano i primi 8 secondi, rallentati dove servono più di 8 attacchi al secondo in una mano. `node tools/piano_course.mjs practise <cartella>` li studia e
scrive ogni esecuzione. I numeri sono errori (note mancate + note di troppo) ogni 100 note, a prima vista.

**Gli schemi.** Le correzioni che lo studio trova valgono per quel passaggio (sezione precedente); quello che si ripete è la posa della mano:

1. **Pollice di traverso** (`HANDS[3]`, sezione precedente).
2. **Tasti bianchi e neri insieme.** Con note dello stesso colore gli errori erano pochi, con colori misti 40–170 ogni 100 note: la mano avanzava
   per suonare il nero a metà tasto e le dita sui bianchi finivano fra i neri. Ora, se la stessa mano ha un bianco e un nero entro 0,35 s, il nero si suona vicino
   al bordo (`front`) e il bianco un po' più in dentro (`deepF`). Sui 18 brani peggiori: da 44,7 a 33,8.
3. **Dita in ritardo sul braccio.** Durante uno spostamento il dito puntava già al tasto lontano, arrivava al limite di abduzione dalla
   parte sbagliata e atterrava 10–20 mm di lato. Ora in volo prende nella mano il posto che avrà all'arrivo, fino a 30 ms prima del tasto (`shape`).
   Stessi 18 brani: da 33,8 a 26,0.
4. **Velocità.** Gli intervalli sotto 0,15 s sono il 16 % delle note e il 34 % degli errori, e lo studio li toglie meno degli altri (39,7 → 33,5; oltre 0,4 s: 10,5 → 6,6).
   Le stesse 707 note dei 18 brani peggiori: al massimo 8 attacchi al secondo in una mano 23,5; 6 al secondo 22,8; 4 al secondo 14,9. Non corretto: è un
   limite di queste mani, e la pagina lo dice già sopra gli 8 al secondo.

**Che cosa dice la didattica** (l'utente: "studiare anche insegnamenti di pianoforte su come va tenuta la mano"). Indicazioni provate una alla volta
sui 18 brani peggiori (707 note, di partenza 26,0), con valori STIMATI:

| Indicazione | Fonte | Risultato |
|---|---|---|
| Dita più alte nei passaggi veloci | Dalla Bella e Palmer 2011, PLoS ONE 6(6) e20518: l'alzata cresce con il tempo | +6 mm: 23,5; +12 mm: 24,6. Tenuta (`quick`, 6 mm) |
| Polso che si allinea al dito che suona | Chang, *Fundamentals of Piano Practice*, III.4 | ±0,1 rad: 36,6 e 46,8. Scartata |
| Avambraccio che ruota verso il dito | Chang, III.4 | 0,1 rad: 34,2; nel verso opposto 25,0, nel rumore. Scartata |
| Dita distese sui tasti neri | Chang, III.4 | un po': 26,0; molto: 32,8. Scartata |
| Palmo inclinato in su o in giù (polso basso o alto) | i maestri in Brower, *Piano Mastery* (1915), non concordano | ±0,08 rad: 27,6 e 29,1. Scartata |
| Mano più alta sui tasti neri | prova nostra | +6 mm: 31,8; −4 mm: 25,5, ma sui 60 brani peggiora. Scartata |

Lo scarto non vuol dire che i maestri abbiano torto: qui il polso gira in 80 ms insieme al braccio e le dita devono compensare. Un gesto più lento e
preparato non è stato provato.

**Tutti i 60 brani** (2.849 note, una esecuzione): da 25,0 a 18,3 con gli schemi 2 e 3, a 17,4 con le dita più alte: quest'ultimo guadagno è
piccolo, vicino al caso. **Lo studio** (due giri per brano, prima di `quick`) porta la media delle prime esecuzioni da 18,5 a 14,2.

**Esame** sui 15 brani tenuti da parte, 6 esecuzioni ciascuno, a prima vista:

| Brano | Note | Pollice raddrizzato (5ca7a72) | Mani nuove (`HANDS[4]`) |
|---|---|---|---|
| Träumerei | 30 | 113,3 | 102,2 |
| Schubert, Improvviso op. 90 n. 4 | 76 | 93,2 | 83,6 |
| Schubert, Marcia militare | 125 | 83,7 | 72,4 |
| Rachmaninov, Preludio in do diesis minore | 18 | 62,0 | 28,7 |
| Debussy, Arabesque n. 2 | 69 | 39,9 | 50,0 |
| Chopin, Notturno op. 27 n. 2 | 31 | 37,1 | 8,1 |
| Pineapple Rag | 82 | 31,7 | 20,3 |
| Chopin, Preludio n. 6 | 31 | 24,7 | 3,2 |
| Sonata Patetica, primo tempo | 42 | 22,6 | 15,9 |
| Burgmüller, Candeur | 52 | 15,1 | 8,7 |
| Fantaisie-Impromptu | 26 | 12,2 | 5,1 |
| Sonata facile, terzo tempo | 77 | 8,2 | 8,9 |
| Gnossienne n. 3 | 26 | 5,1 | 7,7 |
| Sul bel Danubio blu | 33 | 0,5 | 0,5 |
| Minuetto in sol | 31 | 0,0 | 0,0 |
| **Tutti (749 note × 6)** | **749** | **42,9** | **35,5** |
| Media dei brani | | 36,6 | 27,7 |

Dieci brani migliorano, tre peggiorano, due sono uguali. Tre brani fanno oltre metà degli errori e restano fuori portata: sono i prossimi da guardare
(da quel momento non valgono più come esame).

- `HANDS[4]` raccoglie tutto; gli studi fatti con `HANDS[1–3]` suonano identici a prima (controllo su due brani).
- **Da fare:** le due mani nello stesso registro (Clair de lune: si urtano e il braccio resta indietro di 25–30 mm), pollice nei salti veloci,
  accordi larghi, passaggio del pollice, pedale. Regressione della pagina principale non eseguita: nessun suo file è cambiato.
- Le prime prove delle indicazioni sono state rifatte: lo strumento lasciava attiva ogni impostazione in quella dopo. Alcune regolazioni scartate prima
  di accorgersene (`early`, `move`, `free`, `hover` da sole) non sono state tutte ripetute; `move`, `free` e `hover` sì, insieme a `quick`, senza guadagno.

## Velocità: la posizione della mano (2026-12-26, l'utente: "lavoriamo sulla velocità")

**Perché le note veloci sbagliavano.** Su 5.698 note dei 60 brani di studio, con `HANDS[4]`: note a meno di 0,13 s dalla precedente, 39 errori ogni 100;
oltre 0,4 s, 11. Ma non è la forza dei muscoli: con il braccio quasi fermo e un dito riposato anche le veloci riescono (circa 14). Pesano due cose:
lo stesso dito che risuona entro 0,3 s, e il braccio che corre (oltre 400 mm/s: più di 60).

1. **Note ribattute.** Il dito lasciava il tasto in 80 ms, troppo tardi per ribattere: il tasto non risaliva fino al punto in cui il martelletto si
   riarma. Ora lo lascia subito dopo lo scatto (`snap`, `tail`, `relMin`). Prova con 7 combinazioni di dita, 8 ripetizioni: a 0,14 s riescono 80 note su 100 (prima
   39), a 0,16 s 98 (prima 78). Sui brani il guadagno non si distingue dal caso. Far rimbalzare il braccio fra le note ribattute: scartato, risponde in ritardo.
2. **La posizione della mano** (l'utente, dai suoi corsi: si sceglie dove mettere la mano guardando le note che arrivano, non la tonalità). La mano
   non stava mai ferma perché il programma credeva che il pollice premesse bene un bianco solo fra 58 e 70 mm dal centro: misura fatta con il pollice
   ancora di traverso. Rimisurata ogni 4 mm su 6 tasti: pulito da 32 a 88 mm. Nuove finestre, con 4 mm di margine o più, in `HANDS[5]`. Con cinque dita su cinque
   tasti vicini (scale, terze, arpeggi, trilli; 5 posizioni) gli errori sono 0 a 4 e 6 note al secondo, 2 a 8, 11 a 10 (con le finestre vecchie 0, 2, 3, 20).
3. **Scelta delle dita** (`fingerByRisk` in `arrange.js`). Il costo di una diteggiatura è il numero di errori da aspettarsi, imparato da
   11.396 note suonate con 4 diteggiature per brano, buone e cattive (`tools/piano_fingers.mjs`: minimi quadrati con pesi mai negativi). Si confrontano solo dita diverse
   sulla stessa nota: altrimenti il dito prende la colpa dei passaggi difficili (è successo, vedi l'esame). Spiega il 6,3 % di quelle differenze su brani lasciati fuori: poco. Da solo dava diteggiature assurde nei passaggi lenti (1 1 2 1 2): con calma quasi ogni dito va bene. Si aggiungono quindi le regole
   dei corsi per principianti: restare in posizione, spostarsi nelle pause, mai lo stesso dito su due tasti di fila, un tasto che torna entro 1 s tiene il suo dito, note più alte con dita più alte (`shift`,
   0,15 errori: STIMA). I pesi delle singole dita sono circa dimezzati a mano: STIMA. Risultati, mano destra: Re Mi Fa Sol La e ritorno 1 2 3 4 5 4 3 2 1;
   Do Re Mi Re Mi Fa Sol La Sol Fa Mi Re 1 2 3 1 2 3 4 5 4 3 2 1 (prima 1 2 3 2 3 3 4 5 4 3 3 2). La scala di do esce 1 2 3 5 1 2 4 5, non la classica 1 2 3 1 2 3 4 5: era
   un'impostazione sbagliata, corretta in `HANDS[6]` (sezione «Scale»).
4. **Mani nello stesso posto.** Se le due mani scritte nel file si trovano a meno di 85 mm (STIMA) l'una dall'altra, le note si ridividono, restando
   dove si può a quanto è scritto. I 5 brani toccati, 4 esecuzioni: da 40,6 a 17,4 errori ogni 100 note, media dei brani; Clair de lune da 15 errori a 1–2 su 17 note.

**Provato e scartato:** alzare di più la mano negli spostamenti (`arc`: 18,1 e 20,0 contro 15,6), braccio più pigro (`smooth` 8 o 10), motori del braccio più rigidi.

**Esame**, a prima vista, 2 esecuzioni, 6 secondi per passaggio. Gli inizi dei brani erano già serviti, quindi si prendono passaggi più avanti.

| Errori ogni 100 note | `HANDS[4]` (a161ece) | Nuova |
|---|---|---|
| Primo esame, 73 passaggi dal secondo 30: **non superato** | 28,6 | 30,3 |
| Gli stessi dopo la correzione (non valgono più come esame) | 28,6 | 25,7 |
| **Secondo esame, 62 passaggi dal secondo 55, mai usati** (2.575 note × 2) | **37,0** | **31,7** |
| Secondo esame, media dei passaggi / mediana | 30,3 / 17,9 | 25,4 / 16,7 |

- Nel primo esame la diteggiatura cambiava dito sui tasti ribattuti e in The Entertainer la divisione fra le mani mandava note acute alla sinistra. Corrette tutte e due.
- Nel secondo 31 passaggi migliorano, 19 peggiorano, 12 sono uguali. Ricampionando i passaggi, la differenza sta fra −8,4 e −2,3 nel 90 % dei casi. Sono altri passaggi degli stessi
  brani, non brani nuovi.
- Sugli inizi dei 60 brani di studio, più facili, il guadagno è piccolo: da 17,0 a 16,3 (2 esecuzioni). Il risultato dopo lo studio non è stato misurato.
- **Peggiorano alcuni brani lenti:** Gnossienne n. 1 e 3, Gymnopédie n. 1 e 3, La morte di Åse, Clair de lune (da 9,3 a 27,1). Causa non ancora cercata.
- **Quello che resta:** i cambi di posizione. Sui brani di studio le note che arrivano con il braccio oltre 200 mm/s sono il 7 % e fanno il 25 % degli errori: le dita che
  aspettano sfiorano i tasti mentre la mano si sposta. Manca il passaggio del pollice, che ne eviterebbe una parte.
- Gli studi fatti con `HANDS[1–4]` suonano identici a prima (controllo su due brani). I quattro brani pronti usano ancora gli studi di prima: con le dita nuove andrebbero ristudiati.
- Nessuna modifica al modello della mano. Regressione della pagina principale non eseguita: nessun suo file è cambiato.

## Pianoforte: suono e immagine (2026-12-26)

**Perché.** Premendo Suona si vedevano i tasti scendere prima di sentire le note. L'ascolto era da un altro PC, in desktop remoto.

**Misure** sul PC dell'utente, «Per Elisa», audio muto: latenza dichiarata dal browser 32 ms nell'app Claude e 64 ms in Edge, già tolta
dall'orologio dell'immagine. Non compensati: 6 ms del compressore (attacco delle note registrato dopo il compressore) e circa 4 ms di buffer
(mediana, da `getOutputTimestamp`). Nessuna interruzione dell'audio; in Edge 32 fotogrammi al secondo.

**Causa del ritardo visibile: deduzione, non misura.** È il tratto audio del desktop remoto, che il browser non vede.

**Cosa cambia.** `now()` toglie anche `CHAIN` (10 ms) e il valore del cursore «Ritardo audio» (0–600 ms), che si regola a orecchio e resta nel
browser in una voce separata dagli studi. Il controllo che il calcolo resti avanti (`pace`) usa ora l'orologio del suono inviato, non quello
dell'immagine: con l'immagine in attesa, le note sarebbero potute arrivare tardi al suono.

**Limiti.** I 10 ms vengono da un solo PC. Il ritardo della rete può variare; il cursore no.

## Scale: le dita dei metodi e il passaggio del pollice (2026-12-26, l'utente: «mi sembra un grave problema di impostazione»)

**Il problema.** La scala di do usciva 1 2 3 5 1 2 4 5 invece di 1 2 3 1 2 3 4 5. In 12 scale maggiori di due ottave, andata e ritorno, le due mani, a 3 e 6 note
al secondo, solo 458 dita su 1.392 erano quelle dei metodi. Aveva ragione l'utente, e la spiegazione data sopra («senza passaggio del pollice conviene») era sbagliata: **era un'impostazione, non un limite della mano.**
La regola «note più alte con dita più alte» puniva proprio il passaggio, e i pesi imparati venivano da diteggiature che non l'avevano quasi mai. Suonate con le dita dei
metodi, le stesse scale non sbagliano di più (14 errori ogni 100 note contro 16), e il pollice preme pulito fin sotto il palmo (misurato da −16 a 44 mm dal centro della mano).

1. **Dita** (`scales.js`): tabelle per 12 maggiori, 12 minori armoniche, cromatica e arpeggi maggiori e minori. Fonti: C. Chang, *Fundamentals of Piano Practice*, III.5
   (maggiori e passaggio del pollice); University of Evansville, *Scales*, faculty.evansville.edu/gu2/Scales.htm (maggiori, minori, arpeggi). Arpeggio di si bemolle minore: STIMA. Valgono per
   serie di almeno 6 note singole di scala (5 di arpeggio) nella stessa direzione; la nota estrema prende il dito successivo invece del pollice. Ora 1.392 su 1.392.
2. **Passaggio.** Il dito che ha appena suonato restava impigliato fra i tasti: gli interossei che lo tirano di lato lo spingono anche in basso. Intorno a un passaggio la
   spinta laterale pesa meno (`wab`), il dito segue la mano con un attimo di ritardo (`slip`, `lax`), il braccio scorre invece di saltellare (`smooth`) e il pollice passa
   basso (`tuck`). Tutti valori trovati per prova: STIME. Usati in tutto il brano peggioravano la musica (18,1 errori contro 16,3): valgono solo dove il pollice passa.
3. **Brani lenti peggiorati con `HANDS[5]`: due cause.** Nei salti lunghi il braccio partiva all'ultimo momento e andava veloce; il mignolo restava arricciato, con un interosseo al
   massimo, e premeva 130–200 ms dopo. Ora, se c'è tempo, il braccio impiega fino a 1,5 volte tanto (`calm`) e lascia l'ultima nota un po' prima (ne tiene almeno il 75 %: STIMA; non c'è il pedale). E
   negli accordi larghi il pollice doveva prendere tasti neri a 84 mm, dove non arriva in avanti: ora al massimo 77.
4. **Il sol diesis di Per Elisa.** Nel giro della sinistra mi, mi, sol diesis il pollice si fermava 33 mm prima del tasto nero, sempre: disteso di lato è più corto in avanti. Ora la mano entra fino
   a 12 mm in più fra i tasti (`inWide`, STIMA; con 25 mm i brani peggiorano: 13,2 contro 12,1). Trovato solo perché lo studio non riusciva a correggerlo.

| Errori ogni 100 note, dita dei metodi | 3/s | 5/s | 7/s |
|---|---|---|---|
| Scale maggiori (do, re, si b) | | 2 | 7 |
| Scale minori (9 tonalità) | | 2 | |
| Cromatica (da do e da sol) | | 0 | |
| Arpeggi di due ottave (do, sol, mi b, si b; prima 20) | 7 | 16 | |

| A prima vista, 2 esecuzioni | `HANDS[5]` (b1bea9e) | `HANDS[6]` |
|---|---|---|
| Inizi dei 60 brani di studio (serviti per le prove) | 16,3 | 12,1 |
| **Primo esame: 58 passaggi dal secondo 80, mai usati** (prima del punto 4) | **23,3** | **20,7** |
| **Secondo esame: 54 passaggi dal secondo 100, mai usati** (versione finale) | **29,4** | **25,6** |
| Secondo esame, media dei passaggi / mediana | 24,6 / 18,2 | 21,1 / 16,7 |

Nel primo esame 32 passaggi migliorano, 15 peggiorano, 11 sono uguali; nel secondo 25, 17 e 12. Ricampionandoli la differenza sta, nel 90 % dei casi, fra −4,1 e −1,2 e fra −6,1 e −1,6.

**I quattro brani pronti, ristudiati con le dita nuove** (`tests/piano_study.mjs`, 7 minuti al massimo). 12 esecuzioni ciascuno, con ±1 ms casuale:

| | Studio di prima: esecuzioni senza errori, voto | Nuovo |
|---|---|---|
| Per Elisa (26 note) | 10 su 12, 9,7 | 9 su 12, 9,8 |
| Inno alla gioia (78) | 10 su 12, 9,7 | 12 su 12, 9,7 |
| Minuetto in sol (101) | 0 su 12, 9,5 | 11 su 12, 9,7 |
| Preludio in do (66) | 0 su 12, 9,0 | 0 su 12, 9,4 |

Nel Preludio le note ci sono tutte, ma il mignolo destro sfiora ancora 1–2 volte il mi.

**Provato e scartato:** spinta laterale ridotta in tutti i salti (il dito ondeggia di 2 cm), braccio due o tre volte più calmo, impostazioni del passaggio in tutto il brano.

**Limiti.** Nel passaggio il pollice attraversa le altre dita fino a 7 mm (i contatti fra le dita non sono nel modello): in una mano vera si sfiorano. Gli arpeggi della sinistra in mi bemolle restano i
peggiori (circa 21). La morte di Åse peggiora nel primo esame (da 27 a 40) e migliora nel secondo (da 69 a 52): resta fra i brani difficili. Gli studi fatti con `HANDS[1–5]` suonano identici a prima. Nessuna modifica al modello della mano.
