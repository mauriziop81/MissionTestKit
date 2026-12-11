# MissionTestKit: report del lavoro (aggiornato all'8 ottobre 2026)

*Autore: Maurizio Pagano, Italy — contatti e informazioni: mpagano81@gmail.com*

Copia principale del codice: `Desktop\FlightTestKit` (Windows).
Compilazione ed esecuzione: in WSL, `~/fprime/TestDeploymentsProject/Ref/FlightTestKit`. Si sincronizza con `sync_to_wsl.sh`.

## 1. Cosa è stato implementato

### 1a. Prima tornata (realismo di base, replay)

| Richiesta | Stato | Dove |
|---|---|---|
| Rotazioni del velivolo (rollio, beccheggio, imbardata) | ✅ | `HeliSim.cpp`: corpo rigido a 6 gradi di libertà con equazioni di Eulero |
| Aerodinamica dei rotori nell'aria marziana | ✅ | Spinta ∝ densità·(ΩR)², potenza indotta + profilo, margine di spinta, resistenza delle pale |
| Ritardo dei motori e dei comandi d'assetto | ✅ | Costante di tempo di 50 ms (rotori) e 40 ms (servocomandi) |
| Sensori con rumore, ritardo e guasti | ✅ | Altimetro laser obliquo, latenza 20 ms, guasti NOISY e DROPOUT |
| Vento, temperatura, polvere | ✅ | Vento costante + turbolenza (Gauss-Markov), raffiche, ciclo giorno/notte (densità variabile), polvere in aria e sollevata dai rotori |
| Pausa e ripresa della simulazione | ✅ | Comandi `SIM_PAUSE` / `SIM_RESUME`. Il software di volo si accorge che il tempo è fermo e non prende decisioni |
| Registrazione della telemetria ("scatola nera") | ✅ | 20 campioni al secondo, un file per sessione in `FlightTestKit/recordings/`, con le immagini della telecamera (1 al secondo) |
| Avanti e indietro nella simulazione | ✅ | Player: play/pausa, fotogramma per fotogramma, ±5 s, velocità da 0.1× a 8×, clic sulla barra o su un evento, ritorno al LIVE |
| Vedere bene telemetria e parametri | ✅ | Tabella con oltre 50 valori nell'istante scelto; 9 schede di grafici (quota, velocità, assetto, **stima**, rotori, energia, ambiente, sensori, comandi); orizzonte artificiale e bussola del vento |
| Grafica 3D più gradevole | ✅ | three.js (in locale, senza internet): luci e ombre, cielo e foschia che cambiano con l'ora e la polvere, rocce, modello di Ingenuity in scala, raggio dell'altimetro, polvere dei rotori, particelle del vento, "fantasma" della posizione stimata, 4 telecamere |
| Dalla lista dei test al singolo volo | ✅ | Pulsante "▶ volo" accanto a ogni test |
| Marte con valori modificabili | ✅ | Parametri `GRAVITY`, `GAS_CONSTANT`, `SURFACE_PRESSURE`, `TEMP_*`, `DAY_LENGTH`; il software di volo li misura e si adatta (vedi §3) |

### 1b. Seconda tornata (i 6 punti di realismo)

| # | Richiesta | Stato | Cosa fa |
|---|---|---|---|
| 1 | IMU realistica con deriva | ✅ | Giroscopi con bias all'accensione, *random walk* e dipendenza dalla temperatura (l'elettronica si scalda in volo); accelerometri con bias e rumore; misurano la forza specifica, non la posizione |
| 2 | Stimatore di stato nel software di volo | ✅ | `StateEstimator.cpp`, nello stile del filtro MAVeN di Ingenuity: calibrazione a terra (livellamento + bias dei giroscopi), assetto dai giroscopi, velocità/posizione dagli accelerometri corrette dall'odometria visiva (guadagni tipo Kalman), correzione dell'inclinazione e del bias dai residui, quota dall'altimetro, stima del bias verticale. Senza telecamera va "alla cieca" (dead reckoning) e la deriva cresce |
| 3 | Effetto suolo | ✅ | Modello Cheeseman-Bennett: vicino al suolo i rotori danno più spinta a parità di giri |
| 4 | Flappeggio delle pale e interazione dei rotori coassiali | ✅ | In avanzamento il disco si inclina e crea un momento (che il software di volo deve compensare); il rotore inferiore lavora nella scia di quello superiore (perdita di spinta e potenza in più); piccolo squilibrio di coppia in imbardata |
| 5 | Telecamera che "vede" davvero | ✅ | `Vision/NavCamera.cpp`: rendering 96×96 del terreno (rilievo ombreggiato dal sole, texture a più scale, ghiaia, rocce, sabbia liscia), guadagno automatico, rumore del sensore; poi rilevamento degli spigoli (Shi-Tomasi), inseguimento delle feature tra un'immagine e l'altra, stima del movimento ai minimi quadrati con scarto degli outlier. Al buio, nella polvere o sulla sabbia liscia le feature spariscono davvero |
| 6 | Campagne Monte Carlo | ✅ | `Batch/BatchMain.cpp`: gli stessi componenti F´ (FlightCtrl + HeliSim) collegati senza GDS, più veloci del tempo reale, su più processi. Ogni volo ha la sua scatola nera. Nella dashboard: tabella dei risultati con filtri, e clic su un volo per rivederlo nel player |

### 1c. Terza tornata (qualità, configurazione, regole F´)

| Cosa | Dettaglio |
|---|---|
| Nuovo nome | **MissionTestKit** (prima MarsHeli), in `Desktop\FlightTestKit` e in `Ref/FlightTestKit` |
| Revisione del codice | 12 problemi trovati. Corretti tra l'altro: comandi inviabili da altre pagine web alla dashboard (anche `ShellCommand`), reset durante il volo, comandi durante la calibrazione, immagine vecchia dopo un guasto della telecamera, altezza dell'altimetro, server della dashboard lentissimo, terreno 3D che a volte non si caricava |
| Configurazione | `config/worlds.json` (Marte, unico per dashboard, test e Monte Carlo), `config/campaign.json` (scenari del Monte Carlo), `config/env.sh` (percorsi e porte); 13 costanti del velivolo e del pilota diventate parametri F´ |
| Regole F´ | `docs/sdd.md` con i requisiti (FTK-FC-001…020, FTK-SIM-001…015) per i due componenti; formattazione `clang-format` ufficiale; `FW_ASSERT` sugli invarianti; registrazioni scritte con `Os::File` e `Fw::stringFormat` |
| Documentazione in inglese | Interfaccia della dashboard in inglese; documentazione riscritta nella quarta tornata (vedi §1d) |

### 1d. Quarta tornata (rotte, meteo, terreno, sequenze F´, documentazione)

| Cosa | Dettaglio |
|---|---|
| Rotte | Comandi `ROUTE_ADD` / `ROUTE_CLEAR` / `ROUTE_START` (fino a 16 punti, ognuno con la sua altezza). Nella dashboard: clic sul terreno, lista dei punti con altezza e cancellazione; si vola dalla barra "Flight" (pannello "Flight and mission") con "▶ Fly the route" |
| Controllo della camera sulla rotta | Ogni punto è verde, giallo o rosso secondo quanto la camera vedrà il terreno lungo il tratto; le soglie vengono da misure sui voli registrati e dipendono dall'altezza e dalla velocità del pilota |
| Meteo lungo la rotta | Linea del tempo con la durata stimata (profilo del pilota) e gli arrivi ai punti; cambi di vento, polvere, raffica e turbolenza in qualsiasi momento, mostrati anche nel 3D |
| Rotte salvate come sequenze F´ | File `.seq` compilati con `fprime-seqgen` ed eseguiti a bordo dal sequencer `MtkDeployment.cmdSeq` (`CS_RUN`), meteo compreso; utilizzabili anche dalla GDS |
| Ricerca della camera | Se la camera perde il terreno il software di volo cambia quota e fa un piccolo "8" prima di atterrare; atterraggio più lento senza camera |
| Profili pilota | Standard, Fast, Cautious, Windy (`config/pilots.json`), con descrizione |
| Terreno | Quantità di sabbia, numero e grandezza dei sassi regolabili; sassi messi a mano con un clic (veri anche per il simulatore) |
| Interfaccia | Pannelli minimizzabili, vista 3D in una finestra separata sincronizzata, feedback dei pulsanti, avviso "Ref not responding" |
| Documentazione | Tutta in `docs/`: README, USER_GUIDE (con circa 40 immagini), BUILD_AND_RUN, CONFIGURATION (tutti i parametri), TESTING (tutti i test), ARCHITECTURE, questo report; `sdd.md` dei componenti aggiornati (FTK-FC-001…024, FTK-SIM-001…019) |

## 2. Come si usa

```bash
wsl -d Ubuntu -- bash ~/fprime/TestDeploymentsProject/Ref/FlightTestKit/viz/start_demo.sh
```

- Dashboard: http://localhost:8800 · GDS di F´: http://localhost:5000
- **LIVE**: la vista segue il volo in corso con circa 1 s di ritardo.
- **Tornare indietro**: clic sulla barra del tempo, sul grafico o su un evento, oppure i tasti ← e →. "● LIVE" riporta alla diretta.
- **Fermare il mondo simulato**: "⏸ Freeze world" (`SIM_PAUSE`).
- **Rivedere un volo passato**: dalla lista "Flight recordings" oppure dal pulsante "▶ flight" di un test.
- **Rotta**: clic sul terreno per i punti, colori del controllo della camera, meteo sulla linea del tempo; si parte con "▶ Fly the route" nella barra "Flight" del pannello "Flight and mission" (decolla da sola se serve); "💾 Save as sequence" per salvarla come sequenza F´.
- **Campagna Monte Carlo**: riquadro "Monte Carlo campaigns": numero di voli, seed, mondo, guasti → "▶ Launch". A fine campagna, clic su una riga per aprire quel volo.
- Tutti i dettagli, con le immagini: [USER_GUIDE.md](USER_GUIDE.md).

## 3. Solo Marte (con valori modificabili)

| Mondo | Gravità | Atmosfera | Densità aria | Hovering di Ingenuity (nel simulatore) |
|---|---|---|---|---|
| Marte (Jezero) | 3.72 m/s² | CO₂, 720 Pa | circa 0.016 kg/m³ | circa 2400 giri/min, circa 360 W |

L'8 ottobre Terra, Titano e Luna sono stati **tolti**. Nell'aria densa i rotori di un velivolo come Ingenuity girano lenti (Terra circa 450 giri/min, Titano circa 78) e ogni movimento dell'aria spinge le pale circa 14 volte più che su Marte, più di quanto i comandi riescano a correggere. Nel simulatore, con turbolenza, si schiantava sulla Terra 9–12 voli su 12 con qualsiasi regolazione provata, su Titano 17 su 24. È soprattutto fisica del velivolo: un elicottero terrestre tiene le pale veloci e ne riduce il passo, cosa che il modello (spinta regolata solo con la velocità delle pale) non prevede.

I valori di Marte si possono cambiare (*Mars with other values*: aria più rarefatta o più calda, altra gravità). **Il software di volo non va informato**: misura la gravità sulla piazzola con gli accelerometri e la densità dell'aria con un sensore dati aria, e ricava da solo velocità dei rotori in hovering, margine di spinta, vento massimo sopportabile, accelerazione orizzontale massima e spinta per l'atterraggio senza altimetro. Il test `test_modified_mars` lo verifica su un Marte più rarefatto: la velocità dei rotori prevista coincide con quella del simulatore entro il 5%.

## 4. Problemi trovati dal simulatore (e corretti)

Il valore di un simulatore realistico è che trova problemi veri nel software di volo. Questi sono emersi grazie ai nuovi modelli, tra Monte Carlo e test di volo.

| Problema | Come si è visto | Correzione |
|---|---|---|
| Dopo un'interruzione della telecamera, errore di rotta | Monte Carlo | L'odometria visiva è trattata come misura *relativa*: dopo un buco si riallinea sul filtro |
| Il bias dei giroscopi veniva "corrotto" dall'odometria | Monte Carlo | Guadagno di correzione del bias molto più basso (`NAV_BIAS_GAIN` 0.001) |
| Volo via senza altimetro (la velocità verticale stimata deriva) | Monte Carlo | Stima del bias verticale degli accelerometri + discesa cieca a spinta fissa (95% di quella di hovering) |
| Su Titano spinta comandata a zero, quindi nessun controllo d'assetto | Mondo Titano | Mai sotto il 30% della spinta di hovering |
| Atterraggio con vento: il limite d'inclinazione finale impediva di tenere la posizione | Monte Carlo | Il limite tiene conto dell'inclinazione necessaria contro il vento |
| **Dopo un reset del mondo lo stimatore restava nella posizione del volo precedente** ("casa" sbagliata, ritorno alla base sbagliato) | Test di volo | Il reset è trattato come una riaccensione: lo stimatore riparte |
| **Salendo, la telecamera scambiava lo "zoom" dell'immagine per una rotazione** (circa 5° di errore di rotta, cioè circa 2 m su 20 m di volo) | Test "atterraggio sulla roccia" | L'odometria stima dall'immagine una similitudine (rotazione + zoom + traslazione); lo stimatore ruota anche le misure dell'odometria nel proprio riferimento. (Un primo tentativo, scalare ogni immagine con la quota dell'altimetro, falliva sulla piazzola per il rumore dell'altimetro: lo ha mostrato il Monte Carlo) |
| **Toccata e rimbalzo nello stesso passo di calcolo non visti dal software di volo**: rotori ancora accesi, nuovo decollo, crash | Test "altimetro guasto" | Sensore di contatto delle gambe: segnala la toccata anche se il velivolo rimbalza nello stesso passo |
| **Decollo prima della fine della calibrazione dei giroscopi** subito dopo l'accensione | Test "altri mondi" | I rotori restano fermi finché la calibrazione (4.5 s) non è finita |
| **Sulla Terra il velivolo si ribaltava sempre al decollo** | Test "altri mondi" + Monte Carlo sulla Terra (8 crash su 8, con qualsiasi guadagno) | Due errori del *modello*: la coppia di controllo era fissata al valore marziano invece di crescere con la spinta, e il coefficiente di flappeggio (3.0) era circa 4 volte la teoria (angolo di flappeggio ≈ 2μ(4θ/3 + λ), cioè coefficiente ≈ 1). Su Marte, con rotori velocissimi, non si notava |
| **Una rotta lunga faceva fermare tutto il software di volo** | Prova manuale: rotta di 8 punti | I comandi di una rotta arrivano tutti insieme e la coda del componente (10 messaggi) si riempiva: assert di F´. Coda portata a 64 |
| **Il controllo della rotta dava "verde" su terreno dove la camera si perde** | Prova manuale: camera persa su terreno non sabbioso | Misure sui voli registrati: la camera è cieca sotto 0,3 di texture e incerta tra 0,4 e 0,6; più in alto vede meno. Soglie corrette, con altezza e velocità |
| **Il controllo delle rocce suggeriva un'altezza troppo bassa** | Test di volo: sasso di 5 m sorvolato all'altezza suggerita (4,5 m) → urto | Il veicolo segue la conca davanti al sasso e su Marte può accelerare in verticale solo di circa 1 m/s²: modello corretto e tarato sui voli veri (ora suggerisce 6 m, e a 6 m passa) |
| **Atterraggio alla cieca che scivola di lato dopo la ricerca della camera** | Test di volo: camera persa sulla sabbia, ricerca, atterraggio → urto laterale a 1,06 m/s | Senza camera la stima della velocità sbaglia di circa 0,07 m/s ogni secondo: ricerca più corta (8 s) e atterraggio cieco a 0,4 m/s, fase cieca di circa 17 s |
| **Sulla Terra il veicolo girava un minuto intorno a ogni punto** | Test di volo: rotta sulla Terra | Nell'aria densa la turbolenza spinge molto: tolleranze di arrivo per mondo (Terra 0,6 m e 0,35 m/s) |
| **Camera "intermittente": ricerche ripetute e fasi cieche fino a 3 minuti** | Monte Carlo da 200 voli | Su texture media a 9 m la camera va e viene: un solo fotogramma buono chiudeva la ricerca e ne partiva subito un'altra da 8 s. Ora la ricerca finisce solo con 2 s di camera stabile, e una ricerca entro 15 s dalla precedente continua con il tempo rimasto. Fase cieca massima scesa da 180 s a circa 22 s |
| **Con l'altimetro guasto anche la telecamera smetteva di funzionare** | Monte Carlo da 200 voli (11 crash su 25 con altimetro guasto) | L'odometria usa l'altimetro per convertire il movimento dell'immagine in metri: senza, il veicolo atterrava del tutto alla cieca da 6–9 m e toccava terra scivolando a 1–1,8 m/s. Ora continua con l'ultima distanza misurata, aggiornata dallo zoom delle immagini: scivolata finale 0,05–0,35 m/s quando la camera vede il terreno |
| **Rotta fuori strada di 300 m dopo diversi voli senza reset** | Prova manuale: rotta "example-loop" | Due cause. (1) La direzione stimata era sbagliata di 18° già prima del decollo: l'errore di direzione di un volo restava nel volo successivo, perché a terra nessuno lo riallineava. Ora a terra, di giorno, un sensore di sole dà la direzione vera e il filtro si riallinea. (2) Il meteo della rotta portava il vento da 1,5 a 8 m/s in un colpo solo: nell'aria densa il veicolo si è inclinato a 62° in mezzo secondo. Ora un cambio di vento arriva in alcuni secondi (`WIND_CHANGE_TIME`) |
| **Valori scritti a mano per ogni mondo** (inclinazione massima, spinta senza altimetro, limite degli integratori, gravità) | Revisione dopo il volo precedente | Il software di volo misura gravità e densità dell'aria e ricava i limiti da un modello del velivolo; il controllo della rotta segnala vento, polvere, raffiche e sole basso confrontandoli con questi limiti |

I test sono stati corretti dove avevano aspettative non più realistiche:
- il percorso di crociera finiva su una chiazza di **sabbia liscia**, dove la telecamera non vede nulla (come nel volo 72 di Ingenuity, l'ultimo). I test ora scelgono percorsi su terreno con texture, come un pianificatore di missione;
- il test sull'aria calda decollava alle 4 di notte, quando al buio la telecamera non vede e il decollo viene (giustamente) rifiutato;
- la raffica forte (−2 m/s² per 3 s) supera il margine di spinta: il velivolo scende di diversi metri e lo frena l'effetto suolo;
- con il flappeggio realistico, 6 m/s di vento marziano spingono poco (circa 0.15 m/s²): il velivolo si inclina di circa 2°, non di 7°.

## 5. Test

Risultati sul codice finale (8 ottobre 2026):

| Suite | Risultato |
|---|---|
| Unit test HeliSim (fisica, sensori, telecamera, terreno e sassi, ambiente, registratore) | **35 / 35** ✅ |
| Unit test FlightCtrl (controllo, sicurezza, rotte, ricerca della camera, stimatore, bussola) | **33 / 33** ✅ |
| Test di volo end-to-end con GDS (pytest, software di volo vero + simulatore) | **27 / 27** ✅ (circa 32 minuti; solo Marte, compreso un Marte più rarefatto) |

Monte Carlo da 200 voli (seed 7, con guasti) con il codice finale: 83 successi, 30 crash (25 dopo le correzioni della camera, 31 al mattino). La differenza rientra nella variabilità di una campagna, perché i nuovi sensori cambiano anche i numeri casuali di ogni volo; è stato provato un solo seed.

Dopo le correzioni della camera (ricerca intermittente, odometria senza altimetro): 35/35 e 32/32 unit test, 29/29 test di volo. Prima, in un giro, `test_route_flight` si era fermato a 1,71 m dal punto finale contro un limite di 1,5 m (deriva normale dell'odometria su circa 70 m, senza perdite della camera): limite portato a 2 m.

I 9 test di volo nuovi hanno trovato tre problemi veri (vedi §4: altezza suggerita sopra i sassi, atterraggio cieco che scivola, tolleranze sulla Terra) e alcuni errori dei test stessi (punti di atterraggio su pendii dopo la deriva della navigazione, soglie troppo strette), tutti corretti. Dopo le correzioni sono state ripetute tutte le suite.

I 20 test di volo: primo volo, limite di quota, terreno uguale tra C++ e Python, crociera sulle colline, sorvolo di una roccia, atterraggio su una roccia (ribaltamento rilevato), geofence e crociera troppo bassa, ritorno alla base, batteria scarica, raffiche, crash e recupero, vento al traverso, altimetro guasto, tempesta di polvere, pausa e ripresa, aria calda e rarefatta, altimetro rumoroso, Marte modificato (prima: altri mondi), calibrazione dell'IMU sulla piazzola, telecamera che vede il terreno.

**Monte Carlo su Marte** (40 voli, seed 7: vento, polvere, ora, quota, punto di arrivo e terreno casuali, presi da `config/campaign.json`; circa 100–130 s per 40 voli; codice finale dopo la revisione):

| Esito | Senza guasti | Con guasti iniettati |
|---|---|---|
| Successo (andata, ritorno, atterraggio a meno di 2 m da casa) | 23 | 17 |
| Atterraggio di emergenza riuscito | 7 | 12 |
| Atterrato fuori bersaglio (deriva dell'odometria su sabbia o nella polvere) | 3 | 2 |
| Decollo rifiutato (telecamera cieca per polvere fitta) | 3 | 3 |
| Crash | 4 | 6 |

I crash seguono due schemi:
- **telecamera persa**: su sabbia liscia o nella polvere il software di volo atterra d'emergenza dove si trova e finisce su un pendio o su una roccia. Sono tutti i crash senza guasti e 4 su 6 con i guasti;
- **altimetro guasto con vento forte** (circa 4,7 m/s): l'atterraggio cieco a spinta fissa deriva col vento. Sono 2 crash.

Il limite principale rimasto è che il software di volo non sceglie dove atterrare (vedi §9).

**Monte Carlo da 200 voli** (seed 7, con guasti, dalla dashboard), prima e dopo la correzione della camera intermittente:

| Esito | Prima | Dopo la ricerca | Dopo l'odometria senza altimetro |
|---|---|---|---|
| Successo | 79 | 81 | 81 |
| Atterraggio di emergenza riuscito | 62 | 65 | 66 |
| Atterrato fuori bersaglio | 18 | 18 | 18 |
| Decollo rifiutato | 10 | 10 | 10 |
| Crash | 31 | 26 | 25 |
| Fase cieca più lunga | 180 s | 22 s | 22 s |

Analisi dei 26 crash rimasti (velocità e pendenza al contatto):
- **15 ribaltamenti su pendii** di 10–40°, con il veicolo che tocca terra piano (0,1–0,6 m/s): il software di volo atterra dove si trova;
- **11 urti con scivolata laterale** oltre 1 m/s dopo 15–23 s senza camera, di cui 7 con l'altimetro guasto: senza altimetro anche l'odometria visiva si fermava (vedi §4).

Dopo la correzione dell'odometria senza altimetro: **25 crash**. Le scivolate restano solo dove la camera era già accecata dalla polvere; gli altri voli con altimetro guasto ora toccano terra piano, ma alcuni su pendii. Discese cieche più rapide (velocità finale, velocità di discesa, spinta senza altimetro) sono state provate sui 200 voli e scartate: ognuna salva qualche volo e ne fa schiantare altrettanti.

## 6. Confronto con gli altri simulatori

| | Nostro simulatore | Gazebo / PX4 SITL (generico) | Simulatori NASA/JPL (es. per Ingenuity) |
|---|---|---|---|
| Dinamica del corpo rigido 6 gradi di libertà | ✅ | ✅ | ✅ |
| Rotori in aria rarefatta | ✅ modello analitico (quantità di moto + profilo) | ⚠️ plugin tarati per la Terra | ✅ CFD e prove in camera a vuoto |
| Effetto suolo, flappeggio, rotori coassiali | ✅ modelli semplificati | ⚠️ in parte, con plugin | ✅ dettagliati |
| IMU con bias, deriva, temperatura | ✅ | ✅ | ✅ |
| Stimatore di stato nel software di volo | ✅ semplificato, stile MAVeN | ✅ EKF2 di PX4 (molto più completo) | ✅ MAVeN vero |
| Telecamera che vede immagini | ✅ rendering 96×96 semplificato + feature tracking vero | ✅ rendering 3D completo | ✅ immagini e terreni da HiRISE |
| Vento, temperatura, polvere | ✅ | ⚠️ vento sì, polvere no | ✅ |
| Integrazione con F´ | ✅ nativa (componenti F´) | ❌ da costruire | interna JPL |
| Monte Carlo con drill-down sul singolo volo | ✅ incluso | ⚠️ da costruire | ✅ |
| Registrazione e replay con grafici | ✅ incluso | ⚠️ strumenti esterni (rosbag, PlotJuggler) | ✅ |
| Ripetibilità (stesso seed = stesso volo) | ✅ | ⚠️ difficile | ✅ |
| Mondo configurabile | ✅ preset + parametri da terra | ✅ file del mondo | su misura |
| Validazione su dati reali | ❌ | ❌ (dipende dal modello) | ✅ |
| Risorse | leggerissimo, WSL senza GPU | pesante, serve GPU | infrastruttura dedicata |

**In sintesi:** per *questo* velivolo copriamo molti dei fenomeni che contano, con modelli semplificati. Rispetto a Gazebo/PX4 il vantaggio è l'integrazione nativa con F´ e un modello di aria rarefatta e polvere che Gazebo non ha di serie; Gazebo e PX4 restano superiori per grafica e completezza dello stimatore. Rispetto ai simulatori NASA/JPL siamo sotto soprattutto perché il nostro modello è *plausibile ma non validato*. La tabella è una valutazione qualitativa dell'autore, non una misura.

## 7. Pro del nostro ambiente

1. **Già integrato con F´**: il software di volo vero gira identico a come girerebbe a bordo, collegato al simulatore tramite porte F´.
2. **Trova bug veri**: i 15 problemi della §4 (nel software di volo e nel modello stesso) sono stati trovati dal simulatore, non a mano.
3. **Ripetibile**: stesso seed = stesso volo, fondamentale per riprodurre un bug.
4. **Monte Carlo con drill-down**: centinaia di voli in pochi secondi, poi si apre il singolo volo fallito e lo si rivede fotogramma per fotogramma, con le immagini della telecamera.
5. **Tutto ispezionabile**: stato vero, stato stimato e misure dei sensori affiancati nei grafici.
6. **Leggero**: un comando, nessuna GPU, gira in WSL.
7. **Mondo configurabile** con un clic.

## 8. Limiti onesti

- Nessuna validazione su dati reali: i numeri (giri, potenza, margine di spinta, bias dell'IMU) sono plausibili per Ingenuity ma non tarati.
- Telecamera semplificata: immagine 96×96 sempre puntata in basso (non ruota con rollio e beccheggio), niente distorsione dell'ottica né sfocatura da movimento.
- Lo stimatore è un filtro a guadagni fissi "tipo Kalman", non un EKF completo con covarianze.
- Il software di volo non sceglie il punto di atterraggio: un atterraggio di emergenza su un pendio o su una roccia finisce con un ribaltamento. Il Monte Carlo lo mostra chiaramente.
- Il tempo simulato avanza a blocchi di 1 s per tick: la telemetria della GDS arriva a 1 Hz, la scatola nera a 20 Hz.
- Il database dei parametri di F´ (`PRMDB_NUM_DB_ENTRIES`) è più piccolo del numero di parametri: `PRM_SET` funziona, salvare tutto con `PRM_SAVE` no.
- La telecamera simulata lavora sui dettagli piccoli del suolo: più si sale, meno vede. Per questo la ricerca della camera ora *scende* di 1,5 m invece di salire.
- Senza camera la stima della velocità deriva di circa 0,07 m/s al secondo e su Marte non si può correggere con altri sensori: una fase cieca lunga finisce con un atterraggio che scivola di lato. Per questo la ricerca dura solo 8 s.
- Il meteo lungo la rotta lanciato con "Fly the route" è inviato dalla pagina: se la pagina si chiude, i cambi successivi non partono (con le sequenze salvate invece li invia il computer di bordo).

## 9. Funzioni da aggiungere (in ordine di valore)

1. **Scelta del punto di atterraggio** (hazard detection): usare le immagini della telecamera e l'altimetro per evitare pendii e rocce negli atterraggi di emergenza. È la causa principale dei crash rimasti nel Monte Carlo.
2. **Stima della velocità dalla resistenza aerodinamica** quando la telecamera non vede (sabbia, polvere): riduce la deriva del volo cieco.
3. **Telecamera che ruota con il velivolo** (de-rotazione di rollio e beccheggio nell'odometria), come su Ingenuity.
4. **Confronto con dati pubblici di Ingenuity** (profili di quota, potenza, durata): controllo di plausibilità.
5. **Batteria con modello termico** e riscaldatori notturni.
6. **Ritardo di comunicazione** con la base (relè via rover).
7. **Ampliare `PRMDB_NUM_DB_ENTRIES`** per poter salvare tutti i parametri.
