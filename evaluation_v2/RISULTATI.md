# MatSense: risultati ottenuti finora

Aggiornato al 2 dicembre 2026. Raccoglie i risultati dell'articolo (campagne in `campaign/`) e quelli di
`evaluation_v2/`. Ogni studio di `evaluation_v2` ha un piano scritto prima dei dati, in `config/`.

## In una frase

MatSense arriva interamente al sensore simulato. Al sistema sotto test arriva soprattutto attraverso il
**livello** di intensità; la **struttura per materiale** conta solo se il sistema legge l'intensità e non
riceve la classe della superficie da un'altra fonte, e anche allora dipende dalla scala dell'intensità.

## Le quattro versioni del LiDAR confrontate ovunque

| versione | cosa fa |
|---|---|
| RAW | l'intensità di CARLA, invariata |
| UNIFORM | l'intensità di CARLA moltiplicata per un solo numero, scelto per avere lo stesso livello medio di MatSense; nessuna differenza tra materiali |
| MATSENSE | ogni punto moltiplicato per il fattore del suo materiale, calibrato su dati reali |
| SHUFFLED | gli stessi fattori di MatSense, rimescolati a caso tra i punti alla stessa distanza |

UNIFORM e SHUFFLED hanno lo stesso livello di MatSense ma nessuna informazione corretta sui materiali.
Se MatSense batte entrambi, l'effetto viene dai materiali; se tutte e tre si comportano allo stesso modo
e diversamente da RAW, l'effetto viene dal livello.

---

## 1. Livello del sensore: confronto con dati reali (articolo)

**Domanda:** il contrasto di intensità tra materiali calibrato da MatSense corrisponde a quello misurato?

- **Registrazioni mai usate per la calibrazione, altra strada (E1):** errore medio sul contrasto tra
  materiali 0,027 con MatSense, contro 0,308 con un unico valore uniforme.
- **Strada ricostruita in simulazione:** il LiDAR simulato riproduce il contrasto misurato con errore
  0,003, contro 0,242 del controllo uniforme.
- **Pioggia:** i rapporti di pioggia non si trasferiscono meglio di un valore uniforme.

**Cosa dimostra:** il realismo per classe di materiale con l'asciutto, su dati tenuti da parte.
**Limite:** confronta medie per classe, non scene punto per punto; la pioggia non regge.

## 2. Confronto punto per punto sulla strada ricostruita (evaluation_v2, check B)

Piano: `config/twin_check_plan.md`.

**Domanda:** posizionando in CARLA, sulla mappa `fortiss`, un LiDAR nella stessa posa del sensore reale,
l'intensità simulata con MatSense somiglia punto per punto a quella reale più di RAW e SHUFFLED?

- 35 bag di test su Guerickestraße (esclusi i 3 "nominal", presunti di calibrazione), 1.995 scansioni.
- **Non eseguibile.** Il controllo di allineamento (G2) è fallito due volte: 1,1 % e poi 1,2 % dei
  punti reali abbinati, contro il 40 % richiesto. Classi CARLA presenti (G1) e ripetibilità (G3) passati.
- **Diagnosi:** la mesh è ruotata di circa 1,5° e spostata di qualche metro rispetto alle pose GPS;
  questo si corregge con una registrazione. Ma la mesh non contiene la maggior parte di ciò che il LiDAR
  reale colpisce per primo (auto parcheggiate, siepi, alberi, pali, recinzioni), ha superfici dove la
  strada vera è libera ed è piatta. Dopo la registrazione il 94 % dei punti reali ha un raggio simulato
  nella stessa direzione, ma colpisce in mediana 4,3 m più lontano.

**Cosa dimostra:** un limite della ricostruzione, non di MatSense. Un gemello digitale per confronti
LiDAR punto per punto richiede una ricostruzione molto più completa.

## 3. Rilevatore addestrato su dati reali (evaluation_v2)

Piano: `config/detector_plan.md`. SFA3D con pesi KITTI invariati, 12 sequenze CARLA (4 mappe × 3
punti di partenza, 150 fotogrammi). Esito: veicoli rilevati per fotogramma. Unità: la sequenza.

| confronto | k 0,30 (principale) | k 0,50 (verifica) |
|---|---|---|
| MATSENSE − UNIFORM | +0,134, meglio in 12/12, p = 0,0005 | +0,037, meglio in 12/12, p = 0,0005 |
| MATSENSE − SHUFFLED | +0,178, meglio in 12/12, p = 0,0005 | +0,007, 5 meglio / 6 peggio, p = 0,72 |
| UNIFORM − RAW | +0,289, meglio in 12/12, p = 0,0005 | +0,242, meglio in 12/12, p = 0,0005 |

k è il fattore con cui l'intensità di CARLA viene portata nella scala che il rilevatore si aspetta.

**Cosa dimostra:** il livello di CARLA nativo penalizza fortemente il rilevatore (sempre). La struttura
per materiale aiuta in tutte le sequenze a k 0,30; a k 0,50 il vantaggio su UNIFORM è 4 volte più
piccolo e quello su SHUFFLED sparisce.
**Limite:** un solo rilevatore, scene statiche, solo veicoli. Misura l'effetto su un rilevatore, non il
realismo.

## 4. Frenata automatica a circuito chiuso (evaluation_v2, studio AEB)

Piano: `config/closed_loop_aeb_plan.md` (con 8 emendamenti). Un'auto a 30 o 50 km/h; una regola di
frenata d'emergenza frena se SFA3D vede un'auto nella corsia entro la distanza di arresto. Scenari:
strada vuota, auto ferma in corsia, auto ferma spostata di 0,8 m, auto davanti che frena; quattro modelli
di auto bersaglio; 25 auto parcheggiate. 4 mappe (Town03, Town10HD, Town05, Town01), 19 siti,
456 prove con un ostacolo e 38 su strada vuota. Unità: il sito.

**Controlli:** con le posizioni vere al posto del rilevatore (oracolo) 0 urti su 456; 0 frenate inutili
su strada vuota per ogni versione; 0 prove saltate. Rifacendo 10 prove per mappa, il rumore della
simulazione non cambia nessun esito (0 su 90 per mappa). La scorciatoia offline dà gli stessi esiti della
guida reale (gate 2 superato su tutte le mappe).

| versione | urti a k 0,30 | urti a k 0,50 |
|---|---:|---:|
| RAW | 171 / 456 | 331 / 456 |
| UNIFORM | 83 / 456 | 170 / 456 |
| MATSENSE | 38 / 456 | 166 / 456 |
| SHUFFLED | 96 / 456 | 112 / 456 |

| confronto (per sito) | k 0,30 | k 0,50 |
|---|---|---|
| MATSENSE − UNIFORM | meno urti in 11 siti, mai di più, 8 pari; p = 0,001 (Holm 0,001) | 4 più / 6 meno / 9 pari, p = 0,56 |
| MATSENSE − SHUFFLED | meno urti in 15 siti, mai di più, 4 pari; p = 0,00006 (Holm 0,0001) | più urti in 16 siti su 19, p = 0,00005 |
| UNIFORM − RAW | meno urti in 15 siti, mai di più; p = 0,00006 | meno urti in 19 siti su 19; p = 0,000004 |

**Cosa dimostra:** con l'intensità nativa di CARLA il rilevatore manca auto e produce urti che con un
livello sensato non avverrebbero: è un caso di **fallimento falso** dovuto al sensore simulato. A k 0,30
la struttura per materiale riduce ancora gli urti rispetto a entrambi i controlli; a k 0,50 no (SHUFFLED
fa meglio). I casi discordanti sono tutti a 50 km/h.
**Limite:** un solo rilevatore e una regola di frenata semplice, non un sistema di guida completo. Meno
urti significa che il rilevatore lavora meglio con queste intensità, non che sono più vere. La seconda
percezione prevista dal piano (Autoware) non è stata eseguita.

## 5. Agenti completi sugli scenari Leaderboard (articolo)

Cinque scenari in stile Leaderboard, asciutto e pioggia, 10 seed, blocchi di 5 esecuzioni.

- **LAV, 500 corse (E3):** nessuna collisione e nessuna differenza di completamento tra le versioni.
  All'incrocio col semaforo rosso, MatSense, UNIFORM e SHUFFLED si spostano **insieme** di circa 3 m
  rispetto a RAW: è l'effetto del livello. A parità di livello MatSense resta più vicino alla traiettoria
  originale di UNIFORM di 0,16 m (asciutto) e 0,58 m (pioggia), in 1 scenario su 5; negli altri tutte le
  versioni restano entro pochi decimi di metro dalla corsa ripetuta.
- **Camera tolta a LAV, 200 corse (E7):** sotto la pioggia la corretta assegnazione dei materiali fa
  completare il percorso in 8 corse su 10, che nessun controllo completa. Con l'asciutto si inverte. È un
  caso limite costruito, non una condizione reale.
- **TransFuser++, 500 corse (E5):** nessun effetto. Non legge l'intensità.

**Cosa dimostra:** i materiali contano per il comportamento solo se l'agente legge l'intensità e non ha
la classe della superficie dalla camera. Senza i controlli allo stesso livello, i 3 m dell'incrocio
sarebbero stati attribuiti ai materiali.

---

## Cosa si può affermare

1. Il contrasto tra materiali calibrato da MatSense si trasferisce a registrazioni reali mai viste
   (con l'asciutto) e alla strada ricostruita, a livello di classe.
2. L'intensità nativa di CARLA è fuori scala per un sistema addestrato su dati reali: cambia in modo forte
   e ripetibile il rilevamento, la traiettoria e gli urti. Questo vale su tutte le mappe, tutti gli agenti
   che leggono l'intensità e tutte le scale provate.
3. La struttura per materiale aggiunge un effetto proprio, ma più piccolo e condizionato: solo per sistemi
   che leggono l'intensità senza avere la classe da altre fonti, e solo per una delle due scale provate.
4. Lezione di metodo: qualunque modifica di un sensore simulato va confrontata con controlli allo stesso
   livello; altrimenti un cambio di scala si scambia per un effetto di realismo.

## Cosa non si può affermare

- Che MatSense renda la simulazione "più realistica" in generale: il realismo è dimostrato per classe e
  con l'asciutto, non punto per punto né con la pioggia.
- Che meno urti o più rilevamenti siano una prova di realismo.
- Che l'effetto dei materiali valga per ogni rilevatore o ogni scala di intensità.
- Che MatSense faccia emergere fallimenti nuovi negli agenti completi con la camera attiva.

## Ancora aperto

- Commit di `evaluation_v2` (serve nome ed email per git).
- Emendamento al piano AEB per dichiarare che la seconda percezione (Autoware) non è stata eseguita e che
  la correzione di Holm resta su 2 test.
