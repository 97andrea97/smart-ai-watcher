# smart-AI per SenseCAP Watcher

Firmware per il Seeed SenseCAP Watcher W1-A (ESP32-S3, schermo tondo da 412 px, rotella, microfono e altoparlante) che lo
usa come secondo dispositivo di smart-AI accanto all'orologio: si tiene premuta la rotella e si parla, il messaggio va al PC
attraverso il ponte, la risposta torna a schermo e dall'altoparlante. Stesso protocollo dell'orologio (buste AES-256-GCM,
ponte cieco); il ponte dice al PC quale dispositivo ha mandato la busta, e ognuno ha chiave e gettone suoi.

Nel codice non c'e' nessun segreto ne' indirizzo: wifi, indirizzo del ponte, gettone e chiave li scrive l'app smart-AI col
cavo, e restano nella memoria del Watcher.

## Cosa fa (giro 2: la stessa interfaccia dell'orologio)

Le scelte e l'interfaccia sono quelle del firmware dell'orologio (`orologio/main/main.c`), adattate allo schermo tondo:
tutto cio' che si legge o si tocca sta nel rettangolo centrale da 300 px, dentro il cerchio.

- **In alto**: batteria, wifi e PC (la batteria in rosso sotto il 20% senza cavo), l'ora; a sinistra la rotella delle
  **Impostazioni** e, subito a destra, l'**altoparlante** (solo da sbloccato). Il tasto Wifi non c'e' piu': si accende dalle Impostazioni. Sotto, la fascia
  con cio' che il Watcher sta facendo.
- **Altoparlante** (44 x 44 px, scelta del 03/12/2026, uguale all'orologio): silenzia (icona barrata) o riattiva la voce dell'AI
  su tutto il PC, quindi anche per telefono, PC e orologio insieme. Lo stato sta sul PC, che lo dice a ogni aggiornamento della
  schermata (`sil`); il tocco manda `{"t":"silenzioso","v":0|1}`. L'icona cambia subito e poi si allinea alla risposta; se il PC
  non risponde o non conosce il messaggio, torna com'era e la fascia lo dice. Silenziata, il Watcher non legge da solo le
  risposte (la luce resta; Ripeti, premuto apposta, funziona). Il suono nelle Impostazioni e il volume restano com'erano.
- **Tieni premuta la rotella** e parla (anche a schermo spento e da bloccato); rilascia e il messaggio parte (a pezzi mentre
  parli). Nessuna luce mentre si parla.
- **Schermata dell'assistente** (da sbloccato): FATTO, A LAVORO, IN CODA, DOMANDE coi colori dell'app, conteggi, voci come
  righe (sigla o codice e parole chiave; un tocco apre il contesto), "+N", **Letto** (tutto o una voce). Dal 02/12/2026 come
  l'app: le scelte pronte sotto una domanda (un tocco risponde), la sezione AZIONI TUE con "nasce da F3" e **Fatto**. Dalla sera
  del 02/12/2026: una sezione vuota non si vede (tutte vuote: "Niente di nuovo."); **Rispondi** su una domanda, un'azione o un
  esito aperto lega il prossimo messaggio a voce (rotella tenuta) a quella voce, un secondo tocco annulla; "nasce da F3" e
  "azione A1" portano alla voce; un'azione dice la scadenza; in cima l'ultimo messaggio ("Tu: ..."); il tasto **Risponde:
  Claude / Locale** c'e' solo se il PC ha il modello locale, ed e' ricordato; sotto una risposta modello e velocita'. Sopra, le richieste di
  approvazione; sotto il messaggio **Ripeti, Pausa, Velocizza** (1, 1,25, 1,5, 2, salvata). Si aggiorna da sola ogni 30 s a
  schermo acceso, appena cambia qualcosa (anche un passo o la voce pronta), e le voci aperte restano aperte; Letto toglie subito la
  voce; dopo 4 s in vista conta come vista.
- **Risposta**: nel pannello sopra la schermata, con i tempi in cima, Ripeti/Pausa/Velocizza e Chiudi.
- **Suono** (Impostazioni): **Volume** legge da solo risposte e punti nuovi; **Luce** (di partenza) accende una luce tenue
  verde acqua finche' non li hai visti, e si ascolta con Ripeti; **Silenzioso** niente, solo Ripeti.
- **Volume** (Impostazioni): un tocco passa fra 40, 55, 70 (di partenza), 85 e 95% (il massimo del pacchetto della scheda;
  l'orologio arriva a 100), salvato e tenuto anche dopo un aggiornamento; vale per tutto cio' che suona. Al tocco un bip di
  prova al volume nuovo, se nulla sta suonando o registrando e non in Silenzioso.
- **Consumo** (Impostazioni): **Risparmio** (di partenza) a schermo spento non chiama mai il PC da solo, nemmeno la
  telemetria, e spegne la wifi 3 s dopo l'ultimo scambio, salvo una risposta a voce attesa, un aggiornamento o la
  schermata Wifi aperta; la riaccendono lo schermo che si accende e la rotella premuta per registrare, e prova subito
  l'ultima rete buona. **In ascolto** tiene la wifi accesa e chiede le richieste di approvazione ogni 30 s. In tutte e due il
  processore va a 80 MHz quando lo schermo e' spento e la voce o un aggiornamento non lavorano.
- **Schermo**: si spegne dopo 60 s (luce a zero, pannello spento, nessun ridisegno); lo riaccendono solo un clic o un giro
  della rotella, o un tocco. Eccezioni come l'orologio: "Ti ascolto" mentre registra e una richiesta di approvazione nuova
  in In ascolto. Un clic a schermo acceso lo spegne (come PWR dell'orologio).
- **Sblocco**: col gesto sulla griglia 3x3 dello schermo di blocco, oppure col primo messaggio del giorno che comincia con
  la frase; il PC sblocca fino a mezzanotte. Un rifiuto dice solo "Errore PIN".
- **Batteria**: sotto il 20% una scritta e un lampo ambra (una volta per discesa); al 10% per 3 letture di fila, senza cavo,
  con la tensione non sopra 3,8 V, mai nel primo minuto ne' durante un aggiornamento, si spegne da solo.
- **Wifi spenta di partenza** (08/12/2026, anche sui Watcher gia' in uso): Impostazioni > "Wifi: spenta/accesa", salvata
  nella memoria. Spenta, la radio e' ferma davvero e il Watcher parla col PC dal telefono via Bluetooth. Un aggiornamento
  del programma accende la wifi da solo e la rispegne a ogni uscita; senza reti salvate l'aggiornamento dice "serve la wifi".
- **Bluetooth col telefono** (come l'orologio, stesso `telefono.c`, nome "smart-ai watcher"): parte 6 s dopo l'avvio.
  Il primo abbinamento mostra a schermo un codice di sei cifre da digitare nel telefono; poi i messaggi passano di li', e
  se il telefono non conferma si ripiega sulla wifi (se accesa). Con il telefono collegato la riga di stato dice "telefono ok".
  L'app telefono oggi regge un solo dispositivo alla volta: per orologio e Watcher insieme servono due collegamenti.
- **Reti wifi**: le reti salvate (un tocco le prova), "Cerca nuove", password con la tastiera 7x6 a quattro pagine (solo ASCII).
  Una rete gia' salvata non chiede di nuovo la password (dall'elenco trovato e con Riprova); Password la cambia.
- **Spegnere**: Impostazioni > Spegni, col cavo staccato (col cavo collegato l'alimentazione resta e lo schermo lo dice).
- Ogni passo lascia una riga nella fascia, anche quando riesce; un errore dice la fase e il codice. Se la voce si ferma, la
  riga sotto la risposta dice perche' (rotella durante lo scarico, prima di suonare, mentre suona, codec occupato) e quante
  letture della rotella sono fallite; la stessa riga va al PC.

## Differenze dall'orologio (da confermare col proprietario)

| Orologio | Watcher | Perche' |
|---|---|---|
| Wifi di partenza accesa (si puo' spegnere) | Wifi spenta di partenza, tasto solo nelle Impostazioni | richiesta del proprietario, 08/12/2026 |
| Vibrazione | Luce tenue che resta accesa finche' non si e' visto | il Watcher non ha il motorino |
| PWR accende e spegne lo schermo | un clic della rotella, o un tocco per accendere | la rotella tenuta registra |
| PWR tenuto 2,5 s spegne | Impostazioni > Spegni | la rotella tenuta registra; il pacchetto della scheda spegne solo con `bsp_system_shutdown` |
| Fine carica a 4,1 V | nessun limite | il caricatore del Watcher non si comanda dall'ESP32 (l'espansore ha solo le uscite di stato `CHRG_DET` e `STDBY_DET`) |
| Pannello a riposo (sleep) | pannello spento (DISPOFF) | il pilota `esp_lcd_spd2010` non ha il riposo |
| Approvazioni dal secondo approvatore | lato firmware pronto, ma il PC risponde `non_ancora` | la serratura della cassaforte e' solo del dispositivo `orologio`; il Watcher riprova ogni 30 minuti |
| Suona mentre scarica | prima scarica, poi suona | passo successivo |
| Tastiera con tasti da 52 x 62 px | tasti da circa 39 x 36 px | il quadrato utile del cerchio e' piu' piccolo |

## Componenti e licenze

`seeed/` contiene una copia dei componenti di https://github.com/Seeed-Studio/SenseCAP-Watcher-Firmware (Apache 2.0)
e di LVGL 8.4.0 (MIT): origine, commit e cambi in `seeed/LEGGIMI.md`. Il resto del codice riusa i moduli del firmware
dell'orologio di smart-AI (rete, memoria, aggiornamento, telemetria, formato della voce).

## Compilare

Non serve niente sul PC: a ogni push su `main` GitHub Actions compila con l'immagine ufficiale `espressif/idf:v5.2.1`
(fissata per impronta, `.github/workflows/firmware.yml`) e pubblica la release `fw-<commit>` con:

| File | Cosa |
|---|---|
| `bootloader.bin` | il bootloader, a 0x0 |
| `partition-table.bin` | la tabella delle partizioni, a 0x8000 |
| `ota_data_initial.bin` | dice da quale posto partire, all'indirizzo di `otadata` |
| `smart-ai-watcher-wifi.bin` | il programma: col cavo all'indirizzo di `ota_0`, via wifi lo scarica il Watcher |
| `flash_args.txt`, `tabella_partizioni.txt` | gli indirizzi veri di questa compilazione |
| `sdkconfig.txt`, `dependencies.lock` | configurazione e versioni dei componenti usate |

Ogni `.bin` ha accanto il suo `.sha256`. Non c'e' un'immagine unica da scrivere a 0x0, apposta: vedi sotto.

## Caricare col cavo (la prima volta)

La tabella delle partizioni e' quella del firmware di fabbrica (`partitions.csv`), quindi gli indirizzi restano gli stessi:

| Partizione | Indirizzo | Si scrive? |
|---|---|---|
| nvsfactory | 0x9000 (200K) | **MAI**: dati di fabbrica del Watcher |
| nvs | 0x3B000 | no (la usa il firmware) |
| otadata | 0x10D000 | si', `ota_data_initial.bin` |
| ota_0 | 0x110000 | si', `smart-ai-watcher-wifi.bin` |

Prima di scrivere, confrontare questi numeri con `flash_args.txt` della release che si carica.

1. **Copia di tutto, prima.** Con lo strumento ufficiale Espressif `esptool` (non e' nel PC: installarlo e' una decisione da
   prendere prima), dalla presa USB-C in basso del Watcher:
   `esptool.py --chip esp32s3 --port COMx --baud 921600 read_flash 0 0x2000000 watcher_copia_completa.bin`
   La copia contiene anche `nvsfactory`: tenerla in un posto privato, non in un repository.
2. Aprire https://espressif.github.io/esptool-js/ in Chrome, **Connect**, scegliere la porta del Watcher. La presa in basso
   ha due porte seriali (un ponte CH342 doppio): una e' dell'ESP32-S3, l'altra del chip della fotocamera. Se la prima non
   risponde, l'altra.
3. Nella sezione Program aggiungere quattro righe, e nessun'altra:
   `0x0` bootloader.bin, `0x8000` partition-table.bin, `0x10D000` ota_data_initial.bin, `0x110000` smart-ai-watcher-wifi.bin.
   Mai un file a 0x9000, mai "Erase Flash" (cancellerebbe anche `nvsfactory`).
4. **Program**, poi riavviare il Watcher. Il registro si legge dalla sezione Console della stessa pagina (115200).
5. Nell'app smart-AI: Impostazioni > Orologio, cavo collegato, abbinare e aggiungere il wifi (solo 2,4 GHz). L'app
   riconosce il Watcher dalla risposta a `info` (`"disp":"watcher"`).

Dopo, gli aggiornamenti arrivano via wifi: Impostazioni > Aggiorna, con il Watcher sbloccato. Il programma nuovo parte "in prova" e
resta solo se arriva a parlare col PC; altrimenti al riavvio torna il precedente.

Per tornare al firmware di Seeed: riscrivere la copia del punto 1, oppure il firmware di fabbrica che Seeed pubblica.
