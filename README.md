# smart-AI per SenseCAP Watcher

Firmware per il Seeed SenseCAP Watcher W1-A (ESP32-S3, schermo tondo da 412 px, rotella, microfono e altoparlante) che lo
usa come secondo dispositivo di smart-AI accanto all'orologio: si tiene premuta la rotella e si parla, il messaggio va al PC
attraverso il ponte, la risposta torna a schermo e dall'altoparlante. Stesso protocollo dell'orologio (buste AES-256-GCM,
ponte cieco); il ponte dice al PC quale dispositivo ha mandato la busta, e ognuno ha chiave e gettone suoi.

Nel codice non c'e' nessun segreto ne' indirizzo: wifi, indirizzo del ponte, gettone e chiave li scrive l'app smart-AI col
cavo, e restano nella memoria del Watcher.

## Giro 1: cosa fa

- All'avvio: "smart-AI", la versione del firmware, la riga di stato (wifi, PC, aperto o chiuso, batteria).
- **Tieni premuta la rotella** e parla; rilascia e il messaggio parte (a pezzi mentre parli). Poi la risposta a schermo e,
  se il suono e' acceso, letta dall'altoparlante. **Gira la rotella** per scorrere il testo.
- **Un clic**: riascolta l'ultima risposta; se non ce n'e', chiede al PC il riepilogo dell'assistente e lo mostra.
- **Due clic**: menu (Aggiorna, Suono acceso/spento, Spegni, Chiudi); si sceglie girando e si conferma con un clic.
- **Sblocco**: il primo messaggio del giorno comincia con la frase di sblocco; il PC sblocca fino a mezzanotte.
- **Spegnere**: menu > Spegni, col cavo staccato (col cavo collegato l'alimentazione resta e lo schermo lo dice). Tenere
  premuta la rotella non spegne niente: il firmware usa la pressione lunga solo per registrare.
- Ogni passo lascia una riga nella fascia gialla, anche quando riesce; un errore dice la fase e il codice.

## Componenti e licenze

`components/` contiene una copia dei componenti di https://github.com/Seeed-Studio/SenseCAP-Watcher-Firmware (Apache 2.0)
e di LVGL 8.4.0 (MIT): origine, commit e cambi in `components/LEGGIMI.md`. Il resto del codice riusa i moduli del firmware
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

Dopo, gli aggiornamenti arrivano via wifi: menu > Aggiorna, con il Watcher sbloccato. Il programma nuovo parte "in prova" e
resta solo se arriva a parlare col PC; altrimenti al riavvio torna il precedente.

Per tornare al firmware di Seeed: riscrivere la copia del punto 1, oppure il firmware di fabbrica che Seeed pubblica.
