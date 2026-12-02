// Voce del Watcher (29/11/2026, giro 1): microfono, altoparlante e invio dell'audio al PC a pezzi (PROTOCOLLO.md del PC,
// "Voce dall'orologio": stesso protocollo, il PC sa da quale dispositivo arriva la busta).
//
// Audio con il pacchetto della scheda Seeed, come il registratore e il lettore del firmware di fabbrica (app_audio_recorder.c,
// app_audio_player.c di examples/factory_firmware): bus I2S0 a 16 kHz, 16 bit, mono (DRV_AUDIO_SAMPLE_RATE, sensecap-watcher.h),
// microfono ES7243/ES7243E, altoparlante ES8311. Una sola frequenza per registrare e per ascoltare: la risposta letta, che il PC
// manda a 24 kHz, si riduce a 16 kHz qui (voce_riduci). Cosi' il bus non cambia mai frequenza: un cambio per volta.
#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "rete.h"

#define VOCE_HZ 16000
// Durata massima: VOCE_OROLOGIO_MAX_S in pc/regole.mjs (60 s, 1,92 MB nella PSRAM a 16 kHz).
#define VOCE_MAX_S 60
// Un pezzo in salita: 4 s di audio (128 000 byte, circa 171 KB in base64), sotto la busta massima del ponte (1 MiB).
#define VOCE_PEZZO_BYTE (4 * VOCE_HZ * 2)
// Risposta del PC a voce_stato: VOCE_OROLOGIO_MAX_CARATTERI_* in pc/regole.mjs sono calcolati su 8192 byte.
#define RISPOSTA_VOCE_CAP 8192
// La risposta letta arriva dal PC a 24 kHz (VOCE_OROLOGIO_AUDIO_HZ), a pezzi di PCM da 4 s (VOCE_OROLOGIO_AUDIO_PEZZO_BYTE,
// 192 000 byte) o di ADPCM da 2 s (VOCE_OROLOGIO_AUDIO_PEZZO_CAMPIONI_ADPCM, 48 000 campioni).
#define VOCE_PC_HZ 24000
#define VOCE_PC_PEZZO_BYTE (4 * VOCE_PC_HZ * 2)
#define VOCE_AUDIO_ADPCM_CAMPIONI (2 * VOCE_PC_HZ)
// Il JSON di un pezzo della risposta letta: il PCM piu' grande in base64 piu' il resto e lo zero finale. Nella PSRAM.
#define RISPOSTA_AUDIO_CAP (4 * ((VOCE_PC_PEZZO_BYTE + 2) / 3) + 512)
// Volume dell'altoparlante (0-100, il pacchetto lo ferma a 95). Scelta nostra da provare: 70 come l'orologio.
// Dal 02/12/2026 si sceglie nelle Impostazioni (tasto Volume, livelli VOLUME_LIVELLI in main.c, salvato in NVS): questo e' il
// volume di partenza, lo stesso di prima.
#define VOCE_VOLUME 70
// Il volume in uso (0-95): lo scrivono l'avvio e il tasto Volume (compito di LVGL), lo legge voce_riproduci a ogni apertura
// dell'altoparlante (voce, punto, tono di prova).
extern volatile int voce_volume;
// Sotto questa durata la pressione della rotella e' un clic, non un messaggio: l'audio si butta senza dire niente.
#define VOCE_MIN_MS 500

// Audio a pezzi mentre registra: un pezzo parte appena ci sono VOCE_FLUSSO_MIN_MS di audio nuovo (fino a VOCE_PEZZO_BYTE);
// VOCE_FLUSSO_RISERVA_MS restano sempre per il rilascio, cosi' l'ultimo pezzo (fine:true) non e' mai vuoto. Come l'orologio.
#define VOCE_FLUSSO_MIN_MS 1000
#define VOCE_FLUSSO_RISERVA_MS 100
// Audio leggero (PROTOCOLLO.md "Audio leggero"): IMA ADPCM a 4 bit, un quarto del PCM. Il Watcher registra gia' a 16 kHz: in
// salita nessuna riduzione. Si usa solo se il PC l'ha annunciato (`"cod":"ima"` in una sua risposta): voce_pc_ima.
#define VOCE_ADPCM_BYTE(n) ((n) == 0 ? 0 : 4 + (n) / 2)
extern volatile bool voce_pc_ima;

// L'ultimo passo fallito del microfono o dell'altoparlante, con il codice, per lo schermo (vuoto se nessuno).
const char *voce_errore(void);
// Registra in `pcm` (mono, VOCE_HZ, 16 bit) finche' continua() dice true o il posto finisce. Torna i campioni scritti,
// oppure -1 se il microfono non si apre o non si legge (il passo in voce_errore()).
long voce_registra(int16_t *pcm, size_t max_campioni, bool (*continua)(void));
// Campioni gia' scritti in `pcm` dalla registrazione in corso, per mandarli mentre si registra.
extern volatile size_t voce_campioni_pronti;
// Campi in piu' dell'ultimo pezzo (02/12/2026 sera, come l'orologio; PROTOCOLLO.md del PC "Risposte e motore dal dispositivo"): a
// chi risponde (`,"f":"<id>","g":"D1"`) o quale motore (`,"mod":"locale"`). Comincia con la virgola; vuoto = come prima.
#define VOCE_EXTRA_CAP 80
// Manda tutta la registrazione al PC a pezzi; solo l'ultimo aspetta la risposta, che finisce in `risposta`. `extra`: i campi in
// piu' dell'ultimo pezzo, o NULL.
ponte_esito_t voce_spedisci(const int16_t *pcm, size_t campioni, const char *extra, char *risposta, size_t cap);
// Un giro di pezzi: stesso id `r`, indice che cresce, JSON nella PSRAM.
typedef struct {
    char r[9];
    int i;
    char *json;
    size_t cap_json;
    bool ima;
    uint8_t ind;          // indice del passo ADPCM alla fine del pezzo prima
    uint8_t *adpcm;       // pezzo codificato, nella PSRAM
    uint32_t byte_inviati, ms_invio;   // per la banda in salita (telemetria)
    char extra[VOCE_EXTRA_CAP];        // i campi in piu' dell'ultimo pezzo; voce_giro_apri lo lascia vuoto
} voce_giro_t;
bool voce_giro_apri(voce_giro_t *g);
// Manda `campioni` (al massimo VOCE_PEZZO_BYTE / 2) come pezzo successivo del giro; con fine=true aspetta la risposta.
ponte_esito_t voce_giro_pezzo(voce_giro_t *g, const int16_t *pcm, size_t campioni, bool fine, char *risposta, size_t cap);
void voce_giro_chiudi(voce_giro_t *g);
// Fa sentire `pcm` (mono, VOCE_HZ, 16 bit) dall'altoparlante finche' continua() dice true. false se non si apre o non si
// scrive (il passo in voce_errore()). Con voce_in_pausa vera suona silenzio senza avanzare (tasto Pausa, come l'orologio).
extern volatile bool voce_in_pausa;
bool voce_riproduci(const int16_t *pcm, size_t campioni, bool (*continua)(void));
// Tono di prova del tasto Volume (02/12/2026, come l'orologio): un bip breve al volume in uso, con voce_riproduci (4,8 KB nella
// PSRAM, liberati subito). Il codec lo deve aver gia' preso chi chiama (codec_libero in main.c). false se manca la memoria o
// l'altoparlante non si apre.
bool voce_tono(bool (*continua)(void));
// Decodifica un pezzo ADPCM di `n` campioni in `pcm`. false se la lunghezza o l'intestazione non tornano.
bool voce_adpcm_decodifica(const uint8_t *dati, size_t lung, size_t n, int16_t *pcm);
// 24 -> 16 kHz: `n` campioni di `x` diventano circa 2n/3 in `y` (torna quanti). Senza salti fra pezzi lunghi un multiplo di 3.
size_t voce_riduci(const int16_t *x, size_t n, int16_t *y);
