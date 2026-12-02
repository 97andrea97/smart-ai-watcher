// Voce del Watcher (29/11/2026, giro 1). Il codec lo apre una volta bsp_codec_init() all'avvio (main.c, come board_init del
// firmware di fabbrica); qui si usano solo le funzioni pubbliche del pacchetto Seeed, lette sul sorgente (sensecap-watcher.c):
// - bsp_codec_set_fs(frequenza, bit, canali): chiude e riapre altoparlante e microfono alla stessa frequenza (il microfono
//   come 2 canali col solo secondo scelto: in uscita un canale);
// - bsp_i2s_read / bsp_i2s_write: leggono e scrivono tutti i byte chiesti (il tempo massimo passato non conta) e mettono in
//   *bytes la lunghezza chiesta comunque: conta solo il codice di ritorno;
// - bsp_codec_mute_set, bsp_codec_volume_set (fermato a 95), bsp_codec_dev_stop (chiude tutti e due).
// Registrare: come __audio_recorder_stream_start / _stop di fabbrica (set_fs a 16 kHz, mute dell'uscita, poi dev_stop).
// Ascoltare: come __audio_player_set_fs di fabbrica (set_fs, mute, mute tolto, volume), poi dev_stop.
#include "voce.h"
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include "esp_log.h"
#include "esp_err.h"
#include "esp_random.h"
#include "esp_heap_caps.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "mbedtls/base64.h"
#include "sensecap-watcher.h"

static const char *TAG = "voce";

#define LETTURA_CAMPIONI 256    // 16 ms a 16 kHz: il tasto si guarda a ogni lettura
// Silenzio in coda prima di chiudere: svuota i buffer DMA dell'uscita (6 x 240 frame, I2S_CHANNEL_DEFAULT_CONFIG), cosi'
// l'ultima parola non si taglia. Sei giri da 256 campioni, circa 100 ms.
#define GIRI_SILENZIO 6

static int16_t blocco[LETTURA_CAMPIONI];   // 512 byte in memoria interna: registrare e ascoltare non succedono mai insieme
static char errore[160];
const char *voce_errore(void) { return errore; }
volatile size_t voce_campioni_pronti = 0;
volatile bool voce_pc_ima = false;

// Il passo fallito e il codice, con la memoria interna libera (sull'orologio l'I2S falliva per memoria: si vede subito).
static void segna(const char *passo, esp_err_t e)
{
    snprintf(errore, sizeof errore, "%s: %s (0x%x)\ninterna %u, DMA %u, PSRAM %uk", passo, esp_err_to_name(e), (unsigned)e,
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA),
             (unsigned)(heap_caps_get_free_size(MALLOC_CAP_SPIRAM) / 1024));
    ESP_LOGE(TAG, "%s", errore);
}

long voce_registra(int16_t *pcm, size_t max_campioni, bool (*continua)(void))
{
    errore[0] = 0;
    esp_err_t e = bsp_codec_set_fs(VOCE_HZ, 16, I2S_SLOT_MODE_MONO);
    if (e != ESP_OK) { segna("apertura microfono", e); bsp_codec_dev_stop(); return -1; }
    bsp_codec_mute_set(true);   // niente fruscio dell'altoparlante nel microfono
    size_t n = 0;
    bool ok = true;
    int32_t picco = 0;
    voce_campioni_pronti = 0;
    while (n < max_campioni && continua()) {
        size_t letti = 0;
        e = bsp_i2s_read(blocco, sizeof blocco, &letti, portMAX_DELAY);
        if (e != ESP_OK) { segna("lettura microfono", e); ok = false; break; }
        size_t k = max_campioni - n < LETTURA_CAMPIONI ? max_campioni - n : LETTURA_CAMPIONI;
        for (size_t f = 0; f < k; f++) {
            int32_t m = blocco[f];
            pcm[n + f] = (int16_t)m;
            if (m < 0) m = -m;
            if (m > picco) picco = m;
        }
        n += k;
        __sync_synchronize();        // i campioni scritti prima del numero che li rende visibili all'altro compito
        voce_campioni_pronti = n;
    }
    bsp_codec_dev_stop();
    // Nel registro solo durata e picco (per capire se il microfono sente), mai l'audio.
    ESP_LOGI(TAG, "registrati %u campioni, picco %ld su 32767%s", (unsigned)n, (long)picco, ok ? "" : ", lettura fallita");
    return ok ? (long)n : -1;
}

// Pausa (29/11/2026, tasto Pausa, come l'orologio): mentre e' vera si suona silenzio senza avanzare, con l'altoparlante aperto.
volatile bool voce_in_pausa = false;
volatile int voce_volume = VOCE_VOLUME;

bool voce_riproduci(const int16_t *pcm, size_t campioni, bool (*continua)(void))
{
    errore[0] = 0;
    esp_err_t e = bsp_codec_set_fs(VOCE_HZ, 16, I2S_SLOT_MODE_MONO);
    if (e != ESP_OK) { segna("apertura altoparlante", e); bsp_codec_dev_stop(); return false; }
    bsp_codec_mute_set(true);
    bsp_codec_mute_set(false);
    if (bsp_codec_volume_set(voce_volume, NULL) != ESP_OK) ESP_LOGW(TAG, "volume non impostato");
    size_t n = 0;
    bool ok = true;
    while (n < campioni && continua()) {
        size_t scritti = 0;
        if (voce_in_pausa) {
            // Silenzio, non il vecchio contenuto del DMA; la voce riprende da dove era.
            memset(blocco, 0, sizeof blocco);
            e = bsp_i2s_write(blocco, sizeof blocco, &scritti, portMAX_DELAY);
            if (e != ESP_OK) { segna("scrittura altoparlante", e); ok = false; break; }
            continue;
        }
        const size_t k = campioni - n < LETTURA_CAMPIONI ? campioni - n : LETTURA_CAMPIONI;
        memcpy(blocco, pcm + n, k * 2);
        e = bsp_i2s_write(blocco, k * 2, &scritti, portMAX_DELAY);
        if (e != ESP_OK) { segna("scrittura altoparlante", e); ok = false; break; }
        n += k;
    }
    memset(blocco, 0, sizeof blocco);
    for (int g = 0; ok && g < GIRI_SILENZIO; g++) { size_t s = 0; bsp_i2s_write(blocco, sizeof blocco, &s, portMAX_DELAY); }
    bsp_codec_mute_set(true);
    bsp_codec_dev_stop();
    ESP_LOGI(TAG, "suonati %u campioni su %u%s", (unsigned)n, (unsigned)campioni, ok ? "" : ", scrittura fallita");
    return ok;
}

// Tono di prova (02/12/2026, tasto Volume, come l'orologio): 150 ms a 880 Hz, ampiezza fissa (circa un terzo del massimo: e' il
// volume del codec a cambiare, non il campione), con 15 ms di salita e di discesa per non fare clic. Scelte nostre.
#define TONO_HZ 880
#define TONO_MS 150
#define TONO_AMPIEZZA 10000.0f
#define DUE_PI 6.2831853f

bool voce_tono(bool (*continua)(void))
{
    const size_t n = (size_t)VOCE_HZ * TONO_MS / 1000;   // 2400 campioni
    int16_t *pcm = (int16_t *)heap_caps_malloc(n * sizeof(int16_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!pcm) return false;
    const size_t bordo = n / 10;
    for (size_t i = 0; i < n; i++) {
        const size_t dal_bordo = i < n - 1 - i ? i : n - 1 - i;
        const float a = dal_bordo < bordo ? TONO_AMPIEZZA * (float)dal_bordo / (float)bordo : TONO_AMPIEZZA;
        pcm[i] = (int16_t)(a * sinf(DUE_PI * (float)TONO_HZ * (float)i / (float)VOCE_HZ));
    }
    const bool ok = voce_riproduci(pcm, n, continua);
    free(pcm);
    return ok;
}

// ---- audio leggero: IMA ADPCM (copia di orologio/main/voce.c, stesso algoritmo e tabelle di pc/adpcm.mjs) ---------------
// Formato di un pezzo: primo campione int16 little endian, indice del passo (0-88), 0, poi un nibble per campione dal
// secondo, prima il basso.
static const int16_t ADPCM_PASSI[] = {
    7, 8, 9, 10, 11, 12, 13, 14, 16, 17, 19, 21, 23, 25, 28, 31, 34, 37, 41, 45, 50, 55, 60, 66, 73, 80, 88, 97, 107, 118,
    130, 143, 157, 173, 190, 209, 230, 253, 279, 307, 337, 371, 408, 449, 494, 544, 598, 658, 724, 796, 876, 963, 1060,
    1166, 1282, 1411, 1552, 1707, 1878, 2066, 2272, 2499, 2749, 3024, 3327, 3660, 4026, 4428, 4871, 5358, 5894, 6484,
    7132, 7845, 8630, 9493, 10442, 11487, 12635, 13899, 15289, 16818, 18500, 20350, 22385, 24623, 27086, 29794, 32767,
};
static const int8_t ADPCM_SALTI[] = { -1, -1, -1, -1, 2, 4, 6, 8, -1, -1, -1, -1, 2, 4, 6, 8 };

static inline int stringi(int v, int a, int b) { return v < a ? a : v > b ? b : v; }

static uint8_t adpcm_codifica_uno(int *pred, int *ind, int s)
{
    int passo = ADPCM_PASSI[*ind];
    int diff = s - *pred;
    uint8_t cod = 0;
    if (diff < 0) { cod = 8; diff = -diff; }
    int vp = passo >> 3;
    if (diff >= passo) { cod |= 4; diff -= passo; vp += passo; }
    passo >>= 1;
    if (diff >= passo) { cod |= 2; diff -= passo; vp += passo; }
    passo >>= 1;
    if (diff >= passo) { cod |= 1; vp += passo; }
    *pred = stringi(cod & 8 ? *pred - vp : *pred + vp, -32768, 32767);
    *ind = stringi(*ind + ADPCM_SALTI[cod], 0, 88);
    return cod;
}

static int adpcm_decodifica_uno(int *pred, int *ind, uint8_t cod)
{
    const int passo = ADPCM_PASSI[*ind];
    int vp = passo >> 3;
    if (cod & 4) vp += passo;
    if (cod & 2) vp += passo >> 1;
    if (cod & 1) vp += passo >> 2;
    *pred = stringi(cod & 8 ? *pred - vp : *pred + vp, -32768, 32767);
    *ind = stringi(*ind + ADPCM_SALTI[cod], 0, 88);
    return *pred;
}

// n campioni -> VOCE_ADPCM_BYTE(n) byte in `d`. `ind` entra con l'indice di partenza ed esce con quello finale.
static size_t adpcm_codifica(const int16_t *x, size_t n, uint8_t *ind, uint8_t *d)
{
    if (n == 0) return 0;
    const size_t lung = VOCE_ADPCM_BYTE(n);
    memset(d, 0, lung);
    int pred = x[0], i = *ind;
    d[0] = (uint8_t)(pred & 0xFF);
    d[1] = (uint8_t)((pred >> 8) & 0xFF);
    d[2] = (uint8_t)i;
    for (size_t k = 1; k < n; k++) {
        const uint8_t c = adpcm_codifica_uno(&pred, &i, x[k]);
        d[4 + ((k - 1) >> 1)] |= ((k - 1) & 1) ? (uint8_t)(c << 4) : c;
    }
    *ind = (uint8_t)i;
    return lung;
}

bool voce_adpcm_decodifica(const uint8_t *d, size_t lung, size_t n, int16_t *pcm)
{
    if (n < 1 || lung != VOCE_ADPCM_BYTE(n) || d[2] > 88 || d[3] != 0) return false;
    int pred = (int16_t)((uint16_t)d[0] | ((uint16_t)d[1] << 8)), i = d[2];
    pcm[0] = (int16_t)pred;
    for (size_t k = 1; k < n; k++) {
        const uint8_t b = d[4 + ((k - 1) >> 1)];
        pcm[k] = (int16_t)adpcm_decodifica_uno(&pred, &i, ((k - 1) & 1) ? (uint8_t)(b >> 4) : (uint8_t)(b & 15));
    }
    return true;
}

// 24 -> 16 kHz (copia di `riduci` dell'orologio): filtro [1 2 1]/4, poi due campioni ogni tre (il primo e la media fra il
// secondo e il terzo). Se il pezzo comincia a un multiplo di 3 fra pezzi non ci sono salti.
static inline int32_t filtro(const int16_t *x, size_t n, size_t i)
{
    const int32_t a = x[i ? i - 1 : i], c = x[i + 1 < n ? i + 1 : i];
    return (a + 2 * (int32_t)x[i] + c) / 4;
}
size_t voce_riduci(const int16_t *x, size_t n, int16_t *y)
{
    size_t m = 0;
    for (size_t i = 0; i < n; i += 3) {
        y[m++] = (int16_t)filtro(x, n, i);
        if (i + 1 < n) y[m++] = (int16_t)((filtro(x, n, i + 1) + filtro(x, n, i + 2 < n ? i + 2 : i + 1)) / 2);
    }
    return m;
}

// ---- pezzi verso il PC (come l'orologio, senza la riduzione: il Watcher registra gia' a 16 kHz) --------------------------

bool voce_giro_apri(voce_giro_t *g)
{
    memset(g, 0, sizeof *g);
    g->cap_json = 4 * ((VOCE_PEZZO_BYTE + 2) / 3) + 160 + VOCE_EXTRA_CAP;
    g->json = heap_caps_malloc(g->cap_json, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!g->json) { ESP_LOGE(TAG, "memoria per il pezzo"); return false; }
    if (voce_pc_ima) {
        g->adpcm = heap_caps_malloc(VOCE_ADPCM_BYTE(VOCE_PEZZO_BYTE / 2), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        g->ima = g->adpcm != NULL;
        if (!g->ima) ESP_LOGW(TAG, "ADPCM: PSRAM, mando PCM");
    }
    snprintf(g->r, sizeof g->r, "%08lx", (unsigned long)esp_random());   // id della registrazione, non un segreto
    return true;
}

void voce_giro_chiudi(voce_giro_t *g)
{
    free(g->json);
    free(g->adpcm);
    g->json = NULL;
    g->adpcm = NULL;
}

ponte_esito_t voce_giro_pezzo(voce_giro_t *g, const int16_t *pcm, size_t campioni, bool fine, char *risposta, size_t cap)
{
    size_t lung = campioni * 2;
    if (!g->json || lung == 0 || lung > VOCE_PEZZO_BYTE) return PONTE_ERRORE;
    const unsigned char *dati = (const unsigned char *)pcm;
    int h;
    if (g->ima) {
        lung = adpcm_codifica(pcm, campioni, &g->ind, g->adpcm);
        dati = g->adpcm;
        h = snprintf(g->json, g->cap_json, "{\"t\":\"voce\"%s,\"r\":\"%s\",\"i\":%d,\"fine\":%s,\"hz\":%d,\"cod\":\"ima\",\"n\":%u,\"pcm\":\"",
                     fine ? g->extra : "", g->r, g->i, fine ? "true" : "false", VOCE_HZ, (unsigned)campioni);
    } else {
        h = snprintf(g->json, g->cap_json, "{\"t\":\"voce\"%s,\"r\":\"%s\",\"i\":%d,\"fine\":%s,\"hz\":%d,\"pcm\":\"",
                     fine ? g->extra : "", g->r, g->i, fine ? "true" : "false", VOCE_HZ);
    }
    if (h < 0 || (size_t)h >= g->cap_json) return PONTE_ERRORE;
    size_t scritti = 0;
    if (h < 0 || mbedtls_base64_encode((unsigned char *)g->json + h, g->cap_json - (size_t)h - 3, &scritti, dati, lung) != 0) return PONTE_ERRORE;
    memcpy(g->json + h + scritti, "\"}", 3);
    const TickType_t t0 = xTaskGetTickCount();
    ponte_esito_t esito = ponte_manda(g->json, (size_t)h + scritti + 2, fine, risposta, cap);
    if (!fine && esito == PONTE_OK) {
        g->byte_inviati += (uint32_t)((size_t)h + scritti + 2);
        g->ms_invio += (uint32_t)((xTaskGetTickCount() - t0) * portTICK_PERIOD_MS);
    }
    if (esito != PONTE_OK) ESP_LOGW(TAG, "pezzo %d%s: %s", g->i + 1, fine ? " (ultimo)" : "", ponte_esito_testo(esito));
    else g->i++;
    return esito;
}

ponte_esito_t voce_spedisci(const int16_t *pcm, size_t campioni, const char *extra, char *risposta, size_t cap)
{
    if (campioni == 0) return PONTE_ERRORE;
    voce_giro_t g;
    if (!voce_giro_apri(&g)) return PONTE_ERRORE;
    if (extra) snprintf(g.extra, sizeof g.extra, "%s", extra);
    const size_t per_pezzo = VOCE_PEZZO_BYTE / 2;
    ponte_esito_t esito = PONTE_ERRORE;
    for (size_t da = 0; da < campioni; da += per_pezzo) {
        const size_t n = campioni - da < per_pezzo ? campioni - da : per_pezzo;
        esito = voce_giro_pezzo(&g, pcm + da, n, da + n >= campioni, risposta, cap);
        if (esito != PONTE_OK) break;
    }
    voce_giro_chiudi(&g);
    return esito;
}
