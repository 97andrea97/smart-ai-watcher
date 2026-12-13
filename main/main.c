// smart-AI, firmware del SenseCAP Watcher W1-A (Seeed).
//
// Giro 1 (29/11/2026): schermo con versione e stato; abbinamento col cavo (seriale.c, stessi comandi dell'orologio); wifi e
// ponte (rete.c, copia di quello dell'orologio); sblocco con la frase detta nel primo messaggio del giorno; rotella tenuta
// premuta = parla, rilasciata = invia; poi la risposta a schermo e dall'altoparlante.
// Giro 2 (29/11/2026, "il Watcher allo stesso livello dell'orologio"): la stessa interfaccia del firmware dell'orologio
// (orologio/main/main.c a 606abbf), adattata allo schermo tondo da 412 px e a cio' che il Watcher ha e non ha:
// - schermata dell'assistente a quattro sezioni coi colori dell'orologio, voci toccabili, "Letto", Ripeti, Pausa, Velocizza,
//   e il pannello della risposta sopra;
// - Impostazioni dal tasto con la rotella in alto a sinistra (Indietro, Suono, Volume, Consumo, Aggiorna, Stato, Blocca,
//   Spegni);
// - al posto della vibrazione (il Watcher non ha il motorino) una luce tenue che resta accesa finche' la risposta o il punto
//   nuovo non sono stati visti; mai una luce mentre si parla;
// - schermo spento davvero (luce a zero, pannello spento, LVGL senza ridisegni) e acceso solo da chi usa il Watcher.
// La rotella: tenuta premuta = parla (anche a schermo spento e da bloccato), un clic = accende o spegne lo schermo (come PWR
// dell'orologio), girata = scorre cio' che si vede. Il doppio clic non c'e' piu': il menu e' diventato le Impostazioni.
// Protocollo: PROTOCOLLO.md del PC, lo stesso dell'orologio (il ponte dice al PC quale dispositivo manda la busta).
// Nessun segreto nel codice: wifi, indirizzo del ponte, gettone e chiave delle buste li scrive l'app col cavo (memoria.c).
//
// Lo schermo tondo: tutto cio' che si legge o si tocca sta dentro il cerchio. La zona dei contenuti (schermata
// dell'assistente, Impostazioni, pannello della risposta) e' un rettangolo di AREA_L x AREA_H da y AREA_Y: a y 346 il
// cerchio e' largo 312 px, quindi gli angoli in basso restano dentro.
// Ogni nome di LVGL 8.4, del pacchetto della scheda e di ESP-IDF v5.2.1 e' letto sul sorgente (seeed/lvgl, seeed/
// sensecap-watcher, esp_lcd_panel_ops.h di v5.2.1).

#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <stdint.h>
#include <time.h>
#include <sys/time.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "esp_app_desc.h"
#include "esp_system.h"
#include "esp_pm.h"
#include "esp_heap_caps.h"
#include "cJSON.h"
#include "mbedtls/base64.h"
#include "esp_random.h"
#include "sensecap-watcher.h"
#include "memoria.h"
#include "rete.h"
#include "telefono.h"
#include "seriale.h"
#include "aggiorna.h"
#include "batteria.h"
#include "voce.h"
#include "telemetria.h"
#include "wifi_schermo.h"

static const char *TAG = "smart-ai";

// ---- misure dello schermo e tempi (assolute: dipendono dallo schermo tondo da 412 px e dalla mano di chi lo usa) ----------
#define LUMINOSITA        80        // percento, scelta nostra da provare (il firmware di fabbrica parte da 50)
// Lo schermo si spegne dopo SCHERMO_SPENTO_DOPO_MS senza tocchi ne' rotella: 60 s come l'orologio (scelta del 03/12/2026, erano 30 s).
#define SCHERMO_SPENTO_DOPO_MS 60000
#define PASSO_TASTO_MS    10
#define TASTO_STABILE     3         // tre letture uguali di fila, come il filtro dell'orologio
#define PASSO_SCORRI_PX   40        // un passo della rotella sposta il testo di circa due righe
#define AREA_L            300
#define AREA_H            200
#define AREA_Y            146
#define FASCIA_MAX_CAR    72        // come l'orologio: una nota piu' lunga va nel pannello, non nella fascia
#define COLORE_TESTO      0xFFFFFF
#define COLORE_STATO      0x9AA5B1
#define COLORE_TENUE      0x9AA5B1
#define COLORE_BATT_BASSA 0xE06C5A
#define COLORE_TASTO      0x1E4B5E
#define COLORE_VOCE       0x1E2A33
// Lo schermo di blocco dice le due strade (come l'orologio) e mai la frase.
#define TESTO_BLOCCATO    "Disegna il gesto, o tieni premuta\nla rotella e di' la frase"
#define TESTO_DA_ABBINARE "Da abbinare: cavo nella presa USB-C sotto,\napp smart-AI > Impostazioni > Orologio"
// Batteria bassa: sotto questa percentuale, senza cavo, la riga di stato diventa rossa (come l'orologio).
#define BATTERIA_BASSA_PERCENTO 20

// ---- stato condiviso ------------------------------------------------------------------------------
static lv_obj_t *l_stato, *l_ora, *l_fascia, *velo;
// di_fondo: chiesta da sola (punto, visto): se la rete manca non si scrive niente nella fascia. 160: come l'orologio.
typedef struct { char json[160]; bool di_fondo; } richiesta_t;
static QueueHandle_t richieste = NULL;     // messaggi JSON da spedire al PC, uno per volta (dialogo)
static TaskHandle_t compito_veglia = NULL;
static volatile bool sbloccato = false;
static volatile int64_t scade_s = 0;       // fino a quando il PC ci considera sbloccati (mezzanotte del PC), secondi dall'epoca
static volatile int stato_pc = 0;          // 0 non ancora sentito, 1 risponde, 2 non risponde
static volatile bool schermo_acceso = true;
static volatile uint32_t ultima_attivita = 0;
static volatile uint32_t acceso_ms = 0, acceso_dal = 0;   // millisecondi di schermo acceso, per "batt"
static batteria_t batt = { -1, -1, false };
static volatile bool tasto_giu = false;    // la rotella e' premuta (filtrata); la legge chi registra e chi suona
static volatile int32_t passi_rotella = 0; // giri della rotella non ancora usati (+ destra, - sinistra)
static volatile bool voce_occupata = false;   // la voce lavora: la telemetria e il punto aspettano
static volatile bool audio_in_uso = false;    // si scarica o si suona una risposta: una pressione la ferma (e non e' un clic)
static volatile bool scarico_in_corso = false;   // si scarica un aggiornamento: lo schermo non si spegne da solo
// Il codec e' uno solo per microfono e altoparlante: lo tiene chi registra (`orecchio`) o chi suona (`parla`), mai tutti e due.
static SemaphoreHandle_t codec_libero = NULL;
static volatile bool ascolta_richiesta = false;
static volatile bool ascoltabile = false;     // la risposta mostrata ha la voce pronta sul PC (id_voce): Ripeti funziona
static volatile int32_t ascolto_s = -1;       // secondi della registrazione in corso, -1 = nessuna
static TaskHandle_t compito_orecchio = NULL;
// Richieste a veglia (dai tocchi e dalla rotella): accendere o spegnere lo schermo, spegnere il Watcher. Le fa veglia, che
// puo' tenere il blocco di LVGL per un ridisegno intero (una callback di LVGL non puo').
static volatile bool sveglia_chiesta = false, buio_chiesto = false, spegni_chiesto = false;
// Modalita' (memoria.h): la scrive il compito di LVGL (Impostazioni), la leggono la voce e il dialogo.
static volatile int modalita = MODALITA_LUCE;
static volatile int consumo = CONSUMO_RISPARMIO;
static volatile int velocita = 0;
// Volume dell'altoparlante (02/12/2026, Impostazioni, come l'orologio): un tocco passa al livello dopo in VOLUME_LIVELLI, salvato
// in NVS come la velocita' e tenuto anche dopo un aggiornamento del firmware. Vale per ogni cosa che suona (voce_volume, voce.c).
// L'orologio arriva a 100: qui il massimo e' 95, il tetto del pacchetto della scheda (bsp_codec_volume_set, contro la distorsione).
// Al tocco un bip di prova al volume nuovo, suonato da `parla` (prova_volume_richiesta) solo col codec libero e non in Silenzioso.
static const int VOLUME_LIVELLI[VOLUME_N] = { 40, 55, 70, 85, 95 };
static volatile int livello_volume = VOLUME_PARTENZA;
static volatile bool prova_volume_richiesta = false;
static volatile bool in_impostazioni = false;
static lv_obj_t *assistente = NULL, *impostazioni = NULL, *tasto_ingranaggio = NULL, *griglia = NULL;
static lv_obj_t *tasto_silenzio = NULL, *icona_silenzio = NULL;   // il tasto veloce della voce (03/12/2026), piu' sotto
static lv_obj_t *tasto_modalita_testo = NULL, *tasto_consumo_testo = NULL, *tasto_volume_testo = NULL;
// Pannello della risposta: l'ultima risposta (testo_voce), scorrevole, con Chiudi. Sta sopra la schermata dell'assistente,
// come sull'orologio. Niente tempi ne' modello sullo schermo (13/12/2026): vanno al PC e nel registro.
static lv_obj_t *pannello_voce = NULL, *testo_voce = NULL;
static size_t schermo_base = 0;     // lunghezza della risposta, prima delle righe sulla voce
static volatile bool punto_da_chiedere = false;
static volatile bool leggendo = false;
static volatile uint32_t pausa_dal = 0;
static volatile bool ferma_ascolto = false;   // Chiudi o Ripeti fermano la lettura in corso

static uint32_t adesso_ms(void) { return (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS); }

static void sveglia_veglia(void) { if (compito_veglia) xTaskNotifyGive(compito_veglia); }

// ---- luce (29/11/2026, al posto della vibrazione dell'orologio) -------------------------------------------------------
// Richiesta del proprietario: "nessuna luce mentre parlo; una luce va bene solo quando ricevo una risposta o un avviso".
// La luce si accende per un motivo (bit di `luce`) e resta accesa finche' quel motivo non e' stato visto:
// - LUCE_RISPOSTA: una risposta nuova, in Luce e in Volume; si spegne quando il pannello della risposta resta PUNTO_VISTO_MS
//   sullo schermo acceso, quando la risposta e' stata ascoltata fino in fondo, o con Chiudi;
// - LUCE_PUNTO: un punto nuovo dell'assistente con la voce, in Luce e in Volume; si spegne col "visto" (lo stesso del PC),
//   con la lettura del punto o con Letto.
// Un lampo (lampo_fino) e' un segno breve: la scelta di una modalita' e, una volta per discesa, la batteria bassa.
// Mai durante la registrazione (rotella giu' o "Ti ascolto"): la luce la decide solo il compito `comandi`, ogni 10 ms.
// Colori tenui e calmi, mai rossi: verde acqua per gli avvisi, ambra per la batteria. Valori 0-255 del WS2812, bassi apposta
// (scelta nostra da provare al buio: deve vedersi senza illuminare la stanza).
#define LUCE_RISPOSTA 1u
#define LUCE_PUNTO    2u
#define LUCE_AVVISO_R 0
#define LUCE_AVVISO_G 10
#define LUCE_AVVISO_B 7
#define LUCE_BATTERIA_R 12
#define LUCE_BATTERIA_G 6
#define LUCE_BATTERIA_B 0
#define LAMPO_MS 1200
static volatile uint32_t luce = 0;
static volatile uint32_t lampo_fino = 0;      // 0 = nessun lampo
static volatile bool lampo_batteria = false;  // il lampo in corso e' quello della batteria (ambra)

static void luce_accendi(uint32_t motivo)
{
    if (modalita == MODALITA_SILENZIOSO) return;
    __atomic_or_fetch(&luce, motivo, __ATOMIC_RELAXED);
}

static void luce_spegni(uint32_t motivo) { __atomic_and_fetch(&luce, ~motivo, __ATOMIC_RELAXED); }

static void lampo(bool batteria)
{
    lampo_batteria = batteria;
    lampo_fino = (adesso_ms() + LAMPO_MS) | 1;
}

// ---- schermo (le funzioni *_bloccato vanno chiamate con il blocco di LVGL preso) --------------------

static void visibile(lv_obj_t *o, bool si)
{
    if (!o) return;
    if (si) lv_obj_clear_flag(o, LV_OBJ_FLAG_HIDDEN);
    else lv_obj_add_flag(o, LV_OBJ_FLAG_HIDDEN);
}

static bool in_vista(lv_obj_t *o) { return o && !lv_obj_has_flag(o, LV_OBJ_FLAG_HIDDEN); }

// In linea col PC: dalla wifi o, dall'08/12/2026, dal telefono via Bluetooth (con la wifi spenta e' l'unica via).
static bool in_linea_rete(void) { return rete_fase() == RETE_COLLEGATA || telefono_pronto(); }

// Riga di stato (batteria, wifi, PC), ora, e cosa si vede (come aggiorna_bloccato dell'orologio).
static void aggiorna_bloccato(void)
{
    const char *w;
    switch (rete_fase()) {
        case RETE_COLLEGATA: w = "wifi ok"; break;
        case RETE_IN_COLLEGAMENTO: w = "wifi..."; break;
        case RETE_NESSUNA_SALVATA: w = "nessun wifi"; break;
        default: w = telefono_pronto() ? "telefono ok" : "wifi spento"; break;
    }
    const char *p = stato_pc == 1 ? "PC ok" : stato_pc == 2 ? "PC no" : "PC ?";
    char b[16] = "--%";
    if (batt.percento >= 0) snprintf(b, sizeof b, "%d%%%s", batt.percento, batt.cavo ? "+" : "");
    lv_label_set_text_fmt(l_stato, "%s   %s   %s", b, w, p);
    const bool bassa = batt.percento >= 0 && batt.percento <= BATTERIA_BASSA_PERCENTO && !batt.cavo;
    lv_obj_set_style_text_color(l_stato, lv_color_hex(bassa ? COLORE_BATT_BASSA : COLORE_STATO), 0);
    const time_t adesso = time(NULL);
    struct tm t;
    localtime_r(&adesso, &t);
    if (t.tm_year + 1900 >= 2025) lv_label_set_text_fmt(l_ora, "%02d:%02d", t.tm_hour, t.tm_min);
    else lv_label_set_text(l_ora, "--:--");   // ora non ancora presa (wifi o PC via telefono)
    const bool abbinato = memoria_abbinato();
    if (!(abbinato && sbloccato)) in_impostazioni = false;   // bloccato: le Impostazioni si chiudono con lo schermo
    visibile(assistente, abbinato && sbloccato && !in_impostazioni);
    visibile(impostazioni, abbinato && sbloccato && in_impostazioni);
    visibile(tasto_ingranaggio, abbinato && sbloccato && !in_impostazioni);   // dentro c'e' Indietro
    visibile(tasto_silenzio, abbinato && sbloccato && !in_impostazioni);      // come la rotella
    visibile(griglia, abbinato && !sbloccato);   // il gesto serve solo da bloccato (e da abbinato)
    if (!(abbinato && sbloccato)) visibile(pannello_voce, false);
}

// Schermo spento davvero (come l'orologio dal 29/11/2026): luce a zero, pannello spento (esp_lcd_panel_disp_on_off: il
// pilota esp_lcd_spd2010 non ha il riposo, disp_sleep, e risponderebbe ESP_ERR_NOT_SUPPORTED; DISPOFF e' quello che offre)
// e LVGL senza ridisegni (lv_disp_enable_invalidation, lv_disp.h di LVGL 8.4: le etichette cambiano solo in memoria).
// Riaccendendo: pannello acceso, riga di stato aggiornata, tutto ridisegnato (lv_refr_now) e solo dopo la luce, cosi' non si
// vede l'immagine vecchia. Il velo (sopra tutto, in lv_layer_top) assorbe i tocchi a schermo spento: un tocco riaccende e
// basta, senza arrivare ai tasti sotto. Il comando al pannello aspetta da solo i trasferimenti in corso (esp_lcd, SPI).
static void accendi_bloccato(void)
{
    ultima_attivita = adesso_ms();
    lv_disp_trig_activity(NULL);
    if (schermo_acceso) return;
    esp_lcd_panel_handle_t pannello = bsp_lcd_get_panel_handle();
    if (pannello && esp_lcd_panel_disp_on_off(pannello, true) != ESP_OK) ESP_LOGW(TAG, "pannello: accensione non riuscita");
    lv_disp_enable_invalidation(NULL, true);
    lv_obj_add_flag(velo, LV_OBJ_FLAG_HIDDEN);
    aggiorna_bloccato();                      // ora e batteria di adesso, non di quando si e' spento
    lv_obj_invalidate(lv_scr_act());
    lv_refr_now(NULL);
    bsp_lcd_brightness_set(LUMINOSITA);
    acceso_dal = adesso_ms();
    schermo_acceso = true;
    punto_da_chiedere = true;   // la schermata dell'assistente si aggiorna appena lo schermo si riaccende
}

static void spegni_bloccato(void)
{
    if (!schermo_acceso) return;
    lv_obj_clear_flag(velo, LV_OBJ_FLAG_HIDDEN);
    bsp_lcd_brightness_set(0);
    lv_disp_enable_invalidation(NULL, false);
    esp_lcd_panel_handle_t pannello = bsp_lcd_get_panel_handle();
    if (pannello && esp_lcd_panel_disp_on_off(pannello, false) != ESP_OK) ESP_LOGW(TAG, "pannello: spegnimento non riuscito");
    acceso_ms += adesso_ms() - acceso_dal;
    schermo_acceso = false;
}

static uint32_t secondi_acceso(void)
{
    uint32_t ms = acceso_ms;
    if (schermo_acceso) ms += adesso_ms() - acceso_dal;
    return ms / 1000;
}

// La fascia: due righe sopra la zona dei contenuti, con cio' che il Watcher sta facendo o l'ultimo errore. Non riaccende lo
// schermo (a schermo spento il testo cambia solo in memoria e si vede alla prossima accensione).
__attribute__((noinline)) static void fascia(const char *testo)
{
    lvgl_port_lock(0);
    lv_label_set_text(l_fascia, testo);
    lvgl_port_unlock();
}

// Un errore nella fascia, e al PC con tutto il testo (telemetria.c).
static void errore(const char *origine, const char *testo)
{
    telemetria_errore(origine, testo);
    fascia(testo);
}

static void segna_pc(ponte_esito_t e)
{
    stato_pc = e == PONTE_OK ? 1 : (e == PONTE_SENZA_RETE || e == PONTE_NON_ABBINATO) ? stato_pc : 2;
}

static lv_obj_t *etichetta(lv_obj_t *genitore, const lv_font_t *f, uint32_t colore, int larghezza, int y)
{
    lv_obj_t *l = lv_label_create(genitore);
    lv_obj_set_width(l, larghezza);
    lv_label_set_long_mode(l, LV_LABEL_LONG_WRAP);
    lv_obj_set_style_text_align(l, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_set_style_text_font(l, f, 0);
    lv_obj_set_style_text_color(l, lv_color_hex(colore), 0);
    lv_obj_align(l, LV_ALIGN_TOP_MID, 0, y);
    return l;
}

// Il pannello della risposta. `apri`: lo mostra (risposta arrivata) e torna in cima; a schermo spento si apre in memoria e
// lo schermo NON si riaccende (come l'orologio: la risposta si vede alla prossima accensione). Senza, cambia solo il testo.
static void mostra_voce(const char *testo, bool apri)
{
    lvgl_port_lock(0);
    lv_label_set_text(testo_voce, testo);
    if (apri) {
        visibile(pannello_voce, true);
        lv_obj_scroll_to_y(pannello_voce, 0, LV_ANIM_OFF);
    }
    lvgl_port_unlock();
}

// Lo sblocco e' riuscito (frase, o il PC dice che e' gia' sbloccato): da qui lo schermo e' quello dell'assistente, subito.
// Da un compito, mai da una callback di LVGL.
static void sblocco_riuscito(void)
{
    sbloccato = true;
    rete_per_sblocco(false);   // da qui la wifi torna alla scelta delle Impostazioni
    punto_da_chiedere = true;
    lvgl_port_lock(0);
    aggiorna_bloccato();
    lvgl_port_unlock();
}

static void cambiato_dal_cavo(void)
{
    lvgl_port_lock(0);
    aggiorna_bloccato();
    lv_label_set_text(l_fascia, memoria_abbinato() ? "Abbinato o wifi cambiato: riavvio in arrivo" : TESTO_DA_ABBINARE);
    lvgl_port_unlock();
}

// true se il messaggio e' in coda. La copia sulla pila si azzera sempre (come l'orologio).
static bool spedisci_come(const char *json, bool di_fondo)
{
    richiesta_t r;
    strncpy(r.json, json, sizeof r.json - 1);
    r.json[sizeof r.json - 1] = 0;
    r.di_fondo = di_fondo;
    const bool ok = xQueueSend(richieste, &r, 0) == pdTRUE;
    memset(r.json, 0, sizeof r.json);
    return ok;
}

static bool spedisci(const char *json) { return spedisci_come(json, false); }

// Aggiunge "batt" a un messaggio per il PC (`json` finisce con '}'), in `fuori` (PROTOCOLLO.md del PC, "Batteria").
#define RICHIESTA_CON_BATTERIA 256
static const char *con_batteria(const char *json, char *fuori, size_t cap)
{
    size_t n = strlen(json);
    if (batt.percento < 0 || n < 2 || json[n - 1] != '}') return json;
    int k = snprintf(fuori, cap, "%.*s,\"batt\":{\"p\":%d,\"c\":%d,\"mv\":%d,\"s\":%d,\"a\":%lu,\"u\":%lu,\"v\":\"%.24s\"}}",
                     (int)(n - 1), json, batt.percento, batt.cavo ? 1 : 0, batt.mv, schermo_acceso ? 1 : 0,
                     (unsigned long)secondi_acceso(), (unsigned long)(xTaskGetTickCount() / configTICK_RATE_HZ),
                     esp_app_get_description()->version);
    if (k < 0 || (size_t)k >= cap) return json;
    return fuori;
}

// ---- Ripeti, Pausa, Velocizza (come l'orologio) -------------------------------------------------------------------
// Due file uguali di tre tasti: sotto il punto della schermata dell'assistente (QUALE_PUNTO) e sotto la risposta nel pannello
// (QUALE_RISPOSTA). Ripeti legge da capo, anche da fermo; se sta leggendo ferma la lettura e ne chiede una nuova. Pausa ferma
// e riprende la lettura in corso (voce_in_pausa, voce.c); da fermo e' spento. Velocizza passa a giro per VELOCITA_PC.
// Alti 44 px (un dito). Le callback girano nel compito di LVGL col blocco preso.
#define QUALE_PUNTO    0
#define QUALE_RISPOSTA 1
#define PAUSA_MAX_MS (2 * 60 * 1000)   // come l'orologio: oltre, la lettura si chiude
static const char *const VELOCITA_PC[VELOCITA_N] = { "1", "1.25", "1.5", "2" };          // il campo "v" di voce_audio
static const char *const VELOCITA_SCRITTA[VELOCITA_N] = { "1x", "1,25x", "1,5x", "2x" };
typedef struct { lv_obj_t *ripeti, *pausa, *pausa_testo, *veloce_testo; } tasti_voce_t;
static tasti_voce_t tasti_voce[2];
static volatile bool punto_ascolta_richiesta = false;   // la voce del punto, chiesta a `parla`
static char punto_id_ascolta[33];

static void abilita(lv_obj_t *o, bool si)
{
    if (!o) return;
    if (si) lv_obj_clear_state(o, LV_STATE_DISABLED);
    else lv_obj_add_state(o, LV_STATE_DISABLED);
}

static void aggiorna_tasti_voce_bloccato(void)
{
    for (int q = 0; q < 2; q++) {
        tasti_voce_t *t = &tasti_voce[q];
        if (!t->pausa) continue;
        abilita(t->pausa, leggendo);
        lv_label_set_text(t->pausa_testo, leggendo && voce_in_pausa ? "Riprendi" : "Pausa");
        lv_label_set_text(t->veloce_testo, VELOCITA_SCRITTA[velocita]);
    }
}

static bool punto_ha_voce(void);   // dalla schermata dell'assistente, piu' sotto

static void tocco_ripeti(lv_event_t *e)
{
    const int q = (int)(intptr_t)lv_event_get_user_data(e);
    if (q == QUALE_PUNTO) {
        if (!punto_ha_voce()) return;
        punto_ascolta_richiesta = true;
    } else {
        if (!ascoltabile) return;
        ascolta_richiesta = true;
    }
    if (leggendo) { voce_in_pausa = false; pausa_dal = 0; ferma_ascolto = true; }   // da capo: la lettura in corso si chiude
}

static void tocco_pausa(lv_event_t *e)
{
    (void)e;
    if (!leggendo) return;
    voce_in_pausa = !voce_in_pausa;
    pausa_dal = voce_in_pausa ? (adesso_ms() | 1) : 0;
    aggiorna_tasti_voce_bloccato();
}

static void tocco_velocita(lv_event_t *e)
{
    (void)e;
    velocita = (velocita + 1) % VELOCITA_N;
    memoria_imposta_velocita(velocita);
    aggiorna_tasti_voce_bloccato();
}

// Un tasto rotondo con la scritta bianca (il tema di LVGL la farebbe del colore del testo del tema).
static lv_obj_t *tasto(lv_obj_t *genitore, const char *testo, lv_event_cb_t cb, int dato, int l, int h, const lv_font_t *f,
                       lv_obj_t **scritta)
{
    lv_obj_t *b = lv_btn_create(genitore);
    lv_obj_set_size(b, l, h);
    lv_obj_set_style_radius(b, h / 2, 0);
    lv_obj_set_style_bg_color(b, lv_color_hex(COLORE_TASTO), 0);
    lv_obj_set_style_opa(b, LV_OPA_40, LV_STATE_DISABLED);
    lv_obj_add_event_cb(b, cb, LV_EVENT_CLICKED, (void *)(intptr_t)dato);
    lv_obj_t *s = lv_label_create(b);
    lv_label_set_text(s, testo);
    lv_obj_set_style_text_font(s, f, 0);
    lv_obj_set_style_text_color(s, lv_color_hex(COLORE_TESTO), 0);
    lv_obj_center(s);
    if (scritta) *scritta = s;
    return b;
}

// Un contenitore senza stile del tema, largo quanto il genitore, che non si tocca e non scorre.
static lv_obj_t *fila(lv_obj_t *genitore, lv_flex_flow_t verso)
{
    lv_obj_t *f = lv_obj_create(genitore);
    lv_obj_remove_style_all(f);
    lv_obj_set_size(f, LV_PCT(100), LV_SIZE_CONTENT);
    lv_obj_set_flex_flow(f, verso);
    lv_obj_clear_flag(f, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_clear_flag(f, LV_OBJ_FLAG_SCROLLABLE);
    return f;
}

static void crea_tasti_voce(lv_obj_t *genitore, int q)
{
    tasti_voce_t *t = &tasti_voce[q];
    lv_obj_t *f = fila(genitore, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(f, LV_FLEX_ALIGN_SPACE_EVENLY, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    t->ripeti = tasto(f, "Ripeti", tocco_ripeti, q, 92, 44, &lv_font_montserrat_16, NULL);
    t->pausa = tasto(f, "Pausa", tocco_pausa, q, 92, 44, &lv_font_montserrat_16, &t->pausa_testo);
    tasto(f, VELOCITA_SCRITTA[velocita], tocco_velocita, q, 92, 44, &lv_font_montserrat_16, &t->veloce_testo);
    abilita(t->ripeti, false);
    abilita(t->pausa, false);
}

// Inizio e fine di una lettura (dal compito `parla`): i tasti cambiano stato, la pausa si azzera.
static void lettura(bool inizio)
{
    leggendo = inizio;
    voce_in_pausa = false;
    pausa_dal = 0;
    lvgl_port_lock(0);
    aggiorna_tasti_voce_bloccato();
    lvgl_port_unlock();
}

// ---- Impostazioni (come l'orologio) -----------------------------------------------------------------------------
// Indietro, Suono, Volume (02/12/2026), Consumo, Aggiorna, Stato, Blocca, Spegni in una lista che scorre, creata una volta e nascosta (nessun
// oggetto nuovo a runtime). Si apre dal tasto con la rotella in alto a sinistra e si chiude da sola quando il Watcher si
// blocca. Spegni (eccezione rispetto all'orologio, che si spegne con PWR tenuto): sul Watcher la rotella tenuta registra.

static const char *nome_modalita(int k)
{
    return k == MODALITA_SILENZIOSO ? "Silenzioso" : k == MODALITA_VOLUME ? "Volume" : "Luce";
}

static const char *nome_consumo(int k) { return k == CONSUMO_IN_ASCOLTO ? "In ascolto" : "Risparmio"; }

// Il segno della scelta: niente in Silenzioso, un lampo della luce degli avvisi in Luce e in Volume.
static void tocco_modalita(lv_event_t *e)
{
    (void)e;
    const int k = modalita == MODALITA_SILENZIOSO ? MODALITA_LUCE : modalita == MODALITA_LUCE ? MODALITA_VOLUME : MODALITA_SILENZIOSO;
    modalita = k;
    memoria_imposta_modalita(k);
    lv_label_set_text_fmt(tasto_modalita_testo, "Suono: %s", nome_modalita(k));
    if (k == MODALITA_SILENZIOSO) { luce = 0; lampo_fino = 0; }
    else lampo(false);
}

static void tocco_consumo(lv_event_t *e)
{
    (void)e;
    const int k = consumo == CONSUMO_RISPARMIO ? CONSUMO_IN_ASCOLTO : CONSUMO_RISPARMIO;
    consumo = k;
    memoria_imposta_consumo(k);
    lv_label_set_text_fmt(tasto_consumo_testo, "Consumo: %s", nome_consumo(k));
}

// "Volume: 70%" (al massimo 12 caratteri).
static void scrivi_volume(char *testo, size_t cap, int k) { snprintf(testo, cap, "Volume: %d%%", VOLUME_LIVELLI[k]); }

// Il livello dopo (dal massimo si torna al minimo), salvato subito come la velocita' (la pila di LVGL e' nella memoria interna dal
// 579cef4: scrivere in NVS da qui e' sicuro). Il segno e' il bip di prova, se si puo' (lo suona `parla`).
static void tocco_volume(lv_event_t *e)
{
    (void)e;
    const int k = (livello_volume + 1) % VOLUME_N;
    livello_volume = k;
    voce_volume = VOLUME_LIVELLI[k];
    memoria_imposta_volume(k);
    char testo[24];
    scrivi_volume(testo, sizeof testo, k);
    lv_label_set_text(tasto_volume_testo, testo);
    if (modalita != MODALITA_SILENZIOSO) prova_volume_richiesta = true;
}

static void tocco_impostazioni(lv_event_t *e)
{
    (void)e;
    in_impostazioni = true;
    visibile(pannello_voce, false);
    lv_obj_scroll_to_y(impostazioni, 0, LV_ANIM_OFF);
    aggiorna_bloccato();
}

static void tocco_impostazioni_indietro(lv_event_t *e)
{
    (void)e;
    in_impostazioni = false;
    aggiorna_bloccato();
}

static void tocco_aggiorna(lv_event_t *e)
{
    (void)e;
    lv_label_set_text(l_fascia, "Chiedo al PC se c'e' un aggiornamento...");
    char json[96];
    snprintf(json, sizeof json, "{\"t\":\"aggiorna\",\"versione\":\"%.40s\"}", esp_app_get_description()->version);
    spedisci(json);
}

// Schermata Wifi (wifi_schermo.c, come l'orologio): aggiungere una rete senza cavo. Mai mentre la voce lavora o si scarica un
// aggiornamento: ferma il giro della wifi. Dalle Impostazioni, e solo con la wifi accesa (dall'08/12/2026 e' spenta di partenza).
static void tocco_wifi(lv_event_t *e)
{
    (void)e;
    if (voce_occupata || scarico_in_corso) { lv_label_set_text(l_fascia, "Wifi: aspetta che finisca"); return; }
    if (!rete_attiva()) { lv_label_set_text(l_fascia, "Accendi prima la wifi"); return; }
    wifi_schermo_apri();
}

// Interruttore Wifi, nelle Impostazioni (08/12/2026, callback di LVGL, blocco gia' preso): accende o spegne la radio, salvato
// subito (di partenza e' spenta). Mai mentre si scarica un aggiornamento: lo spegnimento lo taglierebbe.
static lv_obj_t *tasto_wifi_testo = NULL;
static void tocco_wifi_interruttore(lv_event_t *e)
{
    (void)e;
    if (scarico_in_corso) { lv_label_set_text(l_fascia, "Wifi: aspetta che finisca"); return; }
    const bool si = !rete_attiva();
    rete_imposta_attiva(si);
    lv_label_set_text_fmt(tasto_wifi_testo, "Wifi: %s", si ? "accesa" : "spenta");
}

static void tocco_stato(lv_event_t *e) { (void)e; lv_label_set_text(l_fascia, "Chiedo al PC..."); spedisci("{\"t\":\"stato\"}"); }
static void tocco_blocca(lv_event_t *e) { (void)e; spedisci("{\"t\":\"blocca\"}"); }
static void tocco_spegni(lv_event_t *e) { (void)e; spegni_chiesto = true; sveglia_veglia(); }

// Chi risponde ai messaggi nuovi (memoria.h, MOTORE_*), come la scelta sopra il messaggio nell'app. Dal 03/12/2026 (come
// l'orologio) il tasto sta nelle Impostazioni e passa fra Claude, Locale, Scaleway e Claude API, quelli che il PC offre (punto->loc,
// punto->cl); c'e' solo se il PC ne offre almeno uno oltre a Claude. Qui in alto perche' le Impostazioni si disegnano prima del
// punto; motore_offerto e tocco_motore stanno dopo. La scrive il compito di LVGL, la legge `parla`.
static volatile int motore_scelto = MOTORE_CLAUDE;
static lv_obj_t *tasto_motore = NULL, *tasto_motore_testo = NULL;
static const char *const MOTORE_NOMI[MOTORE_N] = { "Claude", "Locale", "Scaleway", "Claude API", "Google" };
static const char *const MOTORE_MOD[MOTORE_N] = { "claude", "locale", "scaleway", "claude-api", "google" };   // il campo `mod` per il PC
static void tocco_motore(lv_event_t *e);
// Modello ed effort (08/12/2026, come l'orologio e l'app): la posizione nell'elenco del PC (punto->mv del motore, punto->ef), -1 =
// decide il PC. Uno per motore, salvati nel Watcher; l'effort vale solo per Claude. Li scrive il compito di LVGL, li legge `parla`.
static volatile int8_t modello_scelto[MOTORE_N] = { -1, -1, -1, -1, -1 };
static volatile int8_t effort_scelto = -1;
static lv_obj_t *tasto_modello = NULL, *tasto_modello_testo = NULL, *tasto_effort = NULL, *tasto_effort_testo = NULL;
static void tocco_modello(lv_event_t *e);
static void tocco_effort(lv_event_t *e);

static lv_obj_t *tasto_impostazione(const char *testo, lv_event_cb_t cb, lv_obj_t **scritta)
{
    return tasto(impostazioni, testo, cb, 0, 260, 48, &lv_font_montserrat_18, scritta);
}

static void disegna_impostazioni(lv_obj_t *schermo)
{
    impostazioni = lv_obj_create(schermo);
    lv_obj_remove_style_all(impostazioni);
    lv_obj_set_size(impostazioni, AREA_L, AREA_H);   // lo stesso posto della schermata dell'assistente, che si nasconde
    lv_obj_align(impostazioni, LV_ALIGN_TOP_MID, 0, AREA_Y);
    lv_obj_set_flex_flow(impostazioni, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_flex_align(impostazioni, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_pad_row(impostazioni, 8, 0);
    lv_obj_set_style_pad_bottom(impostazioni, 12, 0);
    lv_obj_add_flag(impostazioni, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_scroll_dir(impostazioni, LV_DIR_VER);
    tasto_impostazione("Indietro", tocco_impostazioni_indietro, NULL);
    char testo[40];
    // Risponde (03/12/2026): secondo, come l'orologio; nascosto finche' il PC non offre un motore oltre a Claude.
    snprintf(testo, sizeof testo, "Risponde: %s", MOTORE_NOMI[motore_scelto]);
    tasto_motore = tasto_impostazione(testo, tocco_motore, &tasto_motore_testo);
    lv_obj_add_flag(tasto_motore, LV_OBJ_FLAG_HIDDEN);
    // Modello ed effort (08/12/2026): subito sotto, nascosti finche' il PC non manda gli elenchi (scrivi_motore_bloccato).
    tasto_modello = tasto_impostazione("Modello: automatico", tocco_modello, &tasto_modello_testo);
    lv_obj_add_flag(tasto_modello, LV_OBJ_FLAG_HIDDEN);
    tasto_effort = tasto_impostazione("Effort: automatico", tocco_effort, &tasto_effort_testo);
    lv_obj_add_flag(tasto_effort, LV_OBJ_FLAG_HIDDEN);
    snprintf(testo, sizeof testo, "Suono: %s", nome_modalita(modalita));
    tasto_impostazione(testo, tocco_modalita, &tasto_modalita_testo);
    scrivi_volume(testo, sizeof testo, livello_volume);
    tasto_impostazione(testo, tocco_volume, &tasto_volume_testo);
    snprintf(testo, sizeof testo, "Consumo: %s", nome_consumo(consumo));
    tasto_impostazione(testo, tocco_consumo, &tasto_consumo_testo);
    tasto_impostazione("Aggiorna", tocco_aggiorna, NULL);   // dopo Volume, come l'orologio
    snprintf(testo, sizeof testo, "Wifi: %s", rete_attiva() ? "accesa" : "spenta");
    tasto_impostazione(testo, tocco_wifi_interruttore, &tasto_wifi_testo);
    tasto_impostazione("Reti wifi", tocco_wifi, NULL);
    tasto_impostazione("Stato", tocco_stato, NULL);
    tasto_impostazione("Blocca", tocco_blocca, NULL);
    tasto_impostazione("Spegni", tocco_spegni, NULL);
    lv_obj_add_flag(impostazioni, LV_OBJ_FLAG_HIDDEN);
}

// ---- schermata dell'assistente (come l'orologio) ----------------------------------------------------------------
// Da abbinato e sbloccato: il messaggio unico dell'assistente principale in quattro sezioni (PROTOCOLLO.md del PC,
// "punto"). Titolo in maiuscolo col colore della sezione, conteggio, le voci in righe toccabili (un tocco apre il
// contesto), "+N" per le altre; in FATTO "Letto" in testa e su ogni voce che ha un id; le domande con le loro scelte pronte (un
// tocco manda "D1: Si'" alla conversazione che ha chiesto). Dal 02/12/2026 come l'app del telefono e l'orologio (PROTOCOLLO.md del
// PC, "Dal 02/12/2026"): sigla di ogni voce (F1, L1, C1), scelte pronte con la consigliata, quinta sezione AZIONI TUE (codice A1,
// "nasce da F3", tasto Fatto) e in un esito il rimando "azione A1". Solo sul telefono restano i passi di un lavoro, i file dello
// Scambio, "Allega file", "Altro..." e gli altri "+N". Contenitore e tasti si creano una
// volta (disegna); le sezioni si rifanno solo quando il punto cambia, con lv_obj_clean. Oggetti e testi nella PSRAM.
#define PUNTO_SEZIONI 5
#define SEZ_FATTO     0
#define SEZ_DOMANDE   3
#define SEZ_AZIONI    4      // solo se ha voci: il PC non la manda vuota
#define PUNTO_VOCI    4      // il PC ne manda al massimo 4 per sezione; le altre sono "+N"
#define PUNTO_B       160
#define PUNTO_P       640
#define PUNTO_Q_N     4      // scelte pronte di una domanda (VOCE_OROLOGIO_PUNTO_MAX_SCELTE del PC)
#define PUNTO_Q       32     // una scelta: il PC la taglia a 28 caratteri (VOCE_OROLOGIO_PUNTO_MAX_CARATTERI_SCELTA)
#define PUNTO_CAP     6144   // la risposta piu' grande che il dialogo riceve (il punto); nella PSRAM
#define PUNTO_OGNI_MS  30000   // ASSOLUTO, lo stesso dell'orologio: l'attesa piu' lunga per vedere da solo un lavoro finito
#define PUNTO_VISTO_MS 4000    // lo stesso tempo del telefono e dell'orologio
#define PUNTO_U       104    // l'ultimo messaggio dell'utente: il PC lo taglia a 100 caratteri (VOCE_OROLOGIO_PUNTO_MAX_ULTIMO)
#define COLORE_RIMANDO 0x7AA9A1   // "nasce da F3" e "azione A1" si toccano: lo stesso verde acqua dell'orologio
#define COLORE_ARMATO  0x8A5A2E   // il tasto Rispondi di una voce a cui va il prossimo messaggio a voce (diventa "Annulla")
// g: sigla (F1, L1, C1); c: codice (D1, A1); d: "nasce da" (azioni); a: codici delle azioni che nascono da un esito ("A1 A2");
// q/nq: le scelte pronte di una domanda, r: indice della consigliata o -1; e: scadenza di un'azione (gg/mm/aaaa, 02/12/2026 sera).
typedef struct { char id[33]; char c[8]; char g[8]; char d[8]; char a[24]; char e[12]; char b[PUNTO_B]; char p[PUNTO_P]; char q[PUNTO_Q_N][PUNTO_Q]; int8_t nq, r; } voce_punto_t;
// rv: il PC lega una risposta a voce alla voce toccata (tasti Rispondi); loc: il PC ha il modello locale (scelta Claude | Locale);
// u: l'ultimo messaggio dell'utente (PROTOCOLLO.md del PC, "Risposte e motore dal dispositivo"). Un PC di prima non li manda.
// cl (03/12/2026): i modelli a consumo che il PC offre, un bit per MOTORE_SCALEWAY e MOTORE_CLAUDE_API.
#define PUNTO_MV_N 8    // modelli per motore ed effort tenuti (il PC ne offre 4 o 5)
#define PUNTO_MV_L 28   // ASSOLUTO: il PC taglia le etichette a 24 caratteri
typedef struct {
    char id[33];
    double quando;
    bool audio, letto, rv, loc;
    uint8_t cl;
    // mv, ef (08/12/2026): le etichette dei modelli di ogni motore (MOTORE_*) e degli effort di Claude, nell'ordine del PC.
    char mv[MOTORE_N][PUNTO_MV_N][PUNTO_MV_L];
    int8_t nmv[MOTORE_N];
    char ef[PUNTO_MV_N][PUNTO_MV_L];
    int8_t nef;
    char u[PUNTO_U];
    int n[PUNTO_SEZIONI], nv[PUNTO_SEZIONI];   // voci in tutto, voci arrivate
    voce_punto_t v[PUNTO_SEZIONI][PUNTO_VOCI];
} punto_t;
static const char *const PUNTO_CHIAVI[PUNTO_SEZIONI] = { "fatto", "lavoro", "coda", "domande", "azioni" };
static const char *const PUNTO_TITOLI[PUNTO_SEZIONI] = { "FATTO", "A LAVORO", "IN CODA", "DOMANDE", "AZIONI TUE" };
// I colori delle sezioni nell'app e sull'orologio.
static const uint32_t PUNTO_COLORI[PUNTO_SEZIONI] = { 0x8FBF9A, 0x8FB4D9, 0xB9A6D6, 0xCDB07A, 0xE59A7A };   // l'ultimo: AZIONI TUE (.vs-tue)
static punto_t *punto = NULL, *punto_nuovo = NULL;   // a schermo (col blocco di LVGL) e appena letto (dal dialogo)
static bool punto_mai = true;
static lv_obj_t *sezioni = NULL;
static lv_obj_t *p_voce[PUNTO_SEZIONI * PUNTO_VOCI];  // l'etichetta del contesto di ogni voce, NULL se non ce n'e'
static lv_obj_t *p_sc[PUNTO_SEZIONI * PUNTO_VOCI][PUNTO_Q_N];   // i tasti delle scelte di una domanda
static lv_obj_t *p_fatto[PUNTO_SEZIONI * PUNTO_VOCI];           // il tasto Fatto di un'azione
static lv_obj_t *p_riga[PUNTO_SEZIONI * PUNTO_VOCI];            // la riga di ogni voce (per arrivarci da "nasce da F3" e "azione A1")
static lv_obj_t *p_risp[PUNTO_SEZIONI * PUNTO_VOCI];            // il tasto Rispondi di ogni voce (in un esito si vede col contesto)
// Rispondi a voce (02/12/2026 sera, come l'orologio e Rispondi nell'app): il prossimo messaggio registrato con la rotella va alla
// conversazione della voce toccata. Si scrivono col blocco di LVGL; li legge e li svuota `parla` quando manda la voce.
static char risp_id[33], risp_sigla[8];
// Il PC offre questo motore? Claude sempre. Col blocco di LVGL (legge `punto`). Le variabili della scelta stanno sopra le Impostazioni.
static bool motore_offerto(int m)
{
    if (m == MOTORE_CLAUDE) return true;
    if (!punto || m < 0 || m >= MOTORE_N) return false;
    return m == MOTORE_LOCALE ? punto->loc : ((punto->cl >> m) & 1) != 0;
}

// Il motore che risponde davvero: quello scelto se il PC lo offre, altrimenti Claude. Col blocco di LVGL.
static int motore_effettivo(void)
{
    const int m = motore_scelto;
    return motore_offerto(m) ? m : MOTORE_CLAUDE;
}

// Modello ed effort che valgono davvero: la scelta se c'e' ancora nell'elenco del PC, altrimenti -1. Col blocco di LVGL.
static int modello_effettivo(int m)
{
    const int i = modello_scelto[m];
    return punto && i >= 0 && i < punto->nmv[m] ? i : -1;
}

static int effort_effettivo(void)
{
    const int i = effort_scelto;
    return punto && i >= 0 && i < punto->nef ? i : -1;
}

static void scrivi_motore_bloccato(void)
{
    const int m = motore_effettivo();
    if (tasto_motore_testo) lv_label_set_text_fmt(tasto_motore_testo, "Risponde: %s", MOTORE_NOMI[m]);
    const int v = modello_effettivo(m), ef = effort_effettivo();
    if (tasto_modello) {
        visibile(tasto_modello, punto && punto->nmv[m] > 0);
        lv_label_set_text_fmt(tasto_modello_testo, "Modello: %s", v >= 0 ? punto->mv[m][v] : "automatico");   // 13/12/2026: lo sceglie l'assistente per il compito (era "dal PC")
    }
    if (tasto_effort) {
        visibile(tasto_effort, m == MOTORE_CLAUDE && punto && punto->nef > 0);
        lv_label_set_text_fmt(tasto_effort_testo, "Effort: %s", ef >= 0 ? punto->ef[ef] : "automatico");   // 13/12/2026: lo sceglie l'assistente per il compito (era "dal PC")
    }
}
static char scelta_inviata[33];                       // la domanda a cui si e' appena risposto: finche' c'e' nel messaggio i suoi tasti restano spenti (col blocco di LVGL)
static uint32_t punto_chiesto_ms = 0;                 // solo veglia
static uint32_t punto_mostrato_ms = 0;                // solo veglia
static volatile bool punto_visto_mandato = false;
static char punto_annunciato[33];                     // solo il dialogo: l'ultimo id letto da solo o segnalato con la luce
static bool punto_forza = false;                      // solo il dialogo: il prossimo punto si ridisegna anche se uguale (dopo un Letto)

static void copia(char *dst, size_t cap, const cJSON *x) { snprintf(dst, cap, "%s", cJSON_IsString(x) ? x->valuestring : ""); }

static void ricorda_aperta(int k, bool apri);   // piu' sotto, dopo sigla_voce

// Apre o chiude il contesto della voce k e, in un esito, il suo Rispondi (che sta col contesto, come nell'app). Blocco preso.
static void apri_voce(int k, bool apri)
{
    if (p_voce[k]) visibile(p_voce[k], apri);
    if (k / PUNTO_VOCI == SEZ_FATTO && p_risp[k]) visibile(p_risp[k], apri);
    ricorda_aperta(k, apri);
}

static void tocco_voce_punto(lv_event_t *e)
{
    const int k = (int)(intptr_t)lv_event_get_user_data(e);
    if (k < 0 || k >= PUNTO_SEZIONI * PUNTO_VOCI) return;
    lv_obj_t *primo = p_voce[k] ? p_voce[k] : (k / PUNTO_VOCI == SEZ_FATTO ? p_risp[k] : NULL);
    if (!primo) return;
    apri_voce(k, lv_obj_has_flag(primo, LV_OBJ_FLAG_HIDDEN));
}

// La sigla con cui una voce si nomina: il codice (D1, A1) o la sigla (F1).
static const char *sigla_voce(const voce_punto_t *v) { return v->c[0] ? v->c : v->g; }

// Le voci aperte restano aperte quando la schermata si ridisegna (come l'app 94, 30/11/2026: "mentre la sto leggendo si richiude da
// sola", e come l'orologio): la chiave e' l'id del messaggio con la sigla, come VISTA_APERTE nell'app. Al ridisegno si riaprono e la
// prima resta in vista; una voce che non c'e' piu' si dimentica. Col blocco di LVGL preso.
#define APERTE_N (PUNTO_SEZIONI * PUNTO_VOCI)
static char aperte[APERTE_N][41];
static char disegnato_id[33];                         // l'id del punto disegnato l'ultima volta: stesso punto, stessa posizione

static void chiave_voce(const voce_punto_t *v, char *out, size_t cap) { snprintf(out, cap, "%.32s%.7s", v->id, sigla_voce(v)); }

static void ricorda_aperta(int k, bool apri)
{
    if (!punto || k < 0 || k >= APERTE_N) return;
    const voce_punto_t *v = &punto->v[k / PUNTO_VOCI][k % PUNTO_VOCI];
    if (!v->id[0] && !sigla_voce(v)[0]) return;   // senza id ne' sigla non c'e' una chiave che resti
    char c[41];
    chiave_voce(v, c, sizeof c);
    int libera = -1;
    for (int j = 0; j < APERTE_N; j++) {
        if (strcmp(aperte[j], c) == 0) { if (!apri) aperte[j][0] = 0; return; }
        if (!aperte[j][0] && libera < 0) libera = j;
    }
    if (apri && libera >= 0) snprintf(aperte[libera], sizeof aperte[libera], "%s", c);
}

// Scritte e colori dei tasti Rispondi secondo la voce scelta (risp_id, risp_sigla). Col blocco di LVGL preso.
static void aggiorna_rispondi_bloccato(void)
{
    if (!punto) return;
    for (int k = 0; k < PUNTO_SEZIONI * PUNTO_VOCI; k++) {
        if (!p_risp[k]) continue;
        const voce_punto_t *v = &punto->v[k / PUNTO_VOCI][k % PUNTO_VOCI];
        const bool scelta = risp_id[0] && strcmp(risp_id, v->id) == 0 && strcmp(risp_sigla, sigla_voce(v)) == 0;
        lv_obj_set_style_bg_color(p_risp[k], lv_color_hex(scelta ? COLORE_ARMATO : COLORE_TASTO), 0);
        if (lv_obj_get_child(p_risp[k], 0)) lv_label_set_text(lv_obj_get_child(p_risp[k], 0), scelta ? "Annulla" : "Rispondi");
    }
}

// Rispondi su una voce (02/12/2026 sera, come l'orologio): il prossimo messaggio a voce (rotella tenuta) va alla conversazione da cui
// nasce la voce; un secondo tocco annulla. La fascia dice a chi va. Blocco di LVGL gia' preso (niente fascia(), che lo prende).
static void tocco_rispondi(lv_event_t *e)
{
    const int k = (int)(intptr_t)lv_event_get_user_data(e);
    if (!punto || k < 0 || k >= PUNTO_SEZIONI * PUNTO_VOCI) return;
    const voce_punto_t *v = &punto->v[k / PUNTO_VOCI][k % PUNTO_VOCI];
    if (!v->id[0]) return;
    const char *sigla = sigla_voce(v);
    if (risp_id[0] && strcmp(risp_id, v->id) == 0 && strcmp(risp_sigla, sigla) == 0) {
        risp_id[0] = 0;
        risp_sigla[0] = 0;
        lv_label_set_text(l_fascia, "Risposta annullata");
    } else {
        snprintf(risp_id, sizeof risp_id, "%s", v->id);
        snprintf(risp_sigla, sizeof risp_sigla, "%s", sigla);
        lv_label_set_text_fmt(l_fascia, "Risposta a %s: tieni premuta la rotella e parla", sigla[0] ? sigla : "questa voce");
    }
    aggiorna_rispondi_bloccato();
}

// "nasce da F3" e "azione A1" (02/12/2026 sera, come l'orologio): porta alla voce nominata e ne apre il contesto.
// `dato` = k * 2 + (0 per "nasce da", 1 per "azione"). Blocco di LVGL gia' preso.
static void tocco_rimando(lv_event_t *e)
{
    const int d = (int)(intptr_t)lv_event_get_user_data(e);
    const int k = d / 2;
    if (!punto || d < 0 || k >= PUNTO_SEZIONI * PUNTO_VOCI) return;
    const voce_punto_t *v = &punto->v[k / PUNTO_VOCI][k % PUNTO_VOCI];
    char cerca[8];
    if (d % 2 == 0) snprintf(cerca, sizeof cerca, "%s", v->d);
    else { size_t n = strcspn(v->a, " "); if (n >= sizeof cerca) n = sizeof cerca - 1; memcpy(cerca, v->a, n); cerca[n] = 0; }   // il primo codice
    if (!cerca[0]) return;
    for (int j = 0; j < PUNTO_SEZIONI * PUNTO_VOCI; j++) {
        const voce_punto_t *w = &punto->v[j / PUNTO_VOCI][j % PUNTO_VOCI];
        if (!p_riga[j] || strcmp(sigla_voce(w), cerca) != 0) continue;
        apri_voce(j, true);
        lv_obj_scroll_to_view_recursive(p_riga[j], LV_ANIM_ON);
        return;
    }
}

// Risponde (02/12/2026 sera; dal 03/12/2026 fra tutti quelli che il PC offre, come l'orologio): un tocco passa al prossimo offerto,
// salvato nel Watcher. Blocco di LVGL gia' preso.
static void tocco_motore(lv_event_t *e)
{
    (void)e;
    const int ora = motore_effettivo();
    int prossimo = MOTORE_CLAUDE;
    for (int i = 1; i < MOTORE_N; i++) {
        const int m = (ora + i) % MOTORE_N;
        if (motore_offerto(m)) { prossimo = m; break; }
    }
    motore_scelto = prossimo;
    memoria_imposta_motore(prossimo);
    scrivi_motore_bloccato();
}

// Modello ed effort (08/12/2026, come l'orologio): un tocco passa al prossimo dell'elenco del PC; dopo l'ultimo torna "automatico".
static void tocco_modello(lv_event_t *e)
{
    (void)e;
    const int m = motore_effettivo();
    const int prossimo = modello_effettivo(m) + 1;
    modello_scelto[m] = (int8_t)(punto && prossimo < punto->nmv[m] ? prossimo : -1);
    memoria_imposta_modello(m, modello_scelto[m]);
    scrivi_motore_bloccato();
}

static void tocco_effort(lv_event_t *e)
{
    (void)e;
    const int prossimo = effort_effettivo() + 1;
    effort_scelto = (int8_t)(punto && prossimo < punto->nef ? prossimo : -1);
    memoria_imposta_effort(effort_scelto);
    scrivi_motore_bloccato();
}

// Tasto veloce della voce (scelta del 03/12/2026, uguale all'orologio): un altoparlante in alto, accanto alla rotella delle
// Impostazioni, che zittisce o riattiva la voce dell'AI su TUTTO il PC (telefono, PC, orologio e Watcher insieme). Lo stato sta sul
// PC: `sil` (0 voce, 1 silenzioso) arriva a ogni risposta a "punto"; un tocco manda {"t":"silenzioso","v":0|1}. L'icona cambia
// subito (ottimista), poi si allinea al `sil` della risposta; in errore torna com'era. Con sil=1 niente lettura da sola
// (punto_ricevi e parla; la luce resta); Ripeti, che si preme apposta, resta. La modalita' del suono nelle Impostazioni non cambia.
// Se `sil` manca (PC vecchio) l'icona resta com'era. Lo stato lo scrivono il compito di LVGL e il dialogo, lo legge anche `parla`.
static volatile bool voce_silenziata = false;
static volatile bool silenzio_attesa = false;   // un tocco e' partito e la sua risposta non e' arrivata: un `sil` piu' vecchio non conta
static volatile bool silenzio_prima = false;    // lo stato di prima del tocco, a cui si torna in errore

// L'icona dallo stato. Col blocco di LVGL preso.
static void silenzio_icona_bloccato(void)
{
    if (!icona_silenzio) return;
    lv_label_set_text(icona_silenzio, voce_silenziata ? LV_SYMBOL_MUTE : LV_SYMBOL_VOLUME_MAX);
    lv_obj_set_style_text_color(icona_silenzio, lv_color_hex(voce_silenziata ? COLORE_TENUE : COLORE_TESTO), 0);
}

// Dal dialogo (blocco di LVGL non preso): nuovo stato e icona; `chiudi_attesa` chiude l'attesa del tocco.
static void silenzio_imposta(bool si, bool chiudi_attesa)
{
    voce_silenziata = si;
    if (chiudi_attesa) silenzio_attesa = false;
    lvgl_port_lock(0);
    silenzio_icona_bloccato();
    lvgl_port_unlock();
}

// Callback di LVGL (blocco gia' preso): il contrario dello stato di ora, subito sull'icona. Un secondo tocco prima della risposta
// del PC non conta (due messaggi in volo darebbero uno stato incerto). Lo scambio col PC lo fa il dialogo, non questa callback.
static void tocco_silenzio(lv_event_t *e)
{
    (void)e;
    if (silenzio_attesa) return;
    const bool nuovo = !voce_silenziata;
    char json[40];
    snprintf(json, sizeof json, "{\"t\":\"silenzioso\",\"v\":%d}", nuovo ? 1 : 0);
    silenzio_prima = voce_silenziata;
    silenzio_attesa = true;
    if (!spedisci(json)) {   // coda piena: niente cambia
        silenzio_attesa = false;
        lv_label_set_text(l_fascia, "Voce: coda piena, riprova");
        return;
    }
    voce_silenziata = nuovo;
    silenzio_icona_bloccato();
}

// `sil` di una risposta a "punto" (dal dialogo). Un valore che non e' un numero non conta; durante un tocco si aspetta la sua risposta.
static void silenzio_leggi(const cJSON *r)
{
    const cJSON *x = cJSON_GetObjectItemCaseSensitive(r, "sil");
    if (!cJSON_IsNumber(x) || silenzio_attesa) return;
    const bool si = x->valueint != 0;
    if (si != voce_silenziata) silenzio_imposta(si, false);
}

// `ts` di una risposta a "punto" (08/12/2026): l'ora del PC in secondi. Con la wifi spenta non c'e' SNTP, quindi si regola
// l'orologio da qui se differisce di oltre 30 s.
static void ora_leggi(const cJSON *r)
{
    const cJSON *x = cJSON_GetObjectItemCaseSensitive(r, "ts");
    if (!cJSON_IsNumber(x) || x->valuedouble < 1700000000.0) return;
    const time_t pc = (time_t)x->valuedouble;
    const time_t qui = time(NULL);
    if (qui > pc + 30 || qui < pc - 30) {
        struct timeval tv = { .tv_sec = pc, .tv_usec = 0 };
        settimeofday(&tv, NULL);
    }
}

static void tocco_letto_tutto(lv_event_t *e)
{
    (void)e;
    if (!punto || !punto->id[0]) return;
    char json[96];
    snprintf(json, sizeof json, "{\"t\":\"punto_letto\",\"id\":\"%.32s\"}", punto->id);
    luce_spegni(LUCE_PUNTO);
    // Letto toglie subito (come l'app 87): le voci di FATTO spariscono al tocco; la schermata vera arriva col punto chiesto dopo.
    if (spedisci(json)) for (int i = 0; i < PUNTO_VOCI; i++) if (p_riga[SEZ_FATTO * PUNTO_VOCI + i]) visibile(p_riga[SEZ_FATTO * PUNTO_VOCI + i], false);
}

static void tocco_letto_voce(lv_event_t *e)
{
    const int k = (int)(intptr_t)lv_event_get_user_data(e);
    if (!punto || k < 0 || k >= PUNTO_SEZIONI * PUNTO_VOCI) return;
    const voce_punto_t *v = &punto->v[k / PUNTO_VOCI][k % PUNTO_VOCI];
    if (!v->id[0]) return;
    char json[96];
    snprintf(json, sizeof json, "{\"t\":\"punto_letto\",\"m\":\"%.32s\"}", v->id);
    luce_spegni(LUCE_PUNTO);
    if (spedisci(json) && p_riga[k]) visibile(p_riga[k], false);   // sparisce subito, come nell'app 87
}

// Un tocco su una scelta pronta (02/12/2026): al PC va solo quale (id della domanda e indice), il testo "D1: Si'" lo mette lui dalla
// sua vista. I tasti di quella domanda si spengono subito (un secondo tocco su un'altra scelta darebbe due risposte) e restano spenti
// finche' la domanda e' nel messaggio. `dato` = k * PUNTO_Q_N + j, con k = sezione * PUNTO_VOCI + voce. Blocco di LVGL gia' preso.
static void tocco_scelta(lv_event_t *e)
{
    const int d = (int)(intptr_t)lv_event_get_user_data(e);
    const int k = d / PUNTO_Q_N, j = d % PUNTO_Q_N;
    if (!punto || d < 0 || k >= PUNTO_SEZIONI * PUNTO_VOCI) return;
    const voce_punto_t *v = &punto->v[k / PUNTO_VOCI][k % PUNTO_VOCI];
    if (!v->id[0] || j >= v->nq) return;
    char json[112];
    snprintf(json, sizeof json, "{\"t\":\"punto_scelta\",\"id\":\"%.32s\",\"i\":%d}", v->id, j);
    if (!spedisci(json)) return;   // coda piena: la scelta resta li', si riprova
    snprintf(scelta_inviata, sizeof scelta_inviata, "%s", v->id);
    for (int x = 0; x < PUNTO_Q_N; x++) abilita(p_sc[k][x], false);
    if (p_sc[k][j] && lv_obj_get_child(p_sc[k][j], 0)) lv_label_set_text(lv_obj_get_child(p_sc[k][j], 0), "Invio...");
}

// "Fatto" su un'azione di AZIONI TUE (02/12/2026): come il tasto del telefono, l'azione esce dal messaggio. Blocco di LVGL gia' preso.
static void tocco_fatta(lv_event_t *e)
{
    const int k = (int)(intptr_t)lv_event_get_user_data(e);
    if (!punto || k < 0 || k >= PUNTO_SEZIONI * PUNTO_VOCI) return;
    const voce_punto_t *v = &punto->v[k / PUNTO_VOCI][k % PUNTO_VOCI];
    if (!v->id[0] || !v->c[0]) return;
    char json[112];
    snprintf(json, sizeof json, "{\"t\":\"punto_fatta\",\"id\":\"%.32s\",\"c\":\"%.7s\"}", v->id, v->c);
    if (!spedisci(json)) return;
    abilita(p_fatto[k], false);
    if (p_fatto[k] && lv_obj_get_child(p_fatto[k], 0)) lv_label_set_text(lv_obj_get_child(p_fatto[k], 0), "...");
}

static void scelta_riaccendi(void);   // piu' sotto: dopo un rifiuto del PC la domanda torna rispondibile

// Il punto a schermo ha la voce: Ripeti la legge (in ogni modalita'). Copia l'id per `parla`. Col blocco di LVGL preso.
static bool punto_ha_voce(void)
{
    if (!punto || !punto->id[0] || !punto->audio) return false;
    snprintf(punto_id_ascolta, sizeof punto_id_ascolta, "%s", punto->id);
    return true;
}

static lv_obj_t *scritta_punto(lv_obj_t *genitore, const lv_font_t *f, uint32_t colore)
{
    lv_obj_t *l = lv_label_create(genitore);
    lv_obj_set_width(l, LV_PCT(100));
    lv_label_set_long_mode(l, LV_LABEL_LONG_WRAP);
    lv_obj_set_style_text_font(l, f, 0);
    lv_obj_set_style_text_color(l, lv_color_hex(colore), 0);
    return l;
}

// Una voce: riga toccabile alta almeno 44 px, sigla o codice e parole chiave, contesto nascosto sotto; in FATTO con un id il suo
// "Letto" a destra, in AZIONI TUE il suo "Fatto"; le righe tenui dicono "nasce da F3" (azione) e "azione A1" (esito); sotto una
// domanda le sue scelte pronte (la consigliata col fondo verde e un asterisco). Col blocco di LVGL preso.
static void riga_punto(int s, int i)
{
    const voce_punto_t *v = &punto->v[s][i];
    const int k = s * PUNTO_VOCI + i;
    lv_obj_t *r = lv_obj_create(sezioni);
    p_riga[k] = r;
    lv_obj_remove_style_all(r);
    lv_obj_set_size(r, LV_PCT(100), LV_SIZE_CONTENT);
    lv_obj_set_style_min_height(r, 44, 0);
    lv_obj_set_style_bg_color(r, lv_color_hex(COLORE_VOCE), 0);
    lv_obj_set_style_bg_opa(r, LV_OPA_COVER, 0);
    lv_obj_set_style_radius(r, 12, 0);
    lv_obj_set_style_pad_all(r, 8, 0);
    lv_obj_set_style_pad_column(r, 8, 0);
    lv_obj_set_flex_flow(r, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(r, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_clear_flag(r, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_flag(r, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_event_cb(r, tocco_voce_punto, LV_EVENT_CLICKED, (void *)(intptr_t)k);
    // Colonna dei testi: non toccabile, cosi' il tocco arriva alla riga.
    lv_obj_t *col = lv_obj_create(r);
    lv_obj_remove_style_all(col);
    lv_obj_set_height(col, LV_SIZE_CONTENT);
    lv_obj_set_flex_grow(col, 1);
    lv_obj_set_flex_flow(col, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_style_pad_row(col, 4, 0);
    lv_obj_clear_flag(col, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_clear_flag(col, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_t *b = scritta_punto(col, &lv_font_montserrat_18, COLORE_TESTO);
    const char *sigla = sigla_voce(v);
    if (sigla[0]) lv_label_set_text_fmt(b, "%s  %s", sigla, v->b);
    else lv_label_set_text(b, v->b[0] ? v->b : "-");
    // "nasce da F3" e "azione A1" si toccano (02/12/2026 sera): portano alla voce nominata.
    if (v->d[0]) {
        lv_obj_t *l = scritta_punto(col, &lv_font_montserrat_16, COLORE_RIMANDO);
        lv_label_set_text_fmt(l, "nasce da %s", v->d);
        lv_obj_add_flag(l, LV_OBJ_FLAG_CLICKABLE);
        lv_obj_add_event_cb(l, tocco_rimando, LV_EVENT_CLICKED, (void *)(intptr_t)(k * 2));
    }
    if (v->a[0]) {
        lv_obj_t *l = scritta_punto(col, &lv_font_montserrat_16, COLORE_RIMANDO);
        lv_label_set_text_fmt(l, "azione %s", v->a);
        lv_obj_add_flag(l, LV_OBJ_FLAG_CLICKABLE);
        lv_obj_add_event_cb(l, tocco_rimando, LV_EVENT_CLICKED, (void *)(intptr_t)(k * 2 + 1));
    }
    // La scadenza di un'azione, sempre in vista come sul telefono.
    if (v->e[0]) lv_label_set_text_fmt(scritta_punto(col, &lv_font_montserrat_16, COLORE_TENUE), "entro il %s", v->e);
    if (v->p[0]) {
        lv_obj_t *c = scritta_punto(col, &lv_font_montserrat_16, COLORE_TENUE);
        lv_label_set_text(c, v->p);
        lv_obj_add_flag(c, LV_OBJ_FLAG_HIDDEN);
        p_voce[k] = c;
    }
    // Rispondi su un esito (con la sua sigla, come nell'app): sta col contesto e si vede quando la voce si apre.
    if (s == SEZ_FATTO && punto->rv && v->id[0] && v->g[0]) {
        p_risp[k] = tasto(col, "Rispondi", tocco_rispondi, k, 96, 44, &lv_font_montserrat_16, NULL);
        lv_obj_add_flag(p_risp[k], LV_OBJ_FLAG_HIDDEN);
    }
    if (s == SEZ_FATTO && v->id[0]) tasto(r, "Letto", tocco_letto_voce, k, 80, 44, &lv_font_montserrat_16, NULL);
    if (s == SEZ_AZIONI && v->id[0] && v->c[0]) p_fatto[k] = tasto(r, "Fatto", tocco_fatta, k, 80, 44, &lv_font_montserrat_16, NULL);
    // Sotto una domanda le scelte pronte (una fila che va a capo) e Rispondi, che vale per una domanda aperta come "Altro..."
    // nell'app; sotto un'azione il suo Rispondi.
    const bool risp_domanda = s == SEZ_DOMANDE && v->id[0] && punto->rv;
    const bool risp_azione = s == SEZ_AZIONI && v->id[0] && v->c[0] && punto->rv;
    if ((s == SEZ_DOMANDE && v->id[0] && v->nq > 0) || risp_domanda || risp_azione) {
        const bool inviata = scelta_inviata[0] && strcmp(scelta_inviata, v->id) == 0;
        lv_obj_t *f = fila(sezioni, LV_FLEX_FLOW_ROW_WRAP);
        lv_obj_set_flex_align(f, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
        lv_obj_set_style_pad_row(f, 8, 0);
        lv_obj_set_style_pad_column(f, 8, 0);
        for (int j = 0; s == SEZ_DOMANDE && j < v->nq && j < PUNTO_Q_N; j++) {
            lv_obj_t *scritta = NULL;
            p_sc[k][j] = tasto(f, v->q[j], tocco_scelta, k * PUNTO_Q_N + j, LV_SIZE_CONTENT, 48, &lv_font_montserrat_18, &scritta);
            lv_obj_set_style_pad_left(p_sc[k][j], 18, 0);
            lv_obj_set_style_pad_right(p_sc[k][j], 18, 0);
            if (j == v->r) {
                lv_obj_set_style_bg_color(p_sc[k][j], lv_color_hex(0x2E6B4F), 0);
                if (scritta) lv_label_set_text_fmt(scritta, "%s *", v->q[j]);
            }
            if (inviata) abilita(p_sc[k][j], false);
        }
        if (risp_domanda || risp_azione) p_risp[k] = tasto(f, "Rispondi", tocco_rispondi, k, 96, 44, &lv_font_montserrat_16, NULL);
    }
}

// Rifa le sezioni da `punto`. Col blocco di LVGL preso. Come sul telefono e sull'orologio (02/12/2026 sera: "Fatto 0, In lavoro 0,
// In coda 0" occupavano spazio): una sezione vuota non si disegna, e se sono vuote tutte resta una riga sola, "Niente di nuovo.".
// Sopra le sezioni l'ultimo messaggio dell'utente ("Tu: ..."); la scelta Claude | Locale si vede solo se il PC la offre.
static void disegna_punto_bloccato(void)
{
    const bool stesso = disegnato_id[0] && strcmp(disegnato_id, punto->id) == 0;
    const lv_coord_t prima_y = lv_obj_get_scroll_y(assistente);
    lv_obj_clean(sezioni);
    memset(p_voce, 0, sizeof p_voce);
    memset(p_sc, 0, sizeof p_sc);
    memset(p_fatto, 0, sizeof p_fatto);
    memset(p_riga, 0, sizeof p_riga);
    memset(p_risp, 0, sizeof p_risp);
    abilita(tasti_voce[QUALE_PUNTO].ripeti, punto->audio && punto->id[0]);
    if (tasto_motore) visibile(tasto_motore, punto->loc || punto->cl);   // nelle Impostazioni (03/12/2026)
    scrivi_motore_bloccato();
    if (punto->u[0]) lv_label_set_text_fmt(scritta_punto(sezioni, &lv_font_montserrat_16, COLORE_TENUE), "Tu: %s", punto->u);
    int mostrate = 0;
    for (int s = 0; s < PUNTO_SEZIONI; s++) {
        if (punto->n[s] == 0 && punto->nv[s] == 0) continue;
        mostrate++;
        lv_obj_t *t = scritta_punto(sezioni, &lv_font_montserrat_18, PUNTO_COLORI[s]);
        lv_label_set_text_fmt(t, "%s  %d", PUNTO_TITOLI[s], punto->n[s]);
        if (s == SEZ_FATTO && punto->nv[0] > 0 && punto->id[0]) tasto(sezioni, "Letto", tocco_letto_tutto, 0, 96, 44, &lv_font_montserrat_16, NULL);
        for (int i = 0; i < punto->nv[s]; i++) riga_punto(s, i);
        if (punto->n[s] > punto->nv[s]) lv_label_set_text_fmt(scritta_punto(sezioni, &lv_font_montserrat_16, COLORE_TENUE), "+%d", punto->n[s] - punto->nv[s]);
    }
    if (!mostrate) lv_label_set_text(scritta_punto(sezioni, &lv_font_montserrat_18, COLORE_TENUE), "Niente di nuovo.");
    aggiorna_rispondi_bloccato();
    // Le voci che erano aperte si riaprono (in ordine di schermo: la prima fa da ancora); quelle sparite si dimenticano.
    bool trovata[APERTE_N] = { false };
    lv_obj_t *ancora = NULL;
    for (int k = 0; k < APERTE_N; k++) {
        if (!p_riga[k]) continue;
        char c[41];
        chiave_voce(&punto->v[k / PUNTO_VOCI][k % PUNTO_VOCI], c, sizeof c);
        for (int j = 0; j < APERTE_N; j++) {
            if (!aperte[j][0] || trovata[j] || strcmp(aperte[j], c) != 0) continue;
            trovata[j] = true;
            apri_voce(k, true);
            if (!ancora) ancora = p_riga[k];
            break;
        }
    }
    for (int j = 0; j < APERTE_N; j++) if (!trovata[j]) aperte[j][0] = 0;
    // La voce che si stava leggendo resta in vista; senza voci aperte lo stesso punto resta dov'era, uno nuovo riparte dall'alto.
    lv_obj_update_layout(assistente);
    if (ancora) lv_obj_scroll_to_view_recursive(ancora, LV_ANIM_OFF);
    else lv_obj_scroll_to_y(assistente, stesso ? prima_y : 0, LV_ANIM_OFF);
    snprintf(disegnato_id, sizeof disegnato_id, "%s", punto->id);
}

// Dopo un rifiuto del PC (dal dialogo): la domanda torna rispondibile. Prende il blocco di LVGL.
static void scelta_riaccendi(void)
{
    lvgl_port_lock(0);
    scelta_inviata[0] = 0;
    if (punto && !punto_mai) disegna_punto_bloccato();
    lvgl_port_unlock();
}

// Risposta a "punto", nel dialogo. Il JSON si legge senza il blocco di LVGL; il blocco solo per scambiare le copie e
// ridisegnare, e solo se il punto e' cambiato (id, quando o letto). Un punto con id nuovo, voce pronta e non letto si
// annuncia secondo la modalita': Volume lo legge e accende la luce, Luce accende la luce, Silenzioso niente. Col pannello di
// una risposta aperto non si annuncia (quella risposta si e' appena sentita o vista) e l'id conta come gia' annunciato.
// Il punto non e' arrivato (11/12/2026, come l'orologio): finche' non se n'e' mai disegnato uno, al posto di "Chiedo al PC..."
// il motivo, cosi' la schermata non resta ferma senza dire perche'. Un punto gia' disegnato resta com'e'.
static void punto_non_arrivato(const char *testo)
{
    if (!sezioni || disegnato_id[0]) return;
    lvgl_port_lock(0);
    lv_obj_clean(sezioni);
    lv_label_set_text(scritta_punto(sezioni, &lv_font_montserrat_18, COLORE_TENUE), testo);
    lvgl_port_unlock();
}

static void punto_ricevi(const cJSON *r)
{
    ora_leggi(r);
    silenzio_leggi(r);   // lo stato della voce vale anche se il punto non cambia (scelta del 03/12/2026)
    if (!punto || !punto_nuovo) return;
    punto_t *q = punto_nuovo;
    memset(q, 0, sizeof *q);
    copia(q->id, sizeof q->id, cJSON_GetObjectItemCaseSensitive(r, "id"));
    const cJSON *quando = cJSON_GetObjectItemCaseSensitive(r, "quando");
    q->quando = cJSON_IsNumber(quando) ? quando->valuedouble : 0;
    q->audio = cJSON_IsTrue(cJSON_GetObjectItemCaseSensitive(r, "audio"));
    q->letto = cJSON_IsTrue(cJSON_GetObjectItemCaseSensitive(r, "letto"));
    q->rv = cJSON_IsTrue(cJSON_GetObjectItemCaseSensitive(r, "rv"));
    q->loc = cJSON_IsTrue(cJSON_GetObjectItemCaseSensitive(r, "loc"));
    const cJSON *nuvola = NULL;   // cl (03/12/2026, come l'orologio): i nomi che non conosce non contano
    cJSON_ArrayForEach(nuvola, cJSON_GetObjectItemCaseSensitive(r, "cl")) {
        if (!cJSON_IsString(nuvola)) continue;
        for (int m = MOTORE_SCALEWAY; m < MOTORE_N; m++)
            if (strcmp(nuvola->valuestring, MOTORE_MOD[m]) == 0) q->cl |= (uint8_t)(1u << m);
    }
    // mv, ef (08/12/2026): un elemento che non e' un testo chiude l'elenco, cosi' le posizioni restano quelle del PC.
    const cJSON *mv = cJSON_GetObjectItemCaseSensitive(r, "mv"), *el = NULL;
    for (int m = 0; m < MOTORE_N && cJSON_IsObject(mv); m++) {
        cJSON_ArrayForEach(el, cJSON_GetObjectItemCaseSensitive(mv, MOTORE_MOD[m])) {
            if (!cJSON_IsString(el) || q->nmv[m] >= PUNTO_MV_N) break;
            copia(q->mv[m][q->nmv[m]++], PUNTO_MV_L, el);
        }
    }
    cJSON_ArrayForEach(el, cJSON_GetObjectItemCaseSensitive(r, "ef")) {
        if (!cJSON_IsString(el) || q->nef >= PUNTO_MV_N) break;
        copia(q->ef[q->nef++], PUNTO_MV_L, el);
    }
    copia(q->u, sizeof q->u, cJSON_GetObjectItemCaseSensitive(r, "u"));
    const cJSON *sez = NULL;
    cJSON_ArrayForEach(sez, cJSON_GetObjectItemCaseSensitive(r, "s")) {
        const cJSON *k = cJSON_GetObjectItemCaseSensitive(sez, "k");
        int s = -1;
        for (int j = 0; j < PUNTO_SEZIONI && cJSON_IsString(k); j++) if (strcmp(k->valuestring, PUNTO_CHIAVI[j]) == 0) s = j;
        if (s < 0) continue;
        int i = 0;
        const cJSON *x = NULL;
        cJSON_ArrayForEach(x, cJSON_GetObjectItemCaseSensitive(sez, "v")) {
            if (i >= PUNTO_VOCI) break;
            voce_punto_t *v = &q->v[s][i++];
            copia(v->id, sizeof v->id, cJSON_GetObjectItemCaseSensitive(x, "id"));
            copia(v->c, sizeof v->c, cJSON_GetObjectItemCaseSensitive(x, "c"));
            copia(v->g, sizeof v->g, cJSON_GetObjectItemCaseSensitive(x, "g"));
            copia(v->d, sizeof v->d, cJSON_GetObjectItemCaseSensitive(x, "d"));
            copia(v->e, sizeof v->e, cJSON_GetObjectItemCaseSensitive(x, "e"));
            copia(v->b, sizeof v->b, cJSON_GetObjectItemCaseSensitive(x, "b"));
            copia(v->p, sizeof v->p, cJSON_GetObjectItemCaseSensitive(x, "p"));
            // Codici delle azioni che nascono da un esito: ["A1","A2"] diventa "A1 A2".
            const cJSON *it = NULL;
            cJSON_ArrayForEach(it, cJSON_GetObjectItemCaseSensitive(x, "a")) {
                if (!cJSON_IsString(it)) continue;
                const size_t l = strlen(v->a);
                snprintf(v->a + l, sizeof v->a - l, "%s%s", l ? " " : "", it->valuestring);
            }
            // Scelte pronte di una domanda e indice della consigliata (-1 se il PC non ne indica una: la memoria azzerata direbbe 0).
            v->nq = 0;
            v->r = -1;
            cJSON_ArrayForEach(it, cJSON_GetObjectItemCaseSensitive(x, "q")) {
                if (v->nq >= PUNTO_Q_N) break;
                if (cJSON_IsString(it)) { copia(v->q[v->nq], PUNTO_Q, it); v->nq++; }
            }
            const cJSON *cons = cJSON_GetObjectItemCaseSensitive(x, "r");
            if (cJSON_IsNumber(cons) && cons->valueint >= 0 && cons->valueint < v->nq) v->r = (int8_t)cons->valueint;
        }
        const cJSON *n = cJSON_GetObjectItemCaseSensitive(sez, "n");
        q->nv[s] = i;
        q->n[s] = cJSON_IsNumber(n) && n->valueint >= i ? n->valueint : i;
    }
    lvgl_port_lock(0);
    // La domanda a cui si e' risposto non c'e' piu' nel messaggio: i suoi tasti spenti non servono piu'.
    if (scelta_inviata[0]) {
        bool ancora = false;
        for (int i = 0; i < q->nv[SEZ_DOMANDE]; i++) if (strcmp(q->v[SEZ_DOMANDE][i].id, scelta_inviata) == 0) ancora = true;
        if (!ancora) scelta_inviata[0] = 0;
    }
    // La voce a cui si stava per rispondere non c'e' piu' nel messaggio: la risposta si annulla e la fascia lo dice.
    if (risp_id[0]) {
        bool ancora = false;
        for (int s = 0; s < PUNTO_SEZIONI; s++)
            for (int i = 0; i < q->nv[s]; i++) if (strcmp(q->v[s][i].id, risp_id) == 0 && strcmp(sigla_voce(&q->v[s][i]), risp_sigla) == 0) ancora = true;
        if (!ancora) { risp_id[0] = 0; risp_sigla[0] = 0; lv_label_set_text(l_fascia, "Risposta annullata: la voce non c'e' piu'"); aggiorna_rispondi_bloccato(); }
    }
    // Uguale solo se uguale in tutto (seconda passata, 02/12/2026 sera, come l'orologio): col solo id, quando e letto restavano sullo
    // schermo i passi vecchi di un lavoro, le voci tolte con Letto e il tasto Ripeti spento quando la voce arrivava dopo il messaggio
    // provvisorio (stesso id). Le due copie partono azzerate (memset qui sopra, calloc all'avvio): il confronto byte per byte e' giusto.
    // punto_forza: dopo un Letto si ridisegna comunque, cosi' una voce nascosta al tocco torna se il PC non l'ha tolta.
    const bool uguale = !punto_mai && !punto_forza && memcmp(punto, q, sizeof *q) == 0;
    // "Visto" si rimanda solo per un punto nuovo (come prima: id, quando o letto cambiati), non per un passo in piu' o una voce tolta.
    const bool nuovo = punto_mai || strcmp(punto->id, q->id) != 0 || punto->quando != q->quando || punto->letto != q->letto;
    punto_forza = false;
    if (!uguale) {
        punto_nuovo = punto;
        punto = q;
        punto_mai = false;
        disegna_punto_bloccato();
        if (nuovo) punto_visto_mandato = false;
    }
    const bool pannello_aperto = in_vista(pannello_voce);
    lvgl_port_unlock();
    if (punto->letto) luce_spegni(LUCE_PUNTO);
    if (!punto->id[0] || !punto->audio || punto->letto || strcmp(punto->id, punto_annunciato) == 0) return;
    snprintf(punto_annunciato, sizeof punto_annunciato, "%s", punto->id);
    if (pannello_aperto) return;
    if (modalita == MODALITA_SILENZIOSO) return;
    luce_accendi(LUCE_PUNTO);
    if (modalita == MODALITA_VOLUME && !voce_silenziata) {   // voce silenziata dal tasto (03/12/2026): resta la luce
        snprintf(punto_id_ascolta, sizeof punto_id_ascolta, "%s", punto->id);
        punto_ascolta_richiesta = true;
    }
}

// Visto (da veglia, ogni 2 s): il punto e' rimasto PUNTO_VISTO_MS sullo schermo acceso, col pannello della risposta e le
// Impostazioni chiusi. Una volta per punto; spegne anche la luce del punto.
static void punto_visto_controlla(uint32_t t)
{
    if (!punto) return;
    char id[33];
    lvgl_port_lock(0);
    const bool visto_ora = sbloccato && schermo_acceso && !in_impostazioni && !punto_mai && punto->id[0] && !in_vista(pannello_voce)
                           && !wifi_schermo_aperto();
    snprintf(id, sizeof id, "%s", punto->id);
    lvgl_port_unlock();
    if (!visto_ora) { punto_mostrato_ms = 0; return; }
    if (punto_visto_mandato) return;
    if (!punto_mostrato_ms) { punto_mostrato_ms = t ? t : 1; return; }
    if (t - punto_mostrato_ms < PUNTO_VISTO_MS) return;
    punto_visto_mandato = true;
    luce_spegni(LUCE_PUNTO);
    char json[96];
    snprintf(json, sizeof json, "{\"t\":\"punto_visto\",\"id\":\"%.32s\"}", id);
    spedisci_come(json, true);
}

// ---- approvazioni (come l'orologio, PROTOCOLLO.md del PC "Approvazioni dall'orologio") -------------------------------
// Le richieste di approvazione (chiavi dei comandi, pubblicazioni) si approvano con due tocchi: "Si'" diventa "Confermo" per
// CONFERMA_MS, e solo il secondo tocco manda "approva"; "No" manda "nega" al primo. Il segreto che apre la serratura lo
// genera il Watcher col generatore hardware (esp_fill_random), lo scrive in NVS PRIMA di mandarlo e non lo mostra ne' lo
// scrive nel registro; al PC va solo dentro le buste cifrate. Finche' il PC non dice `ser` si rimanda "approvatore" ogni
// APPROVATORE_OGNI_MS, solo a schermo acceso. Le richieste si chiedono insieme al punto e stanno in cima alla schermata
// dell'assistente; una richiesta nuova accende la luce (tranne in Silenzioso) e, a schermo spento e da sbloccato, lo schermo.
// Il PC oggi accetta le approvazioni solo dal dispositivo "orologio" (serratura `orologio`, pc\servizio_nucleo.mjs): al
// Watcher risponde {"ok":false,"motivo":"non_ancora"}. Il firmware lo prende in silenzio (niente fascia, niente telemetria)
// e da li' chiede le richieste solo ogni APPROVAZIONI_NON_ANCORA_MS: quando il PC le accettera', bastera' quel giro.
#define RICHIESTE_MAX 3                       // OROLOGIO_RICHIESTE_MAX del PC: le altre restano sul telefono
#define RICHIESTE_SPENTO_OGNI_MS (15u * 60u * 1000u)   // In ascolto, a schermo spento: ogni 15 minuti (13/12/2026, come l'orologio)
#define CONFERMA_MS   5000
#define APPROVATORE_OGNI_MS (10 * 60 * 1000)  // la vita di una richiesta di diventare approvatore sul PC (come l'orologio)
// Assoluto e cautela nostra: un PC che risponde "non_ancora" cambia solo con un aggiornamento del PC; mezz'ora basta per
// accorgersene senza consumare batteria ogni 30 s.
#define APPROVAZIONI_NON_ANCORA_MS (30 * 60 * 1000)
#define COLORE_LIVE 0xE06C5A
#define LUCE_RICHIESTA 4u
typedef struct { char id[33]; char t[84]; char d[204]; char v[48]; bool live; } richiesta_app_t;
static richiesta_app_t *rich = NULL;          // PSRAM, RICHIESTE_MAX; si tocca col blocco di LVGL
static int n_rich = 0, n_rich_tot = 0;
static bool appr_ser = false;                 // il PC ha la serratura del Watcher (solo il dialogo)
static bool richieste_mai = true;
static char rich_firma[RICHIESTE_MAX * 33 + 4];   // gli id a schermo in fila: lo stesso elenco non si ridisegna
static char rich_viste[RICHIESTE_MAX * 33 + 4];   // gli id gia' segnalati (solo il dialogo)
static char appr_riga[72];                    // la riga discreta sullo stato dell'approvatore, "" = niente
static lv_obj_t *box_rich = NULL;
static lv_obj_t *si_tasto[RICHIESTE_MAX], *no_tasto[RICHIESTE_MAX], *si_testo[RICHIESTE_MAX];
static uint32_t conferma_fino[RICHIESTE_MAX];  // 0 = "Si'", altrimenti fino a quando vale "Confermo"
static uint32_t approvatore_inviato_ms = 0;
static bool approvatore_mai = true;
static volatile uint32_t non_ancora_dal = 0;  // 0 = il PC le accetta (o non lo si sa ancora)
static uint32_t richieste_chieste_ms = 0;     // solo veglia

// Si possono chiedere le richieste adesso? Si', salvo un "non_ancora" recente.
static bool approvazioni_ora(uint32_t t)
{
    const uint32_t d = non_ancora_dal;
    return !d || t - d >= APPROVAZIONI_NON_ANCORA_MS;
}

static void tocco_si(lv_event_t *e)
{
    const int k = (int)(intptr_t)lv_event_get_user_data(e);
    if (!rich || k < 0 || k >= n_rich || !si_testo[k]) return;
    const uint32_t t = adesso_ms();
    if (!conferma_fino[k] || (int32_t)(t - conferma_fino[k]) >= 0) {
        conferma_fino[k] = (t + CONFERMA_MS) | 1;
        lv_label_set_text(si_testo[k], "Confermo");
        return;
    }
    conferma_fino[k] = 0;
    char s[65], json[160];
    if (!memoria_segreto_approva(s)) { lv_label_set_text(l_fascia, "Approvazioni: il Watcher non e' ancora approvatore"); return; }
    snprintf(json, sizeof json, "{\"t\":\"approva\",\"id\":\"%.32s\",\"segreto\":\"%.64s\"}", rich[k].id, s);
    const bool in_coda = spedisci(json);
    memset(s, 0, sizeof s);
    memset(json, 0, sizeof json);
    if (!in_coda) { lv_label_set_text(l_fascia, "Approvazione non partita: riprova"); lv_label_set_text(si_testo[k], "Si'"); return; }
    lv_label_set_text(si_testo[k], "Invio...");
    abilita(si_tasto[k], false);
    abilita(no_tasto[k], false);
}

static void tocco_no(lv_event_t *e)
{
    const int k = (int)(intptr_t)lv_event_get_user_data(e);
    if (!rich || k < 0 || k >= n_rich) return;
    char json[96];
    snprintf(json, sizeof json, "{\"t\":\"nega\",\"id\":\"%.32s\"}", rich[k].id);
    if (!spedisci(json)) { lv_label_set_text(l_fascia, "Risposta non partita: riprova"); return; }
    conferma_fino[k] = 0;
    abilita(si_tasto[k], false);
    abilita(no_tasto[k], false);
}

// "Confermo" non toccato in tempo torna "Si'". Timer di LVGL (blocco gia' preso).
static void timer_conferma(lv_timer_t *tm)
{
    (void)tm;
    const uint32_t t = adesso_ms();
    for (int k = 0; k < RICHIESTE_MAX; k++) {
        if (!conferma_fino[k] || (int32_t)(t - conferma_fino[k]) < 0) continue;
        conferma_fino[k] = 0;
        if (si_testo[k]) lv_label_set_text(si_testo[k], "Si'");
    }
}

// Le schede in cima alla schermata, da `rich`. Col blocco di LVGL preso.
static void disegna_richieste_bloccato(void)
{
    lv_obj_clean(box_rich);
    memset(si_tasto, 0, sizeof si_tasto);
    memset(no_tasto, 0, sizeof no_tasto);
    memset(si_testo, 0, sizeof si_testo);
    memset(conferma_fino, 0, sizeof conferma_fino);
    for (int k = 0; k < n_rich; k++) {
        const richiesta_app_t *q = &rich[k];
        lv_obj_t *c = lv_obj_create(box_rich);
        lv_obj_remove_style_all(c);
        lv_obj_set_size(c, LV_PCT(100), LV_SIZE_CONTENT);
        lv_obj_set_style_bg_color(c, lv_color_hex(q->live ? 0x3A1E1E : COLORE_VOCE), 0);
        lv_obj_set_style_bg_opa(c, LV_OPA_COVER, 0);
        lv_obj_set_style_radius(c, 12, 0);
        lv_obj_set_style_pad_all(c, 10, 0);
        lv_obj_set_style_pad_row(c, 6, 0);
        if (q->live) { lv_obj_set_style_border_color(c, lv_color_hex(COLORE_LIVE), 0); lv_obj_set_style_border_width(c, 2, 0); }
        lv_obj_set_flex_flow(c, LV_FLEX_FLOW_COLUMN);
        lv_obj_clear_flag(c, LV_OBJ_FLAG_CLICKABLE);
        lv_obj_clear_flag(c, LV_OBJ_FLAG_SCROLLABLE);
        if (q->live) lv_label_set_text(scritta_punto(c, &lv_font_montserrat_18, COLORE_LIVE), "PUBBLICAZIONE LIVE");
        lv_label_set_text(scritta_punto(c, &lv_font_montserrat_18, COLORE_TESTO), q->t[0] ? q->t : "Richiesta di approvazione");
        if (q->d[0]) lv_label_set_text(scritta_punto(c, &lv_font_montserrat_16, COLORE_TENUE), q->d);
        if (q->v[0]) lv_label_set_text_fmt(scritta_punto(c, &lv_font_montserrat_16, COLORE_TENUE), "Chiave: %s", q->v);
        lv_obj_t *f = fila(c, LV_FLEX_FLOW_ROW);
        lv_obj_set_flex_align(f, LV_FLEX_ALIGN_SPACE_EVENLY, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
        si_tasto[k] = tasto(f, "Si'", tocco_si, k, 110, 44, &lv_font_montserrat_18, &si_testo[k]);
        no_tasto[k] = tasto(f, "No", tocco_no, k, 110, 44, &lv_font_montserrat_18, NULL);
    }
    if (n_rich_tot > n_rich) lv_label_set_text_fmt(scritta_punto(box_rich, &lv_font_montserrat_16, COLORE_TENUE), "+%d sul telefono", n_rich_tot - n_rich);
    if (appr_riga[0]) lv_label_set_text(scritta_punto(box_rich, &lv_font_montserrat_16, COLORE_TENUE), appr_riga);
    visibile(box_rich, n_rich > 0 || appr_riga[0]);
}

static void ridisegna_richieste(void)
{
    if (!box_rich || !rich) return;
    lvgl_port_lock(0);
    disegna_richieste_bloccato();
    lvgl_port_unlock();
}

// Se serve, manda "approvatore" (dal dialogo, dopo un elenco con ser falso). Il segreto si genera solo se non c'e', e si
// scrive in NVS prima dell'invio: se la busta parte e la risposta si perde, il Watcher ha gia' il segreto che il PC conosce.
static void approvatore_se_serve(void)
{
    if (appr_ser) { if (appr_riga[0]) { appr_riga[0] = 0; ridisegna_richieste(); } return; }
    const uint32_t t = adesso_ms();
    if (!approvatore_mai && t - approvatore_inviato_ms < APPROVATORE_OGNI_MS) return;
    char s[65];
    if (!memoria_segreto_approva(s)) {
        uint8_t b[32];
        esp_fill_random(b, sizeof b);
        for (int i = 0; i < 32; i++) snprintf(s + 2 * i, 3, "%02x", b[i]);
        memset(b, 0, sizeof b);
        if (!memoria_imposta_segreto_approva(s)) { memset(s, 0, sizeof s); ESP_LOGW(TAG, "approvatore: segreto non salvato"); return; }
    }
    char json[160];
    snprintf(json, sizeof json, "{\"t\":\"approvatore\",\"segreto\":\"%.64s\"}", s);
    const bool in_coda = spedisci_come(json, true);
    memset(s, 0, sizeof s);
    memset(json, 0, sizeof json);
    if (!in_coda) return;   // coda piena: al prossimo elenco
    approvatore_inviato_ms = t;
    approvatore_mai = false;
}

// Risposta a "richieste" (dialogo): il JSON si legge senza blocco, il blocco solo per scambiare e ridisegnare.
static void richieste_ricevi(const cJSON *r)
{
    if (!rich) return;
    appr_ser = cJSON_IsTrue(cJSON_GetObjectItemCaseSensitive(r, "ser"));
    richiesta_app_t nuove[RICHIESTE_MAX];
    memset(nuove, 0, sizeof nuove);
    int k = 0;
    const cJSON *x = NULL;
    cJSON_ArrayForEach(x, cJSON_GetObjectItemCaseSensitive(r, "r")) {
        if (k >= RICHIESTE_MAX) break;
        richiesta_app_t *q = &nuove[k];
        copia(q->id, sizeof q->id, cJSON_GetObjectItemCaseSensitive(x, "id"));
        if (!q->id[0]) continue;
        copia(q->t, sizeof q->t, cJSON_GetObjectItemCaseSensitive(x, "t"));
        copia(q->d, sizeof q->d, cJSON_GetObjectItemCaseSensitive(x, "d"));
        copia(q->v, sizeof q->v, cJSON_GetObjectItemCaseSensitive(x, "v"));
        q->live = cJSON_IsTrue(cJSON_GetObjectItemCaseSensitive(x, "live"));
        k++;
    }
    const cJSON *n = cJSON_GetObjectItemCaseSensitive(r, "n");
    const int tot = cJSON_IsNumber(n) && n->valueint >= k ? n->valueint : k;
    char firma[sizeof rich_firma];
    firma[0] = 0;
    bool nuova = false;
    for (int i = 0; i < k; i++) {
        strncat(firma, nuove[i].id, sizeof firma - strlen(firma) - 1);
        if (!strstr(rich_viste, nuove[i].id)) nuova = true;
    }
    snprintf(rich_viste, sizeof rich_viste, "%s", firma);
    if (nuova) luce_accendi(LUCE_RICHIESTA);
    if (k == 0) luce_spegni(LUCE_RICHIESTA);
    if (!richieste_mai && strcmp(firma, rich_firma) == 0 && tot == n_rich_tot) return;
    lvgl_port_lock(0);
    memcpy(rich, nuove, sizeof nuove);
    n_rich = k;
    n_rich_tot = tot;
    snprintf(rich_firma, sizeof rich_firma, "%s", firma);
    richieste_mai = false;
    if (box_rich) disegna_richieste_bloccato();
    // Una richiesta NUOVA a schermo spento lo accende sulla richiesta con Si'/No (eccezione voluta a "lo schermo lo accende
    // solo chi usa il Watcher", come l'orologio: senza, chi lo porta non sa che deve guardare). Solo da sbloccato.
    if (nuova && !schermo_acceso && sbloccato) {
        visibile(pannello_voce, false);
        in_impostazioni = false;
        accendi_bloccato();
        if (assistente) lv_obj_scroll_to_y(assistente, 0, LV_ANIM_OFF);
    }
    lvgl_port_unlock();
}

static void bloccato_ora(void);   // nel dialogo, piu' sotto

// Le risposte del PC ai messaggi delle approvazioni (dialogo). Bloccato: lo schermo torna a quello di blocco.
static void approvazioni_risposta(const char *inviato, const cJSON *r, bool ok, const char *motivo)
{
    if (!ok && strcmp(motivo, "bloccato") == 0) { bloccato_ora(); return; }
    // Il PC non accetta ancora le approvazioni da questo dispositivo: in silenzio, e si riprova di rado.
    if (!ok && strcmp(motivo, "non_ancora") == 0) {
        non_ancora_dal = adesso_ms() | 1;
        if (strstr(inviato, "\"approva\"") || strstr(inviato, "\"nega\"")) fascia("Approvazioni non ancora attive per il Watcher");
        return;
    }
    if (ok) non_ancora_dal = 0;
    if (strstr(inviato, "\"richieste\"")) {
        // L'approvatore si rimanda solo a schermo acceso: a schermo spento (In ascolto) rimandarlo ogni 10 minuti farebbe
        // suonare il telefono senza che nessuno guardi il Watcher.
        if (ok) { richieste_ricevi(r); if (schermo_acceso) approvatore_se_serve(); }
        return;
    }
    if (strstr(inviato, "\"approvatore\"")) {
        if (ok) snprintf(appr_riga, sizeof appr_riga, "Approvazioni: in attesa del si' sul telefono");
        else if (strcmp(motivo, "senza_telefono") == 0) snprintf(appr_riga, sizeof appr_riga, "Approvazioni: nessun telefono abbinato");
        else if (strcmp(motivo, "formato") == 0) {   // segreto rovinato: se ne fa uno nuovo al prossimo elenco
            memoria_togli_segreto_approva();
            approvatore_mai = true;
            snprintf(appr_riga, sizeof appr_riga, "Approvazioni: riprovo");
        } else snprintf(appr_riga, sizeof appr_riga, "Approvazioni: il PC dice %.40s", motivo);
        ridisegna_richieste();
        return;
    }
    // "approva" o "nega": un tocco di chi porta il Watcher, quindi l'esito si dice sempre.
    const bool si = strstr(inviato, "\"approva\"") != NULL;
    if (ok) {
        fascia(si ? "Approvato" : "Negato");
    } else {
        char riga[80];
        const cJSON *rim = cJSON_GetObjectItemCaseSensitive(r, "rimasti");
        if (strcmp(motivo, "materiale") == 0 && cJSON_IsNumber(rim) && rim->valueint <= 0) {
            memoria_togli_segreto_approva();   // la serratura e' stata tolta: il segreto non vale piu'
            appr_ser = false;
            approvatore_mai = true;
            snprintf(riga, sizeof riga, "Approvazioni tolte: chiedo di nuovo il si' al telefono");
        } else if (strcmp(motivo, "materiale") == 0) {
            snprintf(riga, sizeof riga, "Segreto rifiutato: restano %d tentativi", cJSON_IsNumber(rim) ? rim->valueint : 0);
        } else if (strcmp(motivo, "non_approvatore") == 0) {
            approvatore_mai = true;
            snprintf(riga, sizeof riga, "Watcher non approvatore: chiedo il si' al telefono");
        } else {
            snprintf(riga, sizeof riga, "%s",
                     strcmp(motivo, "scaduta") == 0 ? "Richiesta scaduta"
                     : strcmp(motivo, "decisa") == 0 ? "Richiesta gia' decisa"
                     : strcmp(motivo, "non_ammessa") == 0 ? "Questa la decide il telefono"
                     : strcmp(motivo, "voce_inesistente") == 0 ? "Chiave inesistente: richiesta caduta"
                     : strcmp(motivo, "formato") == 0 ? "Richiesta non valida"
                     : "Il PC non ha accettato");
        }
        errore(si ? "approva" : "nega", riga);
    }
    spedisci_come("{\"t\":\"richieste\"}", true);   // l'elenco cambia comunque
}

// Il riquadro delle richieste in cima alla schermata (creato una volta, da disegna_assistente).
static void disegna_box_richieste(lv_obj_t *genitore)
{
    box_rich = fila(genitore, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_style_pad_row(box_rich, 8, 0);
    lv_obj_add_flag(box_rich, LV_OBJ_FLAG_HIDDEN);
    lv_timer_create(timer_conferma, 500, NULL);
}

static void disegna_assistente(lv_obj_t *schermo)
{
    assistente = lv_obj_create(schermo);
    lv_obj_remove_style_all(assistente);
    lv_obj_set_size(assistente, AREA_L, AREA_H);   // lo stesso posto del pannello della risposta, che ci si mette sopra
    lv_obj_align(assistente, LV_ALIGN_TOP_MID, 0, AREA_Y);
    lv_obj_set_flex_flow(assistente, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_flex_align(assistente, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_pad_row(assistente, 10, 0);
    lv_obj_set_style_pad_bottom(assistente, 12, 0);
    lv_obj_add_flag(assistente, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_scroll_dir(assistente, LV_DIR_VER);
    disegna_box_richieste(assistente);          // le approvazioni in cima, come l'orologio
    crea_tasti_voce(assistente, QUALE_PUNTO);   // Ripeti, Pausa, Velocizza: sempre sotto il messaggio
    // Il tasto Risponde (Claude | Locale) stava qui fino al 03/12/2026: ora e' nelle Impostazioni (disegna_impostazioni).
    sezioni = fila(assistente, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_flex_align(sezioni, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_START);
    lv_obj_set_style_pad_row(sezioni, 8, 0);
    lv_label_set_text(scritta_punto(sezioni, &lv_font_montserrat_18, COLORE_TENUE), "Chiedo al PC...");
    lv_obj_add_flag(assistente, LV_OBJ_FLAG_HIDDEN);
}

// ---- pannello della risposta ----------------------------------------------------------------------------------------
static volatile uint32_t risposta_vista_dal = 0;   // da quando il pannello e' in vista a schermo acceso (0 = no), solo veglia

static void tocco_chiudi_voce(lv_event_t *e)
{
    (void)e;
    ferma_ascolto = true;
    visibile(pannello_voce, false);
    luce_spegni(LUCE_RISPOSTA);   // chiuderla vuol dire averla vista
    punto_da_chiedere = true;
}

static void disegna_pannello(lv_obj_t *schermo)
{
    pannello_voce = lv_obj_create(schermo);
    lv_obj_remove_style_all(pannello_voce);
    lv_obj_set_size(pannello_voce, AREA_L, AREA_H);
    lv_obj_align(pannello_voce, LV_ALIGN_TOP_MID, 0, AREA_Y);
    lv_obj_set_style_bg_color(pannello_voce, lv_color_black(), 0);
    lv_obj_set_style_bg_opa(pannello_voce, LV_OPA_COVER, 0);
    lv_obj_set_flex_flow(pannello_voce, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_flex_align(pannello_voce, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_pad_row(pannello_voce, 12, 0);
    lv_obj_set_style_pad_bottom(pannello_voce, 12, 0);
    lv_obj_add_flag(pannello_voce, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_scroll_dir(pannello_voce, LV_DIR_VER);
    testo_voce = scritta_punto(pannello_voce, &lv_font_montserrat_18, COLORE_TESTO);
    lv_label_set_text(testo_voce, "");
    crea_tasti_voce(pannello_voce, QUALE_RISPOSTA);   // Ripeti acceso se la risposta ha la voce
    tasto(pannello_voce, "Chiudi", tocco_chiudi_voce, 0, 200, 52, &lv_font_montserrat_18, NULL);
    lv_obj_add_flag(pannello_voce, LV_OBJ_FLAG_HIDDEN);
}

// ---- gesto di sblocco (come l'orologio, PROTOCOLLO.md del PC "Firmware felice-wifi, quinto giro") -----------------------
// 9 punti in una griglia 3x3, da bloccato e abbinato, nello stesso posto della schermata dell'assistente. Il gesto e' la
// sequenza dei punti toccati (1-9 per righe, dall'alto a sinistra): un punto puo' tornare, ma non due volte di fila; da
// GESTO_MIN a GESTO_MAX punti (regola del PC, pc\gesto.mjs). Va al PC nel campo "pin" di "sblocca" e il PC lo confronta con
// l'impronta; vale fino a mezzanotte come la frase. Misure in pixel, assolute: la griglia (3 passi da 66 px) sta nella zona
// dei contenuti, dentro il cerchio. GESTO_RAGGIO largo apposta (quasi mezzo passo), perche' sia sensibile.
// Memoria: 11 oggetti di LVGL creati una volta (nella PSRAM) e circa 200 byte di variabili qui sotto.
#define GESTO_PASSO  66
#define GESTO_LATO   (3 * GESTO_PASSO)
#define GESTO_RAGGIO 30
#define GESTO_PUNTO  30   // il diametro del punto disegnato
#define GESTO_MIN    4
#define GESTO_MAX    16
#define COLORE_PUNTO  0x3A4048
#define COLORE_ACCESO 0x7AA9A1
static lv_obj_t *punti[9], *traccia = NULL;   // `griglia` e' dichiarata in testa (la mostra aggiorna_bloccato)
static lv_point_t tratti[GESTO_MAX];
static char gesto[GESTO_MAX + 1];
static int n_gesto = 0;
static int ultimo_x = -1, ultimo_y = -1;   // posizione precedente del dito, per i movimenti veloci

static void azzera_gesto(void)
{
    n_gesto = 0;
    ultimo_x = ultimo_y = -1;
    memset(gesto, 0, sizeof gesto);
    lv_line_set_points(traccia, tratti, 0);
    for (int i = 0; i < 9; i++) lv_obj_set_style_bg_color(punti[i], lv_color_hex(COLORE_PUNTO), 0);
}

// Callback di LVGL sulla griglia (blocco gia' preso): il dito accende i punti che attraversa; al rilascio, se i punti sono
// abbastanza, il gesto parte per il PC e il disegno si cancella subito. Un gesto troppo corto dice solo "Errore PIN".
static void gesto_evento(lv_event_t *e)
{
    lv_event_code_t c = lv_event_get_code(e);
    if (c == LV_EVENT_PRESSED) azzera_gesto();
    if (c == LV_EVENT_PRESSED || c == LV_EVENT_PRESSING) {
        lv_indev_t *in = lv_indev_get_act();
        if (!in) return;
        lv_point_t p;
        lv_area_t a;
        lv_indev_get_point(in, &p);
        lv_obj_get_coords(griglia, &a);
        int x = p.x - a.x1, y = p.y - a.y1;
        // Si controlla tutto il tratto dalla posizione precedente a questa, a passi di 5 px: con un movimento veloce il dito
        // puo' saltare un punto fra due letture del touch (come l'orologio, a passi proporzionati alla griglia piu' piccola).
        int x0 = ultimo_x < 0 ? x : ultimo_x, y0 = ultimo_y < 0 ? y : ultimo_y;
        int dist = abs(x - x0) > abs(y - y0) ? abs(x - x0) : abs(y - y0);
        int passi = dist / 5 + 1;
        for (int s = 1; s <= passi && n_gesto < GESTO_MAX; s++) {
            int sx = x0 + (x - x0) * s / passi, sy = y0 + (y - y0) * s / passi;
            for (int i = 0; i < 9; i++) {
                int cx = GESTO_PASSO / 2 + (i % 3) * GESTO_PASSO, cy = GESTO_PASSO / 2 + (i / 3) * GESTO_PASSO;
                int dx = sx - cx, dy = sy - cy;
                if (dx * dx + dy * dy > GESTO_RAGGIO * GESTO_RAGGIO) continue;
                if (n_gesto > 0 && gesto[n_gesto - 1] == '1' + i) break;   // ancora sullo stesso punto
                gesto[n_gesto] = (char)('1' + i);
                tratti[n_gesto].x = (lv_coord_t)cx;
                tratti[n_gesto].y = (lv_coord_t)cy;
                n_gesto++;
                lv_line_set_points(traccia, tratti, (uint16_t)n_gesto);
                lv_obj_set_style_bg_color(punti[i], lv_color_hex(COLORE_ACCESO), 0);
                break;
            }
        }
        ultimo_x = x;
        ultimo_y = y;
    } else if (c == LV_EVENT_RELEASED || c == LV_EVENT_PRESS_LOST) {
        if (n_gesto >= GESTO_MIN) {
            char json[80];
            snprintf(json, sizeof json, "{\"t\":\"sblocca\",\"pin\":\"%s\"}", gesto);
            lv_label_set_text(l_fascia, "Controllo...");
            if (!spedisci(json)) lv_label_set_text(l_fascia, "Errore, ripetere");
            memset(json, 0, sizeof json);
        } else if (n_gesto > 0) {
            lv_label_set_text(l_fascia, "Errore PIN");
        }
        azzera_gesto();
    }
}

// La griglia, creata una volta e poi mostrata o nascosta (aggiorna_bloccato). Il dito resta della griglia: niente
// scorrimento passato allo schermo e niente "pressione persa" se esce un attimo dal bordo.
static void disegna_griglia(lv_obj_t *schermo)
{
    griglia = lv_obj_create(schermo);
    lv_obj_remove_style_all(griglia);
    lv_obj_set_size(griglia, GESTO_LATO, GESTO_LATO);
    lv_obj_align(griglia, LV_ALIGN_TOP_MID, 0, AREA_Y);
    lv_obj_add_flag(griglia, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_clear_flag(griglia, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_clear_flag(griglia, LV_OBJ_FLAG_SCROLL_CHAIN | LV_OBJ_FLAG_GESTURE_BUBBLE);
    lv_obj_add_flag(griglia, LV_OBJ_FLAG_PRESS_LOCK);
    lv_obj_add_event_cb(griglia, gesto_evento, LV_EVENT_ALL, NULL);
    traccia = lv_line_create(griglia);
    lv_obj_set_size(traccia, GESTO_LATO, GESTO_LATO);
    lv_obj_set_pos(traccia, 0, 0);
    lv_obj_set_style_line_width(traccia, 8, 0);
    lv_obj_set_style_line_color(traccia, lv_color_hex(COLORE_ACCESO), 0);
    lv_obj_set_style_line_rounded(traccia, true, 0);
    lv_obj_clear_flag(traccia, LV_OBJ_FLAG_CLICKABLE);
    for (int i = 0; i < 9; i++) {
        punti[i] = lv_obj_create(griglia);
        lv_obj_remove_style_all(punti[i]);
        lv_obj_set_size(punti[i], GESTO_PUNTO, GESTO_PUNTO);
        lv_obj_set_style_radius(punti[i], LV_RADIUS_CIRCLE, 0);
        lv_obj_set_style_bg_opa(punti[i], LV_OPA_COVER, 0);
        lv_obj_set_style_bg_color(punti[i], lv_color_hex(COLORE_PUNTO), 0);
        lv_obj_clear_flag(punti[i], LV_OBJ_FLAG_CLICKABLE);
        lv_obj_set_pos(punti[i], GESTO_PASSO / 2 + (i % 3) * GESTO_PASSO - GESTO_PUNTO / 2, GESTO_PASSO / 2 + (i / 3) * GESTO_PASSO - GESTO_PUNTO / 2);
    }
    lv_obj_add_flag(griglia, LV_OBJ_FLAG_HIDDEN);
}

// ---- disegno ----------------------------------------------------------------------------------------------------------

static void tocco_velo(lv_event_t *e) { (void)e; sveglia_chiesta = true; sveglia_veglia(); }

// Lo schermo tondo da 412 px: in alto la riga di stato e l'ora (dentro il cerchio a y 30 ci sono 210 px), il tasto delle
// Impostazioni in alto a sinistra, la fascia, poi la zona dei contenuti e in fondo la versione.
static void disegna(void)
{
    lv_obj_t *s = lv_scr_act();
    lv_obj_set_style_bg_color(s, lv_color_black(), 0);
    lv_obj_set_style_bg_opa(s, LV_OPA_COVER, 0);
    lv_obj_set_style_text_color(s, lv_color_white(), 0);
    lv_obj_clear_flag(s, LV_OBJ_FLAG_SCROLLABLE);

    l_stato = etichetta(s, &lv_font_montserrat_14, COLORE_STATO, 210, 28);
    l_ora = etichetta(s, &lv_font_montserrat_24, COLORE_TESTO, 120, 56);
    lv_label_set_text(l_ora, "--:--");

    // In alto a sinistra la rotella delle Impostazioni (come l'orologio), solo da sbloccato (aggiorna_bloccato).
    tasto_ingranaggio = tasto(s, LV_SYMBOL_SETTINGS, tocco_impostazioni, 0, 52, 40, &lv_font_montserrat_24, NULL);
    lv_obj_align(tasto_ingranaggio, LV_ALIGN_TOP_LEFT, 64, 54);   // 64 (era 72, 03/12/2026): fa posto all'altoparlante, dentro il cerchio
    lv_obj_add_flag(tasto_ingranaggio, LV_OBJ_FLAG_HIDDEN);
    // Tasto veloce della voce (03/12/2026): subito a destra della rotella (che occupa x 64-116, y 54-94), 44 x 44 px (area di tocco
    // minima) a x 124-168, y 52-96: fra la rotella e l'ora (il testo dell'ora sta circa fra x 173 e 239), dentro il cerchio e sopra
    // la fascia (da y 100). Altoparlante con l'onda quando la voce c'e', barrato quando e' silenziata. Nascosto come la rotella.
    tasto_silenzio = tasto(s, LV_SYMBOL_VOLUME_MAX, tocco_silenzio, 0, 44, 44, &lv_font_montserrat_24, &icona_silenzio);
    lv_obj_align(tasto_silenzio, LV_ALIGN_TOP_LEFT, 124, 52);
    silenzio_icona_bloccato();
    lv_obj_add_flag(tasto_silenzio, LV_OBJ_FLAG_HIDDEN);
    // Il tasto Wifi in alto a destra non c'e' piu' (08/12/2026): la wifi e' spenta di partenza e si accende dalle Impostazioni.

    l_fascia = etichetta(s, &lv_font_montserrat_16, COLORE_TENUE, AREA_L, 100);
    lv_label_set_long_mode(l_fascia, LV_LABEL_LONG_DOT);
    lv_obj_set_height(l_fascia, 40);   // due righe del carattere da 16 px; un testo piu' lungo finisce con "..."

    disegna_griglia(s);
    disegna_assistente(s);
    disegna_impostazioni(s);
    disegna_pannello(s);   // dopo: sta sopra la schermata dell'assistente

    // Versione in piccolo in fondo: dopo un aggiornamento via wifi si vede subito se e' arrivato.
    lv_label_set_text_fmt(etichetta(s, &lv_font_montserrat_14, 0x5C6670, 180, 354), "v %.12s", esp_app_get_description()->version);

    aggiorna_bloccato();
    lv_label_set_text(l_fascia, memoria_abbinato() ? "Avvio..." : TESTO_DA_ABBINARE);

    velo = lv_obj_create(lv_layer_top());
    lv_obj_remove_style_all(velo);
    lv_obj_set_size(velo, LV_PCT(100), LV_PCT(100));
    lv_obj_add_flag(velo, LV_OBJ_FLAG_CLICKABLE);   // assorbe i tocchi a schermo spento: un tocco riaccende e basta
    lv_obj_add_event_cb(velo, tocco_velo, LV_EVENT_PRESSED, NULL);
    lv_obj_add_flag(velo, LV_OBJ_FLAG_HIDDEN);
}

// ---- risposte del PC al dialogo -------------------------------------------------------------------

static void leggi_cod(const cJSON *r)
{
    const cJSON *c = cJSON_GetObjectItemCaseSensitive(r, "cod");
    voce_pc_ima = cJSON_IsString(c) && strcmp(c->valuestring, "ima") == 0;
}

static void leggi_scade(const cJSON *r)
{
    const cJSON *x = cJSON_GetObjectItemCaseSensitive(r, "scade");
    if (cJSON_IsNumber(x) && x->valuedouble > 1.7e12) scade_s = (int64_t)(x->valuedouble / 1000.0);
}

static void bloccato_ora(void)
{
    sbloccato = false;
    rete_per_sblocco(true);   // la frase di sblocco deve poter arrivare al PC anche con la wifi spenta
    scade_s = 0;
    lvgl_port_lock(0);
    lv_label_set_text(l_fascia, TESTO_BLOCCATO);
    aggiorna_bloccato();
    lvgl_port_unlock();
}

static void avanzamento(int percento)
{
    char riga[48];
    snprintf(riga, sizeof riga, "Scarico l'aggiornamento: %d%%", percento);
    fascia(riga);
}

// Risposta del PC a "aggiorna" (PROTOCOLLO.md, "Aggiornamento via wifi"): si scarica nel posto libero (ota_0/ota_1);
// se l'impronta coincide si riavvia sul programma nuovo, che parte "in prova".
static void aggiorna_da(cJSON *r, bool ok, const char *motivo)
{
    char riga[96];
    if (!ok) {
        if (strcmp(motivo, "gia_aggiornato") == 0) fascia("Nessun aggiornamento: e' gia' l'ultima versione");
        else if (strcmp(motivo, "bloccato") == 0) bloccato_ora();
        else { snprintf(riga, sizeof riga, "Aggiornamento: il PC dice %.60s", motivo); errore("aggiorna", riga); }
        return;
    }
    cJSON *u = cJSON_GetObjectItemCaseSensitive(r, "url");
    cJSON *d = cJSON_GetObjectItemCaseSensitive(r, "dim");
    cJSON *s = cJSON_GetObjectItemCaseSensitive(r, "sha256");
    cJSON *v = cJSON_GetObjectItemCaseSensitive(r, "versione");
    if (!cJSON_IsString(u) || !cJSON_IsNumber(d) || d->valuedouble < 1 || !cJSON_IsString(s)) {
        errore("aggiorna", "Aggiornamento: risposta del PC non valida"); return;
    }
    snprintf(riga, sizeof riga, "Il PC offre %.12s: scarico...", cJSON_IsString(v) ? v->valuestring : "?");
    fascia(riga);
    ponte_chiudi();   // lo scaricamento apre la sua connessione (LEZIONI_OROLOGIO.md: memoria per AES e TLS)
    scarico_in_corso = true;
    // Col telefono collegato o con la wifi spenta dalle Impostazioni (08/12/2026): l'aggiornamento si scarica sempre dalla wifi,
    // accesa per l'occasione (rete_forza) e rilasciata a ogni uscita, poi il ritocco di veglia la rispegne.
    if (!rete_forza(true) || !rete_attendi(60000)) {
        scarico_in_corso = false;
        rete_forza(false);
        errore("aggiorna", "Aggiornamento: serve la wifi");
        return;
    }
    aggiorna_esito_t e = aggiorna_scarica(u->valuestring, (size_t)d->valuedouble, s->valuestring, avanzamento);
    scarico_in_corso = false;
    rete_forza(false);
    if (e != AGGIORNA_OK) { errore("aggiorna", aggiorna_esito_testo(e)); return; }
    fascia("Aggiornato e verificato: riavvio");
    vTaskDelay(pdMS_TO_TICKS(1500));
    esp_restart();
}

static void gestisci_risposta(const char *inviato, const char *testo)
{
    cJSON *r = cJSON_Parse(testo);
    bool ok = r && cJSON_IsTrue(cJSON_GetObjectItemCaseSensitive(r, "ok"));
    cJSON *m = r ? cJSON_GetObjectItemCaseSensitive(r, "motivo") : NULL;
    const char *motivo = cJSON_IsString(m) ? m->valuestring : "";
    char riga[96];
    if (ok && cJSON_GetObjectItemCaseSensitive(r, "scade")) { leggi_cod(r); leggi_scade(r); }
    // Approvazioni (come l'orologio).
    if (strstr(inviato, "\"richieste\"") || strstr(inviato, "\"approvatore\"") || strstr(inviato, "\"approva\"")
        || strstr(inviato, "\"nega\"")) {
        approvazioni_risposta(inviato, r, ok, motivo);
        cJSON_Delete(r);
        return;
    }
    // Il tasto veloce della voce (03/12/2026): il PC risponde {"ok":true,"sil":N}; si allinea a N (se manca resta il valore del tocco).
    // In errore (PC vecchio, bloccato) l'icona torna a com'era e lo dice la fascia. Gli errori di rete li gestisce il dialogo.
    if (strstr(inviato, "\"silenzioso\"")) {
        if (ok) {
            const cJSON *x = cJSON_GetObjectItemCaseSensitive(r, "sil");
            silenzio_imposta(cJSON_IsNumber(x) ? x->valueint != 0 : voce_silenziata, true);
        } else {
            silenzio_imposta(silenzio_prima, true);
            if (strcmp(motivo, "bloccato") == 0) bloccato_ora();
            else { snprintf(riga, sizeof riga, "Voce: il PC dice %.60s", motivo[0] ? motivo : "errore"); errore("silenzioso", riga); }
        }
        cJSON_Delete(r);
        return;
    }
    // Schermata dell'assistente: "punto" e "punto_visto" vanno in silenzio (si chiedono da soli); "punto_letto" e' un tocco:
    // se non arriva lo si dice. Bloccato: lo schermo torna a quello di blocco.
    const bool di_punto = strstr(inviato, "\"punto\"") || strstr(inviato, "\"punto_letto\"") || strstr(inviato, "\"punto_visto\"")
                          || strstr(inviato, "\"punto_scelta\"") || strstr(inviato, "\"punto_fatta\"");
    if (di_punto) {
        if (!ok && strcmp(motivo, "bloccato") == 0) bloccato_ora();
        else if (strstr(inviato, "\"punto\"")) { if (ok) punto_ricevi(r); }
        else if (strstr(inviato, "\"punto_letto\"")) {
            // La voce si e' nascosta al tocco: il punto che arriva si ridisegna in ogni caso (tolta davvero, o di nuovo in vista se no).
            punto_forza = true;
            spedisci_come("{\"t\":\"punto\"}", true);
            if (!ok) { snprintf(riga, sizeof riga, "Letto: il PC dice %.60s", motivo); errore("punto", riga); }
        }
        // Una scelta pronta o un Fatto (02/12/2026): se il PC li ha presi si richiede il messaggio (la domanda o l'azione escono); se
        // la voce non c'e' piu' ("sparito": risolta altrove) si richiede e basta; altrimenti i tasti tornano accesi e lo dice.
        else if (strstr(inviato, "\"punto_scelta\"") || strstr(inviato, "\"punto_fatta\"")) {
            if (ok || strcmp(motivo, "sparito") == 0) spedisci_come("{\"t\":\"punto\"}", true);
            else {
                if (strstr(inviato, "\"punto_scelta\"")) scelta_riaccendi();
                snprintf(riga, sizeof riga, "Risposta: il PC dice %.60s", motivo);
                errore("punto", riga);
            }
        }
    } else if (strstr(inviato, "\"sblocca\"")) {
        // Il gesto: come la frase vale fino a `scade` (letta qui sopra) e la schermata dell'assistente si mostra subito. Un
        // gesto sbagliato dice solo "Errore PIN" (come l'orologio); tre errori di fila, fra gesti e frasi, scollegano.
        if (ok) { leggi_cod(r); leggi_scade(r); sblocco_riuscito(); fascia("Sbloccato"); }
        else if (strcmp(motivo, "pin_errato") == 0) errore("sblocca", "Errore PIN");
        else if (strcmp(motivo, "scollegato") == 0) errore("sblocca", "Watcher scollegato: va riabbinato col cavo");
        else { snprintf(riga, sizeof riga, "Il PC dice: %.60s", motivo); errore("sblocca", riga); }
    } else if (strstr(inviato, "\"aggiorna\"")) {
        aggiorna_da(r, ok, motivo);
    } else if (strstr(inviato, "\"blocca\"")) {
        bloccato_ora();
        fascia("Bloccato");
    } else {
        // "stato" (all'avvio e dalle Impostazioni): dopo un riavvio il Watcher si crede bloccato, il PC dice com'e' davvero.
        if (ok) { sblocco_riuscito(); fascia("PC raggiungibile, sbloccato fino a mezzanotte"); }
        else if (strcmp(motivo, "bloccato") == 0) bloccato_ora();
        else { snprintf(riga, sizeof riga, "Stato: il PC dice %.60s", motivo); errore("stato", riga); }
    }
    cJSON_Delete(r);
}

static const char *origine_di(const char *json)
{
    return strstr(json, "\"sblocca\"") ? "sblocca" : strstr(json, "\"aggiorna\"") ? "aggiorna" : strstr(json, "\"blocca\"") ? "blocca"
         : strstr(json, "\"punto") ? "punto" : strstr(json, "\"silenzioso\"") ? "silenzioso"
         : strstr(json, "\"approva") || strstr(json, "\"nega\"") || strstr(json, "\"richieste\"") ? "approva" : "stato";
}

#define TELEMETRIA_PAUSA_MS       2000
#define TELEMETRIA_RIPROVA_MS     30000
#define TELEMETRIA_RIPROVA_MAX_MS 120000

static void dialogo(void *arg)
{
    (void)arg;
    char *risposta = (char *)heap_caps_calloc(1, PUNTO_CAP, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    static char con[RICHIESTA_CON_BATTERIA];
    if (!risposta) { ESP_LOGE(TAG, "dialogo: memoria"); vTaskDelete(NULL); return; }
    richiesta_t r;
    uint32_t telemetria_dopo = 0, telemetria_attesa = TELEMETRIA_RIPROVA_MS;
    for (;;) {
        if (xQueueReceive(richieste, &r, pdMS_TO_TICKS(1000)) != pdTRUE) {
            // Niente in coda: la telemetria, se la voce non lavora e la wifi c'e'. In Risparmio a schermo spento non parte da
            // sola, nemmeno a ritentare (come l'orologio): gli eventi aspettano nella coda lo schermo acceso.
            if (!voce_occupata && (schermo_acceso || consumo == CONSUMO_IN_ASCOLTO) && in_linea_rete()
                && memoria_abbinato() && telemetria_da_mandare()
                && (int32_t)(adesso_ms() - telemetria_dopo) >= 0) {
                if (telemetria_manda()) { telemetria_attesa = TELEMETRIA_RIPROVA_MS; telemetria_dopo = adesso_ms() + TELEMETRIA_PAUSA_MS; }
                else { telemetria_dopo = adesso_ms() + telemetria_attesa; telemetria_attesa = telemetria_attesa >= TELEMETRIA_RIPROVA_MAX_MS / 2 ? TELEMETRIA_RIPROVA_MAX_MS : telemetria_attesa * 2; }
            }
            continue;
        }
        const char *json = con_batteria(r.json, con, sizeof con);
        if (rete_fase() == RETE_IN_COLLEGAMENTO && !r.di_fondo) fascia("Wifi in collegamento...");
        ponte_esito_t e = ponte_scambia(json, risposta, PUNTO_CAP);
        segna_pc(e);
        if (e == PONTE_OK) {
            aggiorna_conferma();   // il PC ha risposto: il programma nuovo funziona e resta
            gestisci_risposta(r.json, risposta);
        } else {
            if (strstr(r.json, "\"silenzioso\"")) silenzio_imposta(silenzio_prima, true);   // rete o ponte: l'icona torna com'era
            if (!r.di_fondo) errore(origine_di(r.json), ponte_esito_testo(e));
            else if (strstr(r.json, "\"punto\"")) punto_non_arrivato(ponte_esito_testo(e));
        }
        memset(&r, 0, sizeof r);
        memset(con, 0, sizeof con);
        memset(risposta, 0, PUNTO_CAP);
    }
}

// ---- voce: registrare (compito `orecchio`) -------------------------------------------------------------
// Come l'orologio dal 28/11/2026: un compito sempre acceso apre il microfono appena la rotella va giu', qualunque cosa stia
// facendo il resto; l'audio resta in un posto nella PSRAM finche' `parla` non lo ha spedito. Un posto solo.
// La pressione comincia SEMPRE a registrare: se il rilascio arriva prima di VOCE_MIN_MS era un clic e l'audio si butta.
#define PILA_ORECCHIO 6144
#define ATTESA_AUDIO_LIBERO_MS 3000
#define ATTESA_INVIO_MAX_MS (10 * 60 * 1000)
typedef struct {
    int16_t *pcm;
    size_t max;
    volatile long n;          // campioni registrati, -1 se il microfono non e' andato
    volatile bool finito;     // rotella rilasciata (o durata massima): n e' definitivo
    volatile bool pieno;      // dal primo istante della pressione finche' `parla` non lo ha spedito o buttato
    uint32_t inizio;
} registrazione_t;
static registrazione_t posto;
static uint32_t inizio_registrazione = 0;

// "Ti ascolto" compare solo da VOCE_MIN_MS: prima la pressione puo' ancora essere un clic, e la fascia non deve cambiare.
// Qui non si prende il blocco di LVGL (lo puo' tenere il risveglio dello schermo): la fascia la scrive veglia.
static bool continua_registrazione(void)
{
    const uint32_t ms = adesso_ms() - inizio_registrazione;
    if (ms >= VOCE_MIN_MS) ascolto_s = (int32_t)(ms / 1000);
    return tasto_giu;
}

static void orecchio(void *arg)
{
    (void)arg;
    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        if (posto.pieno || !tasto_giu) continue;   // un clic gia' finito: niente da registrare
        if (wifi_schermo_aperto()) wifi_schermo_chiudi_presto();   // la chiude il suo timer di LVGL, e la wifi riparte
        // Se suona una risposta, la pressione la ferma (continua_ascolto) e il codec torna libero in pochi millisecondi.
        if (xSemaphoreTake(codec_libero, pdMS_TO_TICKS(ATTESA_AUDIO_LIBERO_MS)) != pdTRUE) { fascia("Altoparlante occupato: riprova"); continue; }
        size_t max = (size_t)VOCE_MAX_S * VOCE_HZ;
        int16_t *pcm = NULL;
        for (; max >= (size_t)5 * VOCE_HZ; max /= 2) {
            pcm = heap_caps_malloc(max * 2, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
            if (pcm) break;
        }
        if (!pcm) { xSemaphoreGive(codec_libero); errore("voce", "Memoria insufficiente per registrare"); continue; }
        posto.pcm = pcm;
        posto.max = max;
        posto.n = 0;
        posto.finito = false;
        posto.inizio = adesso_ms();
        inizio_registrazione = posto.inizio;
        voce_campioni_pronti = 0;
        __sync_synchronize();
        posto.pieno = true;   // da qui `parla` puo' gia' mandare i pezzi pronti
        // Nessuna luce mentre si parla: la spegne `comandi`, che vede la rotella giu'.
        long n = voce_registra(pcm, max, continua_registrazione);
        xSemaphoreGive(codec_libero);
        ascolto_s = -1;
        posto.n = n;
        __sync_synchronize();
        posto.finito = true;
    }
}

// ---- voce: spedire, seguire, ascoltare (compito `parla`) ------------------------------------------------
#define RIPROVA_MIN_MS 1000
#define RIPROVA_MAX_MS 30000
#define ATTESA_VOCE_MAX_MS (35 * 60 * 1000)
#define ERRORI_STATO_MAX 3
static char id_voce[40];
static uint32_t riprova_voce = RIPROVA_MIN_MS, voce_dal = 0;
static int errori_voce = 0;
static char *schermo_voce = NULL;   // testo composto per il pannello, nella PSRAM
static uint32_t ms_invio = 0, ms_attesa = 0, ms_scarico = 0, ms_riproduzione = 0, bps_su = 0, bps_giu = 0, cod_giro = 0;
static rete_statistiche_t rete_inizio_giro;
static volatile bool ascolto_fermato = false;
// Perche' la voce si e' fermata (29/11/2026: il registro diceva "voce interrotta" con 0 ms di suono subito dopo lo scarico,
// e le cause possibili erano due, rotella premuta o codec occupato, con lo stesso testo). Ogni causa ha la sua frase, che va
// sotto la risposta, nella fascia e al PC (telemetria, origine "audio"), con le letture della rotella fallite fino a li'.
static const char *volatile motivo_fermata = "";
static volatile uint32_t letture_rotella_fallite = 0;

static void ferma_ascolto_per(const char *motivo)
{
    if (!ascolto_fermato) motivo_fermata = motivo;
    ascolto_fermato = true;
}

static void tempi_telemetria(int esito)
{
    rete_statistiche_t ora;
    rete_statistiche(&ora);
    const telemetria_tempi_t t = {
        .invio = ms_invio, .attesa = ms_attesa, .scarico = ms_scarico, .riproduzione = ms_riproduzione, .esito = esito,
        .richieste = ora.richieste - rete_inizio_giro.richieste,
        .connessioni = ora.collegamenti - rete_inizio_giro.collegamenti,
        .apertura = ora.ms_apertura - rete_inizio_giro.ms_apertura,
        .su = bps_su, .giu = bps_giu, .cod = cod_giro, .primo_suono = 0,
        .telefono = ora.telefono - rete_inizio_giro.telefono,
    };
    telemetria_tempi(&t);
}

static uint32_t riprova_da(cJSON *r)
{
    cJSON *x = cJSON_GetObjectItemCaseSensitive(r, "riprova_ms");
    uint32_t ms = cJSON_IsNumber(x) && x->valuedouble > 0 ? (uint32_t)x->valuedouble : RIPROVA_MIN_MS;
    return ms < RIPROVA_MIN_MS ? RIPROVA_MIN_MS : ms > RIPROVA_MAX_MS ? RIPROVA_MAX_MS : ms;
}

static void rifiuto_voce(const char *motivo)
{
    char riga[96];
    telemetria_errore("pc", motivo);   // il codice del PC, mai testo di chi parla
    if (strcmp(motivo, "bloccato") == 0) { bloccato_ora(); return; }
    if (strcmp(motivo, "incompleto") == 0) snprintf(riga, sizeof riga, "L'audio e' arrivato a meta': riprova");
    else if (strcmp(motivo, "troppo_lungo") == 0) snprintf(riga, sizeof riga, "Audio troppo lungo per il PC");
    else if (strcmp(motivo, "troppi_aperti") == 0) snprintf(riga, sizeof riga, "Troppi messaggi aperti: chiudine qualcuno nell'app");
    else snprintf(riga, sizeof riga, "Il PC dice: %.60s", motivo);
    fascia(riga);
}

// La lettura smette con la rotella premuta (che poi registra un messaggio nuovo), con Chiudi o Ripeti, o dopo una pausa
// piu' lunga di PAUSA_MAX_MS.
static bool continua_ascolto(void)
{
    if (tasto_giu) { ferma_ascolto_per("rotella premuta mentre suonava"); return false; }
    if (ferma_ascolto) { ferma_ascolto_per("fermata dallo schermo"); return false; }
    const uint32_t p = pausa_dal;
    if (voce_in_pausa && p && adesso_ms() - p > PAUSA_MAX_MS) { ferma_ascolto_per("pausa troppo lunga"); return false; }
    return true;
}

// Scarica la voce di `id` (PROTOCOLLO.md, "Risposta a voce sull'orologio": pezzi a 24 kHz, PCM da 4 s o ADPCM da 2 s), la
// riduce a 16 kHz pezzo per pezzo e poi la suona. Prima tutto lo scarico, poi il suono (l'orologio suona mentre scarica: e'
// un passo dopo). La velocita' scelta va al PC come "v" in tutti i pezzi (omessa a 1, come l'orologio).
// NULL se e' andato tutto bene, altrimenti la riga per lo schermo.
static const char *ascolta_risposta(const char *id, unsigned *secondi)
{
    char *buf = (char *)heap_caps_malloc(RISPOSTA_AUDIO_CAP, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    int16_t *pezzo = (int16_t *)heap_caps_malloc(VOCE_PC_PEZZO_BYTE, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    uint8_t *adpcm = (uint8_t *)heap_caps_malloc(VOCE_ADPCM_BYTE(VOCE_AUDIO_ADPCM_CAMPIONI), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    int16_t *pcm = NULL;
    const char *esito = NULL;
    size_t campioni = 0, pezzi = 1, scritti16 = 0;
    bool tagliata = false, ima = false;
    const bool chiedi_ima = voce_pc_ima;
    size_t per_pezzo = VOCE_PC_PEZZO_BYTE / 2;
    uint32_t byte_giu = 0;
    const uint32_t t_scarico = adesso_ms();
    const int vi = velocita;
    const char *v_campo = vi > 0 ? ",\"v\":" : "", *v_valore = vi > 0 ? VELOCITA_PC[vi] : "";
    ascolto_fermato = false;
    motivo_fermata = "";
    *secondi = 0;
    if (!buf || !pezzo || !adpcm) esito = "voce non scaricata: PSRAM piena";
    for (size_t i = 0; i < pezzi && !esito; i++) {
        if (tasto_giu) { ferma_ascolto_per("rotella premuta durante lo scarico"); break; }
        if (ferma_ascolto) { ferma_ascolto_per("fermata dallo schermo"); break; }
        char riga[48];
        snprintf(riga, sizeof riga, "Scarico la voce: pezzo %u di %u", (unsigned)(i + 1), (unsigned)pezzi);
        fascia(riga);
        char json[144];
        if (chiedi_ima) snprintf(json, sizeof json, "{\"t\":\"voce_audio\",\"id\":\"%.36s\",\"i\":%u,\"cod\":\"ima\"%s%s}", id, (unsigned)i, v_campo, v_valore);
        else snprintf(json, sizeof json, "{\"t\":\"voce_audio\",\"id\":\"%.36s\",\"i\":%u%s%s}", id, (unsigned)i, v_campo, v_valore);
        ponte_esito_t e = PONTE_ERRORE;
        for (int t = 0; t < 2 && e != PONTE_OK; t++) e = ponte_scambia(json, buf, RISPOSTA_AUDIO_CAP);   // un pezzo perso: una seconda volta
        segna_pc(e);
        if (e != PONTE_OK) { esito = ponte_esito_testo(e); break; }
        cJSON *r = cJSON_Parse(buf);
        cJSON *p = r ? cJSON_GetObjectItemCaseSensitive(r, "pcm") : NULL;
        if (!r || !cJSON_IsTrue(cJSON_GetObjectItemCaseSensitive(r, "ok")) || !cJSON_IsString(p)) {
            cJSON *m = r ? cJSON_GetObjectItemCaseSensitive(r, "motivo") : NULL;
            esito = cJSON_IsString(m) && strcmp(m->valuestring, "bloccato") == 0 ? "voce: bloccato" : "voce non disponibile sul PC";
            cJSON_Delete(r);
            break;
        }
        if (i == 0) {
            // Il primo pezzo dice quanto e' lunga la risposta: si controlla e si riserva tutto (a 16 kHz) nella PSRAM.
            cJSON *hz = cJSON_GetObjectItemCaseSensitive(r, "hz");
            cJSON *nc = cJSON_GetObjectItemCaseSensitive(r, "campioni");
            cJSON *np = cJSON_GetObjectItemCaseSensitive(r, "pezzi");
            double c = cJSON_IsNumber(nc) ? nc->valuedouble : 0;
            if (!cJSON_IsNumber(hz) || hz->valueint != VOCE_PC_HZ || c < 1 || c > (double)VOCE_MAX_S * VOCE_PC_HZ || !cJSON_IsNumber(np)) {
                esito = "voce in un formato sconosciuto";
            } else {
                cJSON *cod = cJSON_GetObjectItemCaseSensitive(r, "cod");
                ima = chiedi_ima && cJSON_IsString(cod) && strcmp(cod->valuestring, "ima") == 0;
                per_pezzo = ima ? VOCE_AUDIO_ADPCM_CAMPIONI : VOCE_PC_PEZZO_BYTE / 2;
                campioni = (size_t)c;
                pezzi = (campioni + per_pezzo - 1) / per_pezzo;
                tagliata = cJSON_IsTrue(cJSON_GetObjectItemCaseSensitive(r, "tagliata"));
                if ((size_t)np->valueint != pezzi) esito = "voce in un formato sconosciuto";
                else if (!(pcm = (int16_t *)heap_caps_malloc((campioni * 2 / 3 + 2) * 2, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT))) esito = "voce non scaricata: PSRAM piena";
            }
        }
        if (!esito) {
            const size_t attesi = campioni - i * per_pezzo < per_pezzo ? campioni - i * per_pezzo : per_pezzo;
            const size_t lung64 = strlen(p->valuestring);
            size_t letti = 0;
            byte_giu += (uint32_t)lung64;
            if (ima) {
                cJSON *nn = cJSON_GetObjectItemCaseSensitive(r, "n");
                if (!cJSON_IsNumber(nn) || nn->valuedouble != (double)attesi
                    || mbedtls_base64_decode(adpcm, VOCE_ADPCM_BYTE(VOCE_AUDIO_ADPCM_CAMPIONI), &letti, (const unsigned char *)p->valuestring, lung64) != 0
                    || !voce_adpcm_decodifica(adpcm, letti, attesi, pezzo)) esito = "voce arrivata male";
            } else if (mbedtls_base64_decode((unsigned char *)pezzo, attesi * 2, &letti, (const unsigned char *)p->valuestring, lung64) != 0
                       || letti != attesi * 2) {
                esito = "voce arrivata male";
            }
            if (!esito) scritti16 += voce_riduci(pezzo, attesi, pcm + scritti16);   // pezzi da 96 000 o 48 000: multipli di 3
        }
        cJSON_Delete(r);
    }
    ms_scarico = adesso_ms() - t_scarico;
    bps_giu = ms_scarico ? (uint32_t)((uint64_t)byte_giu * 1000u / ms_scarico) : 0;
    if (ima) cod_giro |= 2;
    free(buf);
    free(pezzo);
    free(adpcm);
    ponte_chiudi();   // la connessione sicura non serve mentre suona
    if (!esito && !ascolto_fermato && pcm && scritti16 > 0) {
        *secondi = (unsigned)(scritti16 / VOCE_HZ);
        char riga[48];
        snprintf(riga, sizeof riga, "Suono la voce (%u s)", *secondi);
        fascia(riga);
        if (tasto_giu) {
            ferma_ascolto_per("rotella premuta prima di suonare");
        } else if (xSemaphoreTake(codec_libero, 0) == pdTRUE) {
            const uint32_t t = adesso_ms();
            if (!voce_riproduci(pcm, scritti16, continua_ascolto)) esito = voce_errore()[0] ? voce_errore() : "altoparlante non disponibile";
            ms_riproduzione = adesso_ms() - t;
            xSemaphoreGive(codec_libero);
        } else {
            ferma_ascolto_per("codec occupato dal microfono");   // si sta registrando un messaggio nuovo: la voce cede il posto
        }
    }
    if (!esito && !ascolto_fermato && tagliata) esito = "voce tagliata: il resto e' nell'app";
    free(pcm);
    return esito;
}

// La riga che dice perche' la voce si e' fermata, anche al PC.
static void riga_fermata(char *dst, size_t cap)
{
    snprintf(dst, cap, "voce interrotta: %s (letture rotella fallite %lu)", motivo_fermata, (unsigned long)letture_rotella_fallite);
}

// Ascolta la risposta di id_voce; sotto il testo resta solo un errore (13/12/2026: suonata, interrotta e tempi vanno al PC e
// nel registro). Ogni lettura riparte
// dal testo della risposta (schermo_base): le righe sulla voce non si accumulano.
static void ascolta(bool a_richiesta)
{
    const size_t cap = RISPOSTA_VOCE_CAP + 64;
    const size_t base = schermo_base < cap ? schermo_base : strlen(schermo_voce);
    ferma_ascolto = false;
    schermo_voce[base] = 0;
    unsigned secondi = 0;
    const char *esito = ascolta_risposta(id_voce, &secondi);
    (void)secondi;
    char perche[96];
    riga_fermata(perche, sizeof perche);
    if (esito) snprintf(schermo_voce + base, cap - base, "\n\n(%.150s)", esito);
    mostra_voce(schermo_voce, false);
    fascia(esito ? "Voce non suonata: il motivo e' sotto la risposta" : "");
    if (esito) telemetria_errore("audio", esito);
    else if (ascolto_fermato) telemetria_errore("audio", perche);
    else luce_spegni(LUCE_RISPOSTA);   // ascoltata fino in fondo: vista
    if (!a_richiesta) tempi_telemetria(esito ? TELEMETRIA_VOCE_ERRORE : ascolto_fermato ? TELEMETRIA_VOCE_INTERROTTA : TELEMETRIA_VOCE_SUONATA);
}

// La voce del punto (PROTOCOLLO.md: voce_audio con l'id del punto). Il pannello non si tocca: l'esito va nella fascia.
static void ascolta_punto(const char *id)
{
    ferma_ascolto = false;
    fascia("Leggo il riepilogo...");
    unsigned secondi = 0;
    const char *esito = ascolta_risposta(id, &secondi);
    char riga[96];
    if (esito) { snprintf(riga, sizeof riga, "Voce non suonata: %.70s", esito); errore("audio", riga); }
    else if (ascolto_fermato) { riga_fermata(riga, sizeof riga); errore("audio", riga); }
    else { luce_spegni(LUCE_PUNTO); fascia(""); }
}

// Una richiesta di stato del messaggio a voce. Torna true se bisogna continuare a chiedere.
static bool chiedi_stato_voce(char *risposta)
{
    if (adesso_ms() - voce_dal > ATTESA_VOCE_MAX_MS) { errore("stato", "Non aspetto piu': la risposta sara' nell'app"); return false; }
    char json[96], con[RICHIESTA_CON_BATTERIA];
    snprintf(json, sizeof json, "{\"t\":\"voce_stato\",\"id\":\"%.36s\"}", id_voce);
    ponte_esito_t e = ponte_scambia(con_batteria(json, con, sizeof con), risposta, RISPOSTA_VOCE_CAP);
    segna_pc(e);
    if (e != PONTE_OK) {
        if (++errori_voce < ERRORI_STATO_MAX) return true;
        errore("stato", ponte_esito_testo(e));
        return false;
    }
    errori_voce = 0;
    aggiorna_conferma();
    cJSON *r = cJSON_Parse(risposta);
    bool ok = r && cJSON_IsTrue(cJSON_GetObjectItemCaseSensitive(r, "ok"));
    if (!ok) {
        cJSON *m = r ? cJSON_GetObjectItemCaseSensitive(r, "motivo") : NULL;
        rifiuto_voce(cJSON_IsString(m) ? m->valuestring : "risposta non valida");
        cJSON_Delete(r);
        return false;
    }
    leggi_cod(r);
    // Frase di sblocco (PROTOCOLLO.md): "ok" = questo messaggio ha sbloccato fino a `scade`; "no" = frase sbagliata, nella
    // fascia SOLO la nota del PC ("Errore PIN"); "scollegato" = il PC ha dimenticato il Watcher.
    cJSON *sb = cJSON_GetObjectItemCaseSensitive(r, "sblocco");
    const char *sblocco = cJSON_IsString(sb) ? sb->valuestring : "";
    if (strcmp(sblocco, "no") == 0 || strcmp(sblocco, "scollegato") == 0) {
        const bool via = strcmp(sblocco, "scollegato") == 0;
        cJSON *nota_pc = cJSON_GetObjectItemCaseSensitive(r, "nota");
        ascoltabile = false;
        lvgl_port_lock(0);
        abilita(tasti_voce[QUALE_RISPOSTA].ripeti, false);
        lvgl_port_unlock();
        bloccato_ora();
        fascia(via ? "Watcher scollegato: va riabbinato col cavo"
                   : cJSON_IsString(nota_pc) && nota_pc->valuestring[0] ? nota_pc->valuestring : "Errore PIN");
        telemetria_errore("sblocco", via ? "scollegato" : "rifiutato");
        cJSON_Delete(r);
        return false;
    }
    // Una risposta del PC a un messaggio vuol dire che il PC lo ha accettato da sbloccato (da bloccato risponde solo con "no").
    const bool da_frase = strcmp(sblocco, "ok") == 0;
    if (da_frase) leggi_scade(r);
    const bool fine = cJSON_IsTrue(cJSON_GetObjectItemCaseSensitive(r, "fine"));
    if (!sbloccato && (da_frase || fine)) { sblocco_riuscito(); fascia(""); }
    cJSON *t = cJSON_GetObjectItemCaseSensitive(r, "testo");
    cJSON *ri = cJSON_GetObjectItemCaseSensitive(r, "risposta");
    cJSON *n = cJSON_GetObjectItemCaseSensitive(r, "nota");
    const bool con_risposta = cJSON_IsString(ri) && ri->valuestring[0];
    const char *nota = cJSON_IsString(n) ? n->valuestring : "";
    // Un passaggio intermedio (trascrivo, scelgo, al lavoro...) va nella fascia e l'ultima risposta resta dov'e'. Solo una
    // nota troppo lunga per la fascia (una domanda del lavoro in corso) va nel pannello, come l'orologio.
    const bool in_fascia = !fine && nota[0] && strlen(nota) <= FASCIA_MAX_CAR;
    if (!fine) riprova_voce = riprova_da(r);
    if (in_fascia || (!fine && !nota[0])) {
        if (nota[0]) fascia(nota);
        cJSON_Delete(r);
        return true;
    }
    if (fine && voce_dal) ms_attesa = adesso_ms() - voce_dal;
    // Il messaggio era la sola frase di sblocco: niente da leggere, niente pannello; la fascia dice com'e' andata.
    if (fine && da_frase && !con_risposta && !cJSON_IsString(t)) {
        fascia(nota[0] ? nota : "Sbloccato fino a mezzanotte");
        punto_da_chiedere = true;
        tempi_telemetria(TELEMETRIA_SENZA_RISPOSTA);
        cJSON_Delete(r);
        return false;
    }
    cJSON *f = cJSON_GetObjectItemCaseSensitive(r, "file");
    int n_file = cJSON_IsArray(f) ? cJSON_GetArraySize(f) : 0;
    char riga_file[64] = "";
    if (n_file > 0) snprintf(riga_file, sizeof riga_file, "\n\n%d file nello Scambio: aprili dal telefono", n_file);
    snprintf(schermo_voce, RISPOSTA_VOCE_CAP + 64, "%s%s%s%s%s",
             cJSON_IsString(t) ? "Tu: " : "", cJSON_IsString(t) ? t->valuestring : "", cJSON_IsString(t) ? "\n\n" : "",
             con_risposta ? ri->valuestring : nota, riga_file);
    schermo_base = strlen(schermo_voce);
    // La voce c'e' se il PC l'ha preparata (`audio`; `parla` per un PC di prima). Chi decide se leggerla e' la modalita' del
    // Watcher (come l'orologio): Volume la legge da sola; Luce e Silenzioso col tasto Ripeti.
    const bool con_voce = fine && con_risposta
        && (cJSON_IsTrue(cJSON_GetObjectItemCaseSensitive(r, "audio")) || cJSON_IsTrue(cJSON_GetObjectItemCaseSensitive(r, "parla")));
    const int modo = modalita;
    const bool parla = con_voce && modo == MODALITA_VOLUME && !voce_silenziata;   // voce silenziata dal tasto (03/12/2026): non si legge da sola
    if (fine) {
        ascoltabile = con_voce;
        lvgl_port_lock(0);
        abilita(tasti_voce[QUALE_RISPOSTA].ripeti, con_voce);
        lvgl_port_unlock();
    }
    mostra_voce(schermo_voce, fine);
    if (fine) {
        fascia("");   // la risposta e' arrivata: la fascia non ripete piu' "al lavoro..."
        if (!parla) tempi_telemetria(con_risposta ? TELEMETRIA_SENZA_VOCE : TELEMETRIA_SENZA_RISPOSTA);
        if (con_risposta) luce_accendi(LUCE_RISPOSTA);   // in Luce e in Volume (in Silenzioso luce_accendi non fa niente)
        punto_da_chiedere = true;   // la schermata dell'assistente cambia dopo ogni risposta
    }
    cJSON_Delete(r);
    if (parla) { audio_in_uso = true; lettura(true); ascolta(false); lettura(false); audio_in_uso = false; }
    return !fine;
}

static void libera_posto(void)
{
    free(posto.pcm);
    posto.pcm = NULL;
    __sync_synchronize();
    posto.pieno = false;
}

static bool risposta_incompleta(const char *risposta)
{
    cJSON *r = cJSON_Parse(risposta);
    cJSON *m = r ? cJSON_GetObjectItemCaseSensitive(r, "motivo") : NULL;
    bool si = cJSON_IsString(m) && strcmp(m->valuestring, "incompleto") == 0;
    cJSON_Delete(r);
    return si;
}

// Conferma a voce (13/12/2026, come l'orologio): appena il PC riceve, una frase breve ("ok, ci penso"). Il PC dice quale con
// `ca` nella risposta dell'ultimo pezzo; il Watcher la scarica una volta (voce_conferma, ADPCM a 24 kHz in un pezzo solo), la
// riduce a 16 kHz e la tiene nella PSRAM fino al riavvio. Solo in Volume e senza voce silenziata.
#define CONFERME_MAX 8
#define CONFERMA_MAX_CAMPIONI ((size_t)3 * VOCE_PC_HZ)
#define CONFERMA_ATTESA_MS 800   // dalla risposta del PC all'ultimo pezzo (circa 0,3 s dopo il rilascio): circa un secondo in tutto
static int16_t *conferma_pcm[CONFERME_MAX];
static size_t conferma_n[CONFERME_MAX];
static volatile int conferma_da_dire = -1;

static bool scarica_conferma(int i)
{
    char *buf = (char *)heap_caps_malloc(RISPOSTA_AUDIO_CAP, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!buf) return false;
    char json[64];
    snprintf(json, sizeof json, "{\"t\":\"voce_conferma\",\"i\":%d,\"cod\":\"ima\"}", i);
    ponte_esito_t e = ponte_scambia(json, buf, RISPOSTA_AUDIO_CAP);
    segna_pc(e);
    bool ok = false;
    cJSON *r = e == PONTE_OK ? cJSON_Parse(buf) : NULL;
    cJSON *hz = r ? cJSON_GetObjectItemCaseSensitive(r, "hz") : NULL;
    cJSON *cod = r ? cJSON_GetObjectItemCaseSensitive(r, "cod") : NULL;
    cJSON *p = r ? cJSON_GetObjectItemCaseSensitive(r, "pcm") : NULL;
    cJSON *nn = r ? cJSON_GetObjectItemCaseSensitive(r, "n") : NULL;
    if (r && cJSON_IsTrue(cJSON_GetObjectItemCaseSensitive(r, "ok")) && cJSON_IsNumber(hz) && hz->valueint == VOCE_PC_HZ
        && cJSON_IsString(cod) && strcmp(cod->valuestring, "ima") == 0 && cJSON_IsString(p) && cJSON_IsNumber(nn)
        && nn->valuedouble >= 1 && nn->valuedouble <= (double)CONFERMA_MAX_CAMPIONI) {
        const size_t n = (size_t)nn->valuedouble;
        uint8_t *adpcm = (uint8_t *)heap_caps_malloc(VOCE_ADPCM_BYTE(n), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        int16_t *pc24 = (int16_t *)heap_caps_malloc(n * 2, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        int16_t *pcm = (int16_t *)heap_caps_malloc((n * 2 / 3 + 2) * 2, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        size_t letti = 0;
        if (adpcm && pc24 && pcm
            && mbedtls_base64_decode(adpcm, VOCE_ADPCM_BYTE(n), &letti, (const unsigned char *)p->valuestring, strlen(p->valuestring)) == 0
            && voce_adpcm_decodifica(adpcm, letti, n, pc24)) {
            conferma_n[i] = voce_riduci(pc24, n, pcm);
            conferma_pcm[i] = pcm;
            pcm = NULL;
            ok = true;
        }
        free(adpcm);
        free(pc24);
        free(pcm);
    }
    if (!ok) ESP_LOGW(TAG, "conferma %d non scaricata", i);
    cJSON_Delete(r);
    free(buf);
    return ok;
}

static bool continua_conferma(void) { return !tasto_giu && !ferma_ascolto; }

static void di_conferma(int i)
{
    if (i < 0 || i >= CONFERME_MAX) return;
    const TickType_t t0 = xTaskGetTickCount();
    if (!conferma_pcm[i]) {
        const bool ok = scarica_conferma(i);
        ponte_chiudi();   // la connessione sicura non serve mentre suona
        if (!ok) return;
    }
    // Una pausa prima di parlare (13/12/2026): suonata appena il PC risponde arrivava troppo presto. Il tasto o Chiudi la fermano.
    while (xTaskGetTickCount() - t0 < pdMS_TO_TICKS(CONFERMA_ATTESA_MS)) {
        if (!continua_conferma()) return;
        vTaskDelay(pdMS_TO_TICKS(50));
    }
    if (!voce_riproduci(conferma_pcm[i], conferma_n[i], continua_conferma)) ESP_LOGW(TAG, "conferma non suonata: %s", voce_errore());
}

// Manda la registrazione del posto (gia' cominciata da `orecchio`): i pezzi mentre registra, il resto al rilascio. Torna true
// se c'e' un messaggio di cui seguire la risposta. Il posto si libera sempre prima di tornare. Come l'orologio (main.c,
// registra_e_manda), con l'audio a 16 kHz e un clic (meno di VOCE_MIN_MS) buttato senza dire niente.
static bool registra_e_manda(char *risposta)
{
    int16_t *pcm = posto.pcm;
    const size_t max = posto.max;
    voce_giro_t giro = { 0 };   // si apre solo se diventa un messaggio (giro_aperto)
    bool flusso = false;
    const size_t pezzo_min = (size_t)VOCE_HZ * VOCE_FLUSSO_MIN_MS / 1000;
    const size_t riserva = (size_t)VOCE_HZ * VOCE_FLUSSO_RISERVA_MS / 1000;
    const size_t pezzo_max = VOCE_PEZZO_BYTE / 2;
    size_t inviati = 0;
    bool giro_aperto = false;
    while (!posto.finito) {
        const size_t pronti = voce_campioni_pronti;
        if (!giro_aperto && pronti >= (size_t)VOCE_HZ * VOCE_MIN_MS / 1000) {
            // Da qui e' un messaggio, non un clic: si prepara il giro e si comincia a mandare.
            giro_aperto = true;
            rete_statistiche(&rete_inizio_giro);
            ms_riproduzione = 0; bps_su = bps_giu = 0; cod_giro = 0;
            rete_veloce(true);
            flusso = voce_giro_apri(&giro);
        }
        if (giro_aperto && flusso && pronti >= inviati + pezzo_min + riserva) {
            size_t lung = pronti - riserva - inviati;
            if (lung > pezzo_max) lung = pezzo_max;
            if (voce_giro_pezzo(&giro, pcm + inviati, lung, false, risposta, RISPOSTA_VOCE_CAP) == PONTE_OK) inviati += lung;
            else flusso = false;   // il resto al rilascio, tutto da capo (ripiego)
            continue;
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
    __sync_synchronize();
    long n = posto.n;
    if (n < 0) {
        if (giro_aperto) { voce_giro_chiudi(&giro); rete_veloce(false); }
        libera_posto();
        char riga[200];
        snprintf(riga, sizeof riga, "Microfono non disponibile:\n%s", voce_errore()[0] ? voce_errore() : "motivo sconosciuto");
        errore("mic", riga);
        return false;
    }
    if ((uint32_t)n * 1000u / VOCE_HZ < VOCE_MIN_MS) {   // un clic: niente messaggio, niente scritte
        if (giro_aperto) { voce_giro_chiudi(&giro); rete_veloce(false); }
        libera_posto();
        return false;
    }
    if (!giro_aperto) {   // non succede (n >= VOCE_MIN_MS apre il giro nel ciclo), ma il giro serve aperto qui sotto
        rete_statistiche(&rete_inizio_giro);
        rete_veloce(true);
        flusso = voce_giro_apri(&giro);
        giro_aperto = true;
    }
    ascoltabile = false;   // id_voce sta per cambiare: Ripeti della risposta di prima non vale piu'
    // A chi va questo messaggio (02/12/2026 sera, come l'orologio; PROTOCOLLO.md del PC "Risposte e motore dal dispositivo"): la
    // voce scelta con Rispondi (f, g; la scelta si consuma qui), altrimenti Locale se scelto e offerto dal PC (mod). Da bloccato
    // niente: il messaggio e' quello che sblocca, e la scelta si annulla. Va solo nell'ultimo pezzo (voce.c).
    giro.extra[0] = 0;
    lvgl_port_lock(0);
    abilita(tasti_voce[QUALE_RISPOSTA].ripeti, false);
    if (sbloccato && risp_id[0]) {
        if (risp_sigla[0]) snprintf(giro.extra, sizeof giro.extra, ",\"f\":\"%.32s\",\"g\":\"%.7s\"", risp_id, risp_sigla);
        else snprintf(giro.extra, sizeof giro.extra, ",\"f\":\"%.32s\"", risp_id);
    } else if (sbloccato) {   // Locale, Scaleway o Claude API, se il PC lo offre (03/12/2026); modello ed effort (08/12/2026)
        const int m = motore_effettivo(), v = modello_effettivo(m), ef = m == MOTORE_CLAUDE ? effort_effettivo() : -1;
        if (m != MOTORE_CLAUDE || v >= 0 || ef >= 0) {
            int k = snprintf(giro.extra, sizeof giro.extra, ",\"mod\":\"%s\"", MOTORE_MOD[m]);
            if (v >= 0) k += snprintf(giro.extra + k, sizeof giro.extra - k, ",\"vi\":%d", v);
            if (ef >= 0) snprintf(giro.extra + k, sizeof giro.extra - k, ",\"ei\":%d", ef);
        }
    }
    if (risp_id[0]) { risp_id[0] = 0; risp_sigla[0] = 0; aggiorna_rispondi_bloccato(); }
    lvgl_port_unlock();
    char riga[80];
    snprintf(riga, sizeof riga, "Invio %ld s di audio...%s", n / VOCE_HZ, (size_t)n >= max ? " (durata massima)" : "");
    fascia(riga);
    const uint32_t t_invio = adesso_ms();
    const size_t gia_partiti = inviati;
    ponte_esito_t e = PONTE_ERRORE;
    bool intero = !flusso || inviati == 0;
    if (!intero) {
        for (;;) {
            size_t lung = (size_t)n - inviati;
            const bool fine = lung <= pezzo_max;
            if (!fine) lung = pezzo_max;
            e = voce_giro_pezzo(&giro, pcm + inviati, lung, fine, risposta, RISPOSTA_VOCE_CAP);
            if (e != PONTE_OK) { if (!fine || e == PONTE_SENZA_RETE) intero = true; break; }
            inviati += lung;
            if (fine) break;
        }
        if (e == PONTE_OK && risposta_incompleta(risposta)) intero = true;
    }
    bps_su = giro.ms_invio ? (uint32_t)((uint64_t)giro.byte_inviati * 1000u / giro.ms_invio) : 0;
    cod_giro = giro.ima ? 1 : 0;
    voce_giro_chiudi(&giro);
    if (intero) {
        if (gia_partiti > 0) ESP_LOGW(TAG, "voce: ripiego, tutto da capo dopo %u campioni partiti mentre registrava", (unsigned)gia_partiti);
        memset(risposta, 0, RISPOSTA_VOCE_CAP);
        e = voce_spedisci(pcm, (size_t)n, giro.extra, risposta, RISPOSTA_VOCE_CAP);
        // Senza wifi l'audio non si perde: riparte appena la wifi torna, per ATTESA_INVIO_MAX_MS al massimo.
        for (const uint32_t t_attesa = adesso_ms(); e == PONTE_SENZA_RETE && adesso_ms() - t_attesa < ATTESA_INVIO_MAX_MS;) {
            char attesa[96];
            snprintf(attesa, sizeof attesa, "Audio tenuto (%ld s), riprovo. %.60s", n / VOCE_HZ, ponte_esito_testo(e));
            fascia(attesa);
            vTaskDelay(pdMS_TO_TICKS(2000));
            memset(risposta, 0, RISPOSTA_VOCE_CAP);
            e = voce_spedisci(pcm, (size_t)n, giro.extra, risposta, RISPOSTA_VOCE_CAP);
        }
    }
    ms_invio = adesso_ms() - t_invio;
    ms_attesa = ms_scarico = 0;
    ESP_LOGI(TAG, "voce: %ld campioni, %u partiti mentre registrava%s, invio dopo il rilascio %lu ms",
             n, (unsigned)gia_partiti, intero ? " (invio intero)" : "", (unsigned long)ms_invio);
    libera_posto();
    segna_pc(e);
    if (e != PONTE_OK) { errore("invio", ponte_esito_testo(e)); return false; }
    aggiorna_conferma();
    cJSON *r = cJSON_Parse(risposta);
    bool ok = r && cJSON_IsTrue(cJSON_GetObjectItemCaseSensitive(r, "ok"));
    if (ok) leggi_cod(r);
    cJSON *id = r ? cJSON_GetObjectItemCaseSensitive(r, "id") : NULL;
    if (!ok || !cJSON_IsString(id)) {
        cJSON *m = r ? cJSON_GetObjectItemCaseSensitive(r, "motivo") : NULL;
        rifiuto_voce(cJSON_IsString(m) ? m->valuestring : "risposta non valida");
        cJSON_Delete(r);
        return false;
    }
    snprintf(id_voce, sizeof id_voce, "%s", id->valuestring);
    riprova_voce = riprova_da(r);
    cJSON *ca = cJSON_GetObjectItemCaseSensitive(r, "ca");
    if (cJSON_IsNumber(ca) && modalita == MODALITA_VOLUME && !voce_silenziata) conferma_da_dire = ca->valueint;
    cJSON_Delete(r);
    voce_dal = adesso_ms();
    errori_voce = 0;
    fascia("Inviato, ci penso...");   // senza i secondi (13/12/2026): i tempi vanno al PC
    return true;
}

// Il bip di prova del tasto Volume si ferma se la rotella va giu' (che poi registra).
static bool continua_tono(void) { return !tasto_giu; }

static void parla(void *arg)
{
    (void)arg;
    char *risposta = (char *)heap_caps_malloc(RISPOSTA_VOCE_CAP, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    schermo_voce = (char *)heap_caps_malloc(RISPOSTA_VOCE_CAP + 64, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!risposta || !schermo_voce) { errore("voce", "Voce non disponibile: PSRAM piena"); vTaskDelete(NULL); return; }
    schermo_voce[0] = 0;
    bool segui = false;
    uint32_t prossima = 0;
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(PASSO_TASTO_MS));
        voce_occupata = posto.pieno || segui || audio_in_uso;
        // Bip di prova del tasto Volume (02/12/2026, come l'orologio): qui, nel compito che usa l'altoparlante, quindi mai mentre
        // una lettura suona; mai con un messaggio registrato o da mandare (posto pieno), con la rotella giu' o col codec preso dal
        // microfono (codec_libero, senza aspettare).
        if (!posto.pieno && prova_volume_richiesta) {
            prova_volume_richiesta = false;
            if (!tasto_giu && xSemaphoreTake(codec_libero, 0) == pdTRUE) {
                voce_occupata = audio_in_uso = true;
                if (!voce_tono(continua_tono)) ESP_LOGW(TAG, "bip del volume non suonato: %s", voce_errore());
                audio_in_uso = false;
                xSemaphoreGive(codec_libero);
            }
            continue;
        }
        // Conferma a voce appena il PC ha ricevuto: subito, prima di chiedere lo stato; mai con la rotella giu' o un messaggio nuovo.
        if (conferma_da_dire >= 0) {
            const int i = conferma_da_dire;
            conferma_da_dire = -1;
            if (!posto.pieno && !tasto_giu && xSemaphoreTake(codec_libero, 0) == pdTRUE) {
                voce_occupata = audio_in_uso = true;
                di_conferma(i);
                audio_in_uso = false;
                xSemaphoreGive(codec_libero);
            }
            continue;
        }
        // Ripeti della schermata dell'assistente, o da sola in Volume: la voce del punto, mai durante un messaggio.
        if (!posto.pieno && !segui && punto_ascolta_richiesta) {
            punto_ascolta_richiesta = false;
            char id[33];
            snprintf(id, sizeof id, "%s", punto_id_ascolta);
            if (id[0]) {
                voce_occupata = audio_in_uso = true;
                rete_veloce(true);
                lettura(true);
                ascolta_punto(id);
                lettura(false);
                rete_veloce(false);
                audio_in_uso = false;
            }
            continue;
        }
        // Ripeti del pannello: la risposta di id_voce, nel compito che usa l'altoparlante, mai mentre si registra.
        if (!posto.pieno && ascolta_richiesta) {
            ascolta_richiesta = false;
            if (ascoltabile && id_voce[0]) {
                voce_occupata = audio_in_uso = true;
                rete_veloce(true);
                lettura(true);
                ascolta(true);
                lettura(false);
                rete_veloce(false);
                audio_in_uso = false;
            }
            continue;
        }
        if (!posto.pieno) {
            if (segui && (int32_t)(adesso_ms() - prossima) >= 0) {
                segui = chiedi_stato_voce(risposta);
                prossima = adesso_ms() + riprova_voce;
                if (!segui) { ponte_chiudi(); rete_veloce(false); }
            }
            ponte_pulisci();
            continue;
        }
        // Da bloccato si registra lo stesso: e' il PC che sblocca, se il messaggio comincia con la frase. Un messaggio nuovo
        // smette di seguire il precedente (la sua risposta resta nell'app).
        const bool nuovo = registra_e_manda(risposta);
        if (nuovo) segui = true;
        else if (!segui) rete_veloce(false);
        prossima = adesso_ms() + riprova_voce;
        memset(risposta, 0, RISPOSTA_VOCE_CAP);
    }
}

// ---- rotella e luce (compito `comandi`) ---------------------------------------------------------------------
// Il tasto della rotella si legge dall'espansore (rotella_giu, qui sotto: la lettura e' in cache e si aggiorna con
// l'interruzione dell'espansore) ogni PASSO_TASTO_MS, con tre letture uguali di fila. I giri arrivano dal
// componente knob attraverso esp_lvgl_port (lvgl_port_encoder_register_event_cb, KNOB_LEFT e KNOB_RIGHT).
// Tenere premuto NON spegne: il pacchetto della scheda spegne solo con bsp_system_shutdown(), che qui parte solo dalle
// Impostazioni (Spegni). bsp_set_btn_long_press_cb non si usa. Il verso dei giri (sinistra o destra) e' DA VERIFICARE.

static void giro_rotella(void *maniglia, void *dato)
{
    (void)maniglia;
    __atomic_add_fetch(&passi_rotella, (int32_t)(intptr_t)dato, __ATOMIC_RELAXED);
}

// Spegne il Watcher (Impostazioni > Spegni), da veglia.
static void spegni(void)
{
    fascia("Mi spengo");
    vTaskDelay(pdMS_TO_TICKS(800));
    bsp_lcd_brightness_set(0);
    bsp_system_shutdown();   // toglie il ritegno dell'alimentazione (BSP_PWR_SYSTEM dell'espansore)
    vTaskDelay(pdMS_TO_TICKS(1500));
    // Ancora acceso: col cavo USB collegato l'alimentazione resta (nota del firmware di fabbrica, main.c di Seeed).
    if (schermo_acceso) bsp_lcd_brightness_set(LUMINOSITA);
    fascia("Col cavo collegato non si spegne: staccalo e riprova");
}

// Lo scorrimento con la rotella: cio' che si vede (pannello della risposta, Impostazioni o schermata dell'assistente).
static void scorri(int32_t passi)
{
    lvgl_port_lock(0);
    lv_obj_t *s = wifi_schermo_aperto() ? NULL : in_vista(pannello_voce) ? pannello_voce : in_vista(impostazioni) ? impostazioni
                : in_vista(assistente) ? assistente : NULL;
    if (s) {
        // Destra = avanti nel testo. lv_obj_scroll_by di LVGL 8 non si ferma ai bordi: si limita con scroll_bottom e scroll_top.
        lv_coord_t px = (lv_coord_t)(passi * PASSO_SCORRI_PX);
        if (px > 0) { lv_coord_t resto = lv_obj_get_scroll_bottom(s); if (px > resto) px = resto > 0 ? resto : 0; }
        else { lv_coord_t resto = lv_obj_get_scroll_top(s); if (-px > resto) px = resto > 0 ? -resto : 0; }
        if (px) lv_obj_scroll_by(s, 0, -px, LV_ANIM_OFF);
    }
    lv_disp_trig_activity(NULL);
    lvgl_port_unlock();
}

// Il tasto della rotella letto con l'esito (29/11/2026). bsp_knob_btn_get_key_value (sensecap-watcher.c) chiama
// bsp_exp_io_get_level, che ignora l'esito di esp_io_expander_get_level: se la lettura I2C dell'espansore fallisce (tre
// tentativi da 30 ms, esp_io_expander_pca95xx_16bit.c, sullo stesso bus del codec, che bsp_codec_set_fs riconfigura proprio
// prima di suonare) il livello resta 0, cioe' "premuto". Era la causa probabile di "voce interrotta" con 0 ms di suono subito
// dopo lo scarico: una pressione fantasma ferma la voce. Qui una lettura fallita non cambia niente (torna lo stato di prima) e
// si conta (letture_rotella_fallite, nella riga della voce interrotta).
static bool rotella_giu(bool prima)
{
    static esp_io_expander_handle_t espansore = NULL;
    if (!espansore) espansore = bsp_io_expander_init();   // gia' creato all'avvio: torna quello
    uint32_t livello = 0;
    if (!espansore || esp_io_expander_get_level(espansore, BSP_KNOB_BTN, &livello) != ESP_OK) {
        letture_rotella_fallite++;
        return prima;
    }
    return (livello & BSP_KNOB_BTN) == 0;   // attivo basso, come active_level = 0 del pacchetto della scheda
}

// La luce voluta adesso: 0 spenta, 1 avviso, 2 batteria. Mai mentre si registra.
static int luce_voluta(uint32_t t)
{
    if (tasto_giu || ascolto_s >= 0) return 0;
    const uint32_t f = lampo_fino;
    if (f && (int32_t)(f - t) > 0) return lampo_batteria ? 2 : 1;
    if (f) lampo_fino = 0;
    return luce ? 1 : 0;
}

static void comandi(void *arg)
{
    (void)arg;
    int giu = 0, su = 0, luce_ora = -1;
    bool tenuto = false, pronto = false, era_spento = false, fermava_audio = false, posto_occupato = false;
    uint32_t t_giu = 0;
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(PASSO_TASTO_MS));
        const bool prima = tenuto;
        if (rotella_giu(tenuto)) { su = 0; if (giu < TASTO_STABILE) giu++; if (giu >= TASTO_STABILE) tenuto = true; }
        else { giu = 0; if (su < TASTO_STABILE) su++; if (su >= TASTO_STABILE) tenuto = false; }
        // All'accensione la rotella e' spesso ancora premuta (e' il tasto che accende): conta solo dopo il primo rilascio.
        if (!pronto) { if (!tenuto) pronto = true; else continue; }
        tasto_giu = tenuto;
        const uint32_t t = adesso_ms();
        // La luce, prima di tutto il resto: con la rotella giu' si spegne entro questo giro.
        const int voluta = luce_voluta(t);
        if (voluta != luce_ora) {
            if (voluta == 1) bsp_rgb_set(LUCE_AVVISO_R, LUCE_AVVISO_G, LUCE_AVVISO_B);
            else if (voluta == 2) bsp_rgb_set(LUCE_BATTERIA_R, LUCE_BATTERIA_G, LUCE_BATTERIA_B);
            else bsp_rgb_set(0, 0, 0);
            luce_ora = voluta;
        }
        if (tenuto && !prima) {   // giu': registra sempre (anche a schermo spento e da bloccato)
            t_giu = t;
            era_spento = !schermo_acceso;
            fermava_audio = audio_in_uso;   // la pressione ferma la voce (continua_ascolto): non e' anche un clic
            posto_occupato = posto.pieno;   // il messaggio di prima non e' ancora partito: questa pressione non registra
            if (memoria_abbinato() && !posto.pieno && compito_orecchio) xTaskNotifyGive(compito_orecchio);
        }
        if (tenuto) ultima_attivita = t;
        if (!tenuto && prima) {   // su
            const uint32_t durata = t - t_giu;
            // Un clic accende o spegne lo schermo, come PWR dell'orologio (tranne quando ha fermato una voce).
            if (durata < VOCE_MIN_MS && !fermava_audio) { if (era_spento) sveglia_chiesta = true; else buio_chiesto = true; sveglia_veglia(); }
            else if (durata >= VOCE_MIN_MS && !memoria_abbinato()) fascia(TESTO_DA_ABBINARE);
            else if (durata >= VOCE_MIN_MS && posto_occupato) fascia("Aspetta: il messaggio di prima e' ancora da inviare");
        }
        const int32_t passi = __atomic_exchange_n(&passi_rotella, 0, __ATOMIC_RELAXED);
        if (passi) {
            ultima_attivita = t;
            if (!schermo_acceso) { sveglia_chiesta = true; sveglia_veglia(); }   // a schermo spento il primo giro lo riaccende e basta
            else scorri(passi);
        }
    }
}

// ---- veglia: schermo, riga di stato, punto, batteria, mezzanotte ---------------------------------------------------
#define VEGLIA_PASSO_MS 200
#define STATO_OGNI_MS   2000
#define BATTERIA_OGNI_MS 30000   // la percentuale cambia lentamente (come l'orologio)

// Il pannello della risposta resta in vista a schermo acceso: dopo PUNTO_VISTO_MS la risposta conta come vista e la sua luce
// si spegne (lo stesso tempo del "visto" del punto). Col blocco di LVGL preso.
static void risposta_vista_controlla_bloccato(uint32_t t)
{
    if (!(luce & LUCE_RISPOSTA) || !schermo_acceso || !in_vista(pannello_voce)) { risposta_vista_dal = 0; return; }
    if (!risposta_vista_dal) { risposta_vista_dal = t ? t : 1; return; }
    if (t - risposta_vista_dal >= PUNTO_VISTO_MS) { luce_spegni(LUCE_RISPOSTA); risposta_vista_dal = 0; }
}

// Lo stesso per una richiesta di approvazione nuova: vista quando la schermata dell'assistente (dove stanno le richieste)
// resta PUNTO_VISTO_MS sullo schermo acceso. Col blocco di LVGL preso.
static void richiesta_vista_controlla_bloccato(uint32_t t)
{
    static uint32_t dal = 0;
    if (!(luce & LUCE_RICHIESTA) || !schermo_acceso || !in_vista(assistente) || in_vista(pannello_voce)) { dal = 0; return; }
    if (!dal) { dal = t ? t : 1; return; }
    if (t - dal >= PUNTO_VISTO_MS) { luce_spegni(LUCE_RICHIESTA); dal = 0; }
}

// Cura della batteria (come l'orologio, PROTOCOLLO.md del PC "Firmware felice-wifi, quarto giro"), dopo ogni lettura.
// Avviso sotto BATTERIA_BASSA_PERCENTO senza cavo: la scritta nella fascia (quando la voce e l'aggiornamento la lasciano
// libera) e UN lampo della luce ambra per discesa, in ogni modalita' (e' la batteria, non una risposta); si riarma col cavo o
// risalendo a BATTERIA_RIARMO_PERCENTO. Spegnimento a BATTERIA_SPEGNI_PERCENTO o sotto per BATTERIA_SPEGNI_LETTURE letture di
// fila (una ogni BATTERIA_OGNI_MS), senza cavo, con la tensione letta e non sopra BATTERIA_SPEGNI_MV_MAX, mai nel primo
// minuto ne' durante un aggiornamento: una lettura sbagliata non spegne. Le soglie sono quelle dell'orologio: percentuali
// della carica (sul Watcher calcolate dal pacchetto della scheda sulla tensione, bsp_battery_get_percent) e una tensione
// assoluta (una cella al litio a 3,8 V e' intorno a meta': sopra, la percentuale e' sbagliata).
// "Non in carica" qui e' "senza cavo" (BSP_PWR_VBUS_IN_DET, batteria.c): senza cavo il Watcher non si puo' caricare.
// Col cavo collegato bsp_system_shutdown non toglie l'alimentazione (nota del firmware di fabbrica): per questo il cavo esclude.
#define BATTERIA_RIARMO_PERCENTO   (BATTERIA_BASSA_PERCENTO + 5)
#define BATTERIA_SPEGNI_PERCENTO   10
#define BATTERIA_SPEGNI_LETTURE    3
#define BATTERIA_SPEGNI_DOPO_MS    60000
#define BATTERIA_SPEGNI_MV_MAX     3800
#define BATTERIA_SPEGNI_AVVISO_MS  4000   // il tempo di leggere "mi spengo"
static void cura_batteria(void)
{
    static bool avvisata = false;      // avviso gia' dato in questa discesa
    static bool da_scrivere = false;   // scritta ancora da mostrare
    static int di_fila = 0;            // letture di fila da batteria scarica
    const int p = batt.percento;
    if (p < 0) return;
    if (batt.cavo || p >= BATTERIA_RIARMO_PERCENTO) { avvisata = false; da_scrivere = false; }
    else if (p <= BATTERIA_BASSA_PERCENTO && !avvisata) { avvisata = true; da_scrivere = true; lampo(true); }
    if (da_scrivere && !voce_occupata && !scarico_in_corso && !wifi_schermo_aperto()) {
        char riga[48];
        snprintf(riga, sizeof riga, "Batteria al %d%%: mettilo in carica", p);
        fascia(riga);
        da_scrivere = false;
    }
    const bool scarica = !batt.cavo && p <= BATTERIA_SPEGNI_PERCENTO && batt.mv > 0 && batt.mv <= BATTERIA_SPEGNI_MV_MAX;
    di_fila = (scarica && adesso_ms() >= BATTERIA_SPEGNI_DOPO_MS) ? di_fila + 1 : 0;
    if (di_fila < BATTERIA_SPEGNI_LETTURE || scarico_in_corso) return;
    ESP_LOGW(TAG, "batteria al %d%% (%d mV) per %d letture di fila: mi spengo", p, batt.mv, di_fila);
    di_fila = 0;   // se non si spegne si ricomincia a contare
    fascia("Batteria scarica, mi spengo");
    lampo(true);
    vTaskDelay(pdMS_TO_TICKS(BATTERIA_SPEGNI_AVVISO_MS));
    // Messo in carica mentre leggeva, o aggiornamento partito: si resta accesi.
    batteria_t ora;
    batteria_leggi(&ora);
    if (scarico_in_corso || ora.cavo || ora.percento < 0) { fascia("Batteria scarica: resto acceso per ora"); return; }
    bsp_lcd_brightness_set(0);
    bsp_system_shutdown();
    vTaskDelay(pdMS_TO_TICKS(1000));   // qui solo se l'alimentazione non si e' tolta
    if (schermo_acceso) bsp_lcd_brightness_set(LUMINOSITA);
    errore("batteria", "Spegnimento non riuscito: mettilo in carica");
}

// Processore lento a riposo (02/12/2026, come l'orologio). Con la gestione dell'energia di ESP-IDF (CONFIG_PM_ENABLE) il
// processore va a 240 MHz solo finche' `blocco_veloce` e' preso, altrimenti a 80 MHz. 80 MHz e non meno: il bus delle
// periferiche resta a 80 MHz, quindi schermo, I2C, audio, luce dello schermo e wifi lavorano come prima. Niente sonno leggero
// (light_sleep_enable false): con LVGL, audio e cavo seriale non e' provato. Lo prende e lo lascia solo `veglia`.
static esp_pm_lock_handle_t blocco_veloce = NULL;
static bool veloce_preso = false;

static void processore_veloce(bool si)
{
    if (!blocco_veloce || si == veloce_preso) return;
    if ((si ? esp_pm_lock_acquire(blocco_veloce) : esp_pm_lock_release(blocco_veloce)) == ESP_OK) veloce_preso = si;
}

static void processore_avvia(void)
{
    if (esp_pm_lock_create(ESP_PM_CPU_FREQ_MAX, 0, "veloce", &blocco_veloce) != ESP_OK) { blocco_veloce = NULL; return; }
    processore_veloce(true);   // preso prima di configurare: con lo schermo acceso non c'e' mai un istante a 80 MHz
    const esp_pm_config_t pm = { .max_freq_mhz = 240, .min_freq_mhz = 80, .light_sleep_enable = false };
    const esp_err_t e = esp_pm_configure(&pm);
    if (e != ESP_OK) ESP_LOGW(TAG, "processore lento non attivo: %s", esp_err_to_name(e));
}

// Bluetooth col telefono (08/12/2026, telefono.c): parte una volta sola, dopo TELEFONO_DOPO_MS dall'avvio.
#define TELEFONO_DOPO_MS 6000
static bool telefono_tentato = false;

// L'avviso del Bluetooth (abbinamento non riuscito: cosa fare) sullo schermo, e lo schermo si accende. Lo chiama il
// compito del Bluetooth, mai quello di LVGL: il blocco di LVGL si prende qui.
static void mostra_codice(const char *testo)
{
    lvgl_port_lock(0);
    accendi_bloccato();
    lv_label_set_text(l_fascia, testo);
    lvgl_port_unlock();
}

static void avvia_telefono(void *arg)
{
    (void)arg;
    telefono_avvia(mostra_codice);
    vTaskDelete(NULL);
}

static void veglia(void *arg)
{
    (void)arg;
    int32_t ascolto_mostrato = -1;
    uint32_t stato_ms = 0, batteria_ms = 0;
    for (;;) {
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(VEGLIA_PASSO_MS));
        const uint32_t t = adesso_ms();
        if (spegni_chiesto) { spegni_chiesto = false; spegni(); }
        lvgl_port_lock(0);
        if (sveglia_chiesta) { sveglia_chiesta = false; accendi_bloccato(); }
        if (buio_chiesto) { buio_chiesto = false; spegni_bloccato(); }
        // "Ti ascolto": la scrive solo veglia (il registratore non prende il blocco di LVGL) e accende lo schermo se serve,
        // come l'orologio: serve a sapere da quanto ascolta.
        const int32_t a = ascolto_s;
        if (a >= 0 && a != ascolto_mostrato) {
            accendi_bloccato();
            lv_label_set_text_fmt(l_fascia, "Ti ascolto... %ld s\nRilascia la rotella per inviare", (long)a);
        }
        ascolto_mostrato = a;
        // Lo schermo si spegne da solo dopo SCHERMO_SPENTO_DOPO_MS senza tocchi ne' rotella; mai mentre si scarica un
        // aggiornamento (chi aggiorna guarda), mentre registra o mentre la voce suona.
        if (voce_occupata || audio_in_uso) ultima_attivita = t;
        const int32_t da_rotella = (int32_t)(t - ultima_attivita);   // `comandi` puo' averla scritta dopo t: mai negativa
        const uint32_t da_tocco = lv_disp_get_inactive_time(NULL);
        const uint32_t ferma = da_rotella <= 0 ? 0 : (uint32_t)da_rotella < da_tocco ? (uint32_t)da_rotella : da_tocco;
        if (schermo_acceso && !scarico_in_corso && ascolto_s < 0 && !tasto_giu && ferma > SCHERMO_SPENTO_DOPO_MS) spegni_bloccato();
        if (t - stato_ms >= STATO_OGNI_MS && schermo_acceso) aggiorna_bloccato();   // a schermo spento la aggiorna il risveglio
        risposta_vista_controlla_bloccato(t);
        richiesta_vista_controlla_bloccato(t);
        const bool acceso = schermo_acceso;
        lvgl_port_unlock();
        // Wifi legata allo schermo (02/12/2026, come l'orologio): in Risparmio, a schermo spento e senza lavoro (risposta a voce
        // attesa, audio, aggiornamento, messaggi in coda, schermata Wifi, programma nuovo non ancora confermato dal PC), si
        // spegne 3 s dopo l'ultimo scambio (rete_dormi). La riaccendono lo schermo che si accende (rotella, tocco) e la rotella
        // premuta per registrare, entro questo giro; ogni messaggio da spedire la riaccende da se' (ponte_manda). In ascolto
        // la tiene accesa. Il processore va veloce con lo schermo acceso e mentre la voce o un aggiornamento lavorano.
        // Col telefono collegato (08/12/2026) i messaggi passano di li': wifi spenta anche a schermo acceso, salvo aggiornamento,
        // schermata Wifi e programma in prova. Con la wifi spenta dalle Impostazioni sta ferma sempre (se il Watcher e' abbinato:
        // l'abbinamento passa dal PC). Se il telefono non risponde, ponte_manda la riaccende da solo, se e' accesa nelle Impostazioni.
        rete_cura();
        const bool voce_in_giro = tasto_giu || posto.pieno || a >= 0 || voce_occupata || audio_in_uso;
        if (!telefono_tentato && t >= TELEFONO_DOPO_MS && !aggiorna_in_prova()) {
            // Dopo l'avvio e dopo la conferma del PC per un programma nuovo: la memoria interna del Bluetooth non deve
            // contendere il primo collegamento. Un compito a parte, con la sua pila: telefono_avvia apre NimBLE.
            telefono_tentato = true;
            if (xTaskCreate(avvia_telefono, "bt_avvio", 6144, NULL, 4, NULL) != pdPASS) errore("telefono", "Bluetooth: compito non creato");
        }
        if ((telefono_pronto() || !rete_consentita()) && memoria_abbinato() && !scarico_in_corso && !wifi_schermo_aperto()
            && !aggiorna_in_prova()) {
            rete_dormi();
        } else if (consumo == CONSUMO_RISPARMIO && !acceso && !voce_in_giro && !scarico_in_corso
            && uxQueueMessagesWaiting(richieste) == 0 && !wifi_schermo_aperto() && !aggiorna_in_prova()) {
            rete_dormi();
        } else if (acceso || voce_in_giro || consumo == CONSUMO_IN_ASCOLTO) {
            rete_sveglia();
        }
        processore_veloce(acceso || voce_in_giro || scarico_in_corso);
        if (!batteria_ms || t - batteria_ms >= BATTERIA_OGNI_MS) { batteria_ms = t ? t : 1; batteria_leggi(&batt); cura_batteria(); }
        if (t - stato_ms < STATO_OGNI_MS) continue;
        stato_ms = t;
        const time_t ora = time(NULL);
        struct tm tm;
        localtime_r(&ora, &tm);
        if (sbloccato && scade_s > 0 && tm.tm_year + 1900 >= 2025 && (int64_t)ora >= scade_s) bloccato_ora();   // mezzanotte del PC
        // Schermata dell'assistente: si chiede da sola a schermo acceso, sbloccati e con la wifi, mai mentre la voce lavora
        // (si riprova al giro dopo); poi il "visto" dopo PUNTO_VISTO_MS in vista. Come l'orologio (ritocco).
        const bool in_linea = sbloccato && memoria_abbinato() && in_linea_rete() && !voce_occupata;
        if (in_linea && schermo_acceso && (punto_da_chiedere || t - punto_chiesto_ms >= PUNTO_OGNI_MS)) {
            if (spedisci_come("{\"t\":\"punto\"}", true)) { punto_da_chiedere = false; punto_chiesto_ms = t; }
            // Le approvazioni allo stesso ritmo (come l'orologio), salvo un "non_ancora" recente del PC.
            if (approvazioni_ora(t) && spedisci_come("{\"t\":\"richieste\"}", true)) richieste_chieste_ms = t;
        } else if (in_linea && !schermo_acceso && consumo == CONSUMO_IN_ASCOLTO && t - richieste_chieste_ms >= RICHIESTE_SPENTO_OGNI_MS
                   && approvazioni_ora(t)) {
            // In ascolto: a schermo spento solo le richieste di approvazione, senza il punto. Una richiesta nuova accende la
            // luce e lo schermo (richieste_ricevi). Ogni 15 minuti, con 2 s di giro in piu'.
            if (spedisci_come("{\"t\":\"richieste\"}", true)) richieste_chieste_ms = t;
        }
        punto_visto_controlla(t);
    }
}

// ---- avvio --------------------------------------------------------------------------------------------------

void app_main(void)
{
    ESP_LOGI(TAG, "avvio, versione %s", esp_app_get_description()->version);
    memoria_avvia();
    processore_avvia();
    modalita = memoria_modalita();   // prima di disegnare: i tasti mostrano quelle salvate
    // Dopo ogni aggiornamento del firmware il consumo riparte da Risparmio (02/12/2026 sera, scelta dell'utente), anche se era In ascolto.
    if (memoria_versione_nuova(esp_app_get_description()->version)) memoria_imposta_consumo(CONSUMO_RISPARMIO);
    consumo = memoria_consumo();
    velocita = memoria_velocita();
    livello_volume = memoria_volume();   // prima di disegnare e di suonare; un aggiornamento non lo cambia (02/12/2026)
    voce_volume = VOLUME_LIVELLI[livello_volume];
    // Motore, modello ed effort non si riprendono dalla memoria (13/12/2026): all'accensione risponde sempre Claude, con modello
    // ed effort del PC (Opus, effort medio). Una scelta dal menu vale fino al prossimo riavvio.
    for (int m = 0; m < MOTORE_N; m++) modello_scelto[m] = -1;
    effort_scelto = -1;
    motore_scelto = MOTORE_CLAUDE;
    telemetria_avvia();
    richieste = xQueueCreate(4, sizeof(richiesta_t));
    codec_libero = xSemaphoreCreateMutex();
    // Le due copie del punto dell'assistente (circa 13 KB l'una), nella PSRAM. Senza, la schermata resta su "Chiedo al PC...".
    punto = heap_caps_calloc(1, sizeof(punto_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    punto_nuovo = heap_caps_calloc(1, sizeof(punto_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!punto || !punto_nuovo) { free(punto); free(punto_nuovo); punto = punto_nuovo = NULL; }
    rich = heap_caps_calloc(RICHIESTE_MAX, sizeof(richiesta_app_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);

    // Come board_init del firmware di fabbrica: prima l'espansore (accende schermo, audio, ADC della batteria e tiene accesa
    // l'alimentazione), poi LVGL e schermo. Il chip Himax (fotocamera) non serve: la sua alimentazione si toglie subito.
    bsp_io_expander_init();
    bsp_exp_io_set_level(BSP_PWR_AI_CHIP, 0);
    esp_log_level_set("BSP", ESP_LOG_WARN);   // ogni lettura della batteria scriverebbe righe "voltage" e "percentage"
    lv_disp_t *disp = bsp_lvgl_init();
    if (!disp) ESP_LOGE(TAG, "schermo non avviato");
    lvgl_port_lock(0);
    disegna();
    lv_refr_now(NULL);   // la prima schermata e' disegnata prima che si accenda la luce (lezione dell'orologio)
    // I giri della rotella: l'ingresso "encoder" che il pacchetto ha registrato in LVGL (come bsp_set_btn_long_press_cb lo cerca).
    lv_indev_t *rotella = NULL;
    while ((rotella = lv_indev_get_next(rotella)) != NULL && rotella->driver->type != LV_INDEV_TYPE_ENCODER) {}
    if (rotella) {
        lvgl_port_encoder_register_event_cb(rotella, KNOB_LEFT, giro_rotella, (void *)(intptr_t)-1);
        lvgl_port_encoder_register_event_cb(rotella, KNOB_RIGHT, giro_rotella, (void *)(intptr_t)1);
    } else {
        lv_label_set_text(l_fascia, "Rotella non trovata: si scorre solo col tocco");
    }
    lvgl_port_unlock();
    bsp_lcd_brightness_set(LUMINOSITA);
    acceso_dal = ultima_attivita = adesso_ms();
    bsp_rgb_init();
    // Audio prima del wifi, come il firmware di fabbrica: il DMA dell'I2S trova la memoria interna libera. Poi muto.
    bsp_codec_init();
    bsp_codec_mute_set(true);
    bsp_codec_dev_stop();
    batteria_leggi(&batt);

    seriale_avvia(cambiato_dal_cavo);
    rete_avvia();
    xTaskCreate(dialogo, "dialogo", 8192, NULL, 5, NULL);
    xTaskCreate(veglia, "veglia", 4096, NULL, 3, &compito_veglia);
    if (xTaskCreate(orecchio, "orecchio", PILA_ORECCHIO, NULL, 6, &compito_orecchio) != pdPASS) errore("avvio", "Voce non disponibile: compito orecchio non creato");
    if (xTaskCreate(parla, "parla", 8192, NULL, 5, NULL) != pdPASS) errore("avvio", "Voce non disponibile: compito parla non creato");
    xTaskCreate(comandi, "comandi", 4096, NULL, 7, NULL);
    ESP_LOGI(TAG, "memoria interna libera %u, PSRAM libera %u", (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM));

    if (aggiorna_in_prova()) { fascia("Programma nuovo: controllo che parli col PC..."); spedisci("{\"t\":\"stato\"}"); }
    else if (memoria_abbinato()) { fascia("Chiedo al PC se sono sbloccato..."); spedisci("{\"t\":\"stato\"}"); }
}
