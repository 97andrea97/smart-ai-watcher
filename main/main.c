// smart-AI, firmware del SenseCAP Watcher W1-A (Seeed), giro 1 (29/11/2026).
//
// Cosa fa: schermo con versione e stato; abbinamento col cavo (seriale.c, stessi comandi dell'orologio); wifi e ponte
// (rete.c, copia di quello dell'orologio); sblocco con la frase detta nel primo messaggio del giorno; rotella tenuta premuta
// = parla, rilasciata = invia; poi la risposta a schermo e dall'altoparlante; rotella girata = scorre il testo; un clic =
// riascolta la risposta, o chiede il riepilogo dell'assistente; due clic = menu (Aggiorna, Suono, Spegni, Chiudi).
// Protocollo: PROTOCOLLO.md del PC, lo stesso dell'orologio (il ponte dice al PC quale dispositivo manda la busta).
// Nessun segreto nel codice: wifi, indirizzo del ponte, gettone e chiave delle buste li scrive l'app col cavo (memoria.c).
//
// Base: examples/factory_firmware di Seeed (sequenza d'avvio del pacchetto della scheda) e il firmware dell'orologio di
// smart-AI (protocollo, voce, aggiornamento). Ogni passo di un percorso lungo lascia una riga sullo schermo anche quando
// riesce, e gli errori dicono la fase e il codice (LEZIONI_OROLOGIO.md, "Altoparlante muto" e "Leggere il motivo").

#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <stdint.h>
#include <time.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "esp_app_desc.h"
#include "esp_system.h"
#include "esp_heap_caps.h"
#include "cJSON.h"
#include "mbedtls/base64.h"
#include "sensecap-watcher.h"
#include "memoria.h"
#include "rete.h"
#include "seriale.h"
#include "aggiorna.h"
#include "batteria.h"
#include "voce.h"
#include "telemetria.h"

static const char *TAG = "smart-ai";

// ---- misure dello schermo e tempi (assoluti: dipendono dallo schermo tondo da 412 px e dalla mano di chi usa la rotella) ----
#define LATO              412
#define LUMINOSITA        80        // percento, scelta nostra da provare (il firmware di fabbrica parte da 50)
#define SPENTO_DOPO_MS    60000     // schermo spento dopo un minuto senza rotella, registrazione o risposta
#define DOPPIO_CLIC_MS    400       // due rilasci brevi entro questo tempo = due clic
#define PASSO_TASTO_MS    10
#define TASTO_STABILE     3         // tre letture uguali di fila, come il filtro dell'orologio
#define PASSO_SCORRI_PX   40        // un passo della rotella sposta il testo di circa due righe
#define MENU_CHIUSO_DOPO_MS 20000
#define COLORE_TESTO      0xFFFFFF
#define COLORE_TENUE      0x9AA5B1
#define COLORE_FASCIA     0xCDB07A
#define COLORE_SCELTA     0x1E4B5E
#define TESTO_BLOCCATO    "Bloccato: tieni premuta la rotella\ne di' la frase di sblocco"
#define TESTO_DA_ABBINARE "Da abbinare: cavo nella presa USB-C sotto,\napp smart-AI > Impostazioni > Orologio"

// ---- stato condiviso ------------------------------------------------------------------------------
static lv_obj_t *l_stato, *l_fascia, *riquadro, *l_testo, *l_aiuto, *menu, *voci_menu[4];
// di_fondo (29/11/2026): chiesta da sola (riepilogo, visto): se la rete manca non si scrive niente nella fascia.
typedef struct { char json[96]; bool di_fondo; } richiesta_t;
static QueueHandle_t richieste = NULL;     // messaggi JSON da spedire al PC, uno per volta (dialogo)
static volatile bool sbloccato = false;
static volatile int64_t scade_s = 0;       // fino a quando il PC ci considera sbloccati (mezzanotte del PC), secondi dall'epoca
static volatile int stato_pc = 0;          // 0 non ancora sentito, 1 risponde, 2 non risponde
static volatile bool schermo_acceso = true;
static volatile uint32_t ultima_attivita = 0;
static volatile uint32_t acceso_ms = 0, acceso_dal = 0;   // secondi di schermo acceso, per "batt"
static batteria_t batt = { -1, -1, false };
static volatile bool tasto_giu = false;    // la rotella e' premuta (filtrata); la legge chi registra e chi suona
static volatile int32_t passi_rotella = 0; // giri della rotella non ancora usati (+ destra, - sinistra)
static volatile bool menu_aperto = false;
static volatile int voce_menu = 0;
static volatile uint32_t menu_dal = 0;
static volatile bool voce_occupata = false;   // la voce lavora: la telemetria aspetta
static volatile bool audio_in_uso = false;    // si scarica o si suona una risposta: una pressione la ferma (e non e' un clic)
// Il codec e' uno solo per microfono e altoparlante: lo tiene chi registra (`orecchio`) o chi suona (`parla`), mai tutti e due.
static SemaphoreHandle_t codec_libero = NULL;
static volatile bool ascolta_richiesta = false;
static volatile bool ascoltabile = false;     // c'e' una risposta con la voce pronta sul PC (id_voce)
static volatile int32_t ascolto_s = -1;       // secondi della registrazione in corso, -1 = nessuna
static TaskHandle_t compito_orecchio = NULL;

static uint32_t adesso_ms(void) { return (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS); }

// ---- schermata dell'assistente (29/11/2026, come l'orologio: PROTOCOLLO.md del PC, "Assistente principale") --------------
// Due viste nello stesso riquadro: il riepilogo dell'assistente (la schermata principale) e la risposta a un messaggio appena
// mandato. Il riepilogo si chiede da solo: allo sblocco, al risveglio con la rotella, e ogni PUNTO_OGNI_MS a schermo acceso;
// si ridisegna solo se e' cambiato. Dopo PUNTO_VISTO_MS in vista si dice al PC che e' stato visto (come il telefono).
#define PUNTO_OGNI_MS  30000   // ASSOLUTO, lo stesso dell'orologio: l'attesa piu' lunga per vedere da solo un lavoro finito
#define PUNTO_VISTO_MS 4000    // lo stesso tempo del telefono e dell'orologio
typedef enum { VISTA_PUNTO = 0, VISTA_RISPOSTA } vista_t;
static volatile vista_t vista = VISTA_PUNTO;
static volatile bool punto_da_chiedere = false;
static volatile uint32_t punto_chiesto_ms = 0;
static volatile uint32_t punto_mostrato_ms = 0;   // da quando il riepilogo e' in vista a schermo acceso (0 = no)
static volatile bool punto_visto_mandato = false;
static volatile bool punto_audio = false;         // il PC ha la voce del riepilogo
static volatile bool punto_ascolta_richiesta = false;   // un clic sulla schermata dell'assistente: leggerla a voce
static char punto_id[40];                          // l'id del riepilogo a schermo ("" = nessuno)
static uint32_t punto_impronta = 0;                // del testo a schermo: un riepilogo uguale non si ridisegna

// ---- schermo ---------------------------------------------------------------------------------------

static void accendi_schermo(void)
{
    ultima_attivita = adesso_ms();
    if (schermo_acceso) return;
    bsp_lcd_brightness_set(LUMINOSITA);
    acceso_dal = adesso_ms();
    schermo_acceso = true;
}

static void spegni_schermo(void)
{
    if (!schermo_acceso) return;
    bsp_lcd_brightness_set(0);
    acceso_ms += adesso_ms() - acceso_dal;
    schermo_acceso = false;
}

static uint32_t secondi_acceso(void)
{
    uint32_t ms = acceso_ms;
    if (schermo_acceso) ms += adesso_ms() - acceso_dal;
    return ms / 1000;
}

static void visibile(lv_obj_t *o, bool si)
{
    if (si) lv_obj_clear_flag(o, LV_OBJ_FLAG_HIDDEN);
    else lv_obj_add_flag(o, LV_OBJ_FLAG_HIDDEN);
}

// La fascia: due righe sopra il testo, con cio' che il Watcher sta facendo o l'ultimo errore. Non riaccende lo schermo.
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

// Il testo grande (risposta, riepilogo): torna in cima e riaccende lo schermo.
static void mostra_testo(const char *testo)
{
    lvgl_port_lock(0);
    lv_label_set_text(l_testo, testo);
    lv_obj_scroll_to_y(riquadro, 0, LV_ANIM_OFF);
    lvgl_port_unlock();
    accendi_schermo();
}

// Riga di stato: wifi, PC, sblocco, batteria. Col blocco di LVGL preso.
static void riga_stato_bloccato(void)
{
    const char *w;
    switch (rete_fase()) {
        case RETE_COLLEGATA: w = "wifi ok"; break;
        case RETE_IN_COLLEGAMENTO: w = "wifi..."; break;
        case RETE_NESSUNA_SALVATA: w = "nessun wifi"; break;
        default: w = "wifi spento"; break;
    }
    const char *p = stato_pc == 1 ? "PC ok" : stato_pc == 2 ? "PC no" : "PC ?";
    char b[16] = "--%";
    if (batt.percento >= 0) snprintf(b, sizeof b, "%d%%%s", batt.percento, batt.cavo ? "+" : "");
    lv_label_set_text_fmt(l_stato, "%s  %s  %s  %s", w, p, sbloccato ? "aperto" : "chiuso", b);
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

static const char *const NOMI_MENU[4] = { "Aggiorna", "Suono", "Spegni", "Chiudi" };

// Col blocco di LVGL preso.
static void disegna_menu_bloccato(void)
{
    for (int i = 0; i < 4; i++) {
        if (i == 1) lv_label_set_text_fmt(voci_menu[i], "Suono: %s", memoria_muto() ? "spento" : "acceso");
        else lv_label_set_text(voci_menu[i], NOMI_MENU[i]);
        lv_obj_set_style_bg_opa(voci_menu[i], i == voce_menu ? LV_OPA_COVER : LV_OPA_TRANSP, 0);
    }
    visibile(menu, menu_aperto);
}

// Lo schermo tondo da 412 px: tutto sta in un quadrato centrale di circa 300 px (oltre, gli angoli sono fuori dal cerchio).
static void disegna(void)
{
    lv_obj_t *s = lv_scr_act();
    lv_obj_set_style_bg_color(s, lv_color_hex(0x000000), 0);
    lv_obj_set_style_bg_opa(s, LV_OPA_COVER, 0);
    lv_obj_clear_flag(s, LV_OBJ_FLAG_SCROLLABLE);

    lv_label_set_text(etichetta(s, &lv_font_montserrat_24, COLORE_TESTO, 220, 34), "smart-AI");
    lv_label_set_text_fmt(etichetta(s, &lv_font_montserrat_14, COLORE_TENUE, 220, 64), "Watcher, firmware %.12s",
                          esp_app_get_description()->version);
    l_stato = etichetta(s, &lv_font_montserrat_16, COLORE_TENUE, 330, 86);
    l_fascia = etichetta(s, &lv_font_montserrat_16, COLORE_FASCIA, 340, 112);
    lv_label_set_long_mode(l_fascia, LV_LABEL_LONG_DOT);
    lv_obj_set_height(l_fascia, 44);   // due righe del carattere da 16 px; un testo piu' lungo finisce con "..."

    riquadro = lv_obj_create(s);
    lv_obj_remove_style_all(riquadro);
    lv_obj_set_size(riquadro, 320, 190);
    lv_obj_align(riquadro, LV_ALIGN_TOP_MID, 0, 162);
    lv_obj_set_scroll_dir(riquadro, LV_DIR_VER);
    lv_obj_set_scrollbar_mode(riquadro, LV_SCROLLBAR_MODE_AUTO);
    l_testo = lv_label_create(riquadro);
    lv_obj_set_width(l_testo, 310);
    lv_label_set_long_mode(l_testo, LV_LABEL_LONG_WRAP);
    lv_obj_set_style_text_font(l_testo, &lv_font_montserrat_18, 0);
    lv_obj_set_style_text_color(l_testo, lv_color_hex(COLORE_TESTO), 0);
    lv_label_set_text(l_testo, "");

    l_aiuto = etichetta(s, &lv_font_montserrat_14, COLORE_TENUE, 240, 360);
    lv_label_set_text(l_aiuto, "tieni premuto: parla\nclic: ascolta, due clic: menu");

    menu = lv_obj_create(s);
    lv_obj_remove_style_all(menu);
    lv_obj_set_size(menu, 290, 230);
    lv_obj_center(menu);
    lv_obj_set_style_bg_color(menu, lv_color_hex(0x101820), 0);
    lv_obj_set_style_bg_opa(menu, LV_OPA_COVER, 0);
    lv_obj_set_style_radius(menu, 24, 0);
    lv_obj_clear_flag(menu, LV_OBJ_FLAG_SCROLLABLE);
    for (int i = 0; i < 4; i++) {
        lv_obj_t *v = lv_label_create(menu);
        lv_obj_set_width(v, 240);
        lv_obj_set_style_text_align(v, LV_TEXT_ALIGN_CENTER, 0);
        lv_obj_set_style_text_font(v, &lv_font_montserrat_24, 0);
        lv_obj_set_style_text_color(v, lv_color_hex(COLORE_TESTO), 0);
        lv_obj_set_style_bg_color(v, lv_color_hex(COLORE_SCELTA), 0);
        lv_obj_set_style_radius(v, 14, 0);
        lv_obj_set_style_pad_all(v, 8, 0);
        lv_obj_align(v, LV_ALIGN_TOP_MID, 0, 14 + 52 * i);
        voci_menu[i] = v;
    }
    menu_aperto = false;
    disegna_menu_bloccato();

    riga_stato_bloccato();
    lv_label_set_text(l_fascia, memoria_abbinato() ? "Avvio..." : TESTO_DA_ABBINARE);
}

// Dopo abbina e wifi dal cavo (seriale.c, fuori dal compito di LVGL).
static void cambiato_dal_cavo(void)
{
    lvgl_port_lock(0);
    riga_stato_bloccato();
    lv_label_set_text(l_fascia, memoria_abbinato() ? "Abbinato o wifi cambiato: riavvio in arrivo" : TESTO_DA_ABBINARE);
    lvgl_port_unlock();
}

static bool spedisci_come(const char *json, bool di_fondo)
{
    richiesta_t r;
    strncpy(r.json, json, sizeof r.json - 1);
    r.json[sizeof r.json - 1] = 0;
    r.di_fondo = di_fondo;
    return xQueueSend(richieste, &r, 0) == pdTRUE;
}

static bool spedisci(const char *json) { return spedisci_come(json, false); }

// Aggiunge "batt" a un messaggio per il PC (`json` finisce con '}'), in `fuori` (PROTOCOLLO.md del PC, "Batteria").
// Se la batteria non e' ancora stata letta, o non c'e' posto, torna il messaggio com'era.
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
    scade_s = 0;
    fascia(TESTO_BLOCCATO);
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
    aggiorna_esito_t e = aggiorna_scarica(u->valuestring, (size_t)d->valuedouble, s->valuestring, avanzamento);
    if (e != AGGIORNA_OK) { errore("aggiorna", aggiorna_esito_testo(e)); return; }
    fascia("Aggiornato e verificato: riavvio");
    vTaskDelay(pdMS_TO_TICKS(1500));
    esp_restart();
}

// Il riepilogo dell'assistente (PROTOCOLLO.md, "Assistente principale sull'orologio"): quattro sezioni, ognuna con il totale
// e al massimo poche voci. Giro 1: solo testo, una riga per voce (codice e parole chiave) e il contesto sotto.
#define PUNTO_CAP 6144
static const char *const PUNTO_CHIAVI[4] = { "fatto", "lavoro", "coda", "domande" };
static const char *const PUNTO_TITOLI[4] = { "FATTO", "A LAVORO", "IN CODA", "DOMANDE" };
static char *testo_punto = NULL;   // nella PSRAM

static void punto_ricevi(const cJSON *r)
{
    if (!testo_punto) return;
    size_t n = 0;
    testo_punto[0] = 0;
    const cJSON *sez = NULL;
    cJSON_ArrayForEach(sez, cJSON_GetObjectItemCaseSensitive(r, "s")) {
        const cJSON *k = cJSON_GetObjectItemCaseSensitive(sez, "k");
        int s = -1;
        for (int j = 0; j < 4 && cJSON_IsString(k); j++) if (strcmp(k->valuestring, PUNTO_CHIAVI[j]) == 0) s = j;
        if (s < 0) continue;
        const cJSON *tot = cJSON_GetObjectItemCaseSensitive(sez, "n");
        int quante = 0;
        n += snprintf(testo_punto + n, PUNTO_CAP - n, "%s%s  %d\n", n ? "\n" : "", PUNTO_TITOLI[s], cJSON_IsNumber(tot) ? tot->valueint : 0);
        const cJSON *v = NULL;
        cJSON_ArrayForEach(v, cJSON_GetObjectItemCaseSensitive(sez, "v")) {
            if (n >= PUNTO_CAP - 2) break;
            const cJSON *c = cJSON_GetObjectItemCaseSensitive(v, "c"), *b = cJSON_GetObjectItemCaseSensitive(v, "b");
            const cJSON *p = cJSON_GetObjectItemCaseSensitive(v, "p");
            n += snprintf(testo_punto + n, PUNTO_CAP - n, "- %s%s%s\n", cJSON_IsString(c) ? c->valuestring : "",
                          cJSON_IsString(c) ? "  " : "", cJSON_IsString(b) ? b->valuestring : "-");
            if (cJSON_IsString(p) && p->valuestring[0] && n < PUNTO_CAP - 2) n += snprintf(testo_punto + n, PUNTO_CAP - n, "  %s\n", p->valuestring);
            quante++;
        }
        if (cJSON_IsNumber(tot) && tot->valueint > quante && n < PUNTO_CAP - 2) n += snprintf(testo_punto + n, PUNTO_CAP - n, "+%d\n", tot->valueint - quante);
        if (n >= PUNTO_CAP) { n = PUNTO_CAP - 1; break; }
    }
    if (!testo_punto[0]) snprintf(testo_punto, PUNTO_CAP, "Niente da dire.");
    const cJSON *id = cJSON_GetObjectItemCaseSensitive(r, "id");
    char nuovo_id[40];
    snprintf(nuovo_id, sizeof nuovo_id, "%s", cJSON_IsString(id) ? id->valuestring : "");
    punto_audio = cJSON_IsTrue(cJSON_GetObjectItemCaseSensitive(r, "audio"));
    // Impronta del testo (djb2): un riepilogo uguale non si ridisegna e non riporta il testo in cima.
    uint32_t h = 5381;
    for (const char *c = testo_punto; *c; c++) h = h * 33u + (uint8_t)*c;
    if (vista != VISTA_PUNTO) return;   // c'e' una risposta a schermo: il riepilogo aspetta il prossimo giro
    if (h == punto_impronta && strcmp(nuovo_id, punto_id) == 0) return;
    punto_impronta = h;
    if (strcmp(nuovo_id, punto_id) != 0) { snprintf(punto_id, sizeof punto_id, "%s", nuovo_id); punto_visto_mandato = false; punto_mostrato_ms = 0; }
    lvgl_port_lock(0);
    lv_label_set_text(l_testo, testo_punto);
    lv_obj_scroll_to_y(riquadro, 0, LV_ANIM_OFF);
    lvgl_port_unlock();
}

// Torna alla schermata dell'assistente e la chiede subito al PC (il ridisegno avviene alla risposta).
static void vai_al_punto(void)
{
    vista = VISTA_PUNTO;
    punto_impronta = 0;   // al ritorno si ridisegna anche se uguale (sotto c'era la risposta)
    punto_da_chiedere = true;
}

static void gestisci_risposta(const char *inviato, const char *testo)
{
    cJSON *r = cJSON_Parse(testo);
    bool ok = r && cJSON_IsTrue(cJSON_GetObjectItemCaseSensitive(r, "ok"));
    cJSON *m = r ? cJSON_GetObjectItemCaseSensitive(r, "motivo") : NULL;
    const char *motivo = cJSON_IsString(m) ? m->valuestring : "";
    char riga[96];
    if (ok && cJSON_GetObjectItemCaseSensitive(r, "scade")) { leggi_cod(r); leggi_scade(r); }
    if (strstr(inviato, "\"punto_visto\"")) {
        // In silenzio, come l'orologio: se non e' andato, il PC tratta il riepilogo come non ancora visto. Niente altro.
        if (!ok && strcmp(motivo, "bloccato") == 0) bloccato_ora();
    } else if (strstr(inviato, "\"punto\"")) {
        if (ok) punto_ricevi(r);
        else if (strcmp(motivo, "bloccato") == 0) bloccato_ora();
        else { snprintf(riga, sizeof riga, "Riepilogo: il PC dice %.60s", motivo); errore("punto", riga); }
    } else if (strstr(inviato, "\"aggiorna\"")) {
        aggiorna_da(r, ok, motivo);
    } else {
        // "stato" (all'avvio): dopo un riavvio il Watcher si crede bloccato, il PC dice com'e' davvero.
        if (ok) { sbloccato = true; fascia("PC raggiungibile, sbloccato fino a mezzanotte"); vai_al_punto(); }
        else if (strcmp(motivo, "bloccato") == 0) { sbloccato = false; fascia(TESTO_BLOCCATO); }
        else { snprintf(riga, sizeof riga, "Stato: il PC dice %.60s", motivo); errore("stato", riga); }
    }
    cJSON_Delete(r);
}

static const char *origine_di(const char *json)
{
    return strstr(json, "\"aggiorna\"") ? "aggiorna" : strstr(json, "\"punto\"") ? "punto" : "stato";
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
            // Niente in coda: la telemetria, se la voce non lavora e la wifi c'e'.
            if (!voce_occupata && rete_fase() == RETE_COLLEGATA && memoria_abbinato() && telemetria_da_mandare()
                && (int32_t)(adesso_ms() - telemetria_dopo) >= 0) {
                if (telemetria_manda()) { telemetria_attesa = TELEMETRIA_RIPROVA_MS; telemetria_dopo = adesso_ms() + TELEMETRIA_PAUSA_MS; }
                else { telemetria_dopo = adesso_ms() + telemetria_attesa; telemetria_attesa = telemetria_attesa >= TELEMETRIA_RIPROVA_MAX_MS / 2 ? TELEMETRIA_RIPROVA_MAX_MS : telemetria_attesa * 2; }
            }
            continue;
        }
        const char *json = con_batteria(r.json, con, sizeof con);
        if (rete_fase() == RETE_IN_COLLEGAMENTO) fascia("Wifi in collegamento...");
        ponte_esito_t e = ponte_scambia(json, risposta, PUNTO_CAP);
        segna_pc(e);
        if (e == PONTE_OK) {
            aggiorna_conferma();   // il PC ha risposto: il programma nuovo funziona e resta
            gestisci_risposta(r.json, risposta);
        } else {
            if (!r.di_fondo) errore(origine_di(r.json), ponte_esito_testo(e));
        }
        memset(&r, 0, sizeof r);
        memset(con, 0, sizeof con);
        memset(risposta, 0, PUNTO_CAP);
    }
}

// ---- voce: registrare (compito `orecchio`) -------------------------------------------------------------
// Come l'orologio dal 28/11/2026: un compito sempre acceso apre il microfono appena la rotella va giu', qualunque cosa stia
// facendo il resto; l'audio resta in un posto nella PSRAM finche' `parla` non lo ha spedito. Giro 1: un posto solo.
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
        // Nessuna luce mentre si parla (29/11/2026: nemmeno quella blu tenue).
        bsp_rgb_set(0, 0, 0);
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
#define DECIMI(ms) (unsigned)((ms) / 1000), (unsigned)(((ms) % 1000) / 100)
static char id_voce[40];
static uint32_t riprova_voce = RIPROVA_MIN_MS, voce_dal = 0;
static int errori_voce = 0;
static char *schermo_voce = NULL;   // testo composto per lo schermo, nella PSRAM
static size_t schermo_base = 0;     // lunghezza della risposta, prima delle righe sulla voce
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

// La risposta letta smette con la rotella premuta (che poi registra un messaggio nuovo).
static bool continua_ascolto(void)
{
    if (tasto_giu) { ferma_ascolto_per("rotella premuta mentre suonava"); return false; }
    return true;
}

// Scarica la voce di `id` (PROTOCOLLO.md, "Risposta a voce sull'orologio": pezzi a 24 kHz, PCM da 4 s o ADPCM da 2 s), la
// riduce a 16 kHz pezzo per pezzo e poi la suona. Giro 1: prima tutto lo scarico, poi il suono (l'orologio suona mentre
// scarica: e' un passo dopo). NULL se e' andato tutto bene, altrimenti la riga per lo schermo.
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
    ascolto_fermato = false;
    motivo_fermata = "";
    *secondi = 0;
    if (!buf || !pezzo || !adpcm) esito = "voce non scaricata: PSRAM piena";
    for (size_t i = 0; i < pezzi && !esito; i++) {
        if (tasto_giu) { ferma_ascolto_per("rotella premuta durante lo scarico"); break; }
        char riga[48];
        snprintf(riga, sizeof riga, "Scarico la voce: pezzo %u di %u", (unsigned)(i + 1), (unsigned)pezzi);
        fascia(riga);
        char json[128];
        if (chiedi_ima) snprintf(json, sizeof json, "{\"t\":\"voce_audio\",\"id\":\"%.36s\",\"i\":%u,\"cod\":\"ima\"}", id, (unsigned)i);
        else snprintf(json, sizeof json, "{\"t\":\"voce_audio\",\"id\":\"%.36s\",\"i\":%u}", id, (unsigned)i);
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
        snprintf(riga, sizeof riga, "Suono la risposta (%u s)", *secondi);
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

// Ascolta la risposta di id_voce e lascia una riga sotto il testo in ogni caso (anche quando va bene).
static void ascolta(bool a_richiesta)
{
    audio_in_uso = true;
    voce_occupata = true;
    rete_veloce(true);
    const size_t cap = RISPOSTA_VOCE_CAP + 64;
    const size_t base = schermo_base < cap ? schermo_base : strlen(schermo_voce);
    unsigned secondi = 0;
    const char *esito = ascolta_risposta(id_voce, &secondi);
    char perche[96];
    snprintf(perche, sizeof perche, "voce interrotta: %s (letture rotella fallite %lu)", motivo_fermata,
             (unsigned long)letture_rotella_fallite);
    if (esito) snprintf(schermo_voce + base, cap - base, "\n\n(%.150s)", esito);
    else if (ascolto_fermato) snprintf(schermo_voce + base, cap - base, "\n\n(%s)", perche);
    else snprintf(schermo_voce + base, cap - base, "\n\n(voce suonata, %u s)", secondi);
    if (!esito && ascolto_fermato) telemetria_errore("audio", perche);
    lvgl_port_lock(0);
    lv_label_set_text(l_testo, schermo_voce);
    lvgl_port_unlock();
    char riga[96];
    snprintf(riga, sizeof riga, "invio %u,%u s, risposta dopo %u,%u s, scarico %u,%u s", DECIMI(ms_invio), DECIMI(ms_attesa), DECIMI(ms_scarico));
    fascia(esito ? "Voce non suonata: il motivo e' sotto la risposta" : riga);
    if (esito) telemetria_errore("audio", esito);
    if (!a_richiesta) tempi_telemetria(esito ? TELEMETRIA_VOCE_ERRORE : ascolto_fermato ? TELEMETRIA_VOCE_INTERROTTA : TELEMETRIA_VOCE_SUONATA);
    rete_veloce(false);
    audio_in_uso = false;
}

// La schermata dell'assistente letta a voce (un clic, PROTOCOLLO.md: voce_audio con l'id del punto). Il testo non cambia:
// l'esito va nella fascia.
static void ascolta_punto(void)
{
    char id[40];
    snprintf(id, sizeof id, "%s", punto_id);
    if (!id[0]) return;
    audio_in_uso = true;
    voce_occupata = true;
    rete_veloce(true);
    unsigned secondi = 0;
    const char *esito = ascolta_risposta(id, &secondi);
    char riga[96];
    if (esito) { snprintf(riga, sizeof riga, "Voce non suonata: %.70s", esito); errore("audio", riga); }
    else if (ascolto_fermato) { snprintf(riga, sizeof riga, "Voce interrotta: %.60s", motivo_fermata); fascia(riga); telemetria_errore("audio", riga); }
    else { snprintf(riga, sizeof riga, "Schermata letta (%u s)", secondi); fascia(riga); }
    rete_veloce(false);
    audio_in_uso = false;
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
    // Frase di sblocco (PROTOCOLLO.md): "ok" = questo messaggio ha sbloccato fino a `scade`; "no" = frase sbagliata, a schermo
    // SOLO la nota del PC ("Errore, ripetere"); "scollegato" = il PC ha dimenticato il Watcher.
    cJSON *sb = cJSON_GetObjectItemCaseSensitive(r, "sblocco");
    const char *sblocco = cJSON_IsString(sb) ? sb->valuestring : "";
    if (strcmp(sblocco, "no") == 0 || strcmp(sblocco, "scollegato") == 0) {
        const bool via = strcmp(sblocco, "scollegato") == 0;
        cJSON *nota_pc = cJSON_GetObjectItemCaseSensitive(r, "nota");
        sbloccato = false;
        scade_s = 0;
        ascoltabile = false;
        fascia(via ? "Watcher scollegato: va riabbinato col cavo"
                   : cJSON_IsString(nota_pc) && nota_pc->valuestring[0] ? nota_pc->valuestring : "Errore, ripetere");
        telemetria_errore("sblocco", via ? "scollegato" : "rifiutato");
        cJSON_Delete(r);
        return false;
    }
    const bool da_frase = strcmp(sblocco, "ok") == 0;
    if (da_frase) leggi_scade(r);
    bool fine = cJSON_IsTrue(cJSON_GetObjectItemCaseSensitive(r, "fine"));
    if (da_frase || fine) sbloccato = true;   // il PC ha accettato il messaggio da sbloccato
    cJSON *t = cJSON_GetObjectItemCaseSensitive(r, "testo");
    cJSON *ri = cJSON_GetObjectItemCaseSensitive(r, "risposta");
    cJSON *n = cJSON_GetObjectItemCaseSensitive(r, "nota");
    const bool con_risposta = cJSON_IsString(ri) && ri->valuestring[0];
    const char *nota = cJSON_IsString(n) ? n->valuestring : "";
    if (!fine) {
        // Un passaggio intermedio (trascrivo, scelgo, al lavoro...): nella fascia, l'ultima risposta resta dov'e'.
        riprova_voce = riprova_da(r);
        if (nota[0]) fascia(nota);
        cJSON_Delete(r);
        return true;
    }
    if (voce_dal) ms_attesa = adesso_ms() - voce_dal;
    // Il messaggio era la sola frase di sblocco: niente da leggere.
    if (da_frase && !con_risposta && !cJSON_IsString(t)) {
        fascia(nota[0] ? nota : "Sbloccato fino a mezzanotte");
        vai_al_punto();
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
    // La voce c'e' se il PC l'ha preparata (`audio`; `parla` per un PC di prima). Suono spento (menu): solo testo, e il clic
    // la fa sentire lo stesso.
    const bool con_voce = con_risposta
        && (cJSON_IsTrue(cJSON_GetObjectItemCaseSensitive(r, "audio")) || cJSON_IsTrue(cJSON_GetObjectItemCaseSensitive(r, "parla")));
    const bool parla = con_voce && !memoria_muto();
    if (con_risposta && !con_voce) snprintf(schermo_voce + schermo_base, RISPOSTA_VOCE_CAP + 64 - schermo_base, "\n\n(senza voce: la voce non e' pronta sul PC)");
    else if (con_voce && !parla) snprintf(schermo_voce + schermo_base, RISPOSTA_VOCE_CAP + 64 - schermo_base, "\n\n(suono spento: un clic per ascoltare)");
    ascoltabile = con_voce;
    vista = VISTA_RISPOSTA;
    mostra_testo(schermo_voce);
    fascia(con_risposta ? (parla ? "Risposta arrivata, scarico la voce" : "Risposta arrivata") : "Il PC ha chiuso il messaggio");
    if (!parla) tempi_telemetria(con_risposta ? TELEMETRIA_SENZA_VOCE : TELEMETRIA_SENZA_RISPOSTA);
    cJSON_Delete(r);
    if (parla) ascolta(false);
    return false;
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
    ascoltabile = false;   // id_voce sta per cambiare: il clic non riascolta piu' la risposta di prima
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
        e = voce_spedisci(pcm, (size_t)n, risposta, RISPOSTA_VOCE_CAP);
        // Senza wifi l'audio non si perde: riparte appena la wifi torna, per ATTESA_INVIO_MAX_MS al massimo.
        for (const uint32_t t_attesa = adesso_ms(); e == PONTE_SENZA_RETE && adesso_ms() - t_attesa < ATTESA_INVIO_MAX_MS;) {
            char attesa[96];
            snprintf(attesa, sizeof attesa, "Audio tenuto (%ld s), riprovo. %.60s", n / VOCE_HZ, ponte_esito_testo(e));
            fascia(attesa);
            vTaskDelay(pdMS_TO_TICKS(2000));
            memset(risposta, 0, RISPOSTA_VOCE_CAP);
            e = voce_spedisci(pcm, (size_t)n, risposta, RISPOSTA_VOCE_CAP);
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
    cJSON_Delete(r);
    voce_dal = adesso_ms();
    errori_voce = 0;
    char inviato[64];
    snprintf(inviato, sizeof inviato, "Inviato in %u,%u s. Trascrivo...", DECIMI(ms_invio));
    fascia(inviato);
    return true;
}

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
        if (!posto.pieno && !segui && ascolta_richiesta) {
            ascolta_richiesta = false;
            if (ascoltabile && id_voce[0]) ascolta(true);
            continue;
        }
        if (!posto.pieno && !segui && punto_ascolta_richiesta) {
            punto_ascolta_richiesta = false;
            ascolta_punto();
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

// ---- rotella (compito `comandi`) ---------------------------------------------------------------------------
// Il tasto della rotella si legge dall'espansore (rotella_giu, qui sotto: la lettura e' in cache e si aggiorna con
// l'interruzione dell'espansore) ogni PASSO_TASTO_MS, con tre letture uguali di fila. I giri arrivano dal
// componente knob attraverso esp_lvgl_port (lvgl_port_encoder_register_event_cb, KNOB_LEFT e KNOB_RIGHT).
// Tenere premuto NON spegne: il pacchetto della scheda spegne solo con bsp_system_shutdown(), che qui parte solo dal menu
// (Spegni). bsp_set_btn_long_press_cb non si usa. Il verso dei giri (sinistra o destra) e' DA VERIFICARE sul Watcher.

static void giro_rotella(void *maniglia, void *dato)
{
    (void)maniglia;
    __atomic_add_fetch(&passi_rotella, (int32_t)(intptr_t)dato, __ATOMIC_RELAXED);
}

static void spegni(void)
{
    fascia("Mi spengo");
    vTaskDelay(pdMS_TO_TICKS(800));
    bsp_lcd_brightness_set(0);
    bsp_system_shutdown();   // toglie il ritegno dell'alimentazione (BSP_PWR_SYSTEM dell'espansore)
    vTaskDelay(pdMS_TO_TICKS(1500));
    // Ancora acceso: col cavo USB collegato l'alimentazione resta (nota del firmware di fabbrica, main.c di Seeed).
    bsp_lcd_brightness_set(LUMINOSITA);
    fascia("Col cavo collegato non si spegne: staccalo e riprova");
}

static void scegli_menu(void)
{
    const int v = voce_menu;
    menu_aperto = false;
    if (v == 0) {
        if (!sbloccato) fascia("Aggiorna: prima sblocca con la frase");
        else {
            char json[96];
            snprintf(json, sizeof json, "{\"t\":\"aggiorna\",\"versione\":\"%.40s\"}", esp_app_get_description()->version);
            fascia("Chiedo al PC se c'e' un aggiornamento...");
            spedisci(json);
        }
    } else if (v == 1) {
        memoria_imposta_muto(!memoria_muto());
        fascia(memoria_muto() ? "Suono spento: le risposte solo a schermo" : "Suono acceso: le risposte si leggono");
        menu_aperto = true;   // resta aperto: si vede subito la scelta nuova
    } else if (v == 2) {
        spegni();
    }
    lvgl_port_lock(0);
    disegna_menu_bloccato();
    lvgl_port_unlock();
}

static void un_clic(void)
{
    if (menu_aperto) { scegli_menu(); return; }
    if (!memoria_abbinato()) { fascia(TESTO_DA_ABBINARE); return; }
    // Sulla risposta: un clic la riascolta (se ha la voce), altrimenti si torna alla schermata dell'assistente.
    if (vista == VISTA_RISPOSTA && ascoltabile && id_voce[0]) { fascia("Riascolto la risposta..."); ascolta_richiesta = true; return; }
    if (!sbloccato) { fascia(TESTO_BLOCCATO); return; }
    if (vista == VISTA_RISPOSTA) { fascia("Schermata dell'assistente"); vai_al_punto(); return; }
    // Sulla schermata dell'assistente: un clic la legge a voce, se il PC ne ha la voce; altrimenti la richiede.
    if (punto_audio && punto_id[0]) { fascia("Leggo la schermata dell'assistente..."); punto_ascolta_richiesta = true; return; }
    fascia("Chiedo il riepilogo al PC...");
    spedisci("{\"t\":\"punto\"}");
}

static void due_clic(void)
{
    menu_aperto = !menu_aperto;
    voce_menu = 0;
    menu_dal = adesso_ms();
    lvgl_port_lock(0);
    disegna_menu_bloccato();
    lvgl_port_unlock();
}

static void scorri(int32_t passi)
{
    lvgl_port_lock(0);
    if (menu_aperto) {
        int v = (voce_menu + (int)passi) % 4;
        voce_menu = v < 0 ? v + 4 : v;
        menu_dal = adesso_ms();
        disegna_menu_bloccato();
    } else {
        // Destra = avanti nel testo. lv_obj_scroll_by di LVGL 8 non si ferma ai bordi: si limita con scroll_bottom e scroll_top.
        lv_coord_t px = (lv_coord_t)(passi * PASSO_SCORRI_PX);
        if (px > 0) { lv_coord_t resto = lv_obj_get_scroll_bottom(riquadro); if (px > resto) px = resto > 0 ? resto : 0; }
        else { lv_coord_t resto = lv_obj_get_scroll_top(riquadro); if (-px > resto) px = resto > 0 ? -resto : 0; }
        if (px) lv_obj_scroll_by(riquadro, 0, -px, LV_ANIM_OFF);
    }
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

static void comandi(void *arg)
{
    (void)arg;
    int giu = 0, su = 0;
    bool tenuto = false, pronto = false, era_spento = false, fermava_audio = false, posto_occupato = false;
    uint32_t t_giu = 0, t_clic = 0;
    int clic = 0;
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(PASSO_TASTO_MS));
        const bool prima = tenuto;
        if (rotella_giu(tenuto)) { su = 0; if (giu < TASTO_STABILE) giu++; if (giu >= TASTO_STABILE) tenuto = true; }
        else { giu = 0; if (su < TASTO_STABILE) su++; if (su >= TASTO_STABILE) tenuto = false; }
        // All'accensione la rotella e' spesso ancora premuta (e' il tasto che accende): conta solo dopo il primo rilascio.
        if (!pronto) { if (!tenuto) pronto = true; else continue; }
        tasto_giu = tenuto;
        const uint32_t t = adesso_ms();
        if (tenuto && !prima) {   // giu'
            t_giu = t;
            era_spento = !schermo_acceso;
            if (era_spento && sbloccato) vai_al_punto();   // al risveglio la schermata dell'assistente, aggiornata
            fermava_audio = audio_in_uso;   // la pressione ferma la voce (continua_ascolto): non e' anche un clic
            posto_occupato = posto.pieno;   // il messaggio di prima non e' ancora partito: questa pressione non registra
            accendi_schermo();
            if (!menu_aperto && memoria_abbinato() && !posto.pieno && compito_orecchio) xTaskNotifyGive(compito_orecchio);
        }
        if (tenuto) ultima_attivita = t;
        if (!tenuto && prima) {   // su
            if (t - t_giu < VOCE_MIN_MS && !era_spento && !fermava_audio) { clic++; t_clic = t; }
            else if (t - t_giu >= VOCE_MIN_MS && !memoria_abbinato()) fascia(TESTO_DA_ABBINARE);
            else if (t - t_giu >= VOCE_MIN_MS && posto_occupato && !menu_aperto) fascia("Aspetta: il messaggio di prima e' ancora da inviare");
        }
        if (clic && !tenuto && t - t_clic > DOPPIO_CLIC_MS) {
            if (clic >= 2) due_clic();
            else un_clic();
            clic = 0;
        }
        const int32_t passi = __atomic_exchange_n(&passi_rotella, 0, __ATOMIC_RELAXED);
        if (passi) {
            const bool spento = !schermo_acceso;
            if (spento && sbloccato) vai_al_punto();
            accendi_schermo();
            if (!spento) scorri(passi);   // a schermo spento il primo giro lo riaccende e basta
        }
    }
}

// ---- veglia: riga di stato, batteria, schermo, mezzanotte ---------------------------------------------------
#define VEGLIA_PASSO_MS 200
#define STATO_OGNI      10          // 2 s
#define BATTERIA_OGNI   150         // 30 s: la percentuale cambia lentamente

static void veglia(void *arg)
{
    (void)arg;
    int giro = 0;
    int32_t ascolto_mostrato = -1;
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(VEGLIA_PASSO_MS));
        const int32_t a = ascolto_s;
        if (a != ascolto_mostrato) {
            ascolto_mostrato = a;
            if (a >= 0) {
                char riga[48];
                snprintf(riga, sizeof riga, "Ti ascolto... %ld s", (long)a);
                fascia(riga);
                ultima_attivita = adesso_ms();
            }
        }
        if (giro % BATTERIA_OGNI == 0) batteria_leggi(&batt);
        if (giro % STATO_OGNI == 0) {
            const time_t ora = time(NULL);
            struct tm tm;
            localtime_r(&ora, &tm);
            if (sbloccato && scade_s > 0 && tm.tm_year + 1900 >= 2025 && (int64_t)ora >= scade_s) bloccato_ora();   // mezzanotte del PC
            lvgl_port_lock(0);
            riga_stato_bloccato();
            if (menu_aperto && adesso_ms() - menu_dal > MENU_CHIUSO_DOPO_MS) { menu_aperto = false; disegna_menu_bloccato(); }
            lvgl_port_unlock();
            // Schermata dell'assistente: si chiede da sola a schermo acceso, sbloccati e con la wifi, mai mentre la voce lavora
            // (si riprova al giro dopo); poi il "visto" dopo PUNTO_VISTO_MS in vista. Come l'orologio (ritocco).
            const uint32_t t = adesso_ms();
            const bool in_vista = sbloccato && memoria_abbinato() && rete_fase() == RETE_COLLEGATA && !voce_occupata && !audio_in_uso
                                  && schermo_acceso && vista == VISTA_PUNTO && !menu_aperto;
            if (in_vista && (punto_da_chiedere || t - punto_chiesto_ms >= PUNTO_OGNI_MS)) {
                if (spedisci_come("{\"t\":\"punto\"}", true)) { punto_da_chiedere = false; punto_chiesto_ms = t; }
            }
            if (!in_vista) punto_mostrato_ms = 0;
            else if (punto_id[0] && !punto_visto_mandato) {
                if (!punto_mostrato_ms) punto_mostrato_ms = t ? t : 1;
                else if (t - punto_mostrato_ms >= PUNTO_VISTO_MS) {
                    char json[96];
                    snprintf(json, sizeof json, "{\"t\":\"punto_visto\",\"id\":\"%.36s\"}", punto_id);
                    if (spedisci_come(json, true)) punto_visto_mandato = true;
                }
            }
        }
        if (voce_occupata || audio_in_uso || tasto_giu) ultima_attivita = adesso_ms();
        if (schermo_acceso && adesso_ms() - ultima_attivita > SPENTO_DOPO_MS) spegni_schermo();
        giro++;
    }
}

// ---- avvio --------------------------------------------------------------------------------------------------

void app_main(void)
{
    ESP_LOGI(TAG, "avvio, versione %s", esp_app_get_description()->version);
    memoria_avvia();
    telemetria_avvia();
    richieste = xQueueCreate(4, sizeof(richiesta_t));
    codec_libero = xSemaphoreCreateMutex();
    testo_punto = heap_caps_malloc(PUNTO_CAP, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);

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
    xTaskCreate(veglia, "veglia", 4096, NULL, 3, NULL);
    if (xTaskCreate(orecchio, "orecchio", PILA_ORECCHIO, NULL, 6, &compito_orecchio) != pdPASS) errore("avvio", "Voce non disponibile: compito orecchio non creato");
    if (xTaskCreate(parla, "parla", 8192, NULL, 5, NULL) != pdPASS) errore("avvio", "Voce non disponibile: compito parla non creato");
    xTaskCreate(comandi, "comandi", 4096, NULL, 7, NULL);
    ESP_LOGI(TAG, "memoria interna libera %u, PSRAM libera %u", (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM));

    if (aggiorna_in_prova()) { fascia("Programma nuovo: controllo che parli col PC..."); spedisci("{\"t\":\"stato\"}"); }
    else if (memoria_abbinato()) { fascia("Chiedo al PC se sono sbloccato..."); spedisci("{\"t\":\"stato\"}"); }
}
