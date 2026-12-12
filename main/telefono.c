#include "telefono.h"
#include "telemetria.h"
#include <string.h>
#include <stdio.h>
#include <time.h>
#include <sys/time.h>
#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "esp_err.h"
#include "esp_heap_caps.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "host/ble_hs.h"
#include "host/util/util.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"

// Nel sorgente di NimBLE di ESP-IDF v5.2.1 non sta in un'intestazione pubblica: la dichiarano gli esempi stessi.
void ble_store_config_init(void);

static const char *TAG = "telefono";

#define NOME "smart-ai watcher"
// Memoria interna: il Bluetooth si ritira se dopo l'avvio del controllore ne lascia meno di INTERNA_DOPO_MIN (i microfoni ne
// chiedono circa 17 KB, la wifi quando riparte: lezioni dell'orologio). La guardia si fa PRIMA di far partire il compito del
// Bluetooth (pila di circa INTERNA_COMPITO byte): fermare NimBLE subito dopo la partenza, come faceva 2139b9b, bloccava
// l'avvio e mandava il Watcher in errore (07/12/2026, ritorno a f98cf20). Il PC riceve prima, dopo il controllore e dopo il
// compito (evento di origine "telefono"), cioe' quanto costa davvero.
#define INTERNA_PRIMA_MIN 22000
#define INTERNA_DOPO_MIN  20000
#define INTERNA_COMPITO   6000
// Il telefono conferma di aver ricevuto la richiesta intera: 5 s, piu' il tempo di passarla (5 KB/s nel caso peggiore).
#define ATTESA_CONFERMA_MS 5000
// Oltre al tempo che il telefono ha per ritirare la risposta, quello per passarla qui (8 KB/s nel caso peggiore).
#define MARGINE_RISPOSTA_MS 15000
// Un pacchetto che non trova posto (memoria del Bluetooth piena mentre i precedenti partono) si riprova ogni 10 ms per 2 s.
#define PROVE_PACCHETTO 200

#define PRIMO  0x01   // primo pacchetto di un messaggio: dopo il segno, la lunghezza totale (4 byte, little endian)
#define ULTIMO 0x02

#define BIT_CONFERMA BIT0
#define BIT_RISPOSTA BIT1
#define BIT_PERSO    BIT2

// Servizio f590f63f-97b2-4f39-b134-797226477057; entrata (il telefono scrive) ...f640..., uscita (il Watcher notifica) ...f641...
static const ble_uuid128_t uuid_servizio = BLE_UUID128_INIT(0x57, 0x70, 0x47, 0x26, 0x72, 0x79, 0x34, 0xb1,
                                                            0x39, 0x4f, 0xb2, 0x97, 0x3f, 0xf6, 0x90, 0xf5);
static const ble_uuid128_t uuid_entrata = BLE_UUID128_INIT(0x57, 0x70, 0x47, 0x26, 0x72, 0x79, 0x34, 0xb1,
                                                           0x39, 0x4f, 0xb2, 0x97, 0x40, 0xf6, 0x90, 0xf5);
static const ble_uuid128_t uuid_uscita = BLE_UUID128_INIT(0x57, 0x70, 0x47, 0x26, 0x72, 0x79, 0x34, 0xb1,
                                                          0x39, 0x4f, 0xb2, 0x97, 0x41, 0xf6, 0x90, 0xf5);

static volatile uint16_t conn = BLE_HS_CONN_HANDLE_NONE;
static volatile bool sicuro = false, iscritto = false, avviato = false;
static uint16_t maniglia_uscita;
static uint8_t indirizzo_tipo;
static const char *volatile stato = "spento";
static void (*avviso_cb)(const char *testo);
static EventGroupHandle_t eventi;
static SemaphoreHandle_t blocco;   // protegge `arrivo` fra il compito del Bluetooth e chi aspetta

// Il messaggio che arriva dal telefono: i primi 4 byte (tipo, numero, stato) in `testa`, il resto nel buffer di chi aspetta.
static struct {
    uint8_t *buf;
    size_t cap, totale, ricevuti;
    uint8_t testa[4];
    uint8_t id;
    bool attivo, troppo;
    int stato, corpo;
} arrivo;

static void avvia_annuncio(void);

bool telefono_pronto(void) { return avviato && conn != BLE_HS_CONN_HANDLE_NONE && sicuro && iscritto; }
const char *telefono_stato(void) { return stato; }
// Cosa manca quando il telefono e' collegato ma non pronto: senza, l'errore diceva "non collegato" anche col telefono li'.
const char *telefono_mancante(void) {
    if (!avviato || conn == BLE_HS_CONN_HANDLE_NONE) return NULL;
    if (!sicuro) return "Telefono collegato ma non abbinato: sul telefono tocca Associa, senza codice";
    if (!iscritto) return "Telefono collegato ma app ferma: riapri smart-ai telefono";
    return NULL;
}

// ---- arrivo dal telefono -------------------------------------------------------------------------

static void ricevi(struct os_mbuf *om)
{
    static uint8_t p[520];   // solo dal compito del Bluetooth
    uint16_t n = 0;
    if (ble_hs_mbuf_to_flat(om, p, sizeof p, &n) != 0 || n < 1) return;
    // Ora dal telefono (11/12/2026, come l'orologio): un pacchetto solo 'T' + secondi u32 LE, a ogni collegamento. Solo sul
    // collegamento cifrato e solo se l'ora del Watcher sbaglia di oltre 30 s. Non tocca uno scambio in corso.
    if (n == 10 && p[0] == (PRIMO | ULTIMO) && p[1] == 5 && !p[2] && !p[3] && !p[4] && p[5] == 'T') {
        const time_t t = (time_t)((uint32_t)p[6] | (uint32_t)p[7] << 8 | (uint32_t)p[8] << 16 | (uint32_t)p[9] << 24);
        const time_t ora = time(NULL);
        if (sicuro && t >= 1700000000 && (t - ora > 30 || ora - t > 30)) {
            struct timeval tv = { .tv_sec = t, .tv_usec = 0 };
            settimeofday(&tv, NULL);
            ESP_LOGI(TAG, "ora dal telefono");
        }
        return;
    }
    xSemaphoreTake(blocco, portMAX_DELAY);
    size_t i = 1;
    if (p[0] & PRIMO) {
        if (n < 5) goto via;
        arrivo.totale = (size_t)p[1] | (size_t)p[2] << 8 | (size_t)p[3] << 16 | (size_t)p[4] << 24;
        arrivo.ricevuti = 0;
        arrivo.attivo = true;
        arrivo.troppo = false;
        i = 5;
    }
    if (!arrivo.attivo) goto via;
    while (i < n) {
        const size_t pos = arrivo.ricevuti;
        if (pos < 4) { arrivo.testa[pos] = p[i++]; arrivo.ricevuti++; continue; }
        const size_t m = n - i;
        if (arrivo.buf && pos + m <= arrivo.totale && pos - 4 + m <= arrivo.cap) memcpy(arrivo.buf + pos - 4, p + i, m);
        else arrivo.troppo = true;
        arrivo.ricevuti += m;
        i = n;
    }
    if (p[0] & ULTIMO) {
        arrivo.attivo = false;
        if (arrivo.ricevuti != arrivo.totale || arrivo.ricevuti < 2 || arrivo.testa[1] != arrivo.id) {
            ESP_LOGW(TAG, "messaggio scartato: %u byte su %u", (unsigned)arrivo.ricevuti, (unsigned)arrivo.totale);
            goto via;
        }
        if (arrivo.testa[0] == 'K') xEventGroupSetBits(eventi, BIT_CONFERMA);
        else if (arrivo.testa[0] == 'R' && arrivo.ricevuti >= 4) {
            arrivo.stato = arrivo.testa[2] | arrivo.testa[3] << 8;
            arrivo.corpo = arrivo.troppo ? -1 : (int)(arrivo.ricevuti - 4);
            xEventGroupSetBits(eventi, BIT_RISPOSTA);
        }
    }
via:
    xSemaphoreGive(blocco);
}

static int accesso(uint16_t conn_handle, uint16_t attr_handle, struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    if (ctxt->op == BLE_GATT_ACCESS_OP_WRITE_CHR) { ricevi(ctxt->om); return 0; }
    return BLE_ATT_ERR_UNLIKELY;
}

// Entrata solo cifrata (abbinamento fatto e ricordato): NimBLE rifiuta da solo le altre scritture.
// Il contenuto viaggia comunque nelle buste AES-256-GCM con la chiave del Watcher: il telefono e' un ponte cieco.
static const struct ble_gatt_svc_def servizi[] = {
    {
        .type = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid = &uuid_servizio.u,
        .characteristics = (struct ble_gatt_chr_def[]) {
            {
                .uuid = &uuid_entrata.u,
                .access_cb = accesso,
                .flags = BLE_GATT_CHR_F_WRITE | BLE_GATT_CHR_F_WRITE_NO_RSP | BLE_GATT_CHR_F_WRITE_ENC,
            },
            {
                .uuid = &uuid_uscita.u,
                .access_cb = accesso,
                .flags = BLE_GATT_CHR_F_NOTIFY,
                .val_handle = &maniglia_uscita,
            },
            { 0 },
        },
    },
    { 0 },
};

// ---- partenza verso il telefono ------------------------------------------------------------------

static bool manda_pacchetto(const uint8_t *p, size_t n)
{
    for (int i = 0; i < PROVE_PACCHETTO; i++) {
        const uint16_t c = conn;
        if (c == BLE_HS_CONN_HANDLE_NONE) return false;
        struct os_mbuf *om = ble_hs_mbuf_from_flat(p, n);
        if (om) {
            const int rc = ble_gatts_notify_custom(c, maniglia_uscita, om);   // consuma `om` in ogni caso
            if (rc == 0) return true;
            if (rc != BLE_HS_ENOMEM && rc != BLE_HS_EBUSY) { ESP_LOGW(TAG, "notifica: %d", rc); return false; }
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    ESP_LOGW(TAG, "notifica: memoria del Bluetooth piena per 2 s");
    return false;
}

// Un messaggio fatto di due pezzi contigui (intestazione e busta), a pacchetti grandi quanto la MTU concordata.
static bool manda_messaggio(const uint8_t *a, size_t na, const uint8_t *b, size_t nb)
{
    static uint8_t pacchetto[512];   // un solo scambio alla volta (`scambio` in rete.c); 512 = valore massimo per Bluetooth
    const size_t totale = na + nb;
    uint16_t mtu = ble_att_mtu(conn);
    if (mtu < 23) mtu = 23;
    size_t carico = (size_t)mtu - 3;
    if (carico > sizeof pacchetto) carico = sizeof pacchetto;
    size_t fatto = 0;
    bool primo = true;
    while (primo || fatto < totale) {
        size_t h = 1;
        pacchetto[0] = primo ? PRIMO : 0;
        if (primo) {
            for (int k = 0; k < 4; k++) pacchetto[1 + k] = (uint8_t)(totale >> (8 * k));
            h = 5;
        }
        size_t k = 0;
        while (h + k < carico && fatto < totale) {
            const uint8_t *da = fatto < na ? a + fatto : b + (fatto - na);
            const size_t resto = fatto < na ? na - fatto : totale - fatto;
            const size_t m = resto < carico - h - k ? resto : carico - h - k;
            memcpy(pacchetto + h + k, da, m);
            k += m;
            fatto += m;
        }
        if (fatto == totale) pacchetto[0] |= ULTIMO;
        if (!manda_pacchetto(pacchetto, h + k)) return false;
        primo = false;
    }
    return true;
}

int telefono_manda(const char *base, const char *gettone, const uint8_t *busta, size_t lung, bool attendi, uint32_t attesa_ms,
                   uint8_t *risposta, size_t cap, int *letti)
{
    static uint8_t testa[8 + 255 + 255];
    static uint8_t ultimo_id = 0;
    *letti = 0;
    if (!telefono_pronto()) return TELEFONO_NON_PRONTO;
    const size_t lb = strlen(base), lg = strlen(gettone);
    if (lb > 255 || lg > 255) return TELEFONO_NON_PRONTO;
    const uint8_t id = ++ultimo_id;
    size_t n = 0;
    testa[n++] = 'S';
    testa[n++] = id;
    testa[n++] = attendi ? 1 : 0;
    for (int k = 0; k < 4; k++) testa[n++] = (uint8_t)(attesa_ms >> (8 * k));
    testa[n++] = (uint8_t)lb;
    memcpy(testa + n, base, lb);
    n += lb;
    testa[n++] = (uint8_t)lg;
    memcpy(testa + n, gettone, lg);
    n += lg;

    xSemaphoreTake(blocco, portMAX_DELAY);
    memset(&arrivo, 0, sizeof arrivo);
    arrivo.buf = risposta;
    arrivo.cap = cap;
    arrivo.id = id;
    xEventGroupClearBits(eventi, BIT_CONFERMA | BIT_RISPOSTA | BIT_PERSO);
    xSemaphoreGive(blocco);

    int esito;
    if (!manda_messaggio(testa, n, busta, lung)) {
        esito = TELEFONO_NON_CONSEGNATO;
    } else {
        EventBits_t b = xEventGroupWaitBits(eventi, BIT_CONFERMA | BIT_PERSO, pdFALSE, pdFALSE,
                                            pdMS_TO_TICKS(ATTESA_CONFERMA_MS + lung / 5));
        if (!(b & BIT_CONFERMA)) {
            esito = TELEFONO_NON_CONSEGNATO;
        } else {
            b = xEventGroupWaitBits(eventi, BIT_RISPOSTA | BIT_PERSO, pdFALSE, pdFALSE,
                                    pdMS_TO_TICKS(attesa_ms + MARGINE_RISPOSTA_MS + cap / 8));
            if (!(b & BIT_RISPOSTA)) esito = TELEFONO_PERSO;
            else if (arrivo.corpo < 0) { ESP_LOGW(TAG, "risposta piu' grande di %u byte", (unsigned)cap); esito = TELEFONO_ERRORE_DOPO; }
            else { *letti = arrivo.corpo; esito = arrivo.stato; }
        }
    }
    // Da qui un pacchetto in ritardo non scrive piu' nel buffer di chi ha chiamato.
    xSemaphoreTake(blocco, portMAX_DELAY);
    arrivo.buf = NULL;
    arrivo.cap = 0;
    arrivo.attivo = false;
    xSemaphoreGive(blocco);
    return esito;
}

// ---- collegamento e abbinamento ------------------------------------------------------------------

static int evento(struct ble_gap_event *ev, void *arg)
{
    struct ble_gap_conn_desc d;
    switch (ev->type) {
    case BLE_GAP_EVENT_CONNECT:
        if (ev->connect.status != 0) { avvia_annuncio(); break; }
        conn = ev->connect.conn_handle;
        sicuro = iscritto = false;
        stato = "collegato, abbinamento in corso";
        ble_gap_security_initiate(ev->connect.conn_handle);   // un telefono gia' abbinato riprende la cifratura subito
        // Niente ble_gap_set_data_len qui (tolto l'08/12/2026): chiesto al collegamento, insieme alla cifratura, il controllore
        // non rispondeva (HCI LE Set Data Length, BLE_HS_ETIMEOUT_HCI), NimBLE si azzerava e il telefono cadeva ogni 10 s.
        // I pacchetti lunghi li chiede il telefono, se li regge.
        break;
    case BLE_GAP_EVENT_DISCONNECT:
        conn = BLE_HS_CONN_HANDLE_NONE;
        sicuro = iscritto = false;
        stato = "in attesa del telefono";
        ESP_LOGI(TAG, "telefono scollegato (%d)", ev->disconnect.reason);
        xEventGroupSetBits(eventi, BIT_PERSO);
        avvia_annuncio();
        break;
    case BLE_GAP_EVENT_ADV_COMPLETE:
        avvia_annuncio();
        break;
    case BLE_GAP_EVENT_ENC_CHANGE:
        sicuro = ev->enc_change.status == 0 && ble_gap_conn_find(ev->enc_change.conn_handle, &d) == 0
                 && d.sec_state.encrypted;
        stato = sicuro ? "collegato" : "collegato, non abbinato";
        ESP_LOGI(TAG, "cifratura: esito %d, %s", ev->enc_change.status, sicuro ? "sicura" : "non valida");
        // A ogni ricollegamento riuscito niente avvisi: solo se la cifratura fallisce si dice cosa fare.
        if (!sicuro && avviso_cb) avviso_cb("Abbinamento non riuscito\nDimentica il Watcher nel Bluetooth del telefono e riprova");
        break;
    case BLE_GAP_EVENT_SUBSCRIBE:
        if (ev->subscribe.attr_handle == maniglia_uscita) iscritto = ev->subscribe.cur_notify;
        break;
    case BLE_GAP_EVENT_MTU:
        ESP_LOGI(TAG, "MTU %u", ev->mtu.value);
        break;
    case BLE_GAP_EVENT_REPEAT_PAIRING:
        // Il telefono ha perso l'abbinamento (app reinstallata): si dimentica il vecchio e si rifa' da solo.
        if (ble_gap_conn_find(ev->repeat_pairing.conn_handle, &d) == 0) ble_store_util_delete_peer(&d.peer_id_addr);
        return BLE_GAP_REPEAT_PAIRING_RETRY;
    default:
        break;
    }
    return 0;
}

// Annuncio lento (ogni 0,5-0,7 s) per consumare poco: il telefono lo cerca in sottofondo e si ricollega da solo.
static void avvia_annuncio(void)
{
    if (conn != BLE_HS_CONN_HANDLE_NONE) return;
    struct ble_hs_adv_fields f;
    memset(&f, 0, sizeof f);
    f.flags = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP;
    f.uuids128 = &uuid_servizio;
    f.num_uuids128 = 1;
    f.uuids128_is_complete = 1;
    int rc = ble_gap_adv_set_fields(&f);
    if (rc == 0) {
        struct ble_hs_adv_fields r;
        memset(&r, 0, sizeof r);
        r.name = (const uint8_t *)NOME;
        r.name_len = sizeof NOME - 1;
        r.name_is_complete = 1;
        rc = ble_gap_adv_rsp_set_fields(&r);
    }
    if (rc == 0) {
        struct ble_gap_adv_params a;
        memset(&a, 0, sizeof a);
        a.conn_mode = BLE_GAP_CONN_MODE_UND;
        a.disc_mode = BLE_GAP_DISC_MODE_GEN;
        a.itvl_min = 800;    // unita' da 0,625 ms: 500 ms
        a.itvl_max = 1120;   // 700 ms
        rc = ble_gap_adv_start(indirizzo_tipo, NULL, BLE_HS_FOREVER, &a, evento, NULL);
    }
    if (rc != 0 && rc != BLE_HS_EALREADY) ESP_LOGW(TAG, "annuncio non partito: %d", rc);
}

static void sincronizzato(void)
{
    ble_hs_util_ensure_addr(0);
    ble_hs_id_infer_auto(0, &indirizzo_tipo);
    stato = "in attesa del telefono";
    avvia_annuncio();
}

static void azzerato(int motivo) { ESP_LOGW(TAG, "Bluetooth azzerato: %d", motivo); }

static void compito_host(void *arg)
{
    nimble_port_run();
    nimble_port_freertos_deinit();
}

void telefono_avvia(void (*avviso)(const char *testo))
{
    char riga[80];
    avviso_cb = avviso;
    eventi = xEventGroupCreate();
    blocco = xSemaphoreCreateMutex();
    const size_t prima = heap_caps_get_free_size(MALLOC_CAP_INTERNAL);
    if (!eventi || !blocco || prima < INTERNA_PRIMA_MIN) {
        stato = "spento: poca memoria";
        snprintf(riga, sizeof riga, "non avviato, memoria interna %u", (unsigned)prima);
        ESP_LOGW(TAG, "%s", riga);
        telemetria_errore("telefono", riga);
        return;
    }
    const esp_err_t e = nimble_port_init();
    if (e != ESP_OK) {
        stato = "spento: errore";
        snprintf(riga, sizeof riga, "non avviato: %s, memoria interna %u", esp_err_to_name(e), (unsigned)prima);
        ESP_LOGW(TAG, "%s", riga);
        telemetria_errore("telefono", riga);
        return;
    }
    ble_hs_cfg.reset_cb = azzerato;
    ble_hs_cfg.sync_cb = sincronizzato;
    ble_hs_cfg.store_status_cb = ble_store_util_status_rr;
    // Abbinamento senza codice (LE Secure Connections, "Just Works"), fatto una volta e ricordato nella memoria NVS:
    // scelta del 12/12/2026: il telefono si sblocca con l'impronta e le buste restano cifrate con la chiave del Watcher.
    ble_hs_cfg.sm_io_cap = BLE_SM_IO_CAP_NO_IO;
    ble_hs_cfg.sm_bonding = 1;
    ble_hs_cfg.sm_mitm = 0;
    ble_hs_cfg.sm_sc = 1;
    ble_hs_cfg.sm_our_key_dist = BLE_SM_PAIR_KEY_DIST_ENC | BLE_SM_PAIR_KEY_DIST_ID;
    ble_hs_cfg.sm_their_key_dist = BLE_SM_PAIR_KEY_DIST_ENC | BLE_SM_PAIR_KEY_DIST_ID;
    ble_svc_gap_init();
    ble_svc_gatt_init();
    int rc = ble_gatts_count_cfg(servizi);
    if (rc == 0) rc = ble_gatts_add_svcs(servizi);
    if (rc == 0) rc = ble_svc_gap_device_name_set(NOME);
    if (rc != 0) {
        nimble_port_deinit();
        stato = "spento: errore";
        snprintf(riga, sizeof riga, "servizio non registrato: %d", rc);
        telemetria_errore("telefono", riga);
        return;
    }
    ble_store_config_init();
    const size_t controllore = heap_caps_get_free_size(MALLOC_CAP_INTERNAL);
    if (controllore < INTERNA_DOPO_MIN + INTERNA_COMPITO) {
        nimble_port_deinit();   // sicuro: il compito del Bluetooth non e' ancora partito
        stato = "spento: poca memoria";
        snprintf(riga, sizeof riga, "ritirato, memoria interna %u -> %u", (unsigned)prima, (unsigned)controllore);
        ESP_LOGW(TAG, "%s", riga);
        telemetria_errore("telefono", riga);
        return;
    }
    nimble_port_freertos_init(compito_host);
    const size_t dopo = heap_caps_get_free_size(MALLOC_CAP_INTERNAL);
    avviato = true;
    snprintf(riga, sizeof riga, "avviato, memoria interna %u -> %u -> %u", (unsigned)prima, (unsigned)controllore, (unsigned)dopo);
    ESP_LOGI(TAG, "%s", riga);
    telemetria_errore("telefono", riga);
}
