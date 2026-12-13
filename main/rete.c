#include "rete.h"
#include "memoria.h"
#include "aggiorna.h"
#include "telefono.h"
#include "telemetria.h"
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "freertos/semphr.h"
#include "esp_wifi.h"
#include "esp_netif.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_err.h"
#include "esp_http_client.h"
#include "esp_crt_bundle.h"
#include "esp_netif_sntp.h"
#include <time.h>
#include "mbedtls/gcm.h"
#include "esp_heap_caps.h"

static const char *TAG = "rete";

#define BIT_COLLEGATA BIT0
#define DIR_OROLOGIO 0x4F   // "dal dispositivo al PC": la stessa per l'orologio e il Watcher (pc/protocollo.mjs)
#define DIR_PC       0x50
#define MAX_BUSTA    4096
// Quanto aspetta la risposta del PC a una richiesta, in tempo vero (dal 26/11/2026 conta anche la durata delle richieste:
// prima contava solo le pause). Assoluto: e' il tempo che il PC ha per rispondere a una singola busta.
#define ATTESA_RISPOSTA_MS 25000
// Quanto uno scambio aspetta che la wifi si colleghi prima di arrendersi. Assoluto: una scansione (2-3 s) piu' un paio
// di prove di collegamento; oltre un minuto chi guarda il polso ha gia' rinunciato.
#define ATTESA_WIFI_MS     60000
// Pausa fra due ritiri della risposta. Con la connessione riusata un ritiro costa una frazione di secondo, e il PC risponde
// in poche decine di millisecondi: con i 500 ms fissi di prima la risposta arrivava quasi sempre al secondo ritiro, mezzo
// secondo dopo. Si ritira presto (primo secondo), poi meno spesso: una risposta che tarda e' un lavoro lungo del PC.
#define PASSO_PRIMO_MS     100
#define PASSO_MEDIO_MS     250
#define PASSO_RISPOSTA_MS  500
#define FINE_PRIMO_MS      1000
#define FINE_MEDIO_MS      5000

static EventGroupHandle_t eventi;
static SemaphoreHandle_t scambio;            // un messaggio per volta, come il PC
static rete_t reti[MAX_RETI];
static int n_reti = 0, rete_corrente = 0;
static volatile rete_fase_t fase = RETE_SPENTA;
static esp_netif_t *netif_sta = NULL;
static uint32_t ora_ms(void);                 // definita sotto, con le misure
static void chiudi_connessione(void);         // definita sotto, con la connessione al ponte
static rete_statistiche_t statistiche;        // dall'avvio (rete.h); scrive solo chi ha preso `scambio`, tranne ms_wifi (evento)

// Il motivo vero dell'ultimo "errore di rete" (26/11/2026): su una rete diversa dall'hotspot l'orologio diceva solo
// "Errore di rete" e non si capiva dove si fermava. Tre righe corte per lo schermo: fase (DNS, connessione, tempo
// scaduto, TLS, HTTP, risposta, busta, memoria) e codice; IP e DNS ricevuti dalla rete; ora e memoria interna libera.
// Mai il gettone ne' l'indirizzo del ponte. Si azzera a ogni scambio; lo legge ponte_esito_testo(PONTE_ERRORE).
static char motivo[128];

static void segna_motivo(const char *fase_rete, const char *dettaglio)
{
    char ip[32] = "-", dns[32] = "-", ora[16] = "--:--";   // larghi: niente avvisi di troncamento (-Werror)
    esp_netif_ip_info_t info;
    if (netif_sta && esp_netif_get_ip_info(netif_sta, &info) == ESP_OK) snprintf(ip, sizeof ip, IPSTR, IP2STR(&info.ip));
    esp_netif_dns_info_t d;
    if (netif_sta && esp_netif_get_dns_info(netif_sta, ESP_NETIF_DNS_MAIN, &d) == ESP_OK && d.ip.type == ESP_IPADDR_TYPE_V4) {
        snprintf(dns, sizeof dns, IPSTR, IP2STR(&d.ip.u_addr.ip4));
    }
    time_t adesso = time(NULL);
    struct tm t;
    localtime_r(&adesso, &t);
    if (t.tm_year + 1900 >= 2025) snprintf(ora, sizeof ora, "%02d:%02d", t.tm_hour, t.tm_min);
    snprintf(motivo, sizeof motivo, "Rete, %s: %s\nIP %s DNS %s\nora %s, memoria %uk", fase_rete, dettaglio, ip, dns, ora,
             (unsigned)(heap_caps_get_free_size(MALLOC_CAP_INTERNAL) / 1024));
    ESP_LOGW(TAG, "%s", motivo);
}

// Dopo una chiamata fallita sotto l'HTTP: errno della presa e codice dell'apertura. `fase_rete` la impone (invio, risposta).
// Watcher, ESP-IDF v5.2.1: esp_http_client_get_and_clear_last_tls_error (usata dall'orologio su v5.5.5) in v5.2.1 non c'e'
// (esp_http_client.h del tag v5.2.1, letto il 29/11/2026; compare dalla v5.3.4). Quindi niente codice mbedtls ne' difetti
// del certificato: la fase e' "connessione" quando l'apertura fallisce, e il nome del codice ESP dice il resto
// (ESP_ERR_HTTP_CONNECT, ESP_ERR_HTTP_EAGAIN...). Se serve di piu': l'evento HTTP_EVENT_ERROR con esp_tls_get_and_clear_last_error.
static void segna_trasporto(esp_http_client_handle_t cl, const char *fase_rete, esp_err_t aperta)
{
    int sock_errno = esp_http_client_get_errno(cl);
    const char *nome = aperta != ESP_OK ? esp_err_to_name(aperta) : "nessun codice";
    if (!fase_rete) fase_rete = strstr(nome, "TIMEOUT") || strstr(nome, "EAGAIN") ? "tempo scaduto" : "connessione";
    // Nomi piu' corti per lo schermo: ESP_ERR_HTTP_CONNECT -> HTTP_CONNECT.
    if (strncmp(nome, "ESP_ERR_ESP_", 12) == 0) nome += 12;
    else if (strncmp(nome, "ESP_ERR_", 8) == 0) nome += 8;
    char dettaglio[80];
    int n = snprintf(dettaglio, sizeof dettaglio, "%s", nome);
    if (sock_errno > 0 && n > 0 && n < (int)sizeof dettaglio) snprintf(dettaglio + n, sizeof dettaglio - n, " errno %d", sock_errno);
    segna_motivo(fase_rete, dettaglio);
}

// DNS di ripiego (26/11/2026): con l'hotspot del telefono l'orologio funzionava, sulla wifi di casa no; il DNS lo dava solo
// il modem. Il principale resta quello del DHCP; se la rete non ne ha dato un secondo, il secondo e' 1.1.1.1 (Cloudflare,
// lo stesso fornitore del ponte: scelta da confermare). lwIP passa al secondo solo quando il primo non risponde.
// API di esp_netif v5.2.1 (esp_netif.h): il secondo (BACKUP) puo' darlo anche il DHCP, quindi si guarda prima.
static void dns_di_ripiego(void)
{
    if (!netif_sta) return;
    esp_netif_dns_info_t d = { 0 };
    if (esp_netif_get_dns_info(netif_sta, ESP_NETIF_DNS_BACKUP, &d) == ESP_OK && d.ip.type == ESP_IPADDR_TYPE_V4
        && d.ip.u_addr.ip4.addr != 0) return;   // il DHCP ne ha dato due: restano quelli
    // ESP_IP4ADDR_INIT di v5.2.1 finisce con un punto e virgola (esp_netif_ip_addr.h, riga 82): dentro un inizializzatore
    // non compila. Si scrive a mano lo stesso valore.
    esp_netif_dns_info_t ripiego = { 0 };
    ripiego.ip.type = ESP_IPADDR_TYPE_V4;
    ripiego.ip.u_addr.ip4.addr = ESP_IP4TOADDR(1, 1, 1, 1);
    esp_err_t e = esp_netif_set_dns_info(netif_sta, ESP_NETIF_DNS_BACKUP, &ripiego);
    if (e != ESP_OK) ESP_LOGW(TAG, "DNS di ripiego non impostato: %s", esp_err_to_name(e));
}

// Schermata Wifi dell'orologio (27/11/2026, wifi_schermo.c). Con la schermata aperta il giro di collegamento e' fermo
// (pausa): mentre esp_wifi_connect prova una rete salvata che non c'e', la scansione fallisce. Dopo "Salva" si prova
// per prima la rete nuova (rete_ricarica_prima) e il suo esito resta in esito_nuova: -1 in corso, 0 collegata,
// altrimenti il motivo del rifiuto (wifi_err_reason_t). Le scrive il gestore degli eventi, le legge la schermata.
static volatile bool pausa = false;
static volatile bool scollega_e_prova = false;   // collegata a un'altra rete: si stacca, poi si prova la nuova
static volatile bool provando_nuova = false;
static volatile int esito_nuova = -1;
static volatile bool scansione_finita = false, scansione_ok = false;

static void prova_rete(int i)
{
    wifi_config_t wc = { 0 };
    strncpy((char *)wc.sta.ssid, reti[i].ssid, sizeof wc.sta.ssid - 1);
    strncpy((char *)wc.sta.password, reti[i].password, sizeof wc.sta.password - 1);
    // WPA3 (28/11/2026): gli hotspot dei telefoni Android recenti possono offrire solo WPA3 (SAE). Con l'impostazione di
    // partenza (non specificata) la stazione usa un solo metodo per derivare la chiave; con BOTH accetta anche gli AP che
    // chiedono hash-to-element. Campo sae_pwe_h2e di wifi_sta_config_t (esp_wifi_types.h di ESP-IDF v5.2.1, riga 304).
    wc.sta.sae_pwe_h2e = WPA3_SAE_PWE_BOTH;   // CONFIG_ESP_WIFI_ENABLE_SAE_H2E e WPA3_SAE sono accesi di partenza (Kconfig di esp_wifi)
    esp_wifi_set_config(WIFI_IF_STA, &wc);
    memset(&wc, 0, sizeof wc);   // la password non resta nella pila
    fase = RETE_IN_COLLEGAMENTO;
    esp_wifi_connect();
}

// ---- scelta della rete (27/11/2026) ------------------------------------------------------------------
// Prima le reti salvate si provavano alla cieca, in ordine fisso: con la rete buona in fondo all'elenco la wifi arrivava
// a 27 e a 74 secondi dall'avvio, e lo sblocco scriveva "Nessuna rete wifi" con il segnale buono. Ora, all'avvio e ogni
// volta che il collegamento cade o un giro di prove finisce, si fa una scansione e si provano solo le reti salvate in
// vista: per prima l'ultima che ha funzionato (memoria permanente, memoria.c), poi le altre dalla piu' forte. Se nessuna
// salvata e' in vista (o la scansione non parte) si fa un giro alla cieca come prima, cosi' una rete nascosta si collega
// lo stesso, e poi si scandisce di nuovo. Con la schermata Wifi aperta (pausa) la scelta e' ferma.
#define SCANSIONE_LETTE 32       // reti lette dal driver a ogni scansione, le piu' forti (assoluto: memoria)
// Sotto questa forza l'ultima rete buona non ha la precedenza su una piu' forte. Assoluto, in dBm: attorno a -80 un
// ESP32 si collega ancora ma perde spesso il collegamento (cautela nostra, da ritarare con la telemetria).
#define SEGNALE_DEBOLE_DBM (-80)
#define RIFIUTI_DISTINTI 4
static uint8_t ordine[MAX_RETI];                 // indici in `reti`, nell'ordine in cui si provano in questo giro
static int n_ordine = 0, i_ordine = 0;
static volatile bool scelta_in_corso = false;    // la scansione in corso e' la nostra, non della schermata
static volatile uint32_t scarta_fino = 0;        // fino a questo istante una fine scansione e' quella fermata da noi
static volatile int viste_salvate = -1;          // reti salvate viste dall'ultima scansione; -1 = nessuna scansione riuscita
static char ultima_buona[33];
// I rifiuti dall'ultimo collegamento, per codice (wifi_err_reason_t): vanno al PC quando la wifi arriva (telemetria).
static volatile int ultimo_rifiuto = 0;
static struct { uint8_t codice, volte; } rifiuti[RIFIUTI_DISTINTI];
static uint32_t rifiuti_totali = 0;
// Ultimo esito per rete salvata (28/11/2026, rete_salvate): -1 mai provata, 0 collegata, altrimenti il motivo. Indici di
// `reti`; li scrive il gestore degli eventi, li legge la schermata Wifi (interi: una lettura a meta' non esiste).
static volatile int esito_rete[MAX_RETI];
// Ricerca che si dirada (02/12/2026, come l'orologio). Prima, con nessuna rete salvata in vista (hotspot spento), si scandiva
// e si provava di nuovo SUBITO, per sempre: radio sempre accesa, il consumo piu' alto che ci sia. Ora dopo un giro a vuoto si
// aspetta ATTESE_VUOTO_S[giri] secondi (l'ultima resta), e il giro alla cieca (per le reti nascoste) si fa solo un giro su
// GIRO_CIECO_OGNI. Si riparte da zero a ogni collegamento, a ogni risveglio (rete_sveglia) e quando cambiano le reti. L'attesa
// la fa scadere rete_cura(), chiamata da main.c (veglia, ogni 200 ms). Attese brevi: in Risparmio la wifi e' accesa solo a
// schermo acceso, cioe' quando qualcuno guarda e aspetta; a schermo spento e' spenta (rete_dormi). Assoluti e cautela nostra.
static const uint8_t ATTESE_VUOTO_S[] = { 1, 2, 3, 5 };
#define GIRO_CIECO_OGNI 4
static volatile int giri_a_vuoto = 0;
static volatile uint32_t scelta_dopo_ms = 0;     // 0 = nessuna scansione in attesa
static void avvia_scelta(void);
// Wifi spenta (02/12/2026, rete_dormi e rete_sveglia): vero da quando main.c la spegne a quando un messaggio, lo schermo che si
// accende (rotella, tocco) o la rotella premuta per registrare la riaccendono. `interruttore` mette in fila spegnimento e
// accensione, che possono arrivare da compiti diversi.
static volatile bool dorme = false;
// Wifi accesa o spenta dalle Impostazioni (08/12/2026, memoria_wifi_accesa; di partenza spenta). Spenta la radio non parte
// (rete_avvia) e non riparte (rete_sveglia), salvo `forzata` (aggiornamento in corso, main.c), la schermata Wifi aperta
// (`pausa`) o un programma appena arrivato che aspetta di dichiararsi buono (in_prova): quella conferma passa dal PC, e col
// Bluetooth che parte solo dopo servirebbe la wifi comunque.
static volatile bool attiva = false;
static volatile bool forzata = false;
// aggiorna_in_prova legge la flash: finche' e' vera si richiede, appena e' falsa non si richiede piu' (la conferma e' irreversibile).
static bool in_prova(void)
{
    static bool ancora = true;
    if (ancora) ancora = aggiorna_in_prova();
    return ancora;
}
// Un Watcher non ancora abbinato tiene la wifi: l'abbinamento passa dal PC, e senza abbinamento il telefono non serve.
// `pausa` e' dichiarata sopra (schermata Wifi).
// Bloccato (13/12/2026): la frase di sblocco passa dal PC e le Impostazioni (dove si accende la wifi) si vedono solo da
// sbloccato, quindi da bloccato la wifi serve sempre. Vero all'avvio (il Watcher parte bloccato), main.c lo spegne allo sblocco.
static volatile bool per_sblocco = true;
static bool consentita(void) { return attiva || forzata || pausa || per_sblocco || in_prova() || !memoria_abbinato(); }
static SemaphoreHandle_t interruttore = NULL;
static volatile uint32_t ultimo_scambio_ms = 0;  // fine dell'ultimo scambio col ponte
// Collegamento diretto (02/12/2026, come l'orologio): all'accensione e a ogni
// risveglio la prima prova e' l'ultima rete che ha funzionato, subito, senza la scansione di tutti i canali prima (2-3 s
// risparmiati). Se non va, si scandisce e si sceglie come prima.
static volatile bool diretta = true;
static volatile int in_attesa = 0;               // scambi che aspettano il collegamento (ponte_manda)

// Rilegge le reti salvate tenendo, per nome, l'esito di quelle che restano.
static void rileggi_reti(void)
{
    char nomi[MAX_RETI][33];
    int esiti[MAX_RETI];
    const int prima = n_reti;
    for (int i = 0; i < prima; i++) { memcpy(nomi[i], reti[i].ssid, sizeof nomi[i]); esiti[i] = esito_rete[i]; }
    n_reti = memoria_reti(reti);
    for (int j = 0; j < MAX_RETI; j++) {
        int e = -1;
        for (int i = 0; i < prima && j < n_reti; i++) if (strcmp(nomi[i], reti[j].ssid) == 0) e = esiti[i];
        esito_rete[j] = e;
    }
}

static void segna_rifiuto(int perche)
{
    ultimo_rifiuto = perche;
    rifiuti_totali++;
    int libero = -1;
    for (int i = 0; i < RIFIUTI_DISTINTI; i++) {
        if (rifiuti[i].volte && rifiuti[i].codice == (uint8_t)perche) { if (rifiuti[i].volte < 255) rifiuti[i].volte++; return; }
        if (!rifiuti[i].volte && libero < 0) libero = i;
    }
    if (libero >= 0) { rifiuti[libero].codice = (uint8_t)perche; rifiuti[libero].volte = 1; }
}

// Alla telemetria (evento errore, origine "wifi"): quanti rifiuti prima di collegarsi e con quali codici. Mai il nome della rete.
static void racconta_rifiuti(void)
{
    if (rifiuti_totali == 0) return;
    static char t[128];   // un chiamante per volta: con `scambio` preso
    int n = snprintf(t, sizeof t, "collegata a %lu ms dopo %lu rifiuti, codici", (unsigned long)ora_ms(), (unsigned long)rifiuti_totali);
    for (int i = 0; i < RIFIUTI_DISTINTI; i++) {
        if (rifiuti[i].volte && n > 0 && n < (int)sizeof t) n += snprintf(t + n, sizeof t - n, " %ux%u", (unsigned)rifiuti[i].codice, (unsigned)rifiuti[i].volte);
    }
    if (n > 0 && n < (int)sizeof t) snprintf(t + n, sizeof t - n, ", salvate in vista %d di %d", viste_salvate, n_reti);
    telemetria_errore("wifi", t);
    memset(rifiuti, 0, sizeof rifiuti);
    rifiuti_totali = 0;
}

// Dopo un collegamento riuscito: ricorda la rete (la memoria permanente si scrive solo se cambia) e manda i rifiuti al
// PC. Il gestore degli eventi alza solo `collegata_da_registrare`: scrivere la memoria e comporre il testo li' dentro
// peserebbe sulla pila del compito degli eventi (2304 byte di default). Lo fa ponte_manda, con `scambio` preso.
static volatile bool collegata_da_registrare = false;
static void registra_collegamento(void)
{
    if (n_reti > 0 && strcmp(ultima_buona, reti[rete_corrente].ssid) != 0) {
        strncpy(ultima_buona, reti[rete_corrente].ssid, sizeof ultima_buona - 1);
        ultima_buona[sizeof ultima_buona - 1] = 0;
        memoria_imposta_ultima_rete(ultima_buona);
    }
    racconta_rifiuti();
}

// Un giro finito senza collegamento: si conta e la prossima scansione aspetta (ATTESE_VUOTO_S). La fa partire rete_cura().
static void aspetta_e_scegli(void)
{
    const int g = giri_a_vuoto < 1000 ? giri_a_vuoto + 1 : giri_a_vuoto;
    giri_a_vuoto = g;
    const int n = (int)(sizeof ATTESE_VUOTO_S / sizeof ATTESE_VUOTO_S[0]);
    const uint32_t ms = (uint32_t)ATTESE_VUOTO_S[g - 1 < n ? g - 1 : n - 1] * 1000u;
    fase = RETE_IN_COLLEGAMENTO;
    scelta_dopo_ms = (ora_ms() + ms) | 1;   // mai 0, che vuol dire "nessuna attesa"
    ESP_LOGI(TAG, "giro %d senza collegamento: prossima scansione fra %u s", g, (unsigned)(ms / 1000));
}

// La prova diretta dell'ultima rete buona (vedi `diretta`); false se non c'e' da fare (gia' fatta, o nessuna rete buona salvata).
static bool prova_diretta(void)
{
    if (!diretta) return false;
    diretta = false;
    if (!ultima_buona[0]) return false;
    for (int j = 0; j < n_reti; j++) {
        if (strcmp(reti[j].ssid, ultima_buona) != 0) continue;
        scelta_dopo_ms = 0;
        n_ordine = 0;   // al rifiuto si va alla scansione (evento, ramo n_ordine == 0)
        i_ordine = 0;
        rete_corrente = j;
        ESP_LOGI(TAG, "provo subito l'ultima rete buona, %s", reti[j].ssid);
        prova_rete(j);
        return true;
    }
    return false;
}

// Fa partire la scansione che sceglie la rete. Se il driver non la fa partire, la prossima salvata a giro, come prima.
static void avvia_scelta(void)
{
    scelta_dopo_ms = 0;
    if (n_reti == 0) { fase = RETE_NESSUNA_SALVATA; return; }
    fase = RETE_IN_COLLEGAMENTO;
    n_ordine = 0;
    i_ordine = 0;
    scelta_in_corso = true;
    esp_err_t e = esp_wifi_scan_start(NULL, false);   // tutti i canali, senza aspettare: arriva WIFI_EVENT_SCAN_DONE
    if (e == ESP_OK) return;
    scelta_in_corso = false;
    ESP_LOGW(TAG, "scansione di scelta non partita: %s", esp_err_to_name(e));
    rete_corrente = (rete_corrente + 1) % n_reti;
    prova_rete(rete_corrente);
}

// A scansione finita: mette in `ordine` le reti salvate in vista e prova la prima.
static void scegli_e_prova(bool ok)
{
    int8_t forza[MAX_RETI] = { 0 };
    bool vista[MAX_RETI] = { false };
    uint16_t n = 0;
    wifi_ap_record_t *ap = NULL;
    if (ok) esp_wifi_scan_get_ap_num(&n);
    if (n > SCANSIONE_LETTE) n = SCANSIONE_LETTE;
    if (n > 0) {
        ap = heap_caps_calloc(n, sizeof *ap, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (!ap) ap = calloc(n, sizeof *ap);
    }
    if (ap && esp_wifi_scan_get_ap_records(&n, ap) == ESP_OK) {
        for (int i = 0; i < n; i++) {
            char nome[33];
            memcpy(nome, ap[i].ssid, 32);
            nome[32] = 0;
            for (int j = 0; j < n_reti; j++) {
                if (strcmp(reti[j].ssid, nome) != 0 || (vista[j] && ap[i].rssi <= forza[j])) continue;
                vista[j] = true;
                forza[j] = ap[i].rssi;
            }
        }
    }
    free(ap);
    esp_wifi_clear_ap_list();   // libera la lista del driver anche quando non e' stata letta
    if (n_reti == 0) { fase = RETE_NESSUNA_SALVATA; return; }

    n_ordine = 0;
    i_ordine = 0;
    for (int j = 0; j < n_reti; j++) {
        if (!vista[j]) continue;
        const bool buona_j = strcmp(reti[j].ssid, ultima_buona) == 0 && forza[j] >= SEGNALE_DEBOLE_DBM;
        int k = n_ordine++;
        ordine[k] = (uint8_t)j;
        while (k > 0) {   // risale: prima l'ultima buona, poi dalla piu' forte
            const int p = ordine[k - 1];
            const bool buona_p = strcmp(reti[p].ssid, ultima_buona) == 0 && forza[p] >= SEGNALE_DEBOLE_DBM;
            if (buona_p || (!buona_j && forza[j] <= forza[p])) break;
            ordine[k] = (uint8_t)p;
            ordine[--k] = (uint8_t)j;
        }
    }
    viste_salvate = ok ? n_ordine : -1;
    if (ok) for (int j = 0; j < n_reti; j++) if (!vista[j]) esito_rete[j] = WIFI_REASON_NO_AP_FOUND;
    if (n_ordine == 0) {   // nessuna salvata in vista: un giro alla cieca, dall'ultima buona, ma solo ogni GIRO_CIECO_OGNI giri
        if (giri_a_vuoto % GIRO_CIECO_OGNI != 0) { aspetta_e_scegli(); return; }
        int primo = 0;
        for (int j = 0; j < n_reti; j++) if (strcmp(reti[j].ssid, ultima_buona) == 0) primo = j;
        for (int j = 0; j < n_reti; j++) ordine[n_ordine++] = (uint8_t)((primo + j) % n_reti);
    }
    rete_corrente = ordine[0];
    ESP_LOGI(TAG, "scelta: %d salvate in vista su %d, provo %s", viste_salvate, n_reti, reti[rete_corrente].ssid);
    prova_rete(rete_corrente);
}

static void evento(void *arg, esp_event_base_t base, int32_t id, void *dati)
{
    (void)arg;
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_START) {
        if (n_reti > 0 && !pausa && !dorme && !prova_diretta()) avvia_scelta();
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        xEventGroupClearBits(eventi, BIT_COLLEGATA);
        if (dorme) { fase = RETE_SPENTA; return; }   // l'abbiamo spenta noi (rete_dormi): niente nuovi giri
        if (scollega_e_prova) { scollega_e_prova = false; n_ordine = 0; prova_rete(rete_corrente); return; }
        const bool era_collegata = fase == RETE_COLLEGATA;
        int perche = dati ? ((wifi_event_sta_disconnected_t *)dati)->reason : 0;
        // Il motivo del rifiuto va nel registro (Console di esptool-js) e, contato per codice, al PC: 15 = stretta di
        // mano scaduta (di solito password sbagliata), 2 = autenticazione scaduta, 200 = rete persa, 201 = rete non
        // trovata, 210 = protezione non compatibile (wifi_err_reason_t, esp_wifi_types.h di ESP-IDF v5.2.1).
        if (dati) ESP_LOGW(TAG, "wifi rifiutato da %s, motivo %d", reti[rete_corrente].ssid, perche);
        // Motivo 8 (WIFI_REASON_ASSOC_LEAVE): siamo noi che ci stacchiamo (rete_pausa, rete_ricarica), non un rifiuto.
        const bool nostro = perche == WIFI_REASON_ASSOC_LEAVE;
        if (provando_nuova && !nostro) { provando_nuova = false; esito_nuova = perche > 0 ? perche : 1; }
        if (n_reti == 0) { fase = RETE_NESSUNA_SALVATA; return; }
        if (dati && !nostro && rete_corrente < n_reti) esito_rete[rete_corrente] = perche > 0 ? perche : 1;
        if (pausa) { fase = RETE_IN_COLLEGAMENTO; return; }   // si riprende all'uscita dalla schermata
        if (scelta_in_corso) return;                           // la scansione di scelta e' gia' partita: decide lei
        segna_rifiuto(perche);
        // Un collegamento caduto, o il giro finito: si guarda di nuovo cosa c'e' in vista. Altrimenti la prossima del giro.
        // Un giro finito senza collegamento aspetta prima di scandire di nuovo (aspetta_e_scegli); un collegamento caduto no.
        if (!era_collegata && i_ordine + 1 < n_ordine) {
            rete_corrente = ordine[++i_ordine];
            prova_rete(rete_corrente);
        } else if (!era_collegata && n_ordine == 0) {
            avvia_scelta();   // era una prova fuori dal giro (diretta, o dopo nuove reti): si scandisce subito
        } else if (!era_collegata) {
            aspetta_e_scegli();
        } else {
            avvia_scelta();
        }
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_SCAN_DONE) {
        const bool ok = dati && ((wifi_event_sta_scan_done_t *)dati)->status == 0;
        const uint32_t fino = scarta_fino;
        scarta_fino = 0;
        if (dorme) { scelta_in_corso = false; esp_wifi_clear_ap_list(); return; }   // fermata dallo spegnimento (rete_dormi)
        if (fino && (int32_t)(ora_ms() - fino) < 0) { esp_wifi_clear_ap_list(); return; }   // la nostra, fermata da rete_pausa
        if (scelta_in_corso) {
            scelta_in_corso = false;
            if (pausa || fase == RETE_COLLEGATA) { esp_wifi_clear_ap_list(); return; }
            scegli_e_prova(ok);
            return;
        }
        scansione_ok = ok;
        scansione_finita = true;
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        dns_di_ripiego();   // prima di dichiararsi collegata: il primo scambio ha gia' il secondo DNS
        if (statistiche.ms_wifi == 0) statistiche.ms_wifi = ora_ms();
        fase = RETE_COLLEGATA;
        giri_a_vuoto = 0;
        scelta_dopo_ms = 0;
        if (provando_nuova) { provando_nuova = false; esito_nuova = 0; }
        if (rete_corrente < n_reti) esito_rete[rete_corrente] = 0;
        ESP_LOGI(TAG, "collegato a %s", reti[rete_corrente].ssid);
        collegata_da_registrare = true;   // memoria permanente e telemetria: al primo scambio, non qui (pila piccola)
        xEventGroupSetBits(eventi, BIT_COLLEGATA);
    }
    (void)dati;
}

void rete_avvia(void)
{
    eventi = xEventGroupCreate();
    scambio = xSemaphoreCreateMutex();
    interruttore = xSemaphoreCreateMutex();
    ESP_ERROR_CHECK(esp_netif_init());
    // Ora dal wifi (25/11/2026): SNTP di ESP-IDF, si sincronizza da solo quando c'e' rete. Fuso di Roma con l'ora legale
    // (regola POSIX: ultima domenica di marzo e di ottobre).
    setenv("TZ", "CET-1CEST,M3.5.0,M10.5.0/3", 1);
    tzset();
    esp_sntp_config_t sntp = ESP_NETIF_SNTP_DEFAULT_CONFIG("pool.ntp.org");
    esp_netif_sntp_init(&sntp);
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    netif_sta = esp_netif_create_default_wifi_sta();
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &evento, NULL, NULL));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(IP_EVENT, IP_EVENT_STA_GOT_IP, &evento, NULL, NULL));
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));   // le reti stanno solo nel nostro spazio NVS
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    for (int j = 0; j < MAX_RETI; j++) esito_rete[j] = -1;
    n_reti = memoria_reti(reti);
    if (!memoria_ultima_rete(ultima_buona, sizeof ultima_buona)) ultima_buona[0] = 0;
    attiva = memoria_wifi_accesa();
    if (!consentita()) {
        // Wifi spenta (08/12/2026): driver pronto ma radio ferma; il Bluetooth non ne dipende (esp_wifi_init, netif e ciclo degli
        // eventi restano come prima) e rete_sveglia la accende solo se serve. Come dopo rete_dormi.
        dorme = true;
        fase = RETE_SPENTA;
        ESP_LOGI(TAG, "wifi spenta dalle Impostazioni: radio ferma");
        return;
    }
    fase = n_reti ? RETE_IN_COLLEGAMENTO : RETE_NESSUNA_SALVATA;
    ESP_ERROR_CHECK(esp_wifi_start());
}

// Wifi accesa o spenta dalle Impostazioni (main.c). Accendere avvia la radio subito; spegnere la ferma al giro dopo del ritocco
// (rete_dormi, appena nessuno scambio e' in corso), cosi' non si taglia uno scambio a meta'.
bool rete_attiva(void) { return attiva; }
void rete_imposta_attiva(bool si)
{
    attiva = si;
    memoria_imposta_wifi_accesa(si);
    if (si) rete_sveglia();
}
// Per la durata di un aggiornamento (main.c, aggiorna_da): la wifi parte anche se spenta dalle Impostazioni e non si ferma da
// sola finche' non si rilascia. Chi la chiede con true deve richiamarla con false anche quando l'aggiornamento fallisce.
void rete_per_sblocco(bool si)
{
    per_sblocco = si;
    if (si) rete_sveglia();
}
bool rete_consentita(void) { return consentita(); }
bool rete_forza(bool si)
{
    forzata = si;
    return si ? rete_sveglia() : true;
}

// ---- wifi spenta a schermo spento (02/12/2026) ------------------------------------------------------
// Come l'orologio (richiesta del 02/12/2026): in Risparmio, a schermo spento, il Watcher si comporta quasi da spento e guarda se
// ci sono novita' solo quando lo schermo si riaccende o si manda un messaggio a voce. La wifi collegata, anche col suo risparmio
// (WIFI_PS_MIN_MODEM), riceve i beacon dell'hotspot di continuo; spenta (esp_wifi_stop) la radio non consuma. Chi decide
// quando e' main.c (veglia).
// QUIETE_MS: dopo uno scambio col ponte la wifi resta accesa ancora un po', perche' spesso ne segue un altro (punto, visto,
// richieste). 3 s come l'orologio: wifi legata allo schermo, resta accesa solo per una risposta a voce che si sta aspettando.
// Assoluto e cautela nostra.
#define QUIETE_MS 3000

bool rete_dormi(void)
{
    if (dorme) return true;
    if (forzata) return false;   // aggiornamento in corso con la wifi spenta dalle Impostazioni
    if (!interruttore || pausa || provando_nuova || in_attesa > 0) return false;   // schermata Wifi, rete nuova in prova, scambio che aspetta
    if (ultimo_scambio_ms && (uint32_t)(ora_ms() - ultimo_scambio_ms) < QUIETE_MS) return false;
    if (xSemaphoreTake(scambio, 0) != pdTRUE) return false;                  // uno scambio in corso
    xSemaphoreTake(interruttore, portMAX_DELAY);
    // Arrivato intanto: uno scambio che aspetta, la schermata Wifi, o un risveglio appena fatto (rete_sveglia segna l'ora).
    if (in_attesa > 0 || pausa || (ultimo_scambio_ms && (uint32_t)(ora_ms() - ultimo_scambio_ms) < QUIETE_MS)) {
        xSemaphoreGive(interruttore);
        xSemaphoreGive(scambio);
        return false;
    }
    chiudi_connessione();
    dorme = true;   // prima dello stop: gli eventi di disconnessione e di fine scansione che seguono non fanno nuovi giri
    scelta_dopo_ms = 0;
    scelta_in_corso = false;
    xEventGroupClearBits(eventi, BIT_COLLEGATA);
    const esp_err_t e = esp_wifi_stop();
    fase = RETE_SPENTA;
    xSemaphoreGive(interruttore);
    xSemaphoreGive(scambio);
    if (e != ESP_OK) ESP_LOGW(TAG, "wifi non spenta: %s", esp_err_to_name(e));
    else ESP_LOGI(TAG, "wifi spenta (schermo spento, Risparmio)");
    return e == ESP_OK;
}

bool rete_sveglia(void)
{
    // Sempre col mutex, anche quando non dorme: chi passa di qui (ponte_manda) poi deve trovare la wifi accesa, e rete_dormi
    // ricontrolla `in_attesa` sotto lo stesso mutex.
    if (!interruttore) return true;
    if (!consentita()) return false;   // spenta dalle Impostazioni (08/12/2026): niente da riaccendere, e nessuno la aspetta
    xSemaphoreTake(interruttore, portMAX_DELAY);
    bool ok = true;
    if (dorme) {
        giri_a_vuoto = 0;
        diretta = true;  // al risveglio, prima l'ultima rete buona
        fase = n_reti ? RETE_IN_COLLEGAMENTO : RETE_NESSUNA_SALVATA;
        dorme = false;   // prima dello start: l'evento di partenza fa partire la scelta della rete
        const esp_err_t e = esp_wifi_start();
        if (e != ESP_OK) {   // di solito memoria interna: si riprova alla prossima chiamata (veglia ogni 200 ms, ponte_manda)
            static uint32_t avvisato_ms = 0;
            dorme = true;
            fase = RETE_SPENTA;
            ok = false;
            if (!avvisato_ms || (uint32_t)(ora_ms() - avvisato_ms) > 10000) {   // una riga ogni 10 s, non a ogni tentativo
                avvisato_ms = ora_ms() | 1;
                ESP_LOGW(TAG, "wifi non riaccesa: %s", esp_err_to_name(e));
            }
        } else {
            ultimo_scambio_ms = ora_ms() | 1;   // appena riaccesa non si rispegne per QUIETE_MS (rete_dormi)
            ESP_LOGI(TAG, "wifi riaccesa");
        }
    }
    xSemaphoreGive(interruttore);
    return ok;
}

bool rete_dorme(void) { return dorme; }

// Fa partire la scansione in attesa, una volta sola anche se la chiedono due compiti insieme (rete_cura e ponte_manda).
static void scelta_in_attesa(bool subito)
{
    uint32_t dopo = scelta_dopo_ms;
    if (!dopo || dorme || pausa || fase == RETE_COLLEGATA || (!subito && (int32_t)(ora_ms() - dopo) < 0)) return;
    if (!__atomic_compare_exchange_n(&scelta_dopo_ms, &dopo, 0u, false, __ATOMIC_SEQ_CST, __ATOMIC_SEQ_CST)) return;
    if (subito) giri_a_vuoto = 0;
    avvia_scelta();
}

void rete_cura(void) { scelta_in_attesa(false); }

void rete_ricarica(void)
{
    rileggi_reti();
    giri_a_vuoto = 0;
    scelta_dopo_ms = 0;
    if (dorme) { rete_sveglia(); return; }   // spenta: la riaccensione sceglie gia' fra le reti appena rilette
    rete_corrente = 0;
    n_ordine = 0;            // l'ordine di prima non vale piu': dopo questa prova si scandisce di nuovo
    esp_wifi_disconnect();   // l'evento di disconnessione fa ripartire il giro con le reti nuove
    if (n_reti == 0) fase = RETE_NESSUNA_SALVATA;
    else prova_rete(0);
}

// ---- schermata Wifi (wifi_schermo.c) ----------------------------------------------------------------

void rete_pausa(bool si)
{
    if (si) {
        provando_nuova = false;
        scollega_e_prova = false;
        pausa = true;     // prima della sveglia: con la wifi spenta dalle Impostazioni `pausa` la rende consentita (08/12/2026)
        rete_sveglia();   // la schermata scandisce: la wifi deve essere accesa (02/12/2026)
        scelta_dopo_ms = 0;
        if (scelta_in_corso) {   // la nostra scansione si ferma: la sua fine (entro un secondo) non e' della schermata
            scelta_in_corso = false;
            scarta_fino = ora_ms() + 1000;
            esp_wifi_scan_stop();
        }
        if (fase != RETE_COLLEGATA) esp_wifi_disconnect();   // ferma il collegamento in corso; collegata, la scansione va
        return;
    }
    if (!pausa) return;   // dopo "Salva" il giro e' gia' ripartito
    pausa = false;
    giri_a_vuoto = 0;
    if (!dorme && fase != RETE_COLLEGATA && n_reti > 0) avvia_scelta();
}

void rete_ricarica_prima(const char *ssid)
{
    rileggi_reti();
    rete_corrente = 0;
    for (int i = 0; i < n_reti; i++) if (strcmp(reti[i].ssid, ssid) == 0) rete_corrente = i;
    giri_a_vuoto = 0;   // la rete nuova non eredita le attese della ricerca di prima
    scelta_dopo_ms = 0;
    n_ordine = 0;   // se la nuova non va, si scandisce e si sceglie fra le salvate
    esito_nuova = -1;
    provando_nuova = n_reti > 0;
    pausa = false;
    if (n_reti == 0) { fase = RETE_NESSUNA_SALVATA; return; }
    if (fase == RETE_COLLEGATA) {
        scollega_e_prova = true;   // l'evento di disconnessione prova la nuova
        if (esp_wifi_disconnect() == ESP_OK) return;
        scollega_e_prova = false;
    }
    prova_rete(rete_corrente);
}

int rete_esito_nuova(void) { return esito_nuova; }

int rete_salvate(rete_salvata_t *fuori, int max)
{
    int k = 0;
    for (int i = 0; i < n_reti && k < max; i++, k++) {
        memcpy(fuori[k].ssid, reti[i].ssid, sizeof fuori[k].ssid);
        fuori[k].ssid[sizeof fuori[k].ssid - 1] = 0;
        fuori[k].esito = esito_rete[i];
        fuori[k].collegata = fase == RETE_COLLEGATA && i == rete_corrente;
    }
    return k;
}

// Le parole per i motivi di rifiuto (wifi_err_reason_t, esp_wifi_types.h di ESP-IDF v5.2.1, ricontrollato il 29/11/2026). Le
// cause dette sono le piu' frequenti, non le sole: 15 e 204 sono strette di mano scadute, quasi sempre una password sbagliata.
const char *rete_motivo_parole(int codice)
{
    switch (codice) {
        case WIFI_REASON_4WAY_HANDSHAKE_TIMEOUT: case WIFI_REASON_HANDSHAKE_TIMEOUT: case WIFI_REASON_802_1X_AUTH_FAILED:
            return "password sbagliata";
        case WIFI_REASON_NO_AP_FOUND: return "non in vista (forse banda 5 GHz o hotspot spento)";
        case WIFI_REASON_AUTH_EXPIRE: case WIFI_REASON_AUTH_FAIL: return "accesso rifiutato dalla rete";
        case WIFI_REASON_NO_AP_FOUND_W_COMPATIBLE_SECURITY: case WIFI_REASON_NO_AP_FOUND_IN_AUTHMODE_THRESHOLD:
            return "protezione non compatibile";
        case WIFI_REASON_NO_AP_FOUND_IN_RSSI_THRESHOLD: return "segnale troppo debole";
        case WIFI_REASON_BEACON_TIMEOUT: return "segnale perso";
        case WIFI_REASON_ASSOC_FAIL: case WIFI_REASON_CONNECTION_FAIL: return "collegamento non riuscito";
        default: return NULL;
    }
}

bool rete_scansiona(void)
{
    scansione_finita = false;
    scansione_ok = false;
    esp_err_t e = esp_wifi_scan_start(NULL, false);   // tutti i canali, senza aspettare: arriva WIFI_EVENT_SCAN_DONE
    if (e != ESP_OK) ESP_LOGW(TAG, "scansione non partita: %s", esp_err_to_name(e));
    return e == ESP_OK;
}

bool rete_scansione_finita(bool *ok)
{
    if (ok) *ok = scansione_ok;
    return scansione_finita;
}

void rete_scansione_ferma(void)
{
    esp_wifi_scan_stop();
    esp_wifi_clear_ap_list();   // la lista del driver occupa memoria fino alla prossima lettura
}

// Al piu' SCANSIONE_LETTE reti dal driver, in PSRAM, liberate subito: nomi senza doppioni (resta il segnale piu' forte),
// niente nomi vuoti (reti nascoste), le `max` piu' forti, dalla piu' forte.
int rete_scansione_leggi(rete_vista_t *fuori, int max)
{
    uint16_t n = 0;
    int k = 0;
    esp_wifi_scan_get_ap_num(&n);
    if (n > SCANSIONE_LETTE) n = SCANSIONE_LETTE;
    wifi_ap_record_t *ap = NULL;
    if (n > 0) {
        ap = heap_caps_calloc(n, sizeof *ap, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (!ap) ap = calloc(n, sizeof *ap);
    }
    if (ap && esp_wifi_scan_get_ap_records(&n, ap) == ESP_OK) {
        for (int i = 0; i < n; i++) {
            char nome[33];
            memcpy(nome, ap[i].ssid, 32);
            nome[32] = 0;
            if (!nome[0]) continue;
            int j = 0;
            while (j < k && strcmp(fuori[j].ssid, nome) != 0) j++;
            if (j == k) {
                if (k < max) k++;
                else {   // pieno: si sostituisce la piu' debole, se questa e' piu' forte
                    int d = 0;
                    for (int m = 1; m < k; m++) if (fuori[m].rssi < fuori[d].rssi) d = m;
                    if (ap[i].rssi <= fuori[d].rssi) continue;
                    j = d;
                }
                strcpy(fuori[j].ssid, nome);
            } else if (ap[i].rssi <= fuori[j].rssi) {
                continue;
            }
            fuori[j].rssi = ap[i].rssi;
            fuori[j].aperta = ap[i].authmode == WIFI_AUTH_OPEN;
        }
    }
    free(ap);
    esp_wifi_clear_ap_list();
    for (int i = 1; i < k; i++) {   // dalla piu' forte
        rete_vista_t v = fuori[i];
        int j = i - 1;
        while (j >= 0 && fuori[j].rssi < v.rssi) { fuori[j + 1] = fuori[j]; j--; }
        fuori[j + 1] = v;
    }
    return k;
}

rete_fase_t rete_fase(void) { return fase; }
const char *rete_nome(void) { return n_reti ? reti[rete_corrente].ssid : ""; }
void rete_statistiche(rete_statistiche_t *s) { *s = statistiche; }

int rete_segnale(void)
{
    wifi_ap_record_t ap;
    if (fase != RETE_COLLEGATA || esp_wifi_sta_get_ap_info(&ap) != ESP_OK) return 0;
    return ap.rssi;   // solo la forza: il nome della rete (ap.ssid) non esce da qui
}

bool rete_attendi(int ms)
{
    return xEventGroupWaitBits(eventi, BIT_COLLEGATA, pdFALSE, pdTRUE, pdMS_TO_TICKS(ms)) & BIT_COLLEGATA;
}

// ---- buste ---------------------------------------------------------------------------------------

static void nonce_di(uint8_t n[12], uint8_t direzione, uint64_t contatore)
{
    memset(n, 0, 12);
    n[0] = direzione;
    for (int i = 0; i < 8; i++) n[4 + i] = (uint8_t)(contatore >> (56 - 8 * i));
}

static int sigilla(const uint8_t chiave[32], uint64_t contatore, const char *json, size_t lung, uint8_t *fuori, size_t cap)
{
    if (12 + lung + 16 > cap) return -1;
    nonce_di(fuori, DIR_OROLOGIO, contatore);
    mbedtls_gcm_context g;
    mbedtls_gcm_init(&g);
    int e = mbedtls_gcm_setkey(&g, MBEDTLS_CIPHER_ID_AES, chiave, 256);
    if (e == 0) e = mbedtls_gcm_crypt_and_tag(&g, MBEDTLS_GCM_ENCRYPT, lung, fuori, 12, NULL, 0,
                                              (const uint8_t *)json, fuori + 12, 16, fuori + 12 + lung);
    mbedtls_gcm_free(&g);
    return e == 0 ? (int)(12 + lung + 16) : -1;
}

// Apre una busta del PC: direzione giusta, contatore mai visto, sigillo valido. JSON in `testo`.
// Se la rifiuta, il perche' va nel motivo (fase "busta").
static bool apri(const uint8_t chiave[32], const uint8_t *busta, int lung, char *testo, size_t cap)
{
    if (lung < 29 || busta[0] != DIR_PC) { segna_motivo("busta", "forma non valida"); return false; }
    uint64_t contatore = 0;
    for (int i = 0; i < 8; i++) contatore = (contatore << 8) | busta[4 + i];
    if (contatore <= memoria_visto_pc()) { segna_motivo("busta", "contatore gia' visto"); return false; }   // ripetuta
    size_t corpo = (size_t)lung - 28;
    if (corpo + 1 > cap) { segna_motivo("busta", "troppo grande"); return false; }
    mbedtls_gcm_context g;
    mbedtls_gcm_init(&g);
    int e = mbedtls_gcm_setkey(&g, MBEDTLS_CIPHER_ID_AES, chiave, 256);
    if (e == 0) e = mbedtls_gcm_auth_decrypt(&g, corpo, busta, 12, NULL, 0, busta + lung - 16, 16,
                                             busta + 12, (uint8_t *)testo);
    mbedtls_gcm_free(&g);
    if (e != 0) { segna_motivo("busta", "sigillo non valido"); return false; }
    testo[corpo] = 0;
    memoria_imposta_visto_pc(contatore);
    return true;
}

// ---- HTTP verso il ponte -------------------------------------------------------------------------

// Connessione sicura riusata (26/11/2026). Prima ogni richiesta apriva e chiudeva una connessione nuova: una stretta di
// mano TLS (DNS, TCP, certificati, scambio delle chiavi, fatti dal processore con la memoria nella PSRAM) per l'invio e
// un'altra per ogni ritiro, quindi almeno due a ogni scambio e due per ogni pezzo di voce. Ora la connessione resta
// aperta (HTTP/1.1 la tiene) e le richieste dopo la prima viaggiano su quella. Letto sul sorgente di esp_http_client
// v5.5.5 e ricontrollato su v5.2.1 per il Watcher (29/11/2026: esp_http_client_connect non riconnette se lo stato e' gia' CONNECTED; set_url chiude solo se cambia l'host): esp_http_client_open() riprepara ogni volta la richiesta e non riapre una connessione gia' aperta;
// esp_http_client_set_url() con lo stesso indirizzo non la chiude. Se la connessione riusata e' caduta (il ponte l'ha
// chiusa, il wifi e' cambiato) la richiesta si ripete UNA volta su una nuova, cioe' come prima di questo cambio.
// Solo con `scambio` preso (ponte_manda, ponte_chiudi, ponte_pulisci).
// RIUSO_MAX_FERMA_MS: oltre questo tempo senza richieste la connessione si chiude invece di tentare di riusarla. Assoluto e
// cautela nostra: il tempo per cui il ponte la tiene aperta non e' scritto in nessuna documentazione letta qui, e fra due
// richieste di uno stesso scambio passano al massimo 6 s (RIPROVA_LUNGA_MS del PC).
#define RIUSO_MAX_FERMA_MS 15000
static esp_http_client_handle_t s_cl = NULL;
static uint32_t s_cl_ultimo_ms = 0;
// Misure dell'ultima ponte_manda, solo per il registro seriale ("ponte: ..."): durata in tutto e fino alla fine dell'invio,
// richieste HTTP fatte e connessioni sicure aperte da zero (con la connessione riusata 0 o 1; prima una per richiesta).
static struct { uint32_t ms, ms_invio, richieste, collegamenti; } misura;

static uint32_t ora_ms(void) { return (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS); }

static void chiudi_connessione(void)
{
    if (!s_cl) return;
    esp_http_client_close(s_cl);
    esp_http_client_cleanup(s_cl);
    s_cl = NULL;
}

void ponte_chiudi(void)
{
    if (!scambio || xSemaphoreTake(scambio, pdMS_TO_TICKS(2000)) != pdTRUE) return;   // uno scambio in corso la sta usando
    chiudi_connessione();
    xSemaphoreGive(scambio);
}

void ponte_pulisci(void)
{
    if (!s_cl || (uint32_t)(ora_ms() - s_cl_ultimo_ms) <= RIUSO_MAX_FERMA_MS) return;
    if (!scambio || xSemaphoreTake(scambio, 0) != pdTRUE) return;
    if (s_cl && (uint32_t)(ora_ms() - s_cl_ultimo_ms) > RIUSO_MAX_FERMA_MS) chiudi_connessione();
    xSemaphoreGive(scambio);
}

// Una richiesta: torna il codice HTTP (o -1) e mette il corpo della risposta in `fuori`.
static int chiama(const char *url, const char *gettone, esp_http_client_method_t metodo,
                  const uint8_t *corpo, int lung, uint8_t *fuori, int cap, int *letti)
{
    char autorizzazione[80];
    snprintf(autorizzazione, sizeof autorizzazione, "Bearer %s", gettone);
    *letti = 0;
    int stato = -1;
    misura.richieste++;
    statistiche.richieste++;
    for (int tentativo = 0; tentativo < 2; tentativo++) {
        bool riuso = s_cl != NULL;
        if (riuso && (uint32_t)(ora_ms() - s_cl_ultimo_ms) > RIUSO_MAX_FERMA_MS) { chiudi_connessione(); riuso = false; }
        if (!s_cl) {
            esp_http_client_config_t c = {
                .url = url,
                .method = metodo,
                .timeout_ms = 15000,
                .crt_bundle_attach = esp_crt_bundle_attach,
            };
            s_cl = esp_http_client_init(&c);
            if (!s_cl) { segna_motivo("memoria", "client HTTP non creato"); return -1; }
            misura.collegamenti++;
            statistiche.collegamenti++;
        } else {
            esp_http_client_set_url(s_cl, url);
            esp_http_client_set_method(s_cl, metodo);
        }
        esp_http_client_set_header(s_cl, "Authorization", autorizzazione);
        esp_http_client_set_header(s_cl, "Content-Type", corpo ? "application/octet-stream" : NULL);   // NULL = tolta, come fa il client stesso
        stato = -1;
        *letti = 0;
        // Ogni strada che finisce senza stato HTTP lascia il motivo (segna_trasporto): fase e codici, non solo "errore".
        const uint32_t t_apertura = ora_ms();
        esp_err_t aperta = esp_http_client_open(s_cl, corpo ? lung : 0);
        if (!riuso) statistiche.ms_apertura += ora_ms() - t_apertura;   // connessione nuova: DNS, TCP e stretta di mano TLS stanno qui
        if (aperta == ESP_OK) {
            if (!corpo || esp_http_client_write(s_cl, (const char *)corpo, lung) == lung) {
                esp_http_client_fetch_headers(s_cl);
                stato = esp_http_client_get_status_code(s_cl);
                if (stato <= 0) {
                    segna_trasporto(s_cl, "risposta", ESP_OK);   // niente lettura del corpo: su una connessione morta costerebbe un'altra attesa
                } else {
                    int n = esp_http_client_read_response(s_cl, (char *)fuori, cap);
                    *letti = n > 0 ? n : 0;
                }
            } else {
                segna_trasporto(s_cl, "invio", ESP_OK);
            }
        } else {
            segna_trasporto(s_cl, NULL, aperta);
        }
        if (stato > 0) {
            s_cl_ultimo_ms = ora_ms();
            // Si riusa solo se il ponte la tiene aperta e la risposta e' stata letta tutta: cio' che avanzasse in
            // coda sporcherebbe la risposta della richiesta dopo.
            // Watcher, v5.2.1: esp_http_client_is_persistent_connection non c'e' (header del tag v5.2.1). Si tiene la connessione
            // se la risposta e' stata letta tutta; se il ponte l'ha chiusa, la richiesta dopo fallisce e si ripete UNA volta su una
            // connessione nuova (sotto, come per ogni connessione riusata caduta).
            if (!esp_http_client_is_complete_data_received(s_cl)) chiudi_connessione();
            return stato;
        }
        chiudi_connessione();
        if (!riuso) return stato;        // era gia' una connessione nuova: l'errore e' vero
        ESP_LOGW(TAG, "connessione riusata caduta: ne apro una nuova");
        motivo[0] = 0;                   // il motivo di questo tentativo non vale piu': ne scrivera' uno il prossimo
    }
    return stato;
}

static char senza_rete[96];
// Com'e' andata l'ultima prova col telefono (11/12/2026, come l'orologio): con la wifi spenta "telefono non collegato" copriva
// anche un telefono collegato che non rispondeva (app chiusa o in crash). Valori di telefono.h, piu' i due qui sotto.
#define TEL_NON_PROVATO 99
#define TEL_MEMORIA     (-9)   // busta non preparata sul Watcher (memoria o contatore): il telefono non c'entra
static int ultimo_telefono = TEL_NON_PROVATO;

const char *ponte_esito_testo(ponte_esito_t e)
{
    switch (e) {
        case PONTE_OK: return "ok";
        case PONTE_NON_ABBINATO: return "Watcher non abbinato";
        case PONTE_SENZA_RETE:
            // "Nessuna rete wifi" solo se nessuna rete salvata e' in vista (27/11/2026); altrimenti il collegamento e' in
            // corso o rifiutato, e si dice con che codice (wifi_err_reason_t), che cosi' arriva anche al PC.
            // Dal 28/11/2026 il motivo in parole (rete_motivo_parole), il codice solo se non si sa spiegare.
            if (!consentita()) {
                if (ultimo_telefono == TELEFONO_NON_CONSEGNATO) return "Il telefono non risponde: riapri smart-ai telefono";
                if (ultimo_telefono == TELEFONO_SENZA_INTERNET) return "Il telefono non raggiunge internet (wifi spenta)";
                if (ultimo_telefono == TEL_MEMORIA) return "Watcher senza memoria libera: riprova";
                if (telefono_mancante()) return telefono_mancante();
                return "Telefono non collegato (wifi spenta)";
            }
            if (n_reti == 0) return "Nessuna rete wifi salvata: aggiungila dall'app col cavo";
            if (viste_salvate == 0 || (viste_salvate < 0 && ultimo_rifiuto == WIFI_REASON_NO_AP_FOUND))
                return "Nessuna rete salvata in vista: hotspot spento o a 5 GHz?";
            {
                const char *m = rete_motivo_parole(ultimo_rifiuto);
                if (m) snprintf(senza_rete, sizeof senza_rete, "Wifi non collegato: %s", m);
                else snprintf(senza_rete, sizeof senza_rete, "Wifi non collegato (codice %d)", ultimo_rifiuto);
            }
            return senza_rete;
        case PONTE_PC_SPENTO: return "Il PC non e' collegato";
        case PONTE_RIFIUTATO: return "Watcher non riconosciuto: va riabbinato";
        case PONTE_NESSUNA_RISPOSTA: return "Il PC non ha risposto";
        default: return motivo[0] ? motivo : "Errore di rete";
    }
}

ponte_esito_t ponte_scambia(const char *json, char *risposta, size_t cap)
{
    return ponte_manda(json, strlen(json), true, risposta, cap);
}

// Buffer grandi (voce, 25/11/2026) nella PSRAM: la memoria interna serve a schermo e wifi (LEZIONI_OROLOGIO.md).
static uint8_t *alloca_grande(size_t n)
{
    uint8_t *p = heap_caps_malloc(n, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    return p ? p : malloc(n);
}

// Via Bluetooth (08/12/2026, come l'orologio): il telefono spedisce la busta e ritira lui la risposta, la wifi resta spenta. `*riprova`
// e' true quando la busta di sicuro non e' partita (telefono non pronto, non ha confermato, senza internet): allora si prova la
// wifi, con un contatore nuovo. Dopo la conferma del telefono no, per non mandare due volte lo stesso messaggio.
static ponte_esito_t manda_col_telefono(const char *base, const char *gettone, const uint8_t chiave[32], const char *json,
                                        size_t lung_json, bool attendi, char *risposta, size_t cap, bool *riprova)
{
    *riprova = true;
    xSemaphoreTake(scambio, portMAX_DELAY);
    motivo[0] = 0;
    memset(&misura, 0, sizeof misura);
    const uint32_t inizio = ora_ms();
    ponte_esito_t esito = PONTE_ERRORE;
    char riga[48];
    size_t cap_busta = 12 + lung_json + 16;
    size_t cap_dati = cap + 28 + 1 > MAX_BUSTA ? cap + 28 + 1 : MAX_BUSTA;
    uint8_t *busta = cap_busta > MAX_BUSTA ? alloca_grande(cap_busta) : malloc(cap_busta);
    uint8_t *dati = cap_dati > MAX_BUSTA ? alloca_grande(cap_dati) : malloc(cap_dati);
    int stato = TEL_MEMORIA;
    if (!busta || !dati) goto fine;
    uint64_t contatore = memoria_contatore_nuovo();
    if (contatore == 0) goto fine;
    int lung = sigilla(chiave, contatore, json, lung_json, busta, cap_busta);
    if (lung < 0) goto fine;
    int letti = 0;
    stato = telefono_manda(base, gettone, busta, (size_t)lung, attendi, ATTESA_RISPOSTA_MS, dati, cap_dati, &letti);
    if (stato == TELEFONO_NON_PRONTO || stato == TELEFONO_NON_CONSEGNATO || stato == TELEFONO_SENZA_INTERNET) goto fine;
    *riprova = false;
    statistiche.telefono++;
    if (stato == 200) esito = !attendi ? PONTE_OK : apri(chiave, dati, letti, risposta, cap) ? PONTE_OK : PONTE_ERRORE;
    else if (stato == 204) esito = PONTE_NESSUNA_RISPOSTA;
    else if (stato == 503) esito = PONTE_PC_SPENTO;
    else if (stato == 401) esito = PONTE_RIFIUTATO;
    else if (stato == TELEFONO_PERSO || stato == TELEFONO_ERRORE_DOPO) segna_motivo("telefono", "perso dopo l'invio");
    else { snprintf(riga, sizeof riga, "telefono, stato %d", stato); segna_motivo("HTTP", riga); }
fine:
    ultimo_telefono = stato;
    misura.ms = ora_ms() - inizio;
    ESP_LOGI(TAG, "ponte via telefono: %u ms, stato %d, esito %d%s", (unsigned)misura.ms, stato, (int)esito,
             *riprova ? ", si riprova con la wifi" : "");
    free(busta);
    free(dati);
    ultimo_scambio_ms = ora_ms() | 1;
    xSemaphoreGive(scambio);
    return esito;
}

ponte_esito_t ponte_manda(const char *json, size_t lung_json, bool attendi, char *risposta, size_t cap)
{
    char base[160], gettone[65], url[220];
    uint8_t chiave[32];
    if (!memoria_ponte(base, sizeof base) || !memoria_gettone(gettone, sizeof gettone) || !memoria_chiave(chiave)) {
        return PONTE_NON_ABBINATO;
    }
    ultimo_telefono = TEL_NON_PROVATO;
    if (telefono_pronto()) {
        bool riprova;
        const ponte_esito_t e = manda_col_telefono(base, gettone, chiave, json, lung_json, attendi, risposta, cap, &riprova);
        memset(chiave, 0, sizeof chiave);
        if (!riprova) return e;
        if (!memoria_chiave(chiave)) return PONTE_NON_ABBINATO;
    }
    // Wifi spenta dalle Impostazioni (08/12/2026): senza telefono il messaggio non parte, e lo dice ponte_esito_testo.
    if (!consentita()) { memset(chiave, 0, sizeof chiave); return PONTE_SENZA_RETE; }
    // Wifi spenta a schermo spento (02/12/2026): un messaggio la riaccende. Se l'attesa di una scansione diradata e' in corso,
    // si scandisce subito: qualcuno aspetta.
    // `in_attesa` tiene accesa la wifi (rete_dormi) mentre qui si aspetta il collegamento, prima di prendere `scambio`.
    __atomic_add_fetch(&in_attesa, 1, __ATOMIC_SEQ_CST);
    // Se non riparte (memoria interna), qualche tentativo ravvicinato invece di aspettare un minuto a wifi spenta.
    bool sveglia = rete_sveglia();
    for (int i = 0; i < 6 && !sveglia; i++) { vTaskDelay(pdMS_TO_TICKS(500)); sveglia = rete_sveglia(); }
    if (!sveglia) {
        __atomic_sub_fetch(&in_attesa, 1, __ATOMIC_SEQ_CST);
        segna_motivo("memoria", "wifi non riaccesa");
        return PONTE_ERRORE;
    }
    scelta_in_attesa(true);
    // Senza reti salvate non c'e' niente da aspettare. Altrimenti fino a ATTESA_WIFI_MS: chi chiama scrive intanto
    // "Wifi in collegamento" (main.c). Prima erano 20 s, e la wifi arrivava a 27 e a 74 s dall'avvio (27/11/2026).
    const bool senza_rete = fase == RETE_NESSUNA_SALVATA || !rete_attendi(ATTESA_WIFI_MS);
    if (senza_rete) { __atomic_sub_fetch(&in_attesa, 1, __ATOMIC_SEQ_CST); return PONTE_SENZA_RETE; }

    xSemaphoreTake(scambio, portMAX_DELAY);
    __atomic_sub_fetch(&in_attesa, 1, __ATOMIC_SEQ_CST);   // da qui la wifi la tiene accesa `scambio`
    if (collegata_da_registrare) { collegata_da_registrare = false; registra_collegamento(); }
    motivo[0] = 0;
    memset(&misura, 0, sizeof misura);
    const uint32_t inizio = ora_ms();
    ponte_esito_t esito = PONTE_ERRORE;
    char riga[48];
    // La busta e' grande quanto il messaggio; quella di risposta quanto `cap` (piu' nonce e sigillo), mai meno di MAX_BUSTA.
    size_t cap_busta = 12 + lung_json + 16;
    size_t cap_dati = cap + 28 + 1 > MAX_BUSTA ? cap + 28 + 1 : MAX_BUSTA;
    uint8_t *busta = cap_busta > MAX_BUSTA ? alloca_grande(cap_busta) : malloc(cap_busta);
    uint8_t *dati = cap_dati > MAX_BUSTA ? alloca_grande(cap_dati) : malloc(cap_dati);
    if (!busta || !dati) {
        ESP_LOGW(TAG, "memoria per la busta: %u byte", (unsigned)cap_busta);
        segna_motivo("memoria", "busta non allocata");
        goto fine;
    }

    uint64_t contatore = memoria_contatore_nuovo();   // salvato prima di spedire
    if (contatore == 0) { segna_motivo("memoria", "contatore non salvato"); goto fine; }
    int lung = sigilla(chiave, contatore, json, lung_json, busta, cap_busta);
    if (lung < 0) { segna_motivo("busta", "cifratura non riuscita"); goto fine; }

    int letti = 0;
    snprintf(url, sizeof url, "%s/o/invia", base);
    int stato = chiama(url, gettone, HTTP_METHOD_POST, busta, lung, dati, MAX_BUSTA - 1, &letti);
    if (stato == 503) { esito = PONTE_PC_SPENTO; goto fine; }
    if (stato == 401) { esito = PONTE_RIFIUTATO; goto fine; }
    if (stato != 200) {
        ESP_LOGW(TAG, "/o/invia: %d", stato);
        // stato <= 0: chiama() ha gia' scritto il motivo (DNS, connessione, TLS...).
        if (stato > 0) { snprintf(riga, sizeof riga, "invio, stato %d", stato); segna_motivo("HTTP", riga); }
        goto fine;
    }
    misura.ms_invio = ora_ms() - inizio;
    dati[letti] = 0;
    // {"id":"<uuid>"}: basta trovare il valore fra virgolette dopo "id"
    char *p = strstr((char *)dati, "\"id\"");
    char id[64] = { 0 };
    if (!p || sscanf(p, "\"id\":\"%63[^\"]\"", id) != 1) { segna_motivo("risposta", "invio senza id"); goto fine; }
    if (!attendi) { esito = PONTE_OK; goto fine; }

    snprintf(url, sizeof url, "%s/o/risposta?id=%s", base, id);
    esito = PONTE_NESSUNA_RISPOSTA;
    const uint32_t inizio_attesa = ora_ms();
    for (;;) {
        stato = chiama(url, gettone, HTTP_METHOD_GET, NULL, 0, dati, (int)cap_dati, &letti);
        if (stato == 200) {
            esito = apri(chiave, dati, letti, risposta, cap) ? PONTE_OK : PONTE_ERRORE;
            break;
        }
        if (stato == 401) { esito = PONTE_RIFIUTATO; break; }
        if (stato != 204) {
            if (stato > 0) { snprintf(riga, sizeof riga, "attesa, stato %d", stato); segna_motivo("HTTP", riga); }
            esito = PONTE_ERRORE;
            break;
        }
        const uint32_t attesa = ora_ms() - inizio_attesa;
        if (attesa >= ATTESA_RISPOSTA_MS) break;
        vTaskDelay(pdMS_TO_TICKS(attesa < FINE_PRIMO_MS ? PASSO_PRIMO_MS : attesa < FINE_MEDIO_MS ? PASSO_MEDIO_MS : PASSO_RISPOSTA_MS));
    }
fine:
    misura.ms = ora_ms() - inizio;
    ESP_LOGI(TAG, "ponte: %u ms in tutto (invio %u ms), %u richieste, %u connessioni nuove, esito %d", (unsigned)misura.ms,
             (unsigned)misura.ms_invio, (unsigned)misura.richieste, (unsigned)misura.collegamenti, (int)esito);
    free(busta);
    free(dati);
    memset(chiave, 0, sizeof chiave);
    ultimo_scambio_ms = ora_ms() | 1;
    xSemaphoreGive(scambio);
    return esito;
}

// Wifi senza risparmio energetico durante un giro di voce (27/11/2026, STATO.md del PC "Audio leggero e rete dell'orologio").
// Col risparmio di default (WIFI_PS_MIN_MODEM) la radio dorme fra un beacon e l'altro e le conferme TCP del ponte arrivano a
// scatti di circa 100-300 ms: con una finestra di pochi KB la banda resta a decine di KB/s. Costa un po' di batteria solo
// mentre il giro dura.
void rete_veloce(bool si)
{
    const esp_err_t e = esp_wifi_set_ps(si ? WIFI_PS_NONE : WIFI_PS_MIN_MODEM);
    if (e != ESP_OK) ESP_LOGW(TAG, "risparmio wifi %s: %s", si ? "spento" : "acceso", esp_err_to_name(e));
}