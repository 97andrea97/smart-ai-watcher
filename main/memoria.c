#include "memoria.h"
#include <string.h>
#include <stdio.h>
#include "nvs_flash.h"
#include "nvs.h"
#include "esp_log.h"

static const char *TAG = "memoria";
static const char *SPAZIO = "smartai";

void memoria_avvia(void)
{
    esp_err_t e = nvs_flash_init();
    if (e == ESP_ERR_NVS_NO_FREE_PAGES || e == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        // Memoria lasciata dal firmware di fabbrica in un formato diverso: si ricomincia da zero. nvs_flash_init e
        // nvs_flash_erase lavorano sulla partizione di nome "nvs" (NVS_DEFAULT_PART_NAME), mai su "nvsfactory".
        ESP_ERROR_CHECK(nvs_flash_erase());
        e = nvs_flash_init();
    }
    ESP_ERROR_CHECK(e);
}

static bool apri(nvs_open_mode_t modo, nvs_handle_t *h)
{
    return nvs_open(SPAZIO, modo, h) == ESP_OK;
}

static bool leggi_testo(const char *chiave, char *buf, size_t cap)
{
    nvs_handle_t h;
    if (!apri(NVS_READONLY, &h)) return false;
    size_t lung = cap;
    esp_err_t e = nvs_get_str(h, chiave, buf, &lung);
    nvs_close(h);
    return e == ESP_OK;
}

bool memoria_abbinato(void)
{
    uint8_t k[32];
    char g[65];
    return memoria_chiave(k) && memoria_gettone(g, sizeof g);
}

bool memoria_abbina(const char *ponte, const char *gettone_hex, const uint8_t chiave[32], int lung_pin)
{
    if (lung_pin < LUNG_PIN_MIN || lung_pin > LUNG_PIN_MAX) return false;
    nvs_handle_t h;
    if (!apri(NVS_READWRITE, &h)) return false;
    bool ok = nvs_set_str(h, "ponte", ponte) == ESP_OK
        && nvs_set_str(h, "gettone", gettone_hex) == ESP_OK
        && nvs_set_blob(h, "chiave", chiave, 32) == ESP_OK
        && nvs_set_u64(h, "contatore", 0) == ESP_OK
        && nvs_set_u64(h, "visto_pc", 0) == ESP_OK
        && nvs_set_u8(h, "lung_pin", (uint8_t)lung_pin) == ESP_OK
        && nvs_commit(h) == ESP_OK;
    nvs_close(h);
    ESP_LOGI(TAG, "abbinamento %s", ok ? "salvato" : "NON salvato");
    return ok;
}

int memoria_lung_pin(void)
{
    nvs_handle_t h;
    uint8_t n = 0;
    if (apri(NVS_READONLY, &h)) { nvs_get_u8(h, "lung_pin", &n); nvs_close(h); }
    return (n >= LUNG_PIN_MIN && n <= LUNG_PIN_MAX) ? n : LUNG_PIN_MIN;
}

bool memoria_ponte(char *url, size_t cap) { return leggi_testo("ponte", url, cap); }
bool memoria_gettone(char *hex, size_t cap) { return leggi_testo("gettone", hex, cap); }

bool memoria_chiave(uint8_t chiave[32])
{
    nvs_handle_t h;
    if (!apri(NVS_READONLY, &h)) return false;
    size_t lung = 32;
    esp_err_t e = nvs_get_blob(h, "chiave", chiave, &lung);
    nvs_close(h);
    return e == ESP_OK && lung == 32;
}

uint64_t memoria_contatore_nuovo(void)
{
    nvs_handle_t h;
    uint64_t c = 0;
    if (!apri(NVS_READWRITE, &h)) return 0;
    nvs_get_u64(h, "contatore", &c);
    c += 1;
    bool ok = nvs_set_u64(h, "contatore", c) == ESP_OK && nvs_commit(h) == ESP_OK;
    nvs_close(h);
    return ok ? c : 0;   // 0 = non salvato: chi chiama non spedisce
}

uint64_t memoria_visto_pc(void)
{
    nvs_handle_t h;
    uint64_t c = 0;
    if (apri(NVS_READONLY, &h)) { nvs_get_u64(h, "visto_pc", &c); nvs_close(h); }
    return c;
}

void memoria_imposta_visto_pc(uint64_t c)
{
    nvs_handle_t h;
    if (!apri(NVS_READWRITE, &h)) return;
    nvs_set_u64(h, "visto_pc", c);
    nvs_commit(h);
    nvs_close(h);
}

int memoria_reti(rete_t reti[MAX_RETI])
{
    int n = 0;
    for (int i = 0; i < MAX_RETI; i++) {
        char ks[8], kp[8];
        snprintf(ks, sizeof ks, "ssid%d", i);
        snprintf(kp, sizeof kp, "pass%d", i);
        if (!leggi_testo(ks, reti[n].ssid, sizeof reti[n].ssid)) continue;
        if (!leggi_testo(kp, reti[n].password, sizeof reti[n].password)) reti[n].password[0] = 0;
        n++;
    }
    return n;
}

bool memoria_aggiungi_rete(const char *ssid, const char *password)
{
    int libero = -1;
    for (int i = 0; i < MAX_RETI; i++) {
        char ks[8], s[33];
        snprintf(ks, sizeof ks, "ssid%d", i);
        if (leggi_testo(ks, s, sizeof s)) {
            if (strcmp(s, ssid) == 0) { libero = i; break; }   // stesso nome: si sostituisce
        } else if (libero < 0) {
            libero = i;
        }
    }
    if (libero < 0) return false;
    nvs_handle_t h;
    if (!apri(NVS_READWRITE, &h)) return false;
    char ks[8], kp[8];
    snprintf(ks, sizeof ks, "ssid%d", libero);
    snprintf(kp, sizeof kp, "pass%d", libero);
    bool ok = nvs_set_str(h, ks, ssid) == ESP_OK && nvs_set_str(h, kp, password) == ESP_OK && nvs_commit(h) == ESP_OK;
    nvs_close(h);
    return ok;
}

bool memoria_ultima_rete(char *ssid, size_t cap) { return leggi_testo("rete_ok", ssid, cap); }

void memoria_imposta_ultima_rete(const char *ssid)
{
    nvs_handle_t h;
    if (!apri(NVS_READWRITE, &h)) return;
    nvs_set_str(h, "rete_ok", ssid);
    nvs_commit(h);
    nvs_close(h);
}

bool memoria_togli_rete(const char *ssid)
{
    nvs_handle_t h;
    if (!apri(NVS_READWRITE, &h)) return false;
    bool tolta = false;
    for (int i = 0; i < MAX_RETI; i++) {
        char ks[8], kp[8], s[33];
        snprintf(ks, sizeof ks, "ssid%d", i);
        snprintf(kp, sizeof kp, "pass%d", i);
        size_t lung = sizeof s;
        if (nvs_get_str(h, ks, s, &lung) == ESP_OK && strcmp(s, ssid) == 0) {
            nvs_erase_key(h, ks);
            nvs_erase_key(h, kp);
            tolta = true;
        }
    }
    nvs_commit(h);
    nvs_close(h);
    return tolta;
}

// Il "muto" del giro 1 (chiave "muto") non c'e' piu': lo sostituisce la modalita' del suono (Silenzioso, Luce, Volume).

// Modalita' del suono (29/11/2026, come l'orologio): 0 Silenzioso, 1 Luce, 2 Volume (MODALITA_* in memoria.h). Stessa chiave
// u8 dell'orologio; di partenza Luce. Un valore fuori elenco vale come non salvato.
int memoria_modalita(void)
{
    nvs_handle_t h;
    uint8_t m = MODALITA_LUCE;
    if (apri(NVS_READONLY, &h)) { nvs_get_u8(h, "modalita", &m); nvs_close(h); }
    return m <= MODALITA_VOLUME ? (int)m : MODALITA_LUCE;
}

void memoria_imposta_modalita(int m)
{
    nvs_handle_t h;
    if (m < MODALITA_SILENZIOSO || m > MODALITA_VOLUME || !apri(NVS_READWRITE, &h)) return;
    nvs_set_u8(h, "modalita", (uint8_t)m);
    nvs_commit(h);
    nvs_close(h);
}

// Modalita' di consumo (come l'orologio): 0 Risparmio, 1 In ascolto. Di partenza Risparmio.
int memoria_consumo(void)
{
    nvs_handle_t h;
    uint8_t m = CONSUMO_RISPARMIO;
    if (apri(NVS_READONLY, &h)) { nvs_get_u8(h, "consumo", &m); nvs_close(h); }
    return m <= CONSUMO_IN_ASCOLTO ? (int)m : CONSUMO_RISPARMIO;
}

void memoria_imposta_consumo(int m)
{
    nvs_handle_t h;
    if (m < CONSUMO_RISPARMIO || m > CONSUMO_IN_ASCOLTO || !apri(NVS_READWRITE, &h)) return;
    nvs_set_u8(h, "consumo", (uint8_t)m);
    nvs_commit(h);
    nvs_close(h);
}

// La versione del firmware dell'ultimo avvio (chiave "fw_versione"; esp_app_desc_t.version e' al massimo 31 caratteri).
bool memoria_versione_nuova(const char *versione)
{
    char prima[33] = "";
    leggi_testo("fw_versione", prima, sizeof prima);
    if (strcmp(prima, versione) == 0) return false;
    nvs_handle_t h;
    if (apri(NVS_READWRITE, &h)) {
        nvs_set_str(h, "fw_versione", versione);
        nvs_commit(h);
        nvs_close(h);
    }
    return true;
}

// Velocita' della voce letta (come l'orologio): indice 0..VELOCITA_N-1 (1, 1,25, 1,5, 2), di partenza 0.
int memoria_velocita(void)
{
    nvs_handle_t h;
    uint8_t v = 0;
    if (apri(NVS_READONLY, &h)) { nvs_get_u8(h, "velocita", &v); nvs_close(h); }
    return v < VELOCITA_N ? (int)v : 0;
}

void memoria_imposta_velocita(int v)
{
    nvs_handle_t h;
    if (v < 0 || v >= VELOCITA_N || !apri(NVS_READWRITE, &h)) return;
    nvs_set_u8(h, "velocita", (uint8_t)v);
    nvs_commit(h);
    nvs_close(h);
}

// Volume dell'altoparlante (02/12/2026, tasto Volume): indice 0..VOLUME_N-1, di partenza VOLUME_PARTENZA. Un valore fuori elenco
// vale come non salvato.
int memoria_volume(void)
{
    nvs_handle_t h;
    uint8_t v = VOLUME_PARTENZA;
    if (apri(NVS_READONLY, &h)) { nvs_get_u8(h, "volume", &v); nvs_close(h); }
    return v < VOLUME_N ? (int)v : VOLUME_PARTENZA;
}

void memoria_imposta_volume(int v)
{
    nvs_handle_t h;
    if (v < 0 || v >= VOLUME_N || !apri(NVS_READWRITE, &h)) return;
    nvs_set_u8(h, "volume", (uint8_t)v);
    nvs_commit(h);
    nvs_close(h);
}

// Wifi accesa o spenta (08/12/2026): chiave u8 "wifi_on" (0 spenta, 1 accesa). Assente o fuori elenco vale spenta.
bool memoria_wifi_accesa(void)
{
    nvs_handle_t h;
    uint8_t v = 0;
    if (apri(NVS_READONLY, &h)) { nvs_get_u8(h, "wifi_on", &v); nvs_close(h); }
    return v == 1;
}

void memoria_imposta_wifi_accesa(bool si)
{
    nvs_handle_t h;
    if (!apri(NVS_READWRITE, &h)) return;
    nvs_set_u8(h, "wifi_on", si ? 1 : 0);
    nvs_commit(h);
    nvs_close(h);
}

// Chi risponde ai messaggi nuovi (02/12/2026 sera): uno dei MOTORE_* (dal 03/12/2026 anche Scaleway e Claude API, dal 08/12/2026 Google), di partenza Claude.
int memoria_motore(void)
{
    nvs_handle_t h;
    uint8_t m = MOTORE_CLAUDE;
    if (apri(NVS_READONLY, &h)) { nvs_get_u8(h, "motore", &m); nvs_close(h); }
    return m < MOTORE_N ? m : MOTORE_CLAUDE;
}

void memoria_imposta_motore(int m)
{
    nvs_handle_t h;
    if (m < 0 || m >= MOTORE_N || !apri(NVS_READWRITE, &h)) return;
    nvs_set_u8(h, "motore", (uint8_t)m);
    nvs_commit(h);
    nvs_close(h);
}

// Modello ed effort (08/12/2026): un numero piccolo per chiave ("modv0".."modv4", "effort"), -1 = decide il PC.
static int leggi_i8(const char *k)
{
    nvs_handle_t h;
    int8_t v = -1;
    if (apri(NVS_READONLY, &h)) { nvs_get_i8(h, k, &v); nvs_close(h); }
    return v < -1 ? -1 : v;
}

static void scrivi_i8(const char *k, int v)
{
    nvs_handle_t h;
    if (v < -1 || v > 63 || !apri(NVS_READWRITE, &h)) return;
    nvs_set_i8(h, k, (int8_t)v);
    nvs_commit(h);
    nvs_close(h);
}

int memoria_modello(int motore)
{
    char k[8];
    if (motore < 0 || motore >= MOTORE_N) return -1;
    snprintf(k, sizeof k, "modv%d", motore);
    return leggi_i8(k);
}

void memoria_imposta_modello(int motore, int i)
{
    char k[8];
    if (motore < 0 || motore >= MOTORE_N) return;
    snprintf(k, sizeof k, "modv%d", motore);
    scrivi_i8(k, i);
}

int memoria_effort(void) { return leggi_i8("effort"); }
void memoria_imposta_effort(int i) { scrivi_i8("effort", i); }

// Segreto dell'approvatore (come l'orologio, PROTOCOLLO.md del PC "Approvazioni dall'orologio"): 64 esadecimali minuscoli,
// generati qui e tenuti solo qui. Si scrive PRIMA di mandarlo al PC; non va mai nel registro ne' sullo schermo.
bool memoria_segreto_approva(char hex[65])
{
    if (!leggi_testo("appr", hex, 65)) { hex[0] = 0; return false; }
    if (strlen(hex) == 64) return true;
    memset(hex, 0, 65);
    return false;
}

bool memoria_imposta_segreto_approva(const char *hex)
{
    nvs_handle_t h;
    if (strlen(hex) != 64 || !apri(NVS_READWRITE, &h)) return false;
    bool ok = nvs_set_str(h, "appr", hex) == ESP_OK && nvs_commit(h) == ESP_OK;
    nvs_close(h);
    return ok;
}

void memoria_togli_segreto_approva(void)
{
    nvs_handle_t h;
    if (!apri(NVS_READWRITE, &h)) return;
    nvs_erase_key(h, "appr");
    nvs_commit(h);
    nvs_close(h);
}