// Memoria permanente del Watcher (NVS, partizione "nvs", spazio "smartai"; la partizione "nvsfactory" non si tocca). Dopo l'abbinamento col cavo:
// indirizzo del ponte, gettone, chiave delle buste, contatori e reti wifi. Niente di questo e' nel
// codice: lo scrive la pagina Orologio dell'app attraverso il cavo (seriale.c).
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>

#define MAX_RETI 3

typedef struct {
    char ssid[33];
    char password[65];
} rete_t;

void memoria_avvia(void);

bool memoria_abbinato(void);
// Abbinamento: sostituisce ponte, gettone e chiave, azzera i contatori.
// lung_pin: quante cifre ha il PIN (lo decide il PC, giro 3); fuori da LUNG_PIN_MIN..LUNG_PIN_MAX si rifiuta.
bool memoria_abbina(const char *ponte, const char *gettone_hex, const uint8_t chiave[32], int lung_pin);
#define LUNG_PIN_MIN 4
#define LUNG_PIN_MAX 8
int memoria_lung_pin(void);   // LUNG_PIN_MIN se non salvata
bool memoria_ponte(char *url, size_t cap);
bool memoria_gettone(char *hex, size_t cap);
bool memoria_chiave(uint8_t chiave[32]);

// Contatore delle buste del Watcher: cresce e si salva PRIMA di spedire (PROTOCOLLO.md).
uint64_t memoria_contatore_nuovo(void);
uint64_t memoria_visto_pc(void);
void memoria_imposta_visto_pc(uint64_t c);

int memoria_reti(rete_t reti[MAX_RETI]);
// Aggiunge o sostituisce (stesso nome); false se sono gia' MAX_RETI e il nome e' nuovo.
bool memoria_aggiungi_rete(const char *ssid, const char *password);
bool memoria_togli_rete(const char *ssid);
// L'ultima rete che ha dato un indirizzo (27/11/2026): all'accensione si prova per prima, se e' in vista (rete.c).
// Si scrive solo quando cambia. false se non c'e' ancora.
bool memoria_ultima_rete(char *ssid, size_t cap);
void memoria_imposta_ultima_rete(const char *ssid);
// Modalita' del suono (29/11/2026, come l'orologio, Impostazioni > Suono): come avvisa una risposta o un punto nuovo.
// Silenzioso: niente luce e niente lettura; Luce (al posto della Vibrazione dell'orologio: il Watcher non ha il motorino):
// una luce tenue finche' non si e' visto, lettura con Ripeti; Volume: legge da solo (e accende la stessa luce).
// Stessi numeri dell'orologio: 1 e' la seconda modalita' (Vibrazione la', Luce qui).
#define MODALITA_SILENZIOSO 0
#define MODALITA_LUCE       1
#define MODALITA_VOLUME     2
int memoria_modalita(void);            // MODALITA_LUCE se non salvata
void memoria_imposta_modalita(int m);
// Modalita' di consumo (29/11/2026, come l'orologio): Risparmio = a schermo spento il Watcher non chiama mai il PC da solo;
// In ascolto = a schermo spento chiede le richieste di approvazione ogni 30 s. Di partenza Risparmio.
#define CONSUMO_RISPARMIO  0
#define CONSUMO_IN_ASCOLTO 1
int memoria_consumo(void);             // CONSUMO_RISPARMIO se non salvata
void memoria_imposta_consumo(int m);
// Firmware nuovo (02/12/2026 sera, come l'orologio; scelta dell'utente: "preferisco risparmio e dev'essere sempre il default quando
// aggiorniamo"): true se `versione` e' diversa dall'ultima salvata (anche la prima volta), e la salva. All'avvio, se e' vera, il
// consumo torna Risparmio anche se prima era In ascolto (main.c, app_main).
bool memoria_versione_nuova(const char *versione);
// Velocita' della voce letta (tasto Velocizza): un indice in 1, 1,25, 1,5, 2 (main.c VELOCITA_PC), come l'orologio.
#define VELOCITA_N 4
int memoria_velocita(void);            // 0 (velocita' 1) se non salvata
void memoria_imposta_velocita(int v);
// Volume dell'altoparlante (02/12/2026, Impostazioni > Volume): un indice nei livelli di main.c (VOLUME_LIVELLI), di partenza
// VOLUME_PARTENZA (70, il volume di prima). Diverso dal consumo: un aggiornamento del firmware NON lo riporta alla partenza.
#define VOLUME_N 5
#define VOLUME_PARTENZA 2
int memoria_volume(void);              // VOLUME_PARTENZA se non salvato
void memoria_imposta_volume(int v);
// Wifi accesa o spenta (08/12/2026, Impostazioni > Wifi): di partenza SPENTA, anche per un Watcher che non l'ha mai salvata (chiave
// "wifi_on" assente). Spenta, la radio resta ferma e i messaggi passano dal Bluetooth col telefono; si accende da sola solo per
// un aggiornamento (aggiorna_da in main.c), la schermata Wifi e un programma appena arrivato (rete.c).
bool memoria_wifi_accesa(void);
void memoria_imposta_wifi_accesa(bool si);
// Chi risponde ai messaggi nuovi (02/12/2026 sera, come l'orologio e la scelta Claude | Locale dell'app): Claude, oppure il
// modello locale sul PC. Vale solo se il PC lo offre (campo `loc` del punto); di partenza Claude. Dal 03/12/2026 anche i modelli a
// consumo, se il PC li offre (campo `cl`): Scaleway, Claude API e Google.
#define MOTORE_CLAUDE     0
#define MOTORE_LOCALE     1
#define MOTORE_SCALEWAY   2
#define MOTORE_CLAUDE_API 3
#define MOTORE_GOOGLE     4
#define MOTORE_N          5
int memoria_motore(void);              // MOTORE_CLAUDE se non salvato
void memoria_imposta_motore(int m);
// Modello ed effort scelti (08/12/2026): la posizione nell'elenco `mv` del motore e in `ef` del punto, -1 = decide il PC.
int memoria_modello(int motore);       // -1 se non salvato
void memoria_imposta_modello(int motore, int i);
int memoria_effort(void);              // -1 se non salvato
void memoria_imposta_effort(int i);
// Segreto dell'approvatore (come l'orologio): 64 esadecimali minuscoli, solo qui. false se non c'e' (o e' rovinato).
bool memoria_segreto_approva(char hex[65]);
bool memoria_imposta_segreto_approva(const char *hex);   // false se non scritto
void memoria_togli_segreto_approva(void);
