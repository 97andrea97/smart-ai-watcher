// Collegamento Bluetooth col telefono (07/12/2026). Il Watcher e' quasi sempre vicino al telefono: invece di
// tenere accesa la wifi, il Watcher passa le buste al telefono via Bluetooth a basso consumo e il telefono le porta al ponte su
// internet, ritirando lui la risposta. Il telefono vede l'indirizzo del ponte e il gettone, non il contenuto: le buste sono
// sigillate qui con la chiave che il telefono non ha. Formato dei pacchetti in PROTOCOLLO.md, "Bluetooth".
// La wifi resta per quando il telefono non c'e' e per gli aggiornamenti.
#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

// Avvia il Bluetooth se c'e' abbastanza memoria interna; altrimenti resta spento e lo segnala al PC (telemetria). `avviso`
// mostra a schermo cosa fare se l'abbinamento (senza codice, fatto una volta sola) non riesce.
void telefono_avvia(void (*avviso)(const char *testo));
// true se il telefono e' collegato, abbinato, cifrato e in ascolto: le buste possono passare di li'.
bool telefono_pronto(void);
// Stato in poche parole per lo schermo ("collegato", "in attesa del telefono", "spento: memoria"...).
const char *telefono_stato(void);
// Se il telefono e' collegato ma non pronto, cosa manca in parole; NULL altrimenti.
const char *telefono_mancante(void);

// Esiti di telefono_manda oltre allo stato HTTP che il telefono ha avuto dal ponte (200, 204, 401, 503...).
#define TELEFONO_NON_PRONTO      (-1)   // non collegato: niente e' partito, si usa la wifi
#define TELEFONO_NON_CONSEGNATO  (-2)   // il telefono non ha confermato di aver ricevuto: niente e' partito, si usa la wifi
#define TELEFONO_PERSO           (-3)   // il telefono aveva ricevuto, poi si e' perso: la busta puo' essere arrivata al PC
#define TELEFONO_SENZA_INTERNET  0      // il telefono non ha raggiunto il ponte: niente e' partito, si usa la wifi
#define TELEFONO_ERRORE_DOPO     1      // il telefono ha perso il ponte dopo aver spedito: la busta puo' essere arrivata

// Passa una busta al telefono, che la spedisce a `base`/o/invia col gettone e, se `attendi`, ritira la risposta per al massimo
// `attesa_ms`. Mette in `risposta` il corpo che il telefono ha avuto (con 200 la busta di risposta) e in `*letti` la sua
// lunghezza. Restituisce lo stato HTTP o uno dei codici sopra. Una sola alla volta (la chiama ponte_manda con `scambio`).
int telefono_manda(const char *base, const char *gettone, const uint8_t *busta, size_t lung, bool attendi, uint32_t attesa_ms,
                   uint8_t *risposta, size_t cap, int *letti);
