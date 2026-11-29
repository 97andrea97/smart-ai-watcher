// Schermata Wifi del Watcher (29/11/2026, copia di orologio/main/wifi_schermo.h): aggiungere una rete dallo schermo, senza cavo.
#pragma once
#include <stdbool.h>

// Apre la schermata: va chiamata col blocco di LVGL preso (per esempio dalla callback di un tocco). Si chiude da sola
// col suo tasto Indietro o Fine.
void wifi_schermo_apri(void);
// Vero mentre la schermata e' aperta; si legge da ogni compito.
bool wifi_schermo_aperto(void);
// Chiede di chiudere la schermata da un compito qualunque (la rotella premuta registra subito): la chiude il suo timer di
// LVGL entro 100 ms.
void wifi_schermo_chiudi_presto(void);
