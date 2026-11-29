// Batteria del Watcher (400 mAh) letta con il pacchetto della scheda Seeed (components/sensecap-watcher).
#pragma once
#include <stdbool.h>

typedef struct {
    int percento;   // 0-100, -1 se non letta
    int mv;         // tensione della batteria in millivolt, -1 se non letta
    bool cavo;      // alimentazione dal cavo USB presente (VBUS)
} batteria_t;

// Una lettura (circa 10 conversioni dell'ADC, qualche millisecondo). Da un compito, non da una callback di LVGL.
void batteria_leggi(batteria_t *b);
