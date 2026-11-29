// Batteria (29/11/2026, giro 1). Tutto dal pacchetto della scheda Seeed, letto sul sorgente (sensecap-watcher.c):
// - bsp_battery_get_voltage(): ADC1 canale 2 (GPIO3) con calibrazione a curva, moltiplicato 82/20 (partitore 62k + 20k);
//   0 se la calibrazione non parte. Il partitore e' alimentato da BSP_PWR_BAT_ADC dell'espansore, acceso all'avvio da
//   bsp_io_expander_init (BSP_PWR_START_UP).
// - bsp_battery_get_percent(): media di 10 tensioni e una curva di secondo grado di Seeed, limitata a 0-100.
// - "in carica": il firmware di fabbrica non usa bsp_system_is_charging(), ma guarda il piedino VBUS dell'espansore
//   (bsp_exp_io_get_level(BSP_PWR_VBUS_IN_DET) == 0, app_device_info.c e view.c di examples/factory_firmware). Qui lo
//   stesso: vuol dire "cavo collegato", non "batteria che si sta caricando" (DA VERIFICARE sul Watcher a batteria piena).
// Ogni lettura di tensione scrive una riga di registro a livello INFO (tag "BSP"): main.c abbassa quel tag a WARN.
#include "batteria.h"
#include "sensecap-watcher.h"

void batteria_leggi(batteria_t *b)
{
    const uint16_t mv = bsp_battery_get_voltage();
    b->mv = mv > 0 ? (int)mv : -1;
    b->percento = mv > 0 ? (int)bsp_battery_get_percent() : -1;
    b->cavo = bsp_exp_io_get_level(BSP_PWR_VBUS_IN_DET) == 0;
}
