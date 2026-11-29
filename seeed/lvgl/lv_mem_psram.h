/**
 * smart-AI (29/11/2026): la memoria di LVGL nella PSRAM, come sull'orologio.
 *
 * Il firmware del Watcher tiene CONFIG_SPIRAM_MALLOC_ALWAYSINTERNAL=1024 (valore di fabbrica Seeed): con malloc() ogni
 * oggetto di LVGL (quasi tutti sotto 1 KB) finirebbe nella memoria interna, che serve al wifi, all'I2S e alla connessione
 * sicura. Questo file e' l'intestazione di CONFIG_LV_MEM_CUSTOM_INCLUDE (sdkconfig.defaults): lv_mem.c lo include DOPO
 * lv_conf_internal.h, quindi qui si sostituiscono le due funzioni di LVGL con quelle che chiedono la PSRAM. free()
 * libera anche la memoria presa con heap_caps_malloc (ESP-IDF), quindi LV_MEM_CUSTOM_FREE resta quello di sempre.
 * Lo usa solo src/misc/lv_mem.c (l'unico file che include LV_MEM_CUSTOM_INCLUDE).
 */
#ifndef LV_MEM_PSRAM_H
#define LV_MEM_PSRAM_H

#include <stdlib.h>
#include "esp_heap_caps.h"

#undef LV_MEM_CUSTOM_ALLOC
#undef LV_MEM_CUSTOM_REALLOC
#define LV_MEM_CUSTOM_ALLOC(dim)        heap_caps_malloc((dim), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT)
#define LV_MEM_CUSTOM_REALLOC(p, dim)   heap_caps_realloc((p), (dim), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT)

#endif
