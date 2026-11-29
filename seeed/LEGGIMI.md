# Componenti copiati dal firmware ufficiale Seeed

Origine: https://github.com/Seeed-Studio/SenseCAP-Watcher-Firmware, cartella `components/`,
commit `8e37f7ccd3d836bb99f483e0f6e74e8252406644` (16/07/2026), copiati il 29/11/2026.
Nessuno script del repository di origine e' stato eseguito.

| Cartella | Cosa | Licenza | Cambi nostri |
|---|---|---|---|
| `sensecap-watcher/` | pacchetto della scheda (BSP 1.0.0): espansore PCA9535, schermo SPD2010, tocco, rotella, audio ES8311 + ES7243/ES7243E, batteria, LED | Apache 2.0 (`license.txt`) | nessuno |
| `esp_lvgl_port/` | esp_lvgl_port 1.4.0 di Espressif nella versione di Seeed (rotella con tasto personalizzato) | Apache 2.0 (`license.txt`) | nessuno |
| `esp_io_expander_pca95xx_16bit/` | pilota dell'espansore, versione Seeed con lettura in cache e interruzione | Apache 2.0 (`license.txt`) | nessuno |
| `sscma_client/` | dialogo col chip Himax della fotocamera: serve solo perche' il pacchetto della scheda lo richiede, il firmware non lo usa | Apache 2.0 (`license.txt`) | nessuno |
| `lvgl/` | LVGL 8.4.0 (commit 4495f428 di lvgl/lvgl, come dice `idf_component.yml`) | MIT (`LICENCE.txt`) | vedi sotto |

## Cambi a `lvgl/`

La copia Seeed e' LVGL 8.4.0 identica a quella ufficiale (confronto file per file col tag v8.4.0 del 29/11/2026)
tranne `src/extra/libs/rlottie/lv_rlottie.c` (memoria nella PSRAM, codice spento perche' `LV_USE_RLOTTIE` e' spento) e
il manifesto. Qui:

- **tolta la dipendenza `rlottie`** da `idf_component.yml`: puntava a un sottomodulo git che non si copia, e
  l'animazione Lottie non si usa;
- **tolte le cartelle che non si compilano**: `docs/`, `tests/`, `scripts/`, `env_support/` tranne `cmake/`, e il
  contenuto di `demos/` ed `examples/` tranne `lv_demos.h` e `lv_examples.h`. Le due cartelle restano perche'
  `env_support/cmake/esp.cmake` le dichiara fra le cartelle degli header (una cartella mancante ferma la compilazione).
  Con `CONFIG_LV_BUILD_EXAMPLES=n` e le demo spente non c'e' sorgente da compilare li' dentro;
- tolto `.component_hash`, che descriveva il pacchetto del registro e non questa copia;
- **aggiunto `lv_mem_psram.h`** (29/11/2026, nostro): e' l'intestazione di `CONFIG_LV_MEM_CUSTOM_INCLUDE`
  (`sdkconfig.defaults`) e porta la memoria di LVGL nella PSRAM (heap_caps_malloc e heap_caps_realloc al posto di malloc e
  realloc), come sull'orologio. Nessun file di LVGL e' cambiato: lo include solo `src/misc/lv_mem.c`.

## Perche' la copia locale e non il registro

La copia sta in `seeed/` e non in `components/` (29/11/2026, prima compilazione): ESP-IDF scansiona da solo `components/`
del progetto e, con gli `override_path`, ogni componente risultava due volte ("version solving failed" su `sscma_client`).
Negli esempi Seeed i componenti stanno fuori dal progetto (`../../components`), come qui.

Il pacchetto della scheda chiede LVGL col nome `lvgl` (`REQUIRES ... "lvgl"` in `sensecap-watcher/CMakeLists.txt`) e
trova gli altri tre componenti con `override_path: "../..."` (`sensecap-watcher/idf_component.yml`): stesso schema degli
esempi Seeed, che li prendono da `components/` della radice del repository. Il componente prende il nome dalla sua
cartella, quindi i nomi delle cartelle non si cambiano.

## Componenti dal registro Espressif (non copiati)

Li scarica la prima compilazione, alla versione esatta scritta dai manifesti di Seeed (una versione senza operatore vale
`==`, documentazione dell'idf-component-manager, letta il 29/11/2026): `espressif/esp_lcd_spd2010` 1.0.1,
`espressif/esp_lcd_touch_spd2010` 0.0.1, `espressif/esp_codec_dev` 1.2.0, `espressif/led_strip` 2.5.4,
`espressif/button` 3.2.3, `espressif/knob` 0.1.4, `espressif/esp_io_expander` 1.0.1. Due dipendenze di secondo livello
hanno un intervallo (`cmake_utilities` 0.*, `esp_lcd_touch` ^1): `main/idf_component.yml` le fissa a 0.5.3 e 1.1.2 (la
1.1.2 e' quella che chiede anche il componente touch di Seeed `esp_lcd_touch_chsc6x`, cioe' quella dell'epoca del
firmware di fabbrica). Il risultato esatto sta in `dependencies.lock`, che la compilazione mette nella release.
