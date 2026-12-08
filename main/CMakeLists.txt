# Come gli esempi di Seeed (examples/lvgl_demo/main/CMakeLists.txt): niente REQUIRES ne' PRIV_REQUIRES, quindi il componente
# main dipende da tutti i componenti della compilazione (regola di ESP-IDF per main). L'intestazione del pacchetto della scheda
# (sensecap-watcher.h) include header di molti componenti (esp_adc, fatfs, sdmmc, esp_lvgl_port, sscma_client...): cosi' li
# vede tutti senza indovinare l'elenco esatto di ESP-IDF v5.2.1.
idf_component_register(
    SRCS main.c memoria.c rete.c seriale.c aggiorna.c batteria.c voce.c telemetria.c wifi_schermo.c telefono.c
    INCLUDE_DIRS .)
