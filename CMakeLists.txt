# Firmware del SenseCAP Watcher di smart-AI (ESP-IDF v5.2.1). Si compila su GitHub Actions:
# .github/workflows/firmware.yml. Base: examples/factory_firmware di Seeed (componenti Seeed in seeed/, fuori da components/).
cmake_minimum_required(VERSION 3.16)

# La versione e' il commit da cui si compila (la mette firmware.yml): il PC la confronta con quella
# che vuole sul Watcher. Senza, ESP-IDF la ricava da git a modo suo.
if(DEFINED ENV{VERSIONE_FIRMWARE})
    set(PROJECT_VER "$ENV{VERSIONE_FIRMWARE}")
endif()

include($ENV{IDF_PATH}/tools/cmake/project.cmake)

# Come examples/factory_firmware/CMakeLists.txt di Seeed: gli avvisi sui formati non fermano la compilazione.
add_compile_options(-Wno-format)
project(smart_ai_watcher)
