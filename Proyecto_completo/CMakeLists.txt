# Todo el lado de la Raspberry (pi/) y las pruebas (tests/). El firmware (esp32/) se compila con
# PlatformIO.
#
#   cmake -B build -DACADOS_DIR=<acados> [-DOpenCV_DIR=<opencv>/build]
#   cmake --build build --config Release
#   ctest --test-dir build -C Release
#
# El programa (torreta) se compila solo si hay OpenCV (en la Pi: sudo apt install libopencv-dev).
cmake_minimum_required(VERSION 3.16)
project(torreta LANGUAGES C)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "" FORCE)
endif()
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
# Sin -ffast-math: el codigo usa NaN e isfinite para detectar entradas invalidas.
if(MSVC)
    set(MATE "")
else()
    set(MATE m)
endif()

# --- acados (HPIPM y BLASFEO), para el MPC ---------------------------------------------------
set(ACADOS_DIR "" CACHE PATH "Instalacion de acados (lib/ e include/)")
if(NOT ACADOS_DIR)
    message(FATAL_ERROR "Falta -DACADOS_DIR=<instalacion de acados>")
endif()
add_library(acados INTERFACE)
target_include_directories(acados INTERFACE
    ${ACADOS_DIR}/include ${ACADOS_DIR}/include/acados
    ${ACADOS_DIR}/include/blasfeo/include ${ACADOS_DIR}/include/hpipm/include)
if(MSVC)
    target_link_libraries(acados INTERFACE
        ${ACADOS_DIR}/lib/acados.lib ${ACADOS_DIR}/lib/hpipm.lib ${ACADOS_DIR}/lib/blasfeo.lib)
elseif(EXISTS ${ACADOS_DIR}/lib/libacados.a)
    target_link_libraries(acados INTERFACE
        ${ACADOS_DIR}/lib/libacados.a ${ACADOS_DIR}/lib/libhpipm.a ${ACADOS_DIR}/lib/libblasfeo.a m)
else()
    # Solo bibliotecas compartidas (como en la Raspberry Pi): la ruta va en el ejecutable (-rpath).
    target_link_libraries(acados INTERFACE
        ${ACADOS_DIR}/lib/libacados.so ${ACADOS_DIR}/lib/libhpipm.so ${ACADOS_DIR}/lib/libblasfeo.so m)
    target_link_options(acados INTERFACE -Wl,--disable-new-dtags -Wl,-rpath,${ACADOS_DIR}/lib)
endif()

# --- pi/: una biblioteca por paso del flujo ---------------------------------------------------
# Geometria camara-torreta (la usan la estimacion y el control).
add_library(geometria STATIC pi/geometria/geometria.c pi/geometria/codegen/geometria_gen.c)
target_include_directories(geometria PUBLIC pi/geometria)
target_link_libraries(geometria PUBLIC ${MATE})

# 2. Estimacion: EKF con modelo de Singer (generado por codegen/singer.py).
add_library(estimacion STATIC pi/2_estimacion/ekf.c pi/2_estimacion/seguimiento.c
    pi/2_estimacion/codegen/singer_gen.c)
target_include_directories(estimacion PUBLIC pi/2_estimacion pi/2_estimacion/codegen)
target_link_libraries(estimacion PUBLIC geometria)

# 3. Control: MPC sobre el solver que genera codegen/mpc.py (sin los main_* de ejemplo de acados).
set(CODEGEN_MPC ${CMAKE_CURRENT_SOURCE_DIR}/pi/3_control/codegen)
if(NOT EXISTS ${CODEGEN_MPC}/acados_solver_MPC.c OR NOT EXISTS ${CODEGEN_MPC}/mpc_codegen.h)
    message(FATAL_ERROR "Falta el solver generado en ${CODEGEN_MPC}. Generarlo con:\n"
        "  ACADOS_SOURCE_DIR=<acados> <acados>/venv/Scripts/python -I ${CODEGEN_MPC}/mpc.py")
endif()
file(GLOB_RECURSE FUENTES_SOLVER ${CODEGEN_MPC}/*.c)
list(FILTER FUENTES_SOLVER EXCLUDE REGEX "/main_[^/]*\\.c$")
add_library(control STATIC pi/3_control/mpc.c ${FUENTES_SOLVER})
target_include_directories(control PUBLIC pi/3_control ${CODEGEN_MPC})
target_link_libraries(control PUBLIC geometria acados)

# 4. Torreta: reloj de la ESP32, UART, EKF -> MPC -> trama del plan. El protocolo es el mismo
#    archivo que compila la ESP32.
add_library(protocolo STATIC esp32/src/protocolo.c)
target_include_directories(protocolo PUBLIC esp32/src)
target_link_libraries(protocolo PUBLIC ${MATE})
add_library(enlace STATIC pi/4_torreta/torreta.c)
target_include_directories(enlace PUBLIC pi/4_torreta)
target_link_libraries(enlace PUBLIC control estimacion protocolo)

# 5. Dashboard, parte en C (servidor y datos de un cuadro): sin OpenCV, lo usan tambien las pruebas.
add_library(dashboard STATIC pi/5_dashboard/dashboard.c)
target_include_directories(dashboard PUBLIC pi/5_dashboard)
target_link_libraries(dashboard PUBLIC enlace)
if(WIN32)
    target_link_libraries(dashboard PUBLIC ws2_32 winmm)
endif()

# El programa: main.cpp une 1 -> 5 por cada cuadro.
find_package(OpenCV QUIET COMPONENTS core imgproc imgcodecs videoio)
if(OpenCV_FOUND)
    enable_language(CXX)
    set(CMAKE_CXX_STANDARD 17)
    set(CMAKE_CXX_STANDARD_REQUIRED ON)
    find_package(Threads REQUIRED)
    # La pagina va dentro del programa, como arreglo C (`pagina_html`, `pagina_html_n`). Se genera al
    # configurar; si cambia pagina.html, el build vuelve a configurar solo. Los bytes van en
    # hexadecimal porque MSVC limita el largo de un literal de cadena.
    set(PAGINA ${CMAKE_CURRENT_SOURCE_DIR}/pi/5_dashboard/pagina.html)
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS ${PAGINA})
    file(READ ${PAGINA} hex HEX)
    string(LENGTH "${hex}" largo)
    math(EXPR largo "${largo} / 2")
    string(REGEX REPLACE [[([0-9a-f][0-9a-f])]] [[0x\1,]] bytes "${hex}")
    set(PAGINA_C ${CMAKE_CURRENT_BINARY_DIR}/pagina_embebida.c)
    file(WRITE ${PAGINA_C}.tmp "/* Generado por CMakeLists.txt desde pi/5_dashboard/pagina.html. No editar. */
#include <stddef.h>
const unsigned char pagina_html[] = {
${bytes}0x00};
const size_t pagina_html_n = ${largo};
")
    configure_file(${PAGINA_C}.tmp ${PAGINA_C} COPYONLY) # solo lo reescribe si cambio
    # Seguidor KCF + FHOG (perfil general); lo usan el programa y sus pruebas.
    add_library(kcf STATIC pi/1_percepcion/kcftracker.cpp pi/1_percepcion/fhog.cpp pi/1_percepcion/general.cpp)
    target_include_directories(kcf PUBLIC pi/1_percepcion ${OpenCV_INCLUDE_DIRS})
    target_link_libraries(kcf PUBLIC ${OpenCV_LIBS})
    add_executable(torreta pi/main.cpp pi/1_percepcion/detector.cpp pi/1_percepcion/avion.cpp pi/5_dashboard/publicador.cpp ${PAGINA_C})
    target_link_libraries(torreta PRIVATE kcf dashboard Threads::Threads)
else()
    message(STATUS "Sin OpenCV: no se compila el programa (torreta)")
endif()

# --- Pruebas (tests/) -------------------------------------------------------------------------
enable_testing()
# Prediccion de Singer a partir de una estimacion fija: el blanco ideal de las pruebas del MPC.
add_library(singer STATIC tests/blanco_singer.c)
target_include_directories(singer PUBLIC tests)
target_link_libraries(singer PUBLIC estimacion)
# Ejecutor de planes del firmware (C portable), para probarlo aca.
add_library(esp32_comun STATIC esp32/src/plan.c)
target_link_libraries(esp32_comun PUBLIC protocolo)

# test_<nombre>, con un tope de tiempo: un mpc_resolver que no vuelve (HPIPM llego a colgarse)
# tiene que fallar, no esperar para siempre.
function(prueba nombre)
    add_executable(test_${nombre} tests/test_${nombre}.c)
    target_include_directories(test_${nombre} PRIVATE tests)
    target_link_libraries(test_${nombre} PRIVATE ${ARGN})
    add_test(NAME ${nombre} COMMAND test_${nombre})
    set_tests_properties(${nombre} PROPERTIES TIMEOUT 120)
endfunction()
prueba(geometria control estimacion singer esp32_comun)
prueba(mpc control estimacion singer esp32_comun)
prueba(ekf_mpc control estimacion singer esp32_comun)
prueba(seguimiento control estimacion)
prueba(reloj enlace)
prueba(raspberry enlace esp32_comun)
prueba(registrar dashboard)
prueba(esp32 esp32_comun)
# Pruebas en C++ con OpenCV (seguidores de pi/1_percepcion), solo si hay OpenCV.
function(prueba_cv nombre)
    add_executable(test_${nombre} tests/test_${nombre}.cpp)
    target_include_directories(test_${nombre} PRIVATE tests)
    target_link_libraries(test_${nombre} PRIVATE ${ARGN})
    add_test(NAME ${nombre} COMMAND test_${nombre})
    set_tests_properties(${nombre} PROPERTIES TIMEOUT 120)
endfunction()
if(OpenCV_FOUND)
    prueba_cv(kcf kcf)
    prueba_cv(general kcf)
endif()
