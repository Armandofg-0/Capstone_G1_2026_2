# 1. Pines DIR

**Para qué sirve:** encontrar por qué un motor no cambia de sentido. Revisa, para cada DRV8825, si
el nivel que la ESP32 escribe en el pin DIR llega de verdad al pin y al driver.

**Cómo se usa:**
1. Cargar `1_Pines_DIR.ino` y abrir el Monitor Serie (115200).
2. Por cada motor hace dos pasos; entre cada uno espera que se mande cualquier carácter:
   - **Estático:** deja DIR en bajo y luego en alto. Medir con el multímetro en el pin de la ESP32
     y en el pin DIR del driver (~0 V y ~3,3 V).
   - **Dinámico:** da 400 pasos con DIR en bajo y 400 en alto. El eje debería volver a donde partió.

**Cómo leer el resultado:**
- `escrito` cambia pero `pin` no: algo fuerza el pin (corto en la PCB o pad dañado).
- La ESP32 cambia el pin, pero el multímetro no lo ve en el driver: falla entre ambos (pista,
  soldadura, header).
- El nivel llega al driver pero el motor no invierte: revisar el driver o las bobinas.
- `nFAULT EN FALLA`: el driver está en sobrecorriente o sobretemperatura.
