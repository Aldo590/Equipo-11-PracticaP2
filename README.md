# MicroP2

Jose Raymundo Sandoval Souza °23310309
Angel Francisco Jaramillo Pizeno °23310317
Aldo André Rubio Cortez °22310381
7E Microrrobotica Parcial 3

CODIGO NUEVO EN CARPETA 3ER-PARCIAL, SUSTITUIR CODIGO O ARCHIVO EN EL MAIN ORIGINAL

# Sistema Híbrido de Control de Motor DC (Velocidad, Posición y Torque)

Firmware en C/C++ sobre **ESP-IDF** y **FreeRTOS** para **ESP32-WROOM-32** que implementa control en lazo cerrado de velocidad (con 9 perfiles de trayectoria y *FeedForward*), posición angular con *homing* infrarrojo y control de torque mediante realimentación de corriente, con telemetría en tiempo real para **Teleplot**.

---

## 1. Hardware y Conexiones

### Componentes principales
* **Microcontrolador:** ESP32-WROOM-32 (ESP-IDF v5+, FreeRTOS en doble núcleo).
* **Actuador:** Motorreductor DC JGA25-370 (12 V, 350 RPM en vacío) con encoder óptico/magnético en cuadratura (`937 pulsos/rev` en lectura 4x).
* **Etapa de potencia:** Puente H controlado por PWM (20 kHz, resolución de 10 bits: `0–1023`).
* **Sensores:** Sensor infrarrojo de obstáculos (LM393) para *homing* y sensor de corriente de efecto Hall **ACS712-05B** (`185 mV/A`).
* **Carga mecánica (péndulo):** Masa de $25\text{ g}$ a un radio de $3.5\text{ cm}$.

### Mapa de pines (ESP32-WROOM-32)

| Señal | Pin ESP32 | Periférico / Modo | Conexión física |
| :--- | :---: | :--- | :--- |
| **PWM Motor** | `GPIO 18` | `LEDC_CHANNEL_0` (Salida) | Pin `ENA` / `ENB` del puente H |
| **Dirección IN1** | `GPIO 19` | GPIO Salida | Pin `IN1` del puente H |
| **Dirección IN2** | `GPIO 21` | GPIO Salida | Pin `IN2` del puente H |
| **Encoder Fase A** | `GPIO 26` | `PCNT` (Entrada) | Canal A del encoder del motor |
| **Encoder Fase B** | `GPIO 27` | `PCNT` (Entrada) | Canal B del encoder del motor |
| **Sensor IR (Homing)** | `GPIO 32` | GPIO Entrada (`Pull-Up`) | Pin `OUT` / `D0` del módulo IR (activo en bajo) |
| **Corriente ACS712** | `GPIO 34` | `ADC1_CHANNEL_6` (12 bits) | Pin `OUT` (`VIOUT`) del ACS712-05B |

### Alimentación y referencias
* **Encoder y sensor IR:** Alimentar a `3.3 V` y `GND` del ESP32.
* **Sensor ACS712-05B:** Alimentar a `5 V` (`VIN`) y `GND`. Las borneras `IP+` e `IP-` se conectan **en serie** con uno de los dos cables de potencia entre el puente H y el motor. Mantener el sensor separado de la carcasa del motor para evitar interferencia magnética.
* **Puente H:** Alimentar la etapa de potencia a `12 V`.
* **Tierra común:** Unir los `GND` del ESP32, puente H y sensores para mantener una referencia estable en el encoder y el ADC.

---

## 2. Cálculo de la Constante de Torque ($K_t$)

En un motor DC el torque electromecánico es proporcional a la corriente de armadura:

$$\tau = K_t \cdot I$$

### Datos del motor (hoja de datos a 12 V)

| Condición | Velocidad (RPM) | Corriente (A) | Torque ($\text{kg}\cdot\text{cm}$) | Potencia (W) |
| :--- | :---: | :---: | :---: | :---: |
| **Vacío (*No-load*)** | 350 | 0.10 | — | — |
| **Máxima eficiencia** | 245 | 0.65 | 1.40 | 2.4 |
| **Bloqueo (*Blockage*)** | 0 | 2.20 | 5.20 | — |

### 1. Conversión a Sistema Internacional (SI)

$$\tau_{\text{bloqueo}} = 5.2\text{ kg}\cdot\text{cm} \times 0.0981 = 0.5101\text{ N}\cdot\text{m}$$

$$\tau_{\text{eficiencia}} = 1.4\text{ kg}\cdot\text{cm} \times 0.0981 = 0.1373\text{ N}\cdot\text{m}$$

### 2. Obtención de $K_t$
* **Cálculo directo con datos de bloqueo (usado en el firmware para $\tau = K_t \cdot I$):**

$$K_t = \frac{\tau_{\text{bloqueo}}}{I_{\text{bloqueo}}} = \frac{0.5101\text{ N}\cdot\text{m}}{2.2\text{ A}} \approx \mathbf{0.232\text{ N}\cdot\text{m/A}}$$

* **Cálculo descontando corriente en vacío ($I_0 = 0.1\text{ A}$):**

$$K_t = \frac{\tau_{\text{bloqueo}}}{I_{\text{bloqueo}} - I_0} = \frac{0.5101\text{ N}\cdot\text{m}}{2.2\text{ A} - 0.1\text{ A}} \approx 0.243\text{ N}\cdot\text{m/A}$$

* **Verificación en el punto de máxima eficiencia:**

$$K_t = \frac{\tau_{\text{eficiencia}}}{I_{\text{eficiencia}} - I_0} = \frac{0.1373\text{ N}\cdot\text{m}}{0.65\text{ A} - 0.10\text{ A}} \approx 0.250\text{ N}\cdot\text{m/A}$$

### 3. Referencia experimental con el péndulo
Para el brazo con masa $m = 0.025\text{ kg}$ y radio $r = 0.035\text{ m}$ sostenido en horizontal ($90^\circ$):

$$\tau_{\text{péndulo}} = m \cdot g \cdot r = 0.025\text{ kg} \times 9.81\text{ m/s}^2 \times 0.035\text{ m} \approx 0.00858\text{ N}\cdot\text{m}$$

El comando serial `k` permite calcular $K_t = \tau_{\text{péndulo}} / |I|$ en vivo o asignar manualmente el valor teórico (`k0.232`).

---

## 3. Arquitectura y Explicación del Control

El firmware separa el control en tiempo real de la interfaz serial mediante dos tareas independientes de **FreeRTOS**:
* `control_motor_task` (**Core 1**, prioridad 5): ejecuta lectura de sensores, máquina de estados, controladores PID/PI y salida PWM cada `20 ms` ($50\text{ Hz}$).
* `lectura_serial_task` (**Core 0**, prioridad 2): procesa los comandos del usuario sin bloquear el lazo de control.

### Acondicionamiento de sensores
* **Encoder (`PCNT`):** Cuenta pulsos en cuadratura por hardware sin carga de CPU. Se acumulan para posición absoluta (`posicion_global_pulsos`) y se derivan en cada periodo `dt` para obtener RPM, suavizadas con un filtro pasa-bajas exponencial ($\alpha = 0.30$).
* **Corriente (`ACS712-05B`):** Al arrancar (y con el comando `c`) toma `200` muestras con el motor detenido para fijar el voltaje cero real (`acs_voltaje_cero_mv`). En operación promedia `16` lecturas rápidas del ADC por ciclo, convierte de $\text{mV}$ a Amperios dividiendo entre `185.0 mV/A` (o `148.0 mV/A` si se emplea divisor resistivo de 2.5 V a 2.0 V) y aplica un filtro exponencial ($\alpha = 0.25$).

### Controladores implementados

#### 1. Control de Velocidad — `calcular_PID_velocidad()`
Combina un **PID con acción derivativa sobre la medición**, **FeedForward** y **compensación de fricción estática**:

$$u(t) = K_p e(t) + K_i \int e(t)\,dt - K_d \frac{d\omega}{dt} + K_f \omega_{\text{ref}} + u_{\text{arranque}}$$

* **Ganancias:** $K_p = 2.0$, $K_i = 6.0$, $K_d = 0.02$, $K_f = 2.5$, `PWM_ARRANQUE = 250.0`.
* **FeedForward ($K_f$):** Adelanta el esfuerzo proporcional a la referencia para reducir el error de seguimiento en trayectorias dinámicas.
* **Compensación de fricción estática:** Aplica un impulso inicial desde el reposo (`RPM < 5`) para eliminar la zona muerta al arrancar.
* **Anti-Windup:** Congela la acumulación integral cuando el PWM alcanza la saturación ($\pm 1023$) en el mismo sentido del error.
* **Perfiles integrados:** Constante, rampa lineal, trapezoidal, senoidal, escalonada, exponencial, gaussiano, diente de sierra y ruido blanco (implementado con *Sample and Hold* a $4\text{ Hz}$ para respetar la dinámica mecánica del motor).

#### 2. Control de Posición y Homing — `calcular_PID_posicion()`
Controlador **PD** sobre pulsos absolutos del encoder ($360^\circ = 937\text{ pulsos}$):

$$u(t) = K_p e_{\text{pos}}(t) + K_d \frac{de_{\text{pos}}}{dt}$$

* **Ganancias:** $K_p = 5.0$, $K_d = 0.5$.
* **Homing:** El comando `h` gira el motor hasta detectar flanco activo en el sensor IR (`GPIO 32 == 0`), reinicia `posicion_global_pulsos = 0` y transfiere el control al estado de posición en $0^\circ$.

#### 3. Control de Torque / Corriente — `calcular_PI_torque()`
Lazo cerrado **PI** en corriente a partir del torque objetivo ingresado por el usuario:

$$I_{\text{ref}} = \text{sat}\!\left(\frac{\tau_{\text{ref}}}{K_t},\; \pm 1.5\text{ A}\right), \qquad u(t) = K_p e_I(t) + K_i \int e_I(t)\,dt$$

* **Ganancias:** $K_p = 400.0$, $K_i = 800.0$.
* **Protección:** Limita la corriente objetivo a $\pm 1.5\text{ A}$ e incluye anti-windup integral sobre el PWM. Al aplicar carga o frenar el eje, la corriente tiende a subir y el controlador reduce el PWM automáticamente para sostener el torque objetivo.

---

## 4. Comandos Seriales y Telemetría (Teleplot)

Comunicación por puerto serial a **115200 baudios** (enviar comandos terminados con salto de línea `LF`).

| Comando | Ejemplo | Acción |
| :--- | :--- | :--- |
| `1` – `9` | `3` | Ejecuta uno de los 9 perfiles de velocidad (espera inicial de 3 s) |
| `v<rpm>` | `v150` | Control de velocidad fija en RPM |
| `g<rps>` | `g1.5` | Control de velocidad fija en giros por segundo |
| `h` | `h` | Ejecuta rutina de *Homing* con el sensor IR |
| `p<grados>` | `p90` | Posiciona el péndulo en el ángulo absoluto indicado |
| `c` | `c` | Detiene el motor y recalibra el offset en reposo del ACS712 |
| `k` / `k<val>` | `k0.232` | Calcula $K_t$ con la corriente actual o asigna $K_t$ manual ($\text{N}\cdot\text{m/A}$) |
| `t<nm>` | `t0.08` | Activa el control PI de torque objetivo en $\text{N}\cdot\text{m}$ |
| `s` o `0` | `s` | Paro de emergencia |

### Variables graficadas en Teleplot
* **Velocidad:** `>RPM_Obj`, `>RPM_Real`
* **Posición:** `>Grados_Obj`, `>Grados_Real`
* **Torque y corriente:** `>Corriente`, `>Corriente_Obj`, `>Torque_Est`, `>Torque_Obj`
* **Esfuerzo de control:** `>PWM_Salida`