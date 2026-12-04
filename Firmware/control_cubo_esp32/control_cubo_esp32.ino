#include <Arduino.h>
#include <Wire.h>
#include <Preferences.h>
#include <math.h>
#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include <stdlib.h>

#if !defined(CONFIG_IDF_TARGET_ESP32S3)
#error Seleccionar ESP32S3 Dev Module.
#endif

// CONTROL EXPERIMENTAL PARA ESP32-S3.
// PFM es una consigna del motor, no torque medido.
// Las ganancias requieren validacion en el montaje.

enum class FaseControl : uint8_t {
  Frenado = 0,
  Marcha = 1,
  Inversion = 2
};

struct AjustesControl {
  float kp = 350;
  float kd = 50;
  float ki = 400;

  float integralMax = 1200;

  float arrancar = 150;
  float detener = 75;

  float frenoInversionSeg = .020f;

  int minimo = 800;
  int maximo = 5000;
};

struct SalidaControl {
  int orden = 0;
  FaseControl fase = FaseControl::Frenado;
};

struct ControlAutomatico {
  float integral = 0;
  float tiempoFreno = 0;
  int sentido = 0;
  bool invirtiendo = false;

  void reiniciar() {
    integral = 0;
    tiempoFreno = 0;
    sentido = 0;
    invirtiendo = false;
  }

  SalidaControl paso(
    float theta,
    float omega,
    float dt,
    const AjustesControl &c
  ) {
    SalidaControl s{};

    if (!isfinite(theta) || !isfinite(omega) ||
        !isfinite(dt) || dt <= 0 || dt > .020f) {
      reiniciar();
      return s;
    }

    float pd = c.kp * theta + c.kd * omega;

    float candidato = fmaxf(
      -c.integralMax,
      fminf(c.integralMax, integral + c.ki * theta * dt)
    );

    float limite = c.maximo - c.minimo;
    float previo = pd + integral;

    // Anti-windup.
    if (!invirtiendo &&
        (fabsf(previo) < limite || previo * theta < 0)) {
      integral = candidato;
    }

    float demanda = pd + integral;
    float magnitud = fabsf(demanda);
    float umbral = sentido ? c.detener : c.arrancar;

    int pedido = magnitud >= umbral ?
                 (demanda > 0 ? 1 : -1) : 0;

    // Intervalo minimo de frenado.
    // No hay ciclos periodicos de giro/freno.
    if (invirtiendo) {
      tiempoFreno += dt;

      if (tiempoFreno < c.frenoInversionSeg) {
        s.fase = FaseControl::Inversion;
        return s;
      }

      invirtiendo = false;
      sentido = 0;

      pedido = magnitud >= c.arrancar ?
               (demanda > 0 ? 1 : -1) : 0;
    }

    if (!pedido) {
      if (sentido) {
        sentido = 0;
        invirtiendo = true;
        tiempoFreno = 0;
        s.fase = FaseControl::Inversion;
      }
      return s;
    }

    if (sentido && pedido != sentido) {
      sentido = 0;
      invirtiendo = true;
      tiempoFreno = 0;
      s.fase = FaseControl::Inversion;
      return s;
    }

    sentido = pedido;

    s.orden = sentido * int(lroundf(
      fminf(float(c.maximo), c.minimo + magnitud)
    ));

    s.fase = FaseControl::Marcha;
    return s;
  }
};

// Filtro de vibracion de 40 Hz, muestreo de 200 Hz.
struct NotchGyro {
  float b0, b1, b2, a1, a2;
  float z1 = 0, z2 = 0;
  bool listo = false;

  NotchGyro() {
    float w = 2 * 3.14159265359f * 40 / 200;
    float alfa = sinf(w) / 6;

    b0 = b2 = 1 / (1 + alfa);
    b1 = a1 = -2 * cosf(w) / (1 + alfa);
    a2 = (1 - alfa) / (1 + alfa);
  }

  void reiniciar(float x) {
    z1 = (1 - b0) * x;
    z2 = (b2 - a2) * x;
    listo = true;
  }

  float paso(float x) {
    if (!listo) reiniciar(x);

    float y = b0 * x + z1;
    z1 = b1 * x - a1 * y + z2;
    z2 = b2 * x - a2 * y;
    return y;
  }
};

constexpr uint8_t PFM = 42;
constexpr uint8_t DIR = 40;
constexpr uint8_t FRENO = 41;
constexpr uint8_t BOOT = 0;

constexpr uint8_t SDA_MPU = 8;
constexpr uint8_t SCL_MPU = 9;

constexpr uint32_t PERIODO_US = 5000;
constexpr float LIM_ANGULO = 35;
constexpr float LIM_GIRO = 350;

// Eje obtenido con el montaje anterior del MPU.
// Conservar orientacion del sensor y arista.
constexpr float U[3] = {
  .43854638f, .71628310f, .54278503f
};

enum class Estado : uint8_t {
  Calibrando,
  Desarmado,
  EsperaCero,
  CapturaCero,
  EsperaArmado,
  Armado,
  Fallo
};

struct Muestra {
  float a[3], g[3];
};

struct Estadistica {
  uint16_t n = 0;
  float media[3]{}, m2[3]{};

  void limpiar() {
    n = 0;
    for (uint8_t i = 0; i < 3; i++) {
      media[i] = m2[i] = 0;
    }
  }

  void agregar(const float *x) {
    ++n;
    for (uint8_t i = 0; i < 3; i++) {
      float d = x[i] - media[i];
      media[i] += d / n;
      m2[i] += d * (x[i] - media[i]);
    }
  }

  float sd(uint8_t i) const {
    return n > 1 ? sqrtf(m2[i] / (n - 1)) : 0;
  }
};

Estado estado = Estado::Calibrando;
Estadistica estadistica;
AjustesControl ajustes;
ControlAutomatico controlador;
NotchGyro notch;

uint8_t direccionMPU = 0;

bool salidaOK = false;
bool gyroOK = false;
bool ceroOK = false;
bool filtroOK = false;
bool quiereControl = false;
bool frenoSolicitado = true;

float bias[3]{}, p[3]{}, q[3]{};
float cero = 179, angulo = 0, theta = 0;
float omega = 0, omegaControl = 0, otroEje = 0;
float norma = 1, proyeccion = 0;
float baseCaptura = 0, sumaAng = 0, sumaAng2 = 0;

uint16_t nCero = 0, erroresI2C = 0, ultimaDtUs = 0;
int16_t pfmActual = 0;
FaseControl fase = FaseControl::Frenado;

uint32_t proximaUs = 0, ultimaUs = 0, ultimoDatoMs = 0;
uint32_t inicioPeticionMs = 0, inicioEstadoMs = 0;
uint32_t ultimoTextoMs = 0, ultimoAvisoMs = 0;
uint32_t desdeOtroEje = 0, inicioControlMs = 0;
uint32_t muestras = 0, dtMax = 0, costoMax = 0;
uint32_t perdidasTelemetria = 0, ultimaTelemetriaN = 0;

uint8_t regError = 0, codigoError = 0, bytesError = 0;

// Registro compacto: ultimos 3.2 segundos aproximadamente.
constexpr uint16_t N_LOG = 160;

struct FilaLog {
  uint16_t ms;
  int16_t theta, omega, integral;
  uint16_t salida;
};

struct Registro {
  uint32_t marca = 0x53435033;
  uint16_t n = 0, cabeza = 0;
  char motivo[24]{};
  uint32_t finMs = 0, id = 0;
  float kp = 0, kd = 0, ki = 0, integralMax = 0;
  uint32_t errores = 0;
  FilaLog filas[N_LOG]{};
  uint32_t hash = 0;
};

static_assert(sizeof(FilaLog) == 10,
              "Formato de muestra inesperado");
static_assert(sizeof(Registro) == 1664,
              "Formato de registro inesperado");

Registro registro, comprobacion;
Preferences memoria;

bool memoriaOK = false;
bool guardarPendiente = false;
bool falloGuardado = false;

uint32_t ultimoLogMs = 0;

void parar(const __FlashStringHelper *razon, bool fallo = false);
void pedirCero(bool controlar);

uint32_t hashRegistro(const Registro &r) {
  const uint8_t *b = reinterpret_cast<const uint8_t*>(&r);
  uint32_t h = 2166136261u;

  for (size_t i = 0; i < offsetof(Registro, hash); i++) {
    h = (h ^ b[i]) * 16777619u;
  }

  return h;
}

bool registroValido(const Registro &r) {
  return r.marca == 0x53435033 &&
         r.n <= N_LOG &&
         r.cabeza < N_LOG &&
         r.hash == hashRegistro(r);
}

int16_t cuantizar(float v, float escala) {
  if (!isfinite(v)) return 0;

  return int16_t(lroundf(
    fmaxf(-32768, fminf(32767, v * escala))
  ));
}

FilaLog codificarFila(
  uint32_t ms,
  float th,
  float om,
  float integral,
  int hz,
  uint8_t fase
) {
  return {
    uint16_t(ms),
    cuantizar(th, 100),
    cuantizar(om, 10),
    cuantizar(integral, 1),
    uint16_t(((hz + 8192) & 0x3fff) | ((fase & 3) << 14))
  };
}

void iniciarRegistro() {
  registro = Registro{};
  registro.id = esp_random();

  registro.kp = ajustes.kp;
  registro.kd = ajustes.kd;
  registro.ki = ajustes.ki;
  registro.integralMax = ajustes.integralMax;

  ultimoLogMs = 0;
}

void registrar(bool forzar = false) {
  if (estado != Estado::Armado ||
      (!forzar && millis() - ultimoLogMs < 20)) {
    return;
  }

  ultimoLogMs = millis();
  registro.finMs = millis() - inicioControlMs;

  registro.filas[registro.cabeza] = codificarFila(
    registro.finMs,
    theta,
    omega,
    controlador.integral,
    pfmActual,
    uint8_t(fase)
  );

  registro.cabeza = (registro.cabeza + 1) % N_LOG;
  if (registro.n < N_LOG) registro.n++;
}

void guardarRegistro() {
  if (!guardarPendiente || estado == Estado::Armado) return;
  guardarPendiente = false;

#ifdef RGB_BUILTIN
  rgbLedWrite(RGB_BUILTIN, 8, 0, 8);
#endif

  registro.hash = hashRegistro(registro);

  size_t escritos = memoriaOK ?
    memoria.putBytes("ensayo", &registro, sizeof(registro)) : 0;

  bool ok =
    escritos == sizeof(registro) &&
    memoria.getBytes(
      "ensayo", &comprobacion, sizeof(comprobacion)
    ) == sizeof(comprobacion) &&
    registroValido(comprobacion) &&
    !memcmp(&registro, &comprobacion, sizeof(registro));

  falloGuardado = !ok;

  Serial.printf(
    "# %s,id=%lu,n=%u,bytes=%u,libres=%u\n",
    ok ? "ENSAYO_GUARDADO_VERIFICADO" : "ERROR_GUARDADO_SOLO_RAM",
    (unsigned long)registro.id,
    registro.n,
    unsigned(escritos),
    memoriaOK ? unsigned(memoria.freeEntries()) : 0
  );

  ultimaUs = 0;
  ultimoDatoMs = millis();
  proximaUs = micros() + PERIODO_US;
}

void volcarRegistro() {
  if (estado != Estado::Desarmado &&
      estado != Estado::Fallo) {
    return;
  }

  Serial.printf(
    "# ULTIMO_ENSAYO,id=%lu,n=%u,fin_ms=%lu,motivo=%s\n",
    (unsigned long)registro.id,
    registro.n,
    (unsigned long)registro.finMs,
    registro.motivo
  );

  Serial.printf(
    "# GANANCIAS_ENSAYO,kp=%.1f,kd=%.1f,ki=%.1f,integralMax=%.1f\n",
    registro.kp, registro.kd, registro.ki, registro.integralMax
  );

  Serial.println(F(
    "t_ms,theta_deg,omega_dps,pfm_hz,fase,parada_PFM,integral_hz"
  ));

  uint16_t primero =
    registro.n == N_LOG ? registro.cabeza : 0;

  for (uint16_t i = 0; i < registro.n; i++) {
    const FilaLog &f =
      registro.filas[(primero + i) % N_LOG];

    uint32_t t = registro.finMs -
      uint16_t(uint16_t(registro.finMs) - f.ms);

    int hz = int(f.salida & 0x3fff) - 8192;
    unsigned fase = f.salida >> 14;

    Serial.printf(
      "%lu,%.2f,%.1f,%d,%u,%u,%d\n",
      (unsigned long)t,
      f.theta / 100.0f,
      f.omega / 10.0f,
      hz,
      fase,
      unsigned(hz == 0),
      f.integral
    );
  }

  ultimaUs = 0;
  ultimoDatoMs = millis();
  proximaUs = micros() + PERIODO_US;
}

void pruebaGuardado() {
  if (estado != Estado::Desarmado &&
      estado != Estado::Fallo) {
    return;
  }

  Registro prueba{};
  prueba.id = 0x54455354;
  prueba.n = 3;
  prueba.cabeza = 3;
  prueba.finMs = 45;

  strcpy(prueba.motivo, "PRUEBA_SIN_MOTOR");

  prueba.filas[0] = codificarFila(
    5, -.23f, 1.2f, -1500, -8000, 1
  );
  prueba.filas[1] = codificarFila(
    25, .45f, -2.3f, 1500, 8000, 1
  );
  prueba.filas[2] = codificarFila(
    45, 0, 0, 0, 0, 0
  );

  prueba.hash = hashRegistro(prueba);

  bool ok =
    memoriaOK &&
    memoria.putBytes(
      "prueba", &prueba, sizeof(prueba)
    ) == sizeof(prueba) &&
    memoria.getBytes(
      "prueba", &comprobacion, sizeof(comprobacion)
    ) == sizeof(comprobacion) &&
    registroValido(comprobacion) &&
    !memcmp(&prueba, &comprobacion, sizeof(prueba));

  if (memoriaOK) memoria.remove("prueba");

  Serial.println(
    ok ? F("# PRUEBA_GUARDADO_OK") : F("# PRUEBA_GUARDADO_FALLO")
  );

  ultimaUs = 0;
  ultimoDatoMs = millis();
  proximaUs = micros() + PERIODO_US;
}

void boton() {
  static bool anterior = HIGH;
  static bool estable = HIGH;
  static bool consumido = false;
  static uint32_t cambio = 0;

  bool actual = digitalRead(BOOT);

  if (actual != anterior) {
    anterior = actual;
    cambio = millis();
  }

  if (millis() - cambio < 30 || actual == estable) return;
  estable = actual;

  if (estable == LOW) {
    consumido =
      estado == Estado::Armado ||
      estado == Estado::EsperaCero ||
      estado == Estado::CapturaCero ||
      estado == Estado::EsperaArmado;

    if (consumido) parar(F("BOOT"));
  } else if (!consumido) {
    pedirCero(true);
  }
}

void indicador() {
#ifdef RGB_BUILTIN
  static uint32_t anterior = 0xffffffff;
  uint32_t color = 0x080000;

  if (estado == Estado::Armado) {
    color = 0x000800;
  } else if (estado == Estado::Calibrando) {
    color = 0x080300;
  } else if (estado == Estado::Fallo) {
    color = (millis() / 200) % 2 ? 0x080000 : 0;
  } else if (estado != Estado::Desarmado) {
    color = (millis() / 250) % 2 ? 0x000008 : 0;
  }

  if (color != anterior) {
    rgbLedWrite(
      RGB_BUILTIN,
      (color >> 16) & 255,
      (color >> 8) & 255,
      color & 255
    );
    anterior = color;
  }
#endif
}

float envolver(float x) {
  while (x > 180) x -= 360;
  while (x <= -180) x += 360;
  return x;
}

float punto(const float *a, const float *b) {
  return a[0]*b[0] + a[1]*b[1] + a[2]*b[2];
}

void quitarPFM() {
  if (salidaOK && !ledcWrite(PFM, 0)) {
    ledcDetach(PFM);
    digitalWrite(PFM, LOW);
    pinMode(PFM, OUTPUT);
    salidaOK = false;
  }

  pfmActual = 0;
}

void frenar() {
  // Primero apagar PFM.
  quitarPFM();

  // Despues conectar BREAK a GND.
  digitalWrite(FRENO, LOW);
  pinMode(FRENO, OUTPUT_OPEN_DRAIN);

  frenoSolicitado = true;
}

bool aplicarMotor(int16_t hz) {
  if (!hz) {
    frenar();
    return salidaOK;
  }

  int16_t magnitud = abs(hz);

  if (!salidaOK || magnitud < 800 || magnitud > 8000) {
    frenar();
    return false;
  }

  if (hz == pfmActual && !frenoSolicitado) return true;

  if (!pfmActual || (hz > 0) != (pfmActual > 0)) {
    quitarPFM();
    if (!salidaOK) return false;

    digitalWrite(DIR, hz > 0 ? HIGH : LOW);
  }

  // Liberar BREAK sin forzar HIGH sobre el motor.
  pinMode(FRENO, INPUT);

  if (!ledcWriteTone(PFM, magnitud)) {
    frenar();
    return false;
  }

  pfmActual = hz;
  frenoSolicitado = false;
  return true;
}

void parar(const __FlashStringHelper *razon, bool fallo) {
  bool estabaArmado = estado == Estado::Armado;

  frenar();

  if (estabaArmado) {
    fase = FaseControl::Frenado;
    registrar(true);
    registro.errores = erroresI2C;
  }

  if (estabaArmado && registro.n) {
    snprintf(
      registro.motivo,
      sizeof(registro.motivo),
      "%s",
      (const char*)razon
    );
    guardarPendiente = true;
  }

  quiereControl = false;
  controlador.reiniciar();
  fase = FaseControl::Frenado;

  if (fallo) {
    estado = Estado::Fallo;
    gyroOK = false;
    filtroOK = false;
  } else if (estado != Estado::Calibrando &&
             estado != Estado::Fallo) {
    estado = Estado::Desarmado;
  }

  Serial.print(F("# PARADA,"));
  Serial.print(razon);
  Serial.print(F(",theta_cd="));
  Serial.print(lroundf(theta * 100));
  Serial.print(F(",omega_cdps="));
  Serial.println(lroundf(omega * 100));
}

bool leerRegs(uint8_t reg, uint8_t *b, uint8_t n) {
  Wire.beginTransmission(direccionMPU);
  Wire.write(reg);

  uint8_t codigo = Wire.endTransmission(false);

  if (codigo != 0) {
    erroresI2C++;
    regError = reg;
    codigoError = codigo;
    bytesError = 0;
    return false;
  }

  uint8_t leidos = Wire.requestFrom(
    direccionMPU, n, uint8_t(true)
  );

  if (leidos != n) {
    erroresI2C++;
    regError = reg;
    codigoError = 0;
    bytesError = leidos;
    return false;
  }

  for (uint8_t i = 0; i < n; i++) {
    b[i] = Wire.read();
  }

  return true;
}

bool escribir(uint8_t reg, uint8_t v) {
  Wire.beginTransmission(direccionMPU);
  Wire.write(reg);
  Wire.write(v);
  return Wire.endTransmission() == 0;
}

bool liberarBusI2C() {
  Wire.end();

  digitalWrite(SDA_MPU, LOW);
  digitalWrite(SCL_MPU, LOW);
  pinMode(SDA_MPU, INPUT);
  pinMode(SCL_MPU, INPUT);
  delayMicroseconds(10);

  for (uint8_t i = 0; i < 9; i++) {
    pinMode(SCL_MPU, OUTPUT);
    delayMicroseconds(5);
    pinMode(SCL_MPU, INPUT);

    uint32_t t = micros();
    while (!digitalRead(SCL_MPU) &&
           micros() - t < 1000) {}

    delayMicroseconds(5);
  }

  pinMode(SDA_MPU, OUTPUT);
  delayMicroseconds(5);
  pinMode(SCL_MPU, INPUT);
  delayMicroseconds(5);
  pinMode(SDA_MPU, INPUT);
  delayMicroseconds(10);

  return digitalRead(SDA_MPU) && digitalRead(SCL_MPU);
}

bool iniciarMPU() {
  frenar();
  liberarBusI2C();

  if (!Wire.begin(SDA_MPU, SCL_MPU, 100000)) return false;
  Wire.setTimeOut(3);

  ultimaUs = 0;
  ultimoDatoMs = millis();
  proximaUs = micros() + PERIODO_US;

  for (uint8_t d = 0x68; d <= 0x69; d++) {
    direccionMPU = d;
    uint8_t id = 0;

    if (leerRegs(0x75, &id, 1) && id == 0x68) {
      if (!(escribir(0x6B, 1) &&
            escribir(0x6C, 0) &&
            escribir(0x1B, 8) &&
            escribir(0x1C, 0) &&
            escribir(0x1A, 3) &&
            escribir(0x19, 4))) {
        return false;
      }

      const uint8_t regs[] = {
        0x6B, 0x6C, 0x1B, 0x1C, 0x1A, 0x19
      };
      const uint8_t valores[] = {1, 0, 8, 0, 3, 4};

      for (uint8_t i = 0; i < 6; i++) {
        uint8_t v = 0;

        if (!leerRegs(regs[i], &v, 1) ||
            v != valores[i]) {
          return false;
        }
      }

      return true;
    }
  }

  return false;
}

// 0: error. 1: muestra nueva. 2: todavia sin dato nuevo.
uint8_t leerMuestra(Muestra &m) {
  uint8_t status = 0, b[14];

  if (!leerRegs(0x3A, &status, 1)) return 0;
  if (!(status & 1)) return 2;
  if (!leerRegs(0x3B, b, 14)) return 0;

  bool todoCero = true;

  for (uint8_t i = 0; i < 14; i++) {
    todoCero &= b[i] == 0;
  }

  if (todoCero) return 0;

  for (uint8_t i = 0; i < 3; i++) {
    m.a[i] = int16_t(
      (uint16_t(b[2*i]) << 8) | b[2*i+1]
    ) / 16384.0f;

    m.g[i] = int16_t(
      (uint16_t(b[8+2*i]) << 8) | b[9+2*i]
    ) / 65.5f;
  }

  return 1;
}

void pedirCero(bool controlar) {
  if (estado == Estado::Armado) {
    parar(F("SERIAL"));
    return;
  }

  if (!salidaOK) {
    Serial.println(F("# ERROR_PFM: reiniciar placa"));
    return;
  }

  frenar();
  quiereControl = controlar;
  inicioPeticionMs = millis();

  if (estado == Estado::Fallo) {
    if (!iniciarMPU()) {
      quiereControl = false;
      Serial.println(F("# MPU_NO_DETECTADO"));
      return;
    }

    gyroOK = false;
    filtroOK = false;
    notch.listo = false;
    estadistica.limpiar();
    estado = Estado::Calibrando;
  }

  if (estado == Estado::Calibrando) {
    Serial.println(F("# ESPERAR_GIRO_CALIBRANDO"));
    return;
  }

  estado = Estado::EsperaCero;
  inicioEstadoMs = millis();

  Serial.println(F("# CERO: mantener arista quieta"));
}

void finalizarCero() {
  float media = sumaAng / nCero;
  float var = fmaxf(
    0, sumaAng2 / nCero - media * media
  );

  bool quieta =
    var < .09f &&
    proyeccion > .65f &&
    norma > .85f && norma < 1.15f;

  for (uint8_t i = 0; i < 3; i++) {
    quieta &= estadistica.sd(i) < 3 &&
              fabsf(estadistica.media[i]) < 2.5f;
  }

  if (!quieta) {
    estado = Estado::EsperaCero;
    inicioEstadoMs = millis();
    Serial.println(F("# CERO_REINTENTANDO"));
    return;
  }

  cero = envolver(baseCaptura + media);
  angulo = cero;
  theta = 0;
  ceroOK = true;

  ultimaUs = 0;
  proximaUs = micros() + PERIODO_US;
  ultimoDatoMs = millis();

  Serial.print(F("# CERO_OK,cd="));
  Serial.println(lroundf(cero * 100));

  inicioEstadoMs = millis();
  estado = quiereControl ?
           Estado::EsperaArmado : Estado::Desarmado;
}

void procesar(const Muestra &m, uint32_t us) {
  uint32_t delta = ultimaUs ? us - ultimaUs : 0;
  ultimaUs = us;
  ultimoDatoMs = millis();
  muestras++;

  if (delta > dtMax) dtMax = delta;
  ultimaDtUs = uint16_t(min(delta, uint32_t(65535)));
  float dt = delta * 1e-6f;

  norma = sqrtf(punto(m.a, m.a));

  if (estado == Estado::Calibrando) {
    if (norma < .85f || norma > 1.15f) {
      estadistica.limpiar();
      return;
    }

    estadistica.agregar(m.g);
    if (estadistica.n < 600) return;

    bool quieto = true;

    for (uint8_t i = 0; i < 3; i++) {
      quieto &= estadistica.sd(i) < .8f &&
                fabsf(estadistica.media[i]) < 8;
    }

    if (!quieto) {
      estadistica.limpiar();
      Serial.println(F("# GIRO_REPETIR: dejar quieto"));
      return;
    }

    for (uint8_t i = 0; i < 3; i++) {
      bias[i] = estadistica.media[i];
    }

    gyroOK = true;
    filtroOK = false;
    estadistica.limpiar();
    estado = Estado::Desarmado;

    Serial.println(F("# GIRO_OK"));
    if (quiereControl) pedirCero(true);
    return;
  }

  float w[3] = {
    m.g[0] - bias[0],
    m.g[1] - bias[1],
    m.g[2] - bias[2]
  };

  omega = punto(w, U);
  otroEje = sqrtf(fmaxf(
    0, punto(w, w) - omega * omega
  ));
  omegaControl = notch.paso(omega);

  float x = punto(m.a, p);
  float y = punto(m.a, q);
  proyeccion = hypotf(x, y);

  float acc = atan2f(y, x) * 57.2957795f;

  if (!isfinite(acc) || !isfinite(omega) ||
      norma < .05f) {
    parar(F("MPU_INVALIDO"), true);
    return;
  }

  if (estado == Estado::Armado &&
      (!delta || delta > 20000)) {
    parar(F("TIEMPO"), true);
    return;
  }

  if (!filtroOK || !delta || delta > 30000) {
    angulo = acc;
    filtroOK = true;
  } else {
    float pred = envolver(angulo + omega * dt);
    float error = envolver(acc - pred);

    float confianza = constrain(
      (.20f - fabsf(norma - 1)) / .15f,
      0.0f, 1.0f
    );

    if (estado == Estado::Armado && fabsf(error) > 8) {
      confianza = 0;
    }

    angulo = envolver(
      pred + confianza * dt / (.8f + dt) * error
    );
  }

  theta = envolver(angulo - cero);

  if (estado == Estado::EsperaCero &&
      millis() - inicioEstadoMs >= 1000) {
    baseCaptura = acc;
    sumaAng = sumaAng2 = 0;
    nCero = 0;
    estadistica.limpiar();
    estado = Estado::CapturaCero;
  }

  if (estado == Estado::CapturaCero) {
    float d = envolver(acc - baseCaptura);
    sumaAng += d;
    sumaAng2 += d * d;
    nCero++;
    estadistica.agregar(w);

    if (nCero >= 200) finalizarCero();
    return;
  }

  if (estado == Estado::EsperaArmado &&
      millis() - inicioEstadoMs >= 500) {
    if (fabsf(theta) < 1 &&
        fabsf(omega) < 5 && otroEje < 15) {
      controlador.reiniciar();
      notch.reiniciar(omega);
      fase = FaseControl::Frenado;
      desdeOtroEje = 0;

      estado = Estado::Armado;
      quiereControl = false;
      inicioControlMs = millis();
      iniciarRegistro();

      Serial.println(F("# CONTROL_S3_PID: corte35"));
    }
  }

  if (estado == Estado::Armado) {
    if (fabsf(theta) > LIM_ANGULO) {
      parar(F("ANGULO35"));
      return;
    }

    if (fabsf(omega) > LIM_GIRO) {
      parar(F("GYRO350"));
      return;
    }

    if (otroEje > 35) {
      if (!desdeOtroEje) desdeOtroEje = millis();

      if (millis() - desdeOtroEje > 50) {
        parar(F("OTRO_EJE"));
        return;
      }
    } else {
      desdeOtroEje = 0;
    }

    auto s = controlador.paso(
      theta, omegaControl, dt, ajustes
    );

    fase = s.fase;

    if (!aplicarMotor(s.orden)) {
      parar(F("SALIDA"), true);
      return;
    }

    registrar();
  }
}

void telemetria() {
  if (!gyroOK || estado == Estado::Fallo ||
      muestras == ultimaTelemetriaN ||
      millis() - ultimoTextoMs < 10) {
    return;
  }

  ultimoTextoMs = millis();
  ultimaTelemetriaN = muestras;

  char texto[64];

  int n = snprintf(
    texto, sizeof(texto),
    "T,%lu,%ld,%ld,%d,%u,%u,%u,%u\n",
    (unsigned long)ultimoDatoMs,
    lroundf(theta * 100),
    lroundf(omega * 100),
    pfmActual,
    unsigned(frenoSolicitado),
    unsigned(fase),
    ultimaDtUs,
    unsigned(estado)
  );

  if (n > 0 && n < int(sizeof(texto)) &&
      Serial.availableForWrite() >= n) {
    Serial.write((uint8_t*)texto, n);
  } else {
    perdidasTelemetria++;
  }
}

void estadoSerie() {
  Serial.printf(
    "# CONFIG,kp=%.1f,kd=%.1f,ki=%.1f,integralMax=%.1f,"
    "log_bytes=%u,nvs_libres=%u,falloGuardado=%u\n",
    ajustes.kp,
    ajustes.kd,
    ajustes.ki,
    ajustes.integralMax,
    unsigned(sizeof(registro)),
    memoriaOK ? unsigned(memoria.freeEntries()) : 0,
    unsigned(falloGuardado)
  );

  Serial.print(F("# ESTADO_S3_PFM,"));
  Serial.print(uint8_t(estado));
  Serial.print(F(",MPU="));
  Serial.print(direccionMPU, HEX);
  Serial.print(F(",gyro="));
  Serial.print(gyroOK);
  Serial.print(F(",cero="));
  Serial.print(ceroOK);
  Serial.print(F(",PFM="));
  Serial.print(pfmActual);
  Serial.print(F(",parada_PFM="));
  Serial.println(frenoSolicitado);

  Serial.print(F("# DIAG,n="));
  Serial.print(muestras);
  Serial.print(F(",I2C="));
  Serial.print(erroresI2C);
  Serial.print(F(",dt_max_us="));
  Serial.print(dtMax);
  Serial.print(F(",costo_max_us="));
  Serial.print(costoMax);
  Serial.print(F(",TX_perdidas="));
  Serial.println(perdidasTelemetria);

  Serial.print(F("# BUS,reg="));
  Serial.print(regError, HEX);
  Serial.print(F(",codigo="));
  Serial.print(codigoError);
  Serial.print(F(",bytes="));
  Serial.println(bytesError);

  Serial.print(F("# INTEGRAL_HZ,"));
  Serial.println(controlador.integral, 3);

  Serial.print(F("# BIAS,"));
  for (uint8_t i = 0; i < 3; i++) {
    Serial.print(bias[i], 3);
    Serial.print(i == 2 ? '\n' : ',');
  }
}

void recuperar() {
  frenar();
  quiereControl = false;

  if (!iniciarMPU()) {
    estado = Estado::Fallo;
    Serial.println(F("# MPU_NO_DETECTADO"));
    return;
  }

  gyroOK = false;
  filtroOK = false;
  notch.listo = false;
  estadistica.limpiar();
  estado = Estado::Calibrando;

  ultimaUs = 0;
  ultimoDatoMs = millis();
  proximaUs = micros() + PERIODO_US;

  Serial.println(F("# MPU_OK: calibrando quieto 3s"));
}

void ejecutarComando(char c) {
  if (c == 'g') {
    pedirCero(true);
  } else if (c == 'c') {
    pedirCero(false);
  } else if (c == 's' || c == 'b' || c == '!') {
    parar(F("SERIAL"));
  } else if (c == 'e') {
    if (estado != Estado::Armado) estadoSerie();
  } else if (c == 'd') {
    volcarRegistro();
  } else if (c == 'j') {
    pruebaGuardado();
  } else if (c == 'r') {
    if (estado != Estado::Armado) recuperar();
  } else {
    parar(F("COMANDO"));
    Serial.println(F(
      "# g=cero+control,c=cero,s/b=parar,e=estado,"
      "r=recuperar,d=datos,j=prueba_guardado"
    ));
  }
}

void comandos() {
  static char comando = 0;
  static bool invalido = false;

  for (uint8_t i = 0; i < 8 && Serial.available(); i++) {
    char c = Serial.read();

    if (c == '!') {
      parar(F("SERIAL"));
      comando = 0;
      invalido = false;
      continue;
    }

    if (c == '\r') continue;

    if (c == '\n') {
      if (invalido) {
        parar(F("TRAMA_SERIE"));
      } else if (comando) {
        ejecutarComando(comando);
      }

      comando = 0;
      invalido = false;
    } else if (c != ' ') {
      if (comando) invalido = true;
      else comando = c;
    }
  }
}

void setup() {
  digitalWrite(PFM, LOW);
  pinMode(PFM, OUTPUT);

  digitalWrite(DIR, LOW);
  pinMode(DIR, OUTPUT);

  digitalWrite(FRENO, LOW);
  pinMode(FRENO, OUTPUT_OPEN_DRAIN);
  pinMode(BOOT, INPUT_PULLUP);

  Serial.begin(115200);

  memoriaOK = memoria.begin("cubli-pid", false);

  if (memoriaOK &&
      memoria.getBytesLength("ensayo") == sizeof(registro)) {
    memoria.getBytes("ensayo", &registro, sizeof(registro));

    if (!registroValido(registro)) {
      registro = Registro{};
    }
  }

  if (memoriaOK &&
      memoria.getBytesLength("prueba") == sizeof(comprobacion)) {
    memoria.getBytes(
      "prueba", &comprobacion, sizeof(comprobacion)
    );

    Serial.println(
      registroValido(comprobacion) &&
      comprobacion.id == 0x54455354 ?
      F("# PRUEBA_PERSISTENCIA_OK") :
      F("# PRUEBA_PERSISTENCIA_FALLO")
    );

    memoria.remove("prueba");
  }

  salidaOK = ledcAttach(PFM, 1000, 10);
  frenar();

  float k = sqrtf(1 - U[2]*U[2]);

  p[0] = -U[2]*U[0] / k;
  p[1] = -U[2]*U[1] / k;
  p[2] = (1 - U[2]*U[2]) / k;

  q[0] = p[1]*U[2] - p[2]*U[1];
  q[1] = p[2]*U[0] - p[0]*U[2];
  q[2] = p[0]*U[1] - p[1]*U[0];

  Serial.println(F(
    "# S3_PID_BREAK_REGISTRO_V2: BOOT o g para cero+control."
  ));

  Serial.println(F(
    "# T,t_ms,theta_cdeg,omega_cdps,pfm_hz,"
    "parada_PFM,fase,dt_us,estado"
  ));

  if (!salidaOK) {
    estado = Estado::Fallo;
    Serial.println(F("# ERROR_PFM"));
  } else {
    recuperar();
  }
}

void loop() {
  boton();
  comandos();

  uint32_t ahora = micros();

  if (estado != Estado::Fallo &&
      int32_t(ahora - proximaUs) >= 0) {
    proximaUs += PERIODO_US;

    if (int32_t(ahora - proximaUs) >
        int32_t(PERIODO_US)) {
      proximaUs = ahora + PERIODO_US;
    }

    uint32_t inicio = micros();
    Muestra m;
    uint8_t r = leerMuestra(m);

    if (r == 1) {
      procesar(m, micros());
    } else if (r == 0) {
      parar(F("I2C"), true);
    }

    uint32_t costo = micros() - inicio;
    if (costo > costoMax) costoMax = costo;
  }

  if (estado != Estado::Fallo &&
      millis() - ultimoDatoMs >
      (estado == Estado::Armado ? 20UL : 200UL)) {
    parar(F("SIN_DATOS"), true);
  }

  if ((estado == Estado::EsperaCero ||
       estado == Estado::CapturaCero ||
       estado == Estado::EsperaArmado) &&
      millis() - inicioPeticionMs > 15000) {
    parar(F("CERO_TIEMPO"));
  }

  guardarRegistro();
  indicador();
  telemetria();
}