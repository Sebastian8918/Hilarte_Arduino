// =====================================================
// HIL-ARTE - FIRMWARE COMPLETO
// Arduino UNO + CNC Shield V3
// LCD I2C 16x2 | Joystick | microSD
//
// X: NEMA17 lineal con TMC2208
// Y: NEMA17 de hilado con TMC2208
// Z: DM556 + NEMA23
// =====================================================

#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <SPI.h>
#include <SD.h>

// =====================================================
// PINES LCD / JOYSTICK / SD
// =====================================================

LiquidCrystal_I2C lcd(0x26, 16, 2);

const int CS_SD  = 10;
const int PIN_X  = A0;
const int PIN_Y  = A1;
const int PIN_SW = A2;

// =====================================================
// PINES CNC SHIELD
// =====================================================

#define STEP_X       2
#define STEP_Y       3
#define PUL_DM556    4

#define DIR_X        5
#define DIR_Y        6
#define DIR_DM556    7

#define EN_TMC       8
#define LIMIT_X      9

// NOTA: ajusta estos defines al pin físico real de tu shield.

// =====================================================
// PARÁMETROS MOTORES
// =====================================================

// --- NEMA17 lineal (eje X) ---
const int  VEL_X_US       = 120;

const long PASOS_AVANCE_200 = 28500;   // pasos de referencia para lienzo de 200 mm

const byte X_AVANZAR      = HIGH;
const byte X_RETROCEDER   = LOW;

// --- NEMA17 hilado (eje Y) ---
const int  VEL_HILADO_US  = 400;
const long PASOS_HILADO   = 1200;
const byte HILADO_BAJAR   = LOW;
const byte HILADO_SUBIR   = HIGH;

// --- NEMA23 / DM556 (eje Z, lienzo) ---
int   puntosLienzo         = 150;  // se sobreescribe con numPuntos al iniciar hilado
const int   PULSOS_MOTOR_REV   = 8000;
const float RELACION_REDUCTOR  = 5.0;

// Velocidad
const int   VEL_MAX_US         = 20;      // NO modificar
const byte  VEL_DM556_PORC     = 70;     // 100%=máxima, 50%=media, etc.

const byte  DM_HORARIO         = HIGH;
const byte  DM_ANTIHORARIO     = LOW;

// --- Pasos por iteración en giro manual (Modo Libre / Ajuste Inicial) ---
const int   ML_PASOS_LIENZO    = 8;   // pasos DM556 por iteracion
const int   ML_PASOS_HILADO    = 4;   // pasos NEMA17-Y por iteracion

// --- Rango del diámetro editable en Modo Libre ---
const int   DIAMETRO_MIN       = 10;
const int   DIAMETRO_MAX       = 60;

// =====================================================
// ESTADO DE MÁQUINA
// =====================================================

enum Estado : uint8_t {
  MENU_PRINCIPAL,
  LISTA_ARCHIVOS,
  HILANDO,
  MODO_LIBRE,
  CALIBRAR,
  AJUSTE_INICIAL,
  AJUSTE_DIAMETRO
};

Estado estadoActual = MENU_PRINCIPAL;

// =====================================================
// MENÚ PRINCIPAL
// =====================================================

const char mOpc0[] PROGMEM = "Archivos";
const char mOpc1[] PROGMEM = "Modo libre";
const char mOpc2[] PROGMEM = "Calibrar";

const char* const menuOpciones[] PROGMEM = { mOpc0, mOpc1, mOpc2 };
const uint8_t MENU_TOTAL = 3;

uint8_t menuActual  = 0;
uint8_t menuVentana = 0;

// =====================================================
// MICRO SD
// =====================================================

bool sdLista = false;

const uint8_t MAX_ARCHIVOS = 10;
char     archivos[MAX_ARCHIVOS][13];
uint8_t  totalArchivos  = 0;
uint8_t  archivoActual  = 0;
uint8_t  archivoVentana = 0;

char archivoElegido[13];

// =====================================================
// HILADO
// =====================================================

int  diametro  = 0;
int  numPuntos = 0;

int totalLineas = 0;
int lineaActual = 0;

File archivoSD;
bool archivoAbierto = false;

// Estado del lienzo y del hilado
float pasosPorPunto  = 0;
int   puntoActual    = 0;    // posición lógica del lienzo
bool  hiladoAbajo    = false;
int   indiceSecuencia = 0;   // índice del próximo punto a leer

uint32_t pasosTotales = 0;   // para mostrar avance en LCD

bool hiladoPausado = false;

unsigned long tiempoInicioHilado = 0;
unsigned long tiempoFinalHilado = 0;

// =====================================================
// PROTOCOLO SERIAL (sincronizacion con la PC)
// =====================================================

enum Origen : uint8_t { LOCAL, REMOTO };
Origen origenTrabajo = LOCAL;

int totalLineasRemoto = 0;   // totalLineas recibido por HILAR: cuando origen es REMOTO

// =====================================================
// JOYSTICK
// =====================================================

unsigned long tUltimoMov = 0;
const unsigned long MOV_INTERVALO = 250;

// =====================================================
// SETUP
// =====================================================

void setup() {
  Serial.begin(9600);

  // Joystick
  pinMode(PIN_SW, INPUT_PULLUP);
  pinMode(CS_SD, OUTPUT);
  digitalWrite(CS_SD, HIGH);

  // Motores
  pinMode(STEP_X,    OUTPUT);
  pinMode(DIR_X,     OUTPUT);
  pinMode(STEP_Y,    OUTPUT);
  pinMode(DIR_Y,     OUTPUT);
  pinMode(PUL_DM556, OUTPUT);
  pinMode(DIR_DM556, OUTPUT);
  pinMode(EN_TMC,    OUTPUT);
  pinMode(LIMIT_X,   INPUT_PULLUP);

  digitalWrite(STEP_X,    LOW);
  digitalWrite(STEP_Y,    LOW);
  digitalWrite(PUL_DM556, HIGH);  // reposo ánodo común
  digitalWrite(EN_TMC,    HIGH);  // deshabilitado

  // LCD
  lcd.init();
  lcd.backlight();
  lcd.noCursor();
  lcd.noBlink();

  // Splash
  lcd.clear();
  lcd.setCursor(3, 0); lcd.print(F("HIL-ARTE"));
  lcd.setCursor(2, 1); lcd.print(F("String Art"));
  delay(1600);

  mostrarMenuPrincipal();
}

// =====================================================
// LOOP
// =====================================================

void loop() {
  procesarSerial();

  int8_t dY = leerY();
  int8_t dX = leerX();

  switch (estadoActual) {
    case MENU_PRINCIPAL:   loopMenu(dY, dX);        break;
    case LISTA_ARCHIVOS:   loopArchivos(dY, dX);    break;
    case HILANDO:          loopHilando(dX);         break;
    case MODO_LIBRE:       loopModoLibre(dX);       break;
    case CALIBRAR:         loopCalibrar(dX);        break;
    case AJUSTE_INICIAL:   loopAjusteInicial(dX);   break;
    case AJUSTE_DIAMETRO:  loopAjusteDiametro(dY, dX); break;
  }
}

// =====================================================
// MENÚ PRINCIPAL
// =====================================================

void mostrarMenuPrincipal() {
  lcd.clear();
  char buf[13];

  for (uint8_t fila = 0; fila < 2; fila++) {
    uint8_t idx = menuVentana + fila;
    if (idx >= MENU_TOTAL) break;

    lcd.setCursor(0, fila);
    lcd.print(idx == menuActual ? F("> ") : F("  "));

    strcpy_P(buf, (char*)pgm_read_word(&menuOpciones[idx]));
    lcd.print(buf);
  }
}

void loopMenu(int8_t dY, int8_t dX) {
  if (dY != 0) {
    menuActual = (menuActual + dY + MENU_TOTAL) % MENU_TOTAL;
    ajustarVentana(menuActual, menuVentana, MENU_TOTAL);
    mostrarMenuPrincipal();
  }

  if (dX == 1) {
    switch (menuActual) {
      case 0: entrarAArchivos();                            break;
      case 1: irA(AJUSTE_DIAMETRO, mostrarAjusteDiametro);  break;
      case 2: irA(CALIBRAR,   mostrarCalibrar);             break;
    }
  }
}

// =====================================================
// LISTA ARCHIVOS
// =====================================================

void entrarAArchivos() {
  lcd.clear();
  lcd.setCursor(0, 0); lcd.print(F("Leyendo SD..."));

  sdLista = false;

  if (!SD.begin(CS_SD)) {
    lcd.clear();
    lcd.setCursor(0, 0); lcd.print(F("Error microSD"));
    lcd.setCursor(0, 1); lcd.print(F("< volver"));
    totalArchivos = 0;
    estadoActual = LISTA_ARCHIVOS;
    enviarEstado();
    return;
  }

  sdLista = true;
  cargarArchivos();

  archivoActual  = 0;
  archivoVentana = 0;
  estadoActual   = LISTA_ARCHIVOS;

  mostrarListaArchivos();
  enviarEstado();
}

void cargarArchivos() {
  totalArchivos = 0;

  File root = SD.open(F("/"));
  if (!root) return;

  while (totalArchivos < MAX_ARCHIVOS) {
    File f = root.openNextFile();
    if (!f) break;

    if (!f.isDirectory()) {
      const char* nom = f.name();
      if (nom[0] == '/') nom++;

      strncpy(archivos[totalArchivos], nom, 12);
      archivos[totalArchivos][12] = '\0';
      totalArchivos++;
    }
    f.close();
  }
  root.close();
}

void mostrarListaArchivos() {
  lcd.clear();

  if (!sdLista) {
    lcd.setCursor(0, 0); lcd.print(F("Error microSD"));
    lcd.setCursor(0, 1); lcd.print(F("< volver"));
    return;
  }

  if (totalArchivos == 0) {
    lcd.setCursor(0, 0); lcd.print(F("Sin archivos"));
    lcd.setCursor(0, 1); lcd.print(F("< volver"));
    return;
  }

  for (uint8_t fila = 0; fila < 2; fila++) {
    uint8_t idx = archivoVentana + fila;
    if (idx >= totalArchivos) break;

    lcd.setCursor(0, fila);
    lcd.print(idx == archivoActual ? F("> ") : F("  "));
    lcdPrintN(archivos[idx], 14);
  }
}

void loopArchivos(int8_t dY, int8_t dX) {
  if (dX == -1) { irA(MENU_PRINCIPAL, mostrarMenuPrincipal); return; }

  if (!sdLista || totalArchivos == 0) return;

  if (dY != 0) {
    archivoActual = (archivoActual + dY + totalArchivos) % totalArchivos;
    ajustarVentana(archivoActual, archivoVentana, totalArchivos);
    mostrarListaArchivos();
  }

  if (dX == 1) seleccionarArchivo();
}

void seleccionarArchivo() {
  strncpy(archivoElegido, archivos[archivoActual], 12);
  archivoElegido[12] = '\0';

  lcd.clear();
  lcd.setCursor(0, 0); lcd.print(F("Leyendo:"));
  lcd.setCursor(0, 1); lcdPrintN(archivoElegido, 16);
  delay(600);

  if (!leerEncabezado()) {
    lcd.clear();
    lcd.setCursor(0, 0); lcd.print(F("Archivo invalido"));
    delay(1500);
    mostrarListaArchivos();
    return;
  }

  // Resumen antes de hilar
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print(F("D:")); lcd.print(diametro);
  lcd.print(F(" P:")); lcd.print(numPuntos);
  lcd.setCursor(0, 1); lcd.print(F("> Comenzar"));

  while (true) {
    int8_t dx = leerX();
    if (dx ==  1) { origenTrabajo = LOCAL; iniciarHilado(); return; }
    if (dx == -1) { mostrarListaArchivos(); return; }
  }
}

// =====================================================
// ENCABEZADO DEL ARCHIVO
// Formato: <diámetro>,<numPuntos>,<p0>,<p1>,...
// =====================================================

bool leerEncabezado() {
  File f = SD.open(archivoElegido);
  if (!f) return false;

  bool ok = leerNumero(f, diametro) && leerNumero(f, numPuntos);
  f.close();

  return (ok && diametro > 0 && numPuntos > 0);
}


// =====================================================
// CUENTA LINEAS REALES DE LA SECUENCIA
// Formato archivo: diametro, numPuntos, p0,p1,p2,p3...
// 2 puntos = 1 linea
// =====================================================

int contarLineasArchivo() {

  File f = SD.open(archivoElegido);
  if(!f) return 0;

  int numeroCampo = 0;
  int puntos = 0;

  // Saltar diámetro y cantidad de puntos
  while(f.available() && numeroCampo < 2){

    char c = f.read();

    if(c == ',' || c == '\n')
      numeroCampo++;
  }


  // Contar números restantes (secuencia)
  while(f.available()){

    char c = f.read();

    if(c >= '0' && c <= '9'){

      puntos++;

      while(f.available()){

        char n = f.peek();

        if(n >= '0' && n <= '9')
          f.read();
        else
          break;
      }
    }
  }


  f.close();

  return puntos / 2;
}


// =====================================================
// INICIAR HILADO
// Hace homing, abre el archivo y entra al estado HILANDO
// =====================================================

void iniciarHilado() {
  // --- HOMING ---
  lcd.clear();
  lcd.setCursor(0, 0); lcd.print(F("Homing..."));
  lcd.setCursor(0, 1); lcd.print(F("Por favor espera"));

  if (!homingNema17()) {
    lcd.clear();
    lcd.setCursor(0, 0); lcd.print(F("Error homing"));
    delay(2000);
    mostrarListaArchivos();
    return;
  }

  // --- AJUSTE MANUAL DEL PUNTO 0 ---
  // En vez de seguir directo al hilado, dejamos que el usuario
  // gire el lienzo a mano hasta ubicar con precisión el punto 0.
  digitalWrite(EN_TMC, LOW);   // habilitar motores para poder girar
  irA(AJUSTE_INICIAL, mostrarAjusteInicial);
}

// =====================================================
// CONFIRMAR INICIO DE HILADO
// Se llama cuando el usuario confirma el punto 0 ajustado
// manualmente en AJUSTE_INICIAL. Continúa el flujo que antes
// seguía directo dentro de iniciarHilado().
// =====================================================

void confirmarInicioHilado() {
  // La posición física actual pasa a ser el punto lógico 0
  puntoActual = 0;

  // El total de puntos del lienzo (puntosLienzo) viene de numPuntos:
  // si es LOCAL, se leyó en leerEncabezado() al seleccionar el archivo;
  // si es REMOTO, lo mandó la PC en el comando HILAR.
  puntosLienzo = numPuntos;

  if (origenTrabajo == LOCAL) {
    // --- ABRIR ARCHIVO ---
    if (archivoAbierto) { archivoSD.close(); archivoAbierto = false; }

    archivoSD = SD.open(archivoElegido);
    if (!archivoSD) {
      lcd.clear();
      lcd.setCursor(0, 0); lcd.print(F("No abre archivo"));
      delay(1400);
      mostrarListaArchivos();
      estadoActual = LISTA_ARCHIVOS;
      enviarEstado();
      return;
    }

    archivoAbierto = true;

    // Saltar encabezado (diámetro y numPuntos ya se leyeron antes)
    int tmp;
    leerNumero(archivoSD, tmp);
    leerNumero(archivoSD, tmp);

    totalLineas = contarLineasArchivo();
  } else {
    // REMOTO: no hay archivo que contar, la PC ya nos dijo el total
    totalLineas = totalLineasRemoto;
  }

  // --- ESTADO INICIAL ---
  // puntoActual ya quedó en 0 al confirmar el ajuste manual
  pasosPorPunto    = (PULSOS_MOTOR_REV * RELACION_REDUCTOR) / (float)puntosLienzo;
  hiladoAbajo      = false;
  indiceSecuencia  = 0;
  pasosTotales = 0;

  lineaActual = 0;

  hiladoPausado = false;

  tiempoInicioHilado = millis();

  // Leer punto 0 (posición inicial del lienzo): de la SD si es LOCAL,
  // por Serial (PIDE_PUNTO / PUNTO:) si es REMOTO
  int primerPunto;
  if (!leerPunto(primerPunto)) {
    lcd.clear();
    lcd.setCursor(0, 0); lcd.print(F("Archivo vacio"));
    if (origenTrabajo == LOCAL) cerrarArchivoSD();
    delay(1500);
    mostrarListaArchivos();
    estadoActual = LISTA_ARCHIVOS;
    enviarEstado();
    return;
  }

  // Mover lienzo al punto inicial (punto 0)
  if (!moverLienzoAlPunto(primerPunto)) {
      cancelarHilado();
      return;
  }

  // Pulso inicial idéntico al doc 2:
  // bajar 0 pasos (carga hilo), subir 500 (o los tuyos: 650)
  if (!moverHiladoPasos(HILADO_BAJAR, 0)) {   // ← ajusta si usas 1200
      cancelarHilado(); return;
  }
  delay(200);
  if (!moverHiladoPasos(HILADO_SUBIR, 650)) {
      cancelarHilado(); return;
  }
  hiladoAbajo = false;   // después de subir, estamos arriba

  indiceSecuencia = 1;   // el índice 0 ya fue consumido
  estadoActual = HILANDO;
  mostrarPasoHilado();
  enviarEstado();
}

// =====================================================
// AJUSTE MANUAL DEL PUNTO 0
// Tras el homing, el usuario gira el lienzo a mano (joystick,
// giro continuo) hasta ubicar con precisión el punto 0 real.
// No se trackean los pasos: al confirmar con SW, la posición
// física actual pasa a ser el punto lógico 0.
//
// El giro es libre en ambos sentidos (izquierda/derecha del
// joystick); no hay opción de cancelar aquí, solo confirmar
// con SW.
// =====================================================

void mostrarAjusteInicial() {
  lcd.clear();
  lcd.setCursor(0, 0); lcd.print(F("Ajusta punto 0"));
  lcd.setCursor(0, 1); lcd.print(F("SW = OK"));
}

void loopAjusteInicial(int8_t dX) {
  // Confirmar punto 0 y continuar con el hilado
  if (swPresionado()) {
    confirmarInicioHilado();
    return;
  }

  // Giro continuo y libre del lienzo en ambos sentidos
  // (idéntico al de MODO_LIBRE)
  int vx = analogRead(PIN_X);

  if (vx > 750) {
    digitalWrite(DIR_DM556, DM_HORARIO);
    for (int i = 0; i < ML_PASOS_LIENZO; i++) {
      digitalWrite(PUL_DM556, LOW);
      delayMicroseconds(5);
      digitalWrite(PUL_DM556, HIGH);
      delayMicroseconds(obtenerDelayDM556());
    }
  }
  else if (vx < 250) {
    digitalWrite(DIR_DM556, DM_ANTIHORARIO);
    for (int i = 0; i < ML_PASOS_LIENZO; i++) {
      digitalWrite(PUL_DM556, LOW);
      delayMicroseconds(5);
      digitalWrite(PUL_DM556, HIGH);
      delayMicroseconds(obtenerDelayDM556());
    }
  }

  delayMicroseconds(200);
}

// =====================================================
// LOOP HILANDO
// Lee UN punto por iteración del loop() → RAM mínima
// =====================================================

void loopHilando(int8_t dX) {

  if(hiladoPausado){

    if(dX == -1){
      cancelarHilado();
      return;
    }

    if(digitalRead(PIN_SW)==LOW){

      delay(300);
      hiladoPausado=false;
      mostrarPasoHilado();
      enviarEstado();
    }

    return;
  }


  if(digitalRead(PIN_SW)==LOW){

    delay(300);

    hiladoPausado=true;

    lcd.clear();
    lcd.setCursor(0,0);
    lcd.print(F("-- PAUSA --"));

    lcd.setCursor(0,1);
    lcd.print(F("SW=cont <cancel"));

    enviarEstado();

    return;
  }


  if(dX==-1){

    cancelarHilado();
    return;
  }


  if(lineaActual >= totalLineas){

    terminarHilado();
    return;
  }


  int destino;


  if(!leerPunto(destino)){

    terminarHilado();
    return;
  }


  moverLienzoAlPunto(destino);


  if(!moverHilado(HILADO_BAJAR)){

    cancelarHilado();
    return;
  }


  delay(150);


  if(!leerPunto(destino)){

    terminarHilado();
    return;
  }


  moverLienzoAlPunto(destino);


  if(!moverHilado(HILADO_SUBIR)){

    cancelarHilado();
    return;
  }


  delay(150);


  lineaActual++;

  pasosTotales++;


  mostrarPasoHilado();
  enviarProgreso();

}

void mostrarPasoHilado(){

    lcd.clear();

    lcd.setCursor(0,0);

    lcd.print(F("Linea "));
    lcd.print(lineaActual + 1);   // <-- Mostrar desde 1
    lcd.print(F("/"));
    lcd.print(totalLineas);

    lcd.setCursor(0,1);

    lcd.print(F("Pto:"));
    lcd.print(puntoActual);

    lcd.print(F(" SW=pausa"));

}

void cancelarHilado() {
  if (origenTrabajo == LOCAL) cerrarArchivoSD();
  detenerTodo();
  lcd.clear();
  lcd.setCursor(0, 0); lcd.print(F("Cancelado"));
  delay(1000);
  mostrarListaArchivos();
  estadoActual = LISTA_ARCHIVOS;
  origenTrabajo = LOCAL;
  enviarEstado();
}

void terminarHilado(){

  if(hiladoAbajo)
    moverHilado(HILADO_SUBIR);


  if (origenTrabajo == LOCAL) cerrarArchivoSD();

  detenerTodo();


  tiempoFinalHilado = millis();


  lcd.clear();

  lcd.setCursor(0,0);

  lcd.print(F("HILADO OK"));


  lcd.setCursor(0,1);

  lcd.print(F("L:"));
  lcd.print(totalLineas);

  lcd.print(F(" "));
  lcd.print((tiempoFinalHilado-tiempoInicioHilado)/1000);

  lcd.print(F("s"));

  Serial.println(F("ESTADO:COMPLETADO"));

  while(true){

    procesarSerial();   // permitir STATUS? mientras se espera el boton

    if(digitalRead(PIN_SW)==LOW){

      delay(300);

      origenTrabajo = LOCAL;
      irA(MENU_PRINCIPAL,mostrarMenuPrincipal);

      break;

    }

  }

}


void cerrarArchivoSD() {
  if (archivoAbierto) {
    archivoSD.close();
    archivoAbierto = false;
  }
}

// =====================================================
// PROTOCOLO SERIAL
// Comandos PC -> Arduino: HILAR:, PAUSA, REANUDAR, CANCELAR, STATUS?
// Reportes Arduino -> PC: OK, OCUPADO, ERROR:, ESTADO:, PROGRESO:, PIDE_PUNTO
// =====================================================

bool maquinaLibre() {
  return (estadoActual == MENU_PRINCIPAL || estadoActual == LISTA_ARCHIVOS);
}

const char* nombreEstado(Estado e) {
  switch (e) {
    case MENU_PRINCIPAL:  return "MENU_PRINCIPAL";
    case LISTA_ARCHIVOS:  return "LISTA_ARCHIVOS";
    case HILANDO:         return hiladoPausado ? "PAUSADO" : "HILANDO";
    case MODO_LIBRE:      return "MODO_LIBRE";
    case CALIBRAR:        return "CALIBRAR";
    case AJUSTE_INICIAL:  return "AJUSTE_INICIAL";
    case AJUSTE_DIAMETRO: return "AJUSTE_DIAMETRO";
    default:              return "DESCONOCIDO";
  }
}

void enviarProgreso() {
  Serial.print(F("PROGRESO:"));
  Serial.print(lineaActual);
  Serial.print(F("/"));
  Serial.println(totalLineas);
}

void enviarEstado() {
  Serial.print(F("ESTADO:"));
  Serial.println(nombreEstado(estadoActual));
  if (estadoActual == HILANDO) enviarProgreso();
}

// Pide el siguiente punto de la secuencia, sin importar el origen:
// LOCAL  -> lo lee del archivo abierto en la SD (igual que siempre)
// REMOTO -> lo pide a la PC por Serial y espera la respuesta (streaming,
//           igual que la SD: nunca guarda mas de un punto en memoria)
bool leerPunto(int &valor) {
  if (origenTrabajo == LOCAL) {
    return leerNumero(archivoSD, valor);
  }

  Serial.println(F("PIDE_PUNTO"));

  unsigned long t0 = millis();
  while (millis() - t0 < 5000UL) {
    if (Serial.available()) {
      String resp = Serial.readStringUntil('\n');
      resp.trim();
      if (resp.startsWith("PUNTO:")) {
        valor = resp.substring(6).toInt();
        return true;
      }
      if (resp == "CANCELAR") {
        cancelarHilado();
        Serial.println(F("OK"));
        return false;
      }
      // cualquier otro mensaje inesperado mientras se espera el punto
      // se ignora (por ejemplo un STATUS? suelto)
    }
  }

  return false;  // timeout: se trata igual que "fin de secuencia"
}

// Arranca un trabajo pedido desde la PC: mismos pasos que arrancar desde
// la SD (homing -> AJUSTE_INICIAL -> confirmarInicioHilado), solo que el
// origen queda marcado como REMOTO para que loopHilando() pida los puntos
// por Serial en vez de leerlos del archivo.
void iniciarHiladoRemoto(int d, int np, int tl) {
  diametro          = d;
  numPuntos         = np;
  totalLineasRemoto = tl;
  origenTrabajo     = REMOTO;
  iniciarHilado();
}

void manejarComandoSerial(String cmd) {
  if (cmd.length() == 0) return;

  if (cmd == "STATUS?") {
    enviarEstado();
    return;
  }

  if (cmd == "PAUSA") {
    if (estadoActual == HILANDO && !hiladoPausado) {
      hiladoPausado = true;
      lcd.clear();
      lcd.setCursor(0, 0); lcd.print(F("-- PAUSA --"));
      lcd.setCursor(0, 1); lcd.print(F("SW=cont <cancel"));
      Serial.println(F("OK"));
      enviarEstado();
    } else {
      Serial.println(F("ERROR:no_hilando"));
    }
    return;
  }

  if (cmd == "REANUDAR") {
    if (estadoActual == HILANDO && hiladoPausado) {
      hiladoPausado = false;
      mostrarPasoHilado();
      Serial.println(F("OK"));
      enviarEstado();
    } else {
      Serial.println(F("ERROR:no_pausado"));
    }
    return;
  }

  if (cmd == "CANCELAR") {
    if (estadoActual == HILANDO || estadoActual == AJUSTE_INICIAL) {
      cancelarHilado();
      Serial.println(F("OK"));
    } else {
      Serial.println(F("ERROR:no_hilando"));
    }
    return;
  }

  if (cmd.startsWith("HILAR:")) {
    if (!maquinaLibre()) {
      Serial.println(F("OCUPADO"));
      return;
    }

    String datos = cmd.substring(6);
    int c1 = datos.indexOf(',');
    int c2 = datos.indexOf(',', c1 + 1);

    if (c1 < 0 || c2 < 0) {
      Serial.println(F("ERROR:formato"));
      return;
    }

    int d  = datos.substring(0, c1).toInt();
    int np = datos.substring(c1 + 1, c2).toInt();
    int tl = datos.substring(c2 + 1).toInt();

    if (d <= 0 || np <= 0 || tl <= 0) {
      Serial.println(F("ERROR:datos_invalidos"));
      return;
    }

    Serial.println(F("OK"));
    iniciarHiladoRemoto(d, np, tl);
    return;
  }

  Serial.println(F("ERROR:comando_desconocido"));
}

void procesarSerial() {
  if (!Serial.available()) return;
  String linea = Serial.readStringUntil('\n');
  linea.trim();
  manejarComandoSerial(linea);
}

// =====================================================
// AJUSTE DE DIÁMETRO (previo a Modo Libre)
//
// Pantalla tipo "_ _" con 2 dígitos (decenas y unidades).
// Joystick Y: sube/baja el dígito seleccionado.
//   Arriba (dY=+1) incrementa el valor, abajo (dY=-1) lo reduce.
// Joystick X: cambia de dígito (izq=decenas, der=unidades);
//             estando en decenas, izq de nuevo = salir al menú.
// Botón SW:   confirma y pasa a Modo Libre (con homing incluido).
// El dígito seleccionado parpadea.
// =====================================================

int     mlDiametroTemp = 20;   // valor en edición
uint8_t mlDigitoSel    = 0;    // 0 = decenas, 1 = unidades

bool blinkVisible   = true;
unsigned long tBlinkDigito = 0;
const unsigned long BLINK_INTERVALO = 400;

void mostrarAjusteDiametro() {
  // Precarga el último diámetro usado (diametro esta en mm, aqui se muestra en cm)
  int diametroCm = diametro / 10;
  mlDiametroTemp = (diametroCm >= DIAMETRO_MIN && diametroCm <= DIAMETRO_MAX)
                     ? diametroCm : 20;
  mlDigitoSel = 0;
  reiniciarBlink();
  dibujarAjusteDiametro();
}

void dibujarAjusteDiametro() {
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print(F("Ajustar diametro"));

  int decenas  = mlDiametroTemp / 10;
  int unidades = mlDiametroTemp % 10;

  lcd.setCursor(0, 1);

  if (mlDigitoSel == 0 && !blinkVisible) lcd.print(' ');
  else                                    lcd.print(decenas);

  if (mlDigitoSel == 1 && !blinkVisible) lcd.print(' ');
  else                                    lcd.print(unidades);

  lcd.print(F("cm  SW=ok"));
}

void reiniciarBlink() {
  blinkVisible  = true;
  tBlinkDigito  = millis();
}

void actualizarBlinkDigito() {
  if (millis() - tBlinkDigito >= BLINK_INTERVALO) {
    tBlinkDigito = millis();
    blinkVisible = !blinkVisible;
    dibujarAjusteDiametro();
  }
}

void loopAjusteDiametro(int8_t dY, int8_t dX) {
  // Salir al menú principal (parado en decenas + izquierda otra vez)
  if (dX == -1 && mlDigitoSel == 0) {
    irA(MENU_PRINCIPAL, mostrarMenuPrincipal);
    return;
  }

  // Cambiar de dígito
  if (dX == 1 && mlDigitoSel == 0) {
    mlDigitoSel = 1;
    reiniciarBlink();
    dibujarAjusteDiametro();
    return;
  }
  if (dX == -1 && mlDigitoSel == 1) {
    mlDigitoSel = 0;
    reiniciarBlink();
    dibujarAjusteDiametro();
    return;
  }

  // Cambiar el valor del dígito seleccionado
  // Arriba (dY=+1) sube el valor, abajo (dY=-1) lo baja.
  if (dY != 0) {
    int delta = (mlDigitoSel == 0) ? 10 : 1;   // decenas mueve de 10 en 10
    mlDiametroTemp = constrain(mlDiametroTemp - dY * delta, DIAMETRO_MIN, DIAMETRO_MAX);
    reiniciarBlink();
    dibujarAjusteDiametro();
    return;
  }

  // Confirmar y pasar a Modo Libre (que hace su propio homing)
  if (swPresionado()) {
    diametro = mlDiametroTemp * 10;  // mlDiametroTemp esta en cm (10-60), diametro se guarda en mm
    irA(MODO_LIBRE, mostrarModoLibre);
    return;
  }

  actualizarBlinkDigito();
}

// =====================================================
// MODO LIBRE
//
// Al entrar: homing automatico
// Joystick derecha  → lienzo horario (continuo)
// Joystick izquierda→ lienzo antihorario (continuo)
// Joystick arriba   → subir boquilla (un movimiento)
// Joystick abajo    → bajar boquilla (un movimiento)
// Boton SW          → pausa → [ < salir | SW continuar ]
// =====================================================

bool mlHiladoAbajo  = false;
bool mlPausado      = false;

// Debounce simple para el boton SW en modo libre
unsigned long tUltimoSW = 0;
const unsigned long SW_DEBOUNCE = 400;

bool swPresionado() {
  if (digitalRead(PIN_SW) == LOW && millis() - tUltimoSW > SW_DEBOUNCE) {
    tUltimoSW = millis();
    return true;
  }
  return false;
}

void mostrarModoLibre() {
  // --- HOMING al entrar en modo libre ---
  lcd.clear();
  lcd.setCursor(0, 0); lcd.print(F("Calibrando..."));
  lcd.setCursor(0, 1); lcd.print(F("Por favor espera"));

  if (!homingNema17()) {
    lcd.clear();
    lcd.setCursor(0, 0); lcd.print(F("Error homing"));
    delay(2000);
    irA(MENU_PRINCIPAL, mostrarMenuPrincipal);
    return;
  }

  mlHiladoAbajo = false;
  mlPausado     = false;

  digitalWrite(EN_TMC, LOW);   // habilitar motores

  dibujarLCDLibre();
}

void dibujarLCDLibre() {
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print(mlHiladoAbajo ? F("v abajo ") : F("^ arriba"));
  lcd.setCursor(0, 1);
  lcd.print(F("[SW]=pausa"));
}

void dibujarLCDPausa() {
  lcd.clear();
  lcd.setCursor(0, 0); lcd.print(F("-- PAUSA --"));
  lcd.setCursor(0, 1); lcd.print(F("<salir  SW=cont"));
}

void loopModoLibre(int8_t dX) {

  // ---- MODO PAUSADO ----
  if (mlPausado) {
    // Salir al menu
    if (dX == -1) {
      digitalWrite(EN_TMC, HIGH);
      irA(MENU_PRINCIPAL, mostrarMenuPrincipal);
      return;
    }
    // Reanudar con SW
    if (swPresionado()) {
      mlPausado = false;
      dibujarLCDLibre();
    }
    return;   // no mover motores mientras esta pausado
  }

  // ---- MODO ACTIVO ----

  // Entrar en pausa con SW
  if (swPresionado()) {
    mlPausado = true;
    dibujarLCDPausa();
    return;
  }

  // Leer ADC crudo (sin debounce → movimiento continuo)
  int vx = analogRead(PIN_X);
  int vy = analogRead(PIN_Y);

  // --- Lienzo: eje X del joystick ---
  if (vx > 750) {
    digitalWrite(DIR_DM556, DM_HORARIO);
    for (int i = 0; i < ML_PASOS_LIENZO; i++) {
      digitalWrite(PUL_DM556, LOW);
      delayMicroseconds(5);
      digitalWrite(PUL_DM556, HIGH);
      delayMicroseconds(obtenerDelayDM556());
    }
  }
  else if (vx < 250) {
    digitalWrite(DIR_DM556, DM_ANTIHORARIO);
    for (int i = 0; i < ML_PASOS_LIENZO; i++) {
      digitalWrite(PUL_DM556, LOW);
      delayMicroseconds(5);
      digitalWrite(PUL_DM556, HIGH);
      delayMicroseconds(obtenerDelayDM556());
    }
  }

  // --- Boquilla: eje Y del joystick ---
  // moverHilado() ya chequea si está en la posición correcta,
  // habilita EN_TMC, mueve PASOS_HILADO completos y actualiza hiladoAbajo
  if (vy > 750 && !mlHiladoAbajo) {
    moverHilado(HILADO_BAJAR);
    mlHiladoAbajo = hiladoAbajo;   // sincronizar estado local
    digitalWrite(EN_TMC, LOW);     // re-habilitar para seguir girando lienzo
    dibujarLCDLibre();
  }
  else if (vy < 250 && mlHiladoAbajo) {
    moverHilado(HILADO_SUBIR);
    mlHiladoAbajo = hiladoAbajo;
    digitalWrite(EN_TMC, LOW);
    dibujarLCDLibre();
  }

  delayMicroseconds(200);
}

// =====================================================
// CALIBRAR
// =====================================================

void mostrarCalibrar() {
  lcd.clear();
  lcd.setCursor(0, 0); lcd.print(F("Calibrando..."));
  lcd.setCursor(0, 1); lcd.print(F("< volver"));
}

void loopCalibrar(int8_t dX) {
  // TODO: rutina de homing manual
  if (dX == -1) irA(MENU_PRINCIPAL, mostrarMenuPrincipal);
}

// =====================================================
// HOMING DEL NEMA17 LINEAL
// =====================================================

bool homingNema17() {
  digitalWrite(EN_TMC, LOW);
  digitalWrite(DIR_X, X_RETROCEDER);
  delayMicroseconds(20);

  // Ir hacia el fin de carrera
  while (digitalRead(LIMIT_X) != LOW) {
    darPasoX();
  }

  digitalWrite(STEP_X, LOW);
  digitalWrite(EN_TMC, HIGH);
  delay(1000);

  // Pulso inicial de hilado
  if (!moverHiladoPasos(HILADO_BAJAR, 1200)) return false;
  delay(200);
  if (!moverHiladoPasos(HILADO_SUBIR, 650))  return false;

  // Avanzar posición inicial
  digitalWrite(EN_TMC, LOW);
  digitalWrite(DIR_X, X_AVANZAR);
  delayMicroseconds(20);

  if (!moverNema17X(obtenerPasosAvanceX())) return false;

  digitalWrite(STEP_X, LOW);
  digitalWrite(EN_TMC, HIGH);

  return true;
}

void darPasoX() {
  digitalWrite(STEP_X, HIGH);
  delayMicroseconds(VEL_X_US);
  digitalWrite(STEP_X, LOW);
  delayMicroseconds(VEL_X_US);
}

bool moverNema17X(long pasos) {
  for (long i = 0; i < pasos; i++) {
    darPasoX();
  }
  return true;
}

bool moverHiladoPasos(byte direccion, long pasos) {
  digitalWrite(STEP_Y, LOW);
  digitalWrite(DIR_Y, direccion);
  digitalWrite(EN_TMC, LOW);
  delay(10);
  delayMicroseconds(20);

  for (long i = 0; i < pasos; i++) {
    digitalWrite(STEP_Y, HIGH);
    delayMicroseconds(10);
    digitalWrite(STEP_Y, LOW);
    delayMicroseconds(VEL_HILADO_US);
  }

  digitalWrite(STEP_Y, LOW);
  digitalWrite(EN_TMC, HIGH);
  return true;
}

// =====================================================
// MOVER HILADO (cantidad fija PASOS_HILADO)
// =====================================================

bool moverHilado(byte direccion) {
  if (direccion == HILADO_BAJAR &&  hiladoAbajo) return true;
  if (direccion == HILADO_SUBIR && !hiladoAbajo) return true;

  digitalWrite(STEP_Y, LOW);
  digitalWrite(DIR_Y, direccion);
  digitalWrite(EN_TMC, LOW);
  delay(10);
  delayMicroseconds(20);

  for (long i = 0; i < PASOS_HILADO; i++) {
    digitalWrite(STEP_Y, HIGH);
    delayMicroseconds(10);
    digitalWrite(STEP_Y, LOW);
    delayMicroseconds(VEL_HILADO_US);
  }

  digitalWrite(STEP_Y, LOW);
  digitalWrite(EN_TMC, HIGH);

  hiladoAbajo = (direccion == HILADO_BAJAR);
  return true;
}

// =====================================================
// MOVER LIENZO (NEMA23 + DM556) AL PUNTO DESTINO
// =====================================================

bool moverLienzoAlPunto(int destino) {
  int deltaHorario = destino - puntoActual;
  if (deltaHorario < 0) deltaHorario += puntosLienzo;

  int deltaAntihorario = puntosLienzo - deltaHorario;

  bool sentidoHorario;
  long pasos;

  if (deltaHorario <= deltaAntihorario) {
    sentidoHorario = true;
    pasos = (long)(deltaHorario * pasosPorPunto + 0.5);
  } else {
    sentidoHorario = false;
    pasos = (long)(deltaAntihorario * pasosPorPunto + 0.5);
  }

  digitalWrite(DIR_DM556, sentidoHorario ? DM_HORARIO : DM_ANTIHORARIO);
  delayMicroseconds(20);

  for (long i = 0; i < pasos; i++) {
    digitalWrite(PUL_DM556, LOW);
    delayMicroseconds(5);
    digitalWrite(PUL_DM556, HIGH);
    delayMicroseconds(obtenerDelayDM556());
  }

  digitalWrite(PUL_DM556, HIGH);
  puntoActual = destino;
  return true;
}

// =====================================================
// PARADA DE EMERGENCIA
// =====================================================

void detenerTodo() {
  digitalWrite(STEP_X,    LOW);
  digitalWrite(STEP_Y,    LOW);
  digitalWrite(PUL_DM556, HIGH);
  digitalWrite(EN_TMC,    HIGH);
}

// =====================================================
// LECTOR DE NÚMEROS DESDE FILE
// Acepta separadores: espacios, comas, llaves, saltos
// =====================================================

bool leerNumero(File &f, int &valor) {
  valor = 0;
  bool encontrado = false;

  while (f.available()) {
    char c = f.read();
    if (c >= '0' && c <= '9') {
      valor = c - '0';
      encontrado = true;
      break;
    }
  }

  if (!encontrado) return false;

  while (f.available()) {
    char c = (char)f.peek();
    if (c >= '0' && c <= '9') {
      f.read();
      valor = valor * 10 + (c - '0');
    } else break;
  }

  return true;
}

// =====================================================
// UTILIDADES
// =====================================================

void irA(Estado e, void (*mostrar)()) {
  estadoActual = e;
  mostrar();
  enviarEstado();
}

void ajustarVentana(uint8_t actual, uint8_t &ventana, uint8_t total) {
  if (actual < ventana)                      ventana = actual;
  if (actual > (uint8_t)(ventana + 1))       ventana = actual - 1;
  if (actual == 0)                           ventana = 0;
  if (actual == total - 1 && total >= 2)     ventana = total - 2;
}

void lcdPrintN(const char* s, uint8_t n) {
  for (uint8_t i = 0; i < n && s[i]; i++) lcd.print(s[i]);
}

// =====================================================
// JOYSTICK
// =====================================================

int8_t leerY() {
  if (millis() - tUltimoMov < MOV_INTERVALO) return 0;
  int v = analogRead(PIN_Y);
  if (v < 250) { tUltimoMov = millis(); return -1; }
  if (v > 750) { tUltimoMov = millis(); return  1; }
  return 0;
}

int8_t leerX() {
  if (millis() - tUltimoMov < MOV_INTERVALO) return 0;
  int v = analogRead(PIN_X);
  if (v < 250) { tUltimoMov = millis(); return -1; }
  if (v > 750) { tUltimoMov = millis(); return  1; }
  return 0;
}

// =====================================================
//EXTRA
// =====================================================
//VELOCIDAD
int obtenerDelayDM556() {

    byte porcentaje = constrain(VEL_DM556_PORC, 1, 100);

    // 100% -> 20 us
    // 50%  -> 40 us
    // 25%  -> 80 us

    return VEL_MAX_US * 100 / porcentaje;
}
//DISTANCIA HORIZONTAL
long obtenerPasosAvanceX()
{
    return PASOS_AVANCE_200 - (((diametro - 200) / 50) * 5000L);
}
