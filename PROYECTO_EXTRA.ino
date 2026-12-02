/*
 * PROYECTO: Interfaz HMI - Control de Acceso RFID (RC522) y Monitoreo de Corriente (ACS712)
 * ESTUDIANTE: Cristofer Paul Perez Tulcan
 * ASIGNATURA: Recuperación Primer Parcial - Interfaz HMI
 * MICROCONTROLADOR: Arduino UNO (Simulación en Proteus 8)
 */

#include <SPI.h>               // Comunicación síncrona SPI para el lector RFID RC522
#include <MFRC522.h>           // Librería del módulo lector RFID RC522
#include <Wire.h>              // Comunicación I2C (Pines A4 = SDA, A5 = SCL)
#include <LiquidCrystal_I2C.h> // Control del display LCD 16x2 mediante expansor  PCF8574

// --- DEFINICIÓN DE PINES SEGÚN TU ESQUEMÁTICO EN PROTEUS ---
#define RST_PIN         9      // Pin RST del RC522 -> D9
#define SS_PIN          10     // Pin SDA (SS) del RC522 -> D10 (SCK=13, MOSI=11, MISO=12)
#define ACS712_PIN      A0     // Pin VIOUT (7) del ACS712ELCTR-05B-T -> A0
#define RELE_CARGA_PIN  5      // Bobina del relé RL1 -> D5
#define LED_ROJO_PIN    6      // LED Rojo D2 (con resistencia R2 de 220Ω) -> D6
#define LED_VERDE_PIN   7      // LED Verde D1 (con resistencia R1 de 220Ω) -> D7

// --- CONSTANTES DE CALIBRACIÓN Y PARÁMETROS DEL CIRCUITO ---
const float SENSIBILIDAD_ACS712   = 0.185; // Modelo 5A (ACS712-05B): 185 mV/A = 0.185 V/A
const float VOLTAJE_CERO          = 2.50;  // Salida en reposo (0 A) = VCC / 2 = 2.50 V
const float UMBRAL_SOBRECORRIENTE = 3.50;  // Límite máximo permitido en Amperios (3.50 A)
const float VOLTAJE_FUENTE_DC     = 12.0;  // Voltaje de la fuente V1 en Proteus (12 V DC)

// UID de la tarjeta RFID autorizada ("A3 4F 12 9B")
byte uidAutorizado[4] = {0xA3, 0x4F, 0x12, 0x9B};

// --- INSTANCIAS DE OBJETOS ---
MFRC522 mfrc522(SS_PIN, RST_PIN);       // Objeto lector RFID
LiquidCrystal_I2C lcd(0x27, 16, 2);     // Objeto LCD 16x2 con PCF8574 (A0, A1, A2 a +5V -> 0x27)

// --- VARIABLES GLOBALES DE ESTADO ---
bool sistemaAutorizado = false;         // Indica si el acceso está habilitado
float corrienteMedida = 0.0;            // Corriente leída en Amperios (A)
float potenciaWatts = 0.0;              // Potencia calculada en Watts (W)
unsigned long tiempoAnterior = 0;       // Control de tiempo no bloqueante
const unsigned long intervaloHMI = 500; // Refresco de pantalla cada 500 ms

void setup() {
  Serial.begin(9600);           // Virtual Terminal en pines D0 (RX) y D1 (TX) a 9600 baudios
  SPI.begin();                  // Inicia bus SPI para RC522
  mfrc522.PCD_Init();           // Inicializa módulo MFRC522

  // Configurar pines digitales de salida
  pinMode(RELE_CARGA_PIN, OUTPUT);
  pinMode(LED_ROJO_PIN, OUTPUT);
  pinMode(LED_VERDE_PIN, OUTPUT);

  // Estado inicial seguro: relé apagado, LED rojo encendido, LED verde apagado
  digitalWrite(RELE_CARGA_PIN, LOW);
  digitalWrite(LED_ROJO_PIN, HIGH);
  digitalWrite(LED_VERDE_PIN, LOW);

  // Inicializar pantalla LCD I2C
  lcd.init();
  lcd.backlight();
  mostrarPantallaEspera();

  Serial.println("=== SISTEMA HMI INICIADO ===");
  Serial.println("Envia '1' (Tarjeta Valida), '2' (Tarjeta Invalida) o '0' (Cerrar sesion):");
}

void loop() {
  // 1. Revisar lectura de tarjeta por Virtual Terminal o módulo RC522
  verificarAccesoRFID();

  // 2. Si el sistema está autorizado, medir corriente y actualizar HMI cada 500 ms
  if (sistemaAutorizado && (millis() - tiempoAnterior >= intervaloHMI)) {
    tiempoAnterior = millis();
    corrienteMedida = leerCorrienteACS712(100);
    potenciaWatts = corrienteMedida * VOLTAJE_FUENTE_DC;

    actualizarHMI(corrienteMedida, potenciaWatts);
    verificarProteccionSobrecorriente(corrienteMedida);
  }
}

void verificarAccesoRFID() {
  // Simulación interactiva desde el Virtual Terminal de Proteus
  if (Serial.available() > 0) {
    char cmd = Serial.read();
    if (cmd == '1') {
      concederAcceso("A3 4F 12 9B");
    } else if (cmd == '2') {
      denegarAcceso("FF 00 11 22");
    } else if (cmd == '0') {
      cerrarSesion();
    }
  }

  // Lectura física mediante bus SPI del RC522
  if (!mfrc522.PICC_IsNewCardPresent() || !mfrc522.PICC_ReadCardSerial()) {
    return;
  }

  bool coincide = true;
  String uidTexto = "";
  for (byte i = 0; i < 4; i++) {
    if (mfrc522.uid.uidByte[i] != uidAutorizado[i]) {
      coincide = false;
    }
    uidTexto += String(mfrc522.uid.uidByte[i], HEX) + " ";
  }
  uidTexto.toUpperCase();

  if (coincide) {
    concederAcceso(uidTexto);
  } else {
    denegarAcceso(uidTexto);
  }

  mfrc522.PICC_HaltA();
}

float leerCorrienteACS712(int numMuestras) {
  float sumaVoltajes = 0.0;

  for (int i = 0; i < numMuestras; i++) {
    int lecturaADC = analogRead(ACS712_PIN);
    float voltaje = (lecturaADC * 5.0) / 1023.0;
    sumaVoltajes += voltaje;
  }

  float voltajePromedio = sumaVoltajes / numMuestras;
  float corriente = (voltajePromedio - VOLTAJE_CERO) / SENSIBILIDAD_ACS712;

  if (abs(corriente) < 0.05) {
    corriente = 0.0;
  }
  return abs(corriente);
}

void concederAcceso(String uid) {
  sistemaAutorizado = true;
  digitalWrite(RELE_CARGA_PIN, HIGH); // Activa relé RL1 (D5)
  digitalWrite(LED_VERDE_PIN, HIGH);  // Enciende LED Verde D1 (D7)
  digitalWrite(LED_ROJO_PIN, LOW);    // Apaga LED Rojo D2 (D6)

  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("ACCESO PERMITIDO");
  lcd.setCursor(0, 1);
  lcd.print("UID: " + uid);

  Serial.println("[OK] Acceso Autorizado - UID: " + uid);
  delay(1200);
}

void denegarAcceso(String uid) {
  sistemaAutorizado = false;
  digitalWrite(RELE_CARGA_PIN, LOW);
  digitalWrite(LED_VERDE_PIN, LOW);
  digitalWrite(LED_ROJO_PIN, HIGH);

  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("ACCESO DENEGADO!");
  lcd.setCursor(0, 1);
  lcd.print("Tarjeta Invalida");

  Serial.println("[ALERTA] Acceso Denegado - UID: " + uid);
  delay(1500);
  mostrarPantallaEspera();
}

void verificarProteccionSobrecorriente(float corriente) {
  if (corriente > UMBRAL_SOBRECORRIENTE) {
    digitalWrite(RELE_CARGA_PIN, LOW); // Desconecta relé RL1 por seguridad
    digitalWrite(LED_VERDE_PIN, LOW);
    digitalWrite(LED_ROJO_PIN, HIGH);

    lcd.clear();
    lcd.setCursor(0, 0);
    lcd.print("!SOBRECORRIENTE!");
    lcd.setCursor(0, 1);
    lcd.print("I=");
    lcd.print(corriente, 2);
    lcd.print("A > 3.50A");

    Serial.print("[PELIGRO] Corte por sobrecorriente: ");
    Serial.print(corriente, 2);
    Serial.println(" A");
    sistemaAutorizado = false;
    delay(2500);
    mostrarPantallaEspera();
  }
}

void actualizarHMI(float corriente, float potencia) {
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("I: ");
  lcd.print(corriente, 2);
  lcd.print(" A  [ON]");

  lcd.setCursor(0, 1);
  lcd.print("P: ");
  lcd.print(potencia, 1);
  lcd.print(" W");

  Serial.print("Corriente: ");
  Serial.print(corriente, 2);
  Serial.print(" A | Potencia: ");
  Serial.print(potencia, 1);
  Serial.println(" W");
}

void mostrarPantallaEspera() {
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("SISTEMA BLOQUEADO");
  lcd.setCursor(0, 1);
  lcd.print("Acerque Tarjeta..");
}

void cerrarSesion() {
  sistemaAutorizado = false;
  digitalWrite(RELE_CARGA_PIN, LOW);
  digitalWrite(LED_VERDE_PIN, LOW);
  digitalWrite(LED_ROJO_PIN, HIGH);
  Serial.println("[INFO] Sesion cerrada por el operador.");
  mostrarPantallaEspera();
}