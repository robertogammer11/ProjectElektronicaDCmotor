// --- PIN DEFINITIES ---
const int sensorPin = 3; // D3: Ingang optocoupler
const int pwmPin = 9;    // D9: Uitgang naar optocoupler MOSFET-sturing (Timer 1)

// --- MOTOR & SENSOR PARAMETERS ---
const float maxRPM = 4000.0;
const float pulsenPerOmwenteling = 2.0; // 2 inkepingen = 2 pulsen per omwenteling

// --- RUISFILTER ---
volatile unsigned long pulsTeller = 0;
volatile unsigned long laatstePulsUs = 0;
const unsigned long minPulsIntervalUs = 4500; // Filter PWM-ruis (< 4,5 ms)

// --- SCHUIVEND VENSTER VAN 3000 MS (30 x 100 MS -> 10 RPM PER PULS) ---
const int aantalVakjes = 30;
unsigned long pulsGeschiedenis[aantalVakjes] = {0};
int vakjeIndex = 0;

// --- PI REGELING + SOFT-START ---
float ingesteldDoelRPM = 0.0;
float huidigDoelRPM = 0.0;
float gemetenRPM = 0.0;
float integraal = 0.0;
float vorigeFout = 0.0;

float Kp = 0.012;
float Ki = 0.020; // Iets lager gezet zodat hij niet doorschiet door het 3s-venster
float Kd = 0.000;

// --- TIMING ---
unsigned long laatsteRegelTijd = 0;
const unsigned long regelInterval = 100; // Elke 100 ms updaten (totaal venster = 30 x 100 = 3000 ms)

void telPuls() {
  unsigned long nu = micros();
  if (nu - laatstePulsUs >= minPulsIntervalUs) {
    pulsTeller++;
    laatstePulsUs = nu;
  }
}

void setup() {
  Serial.begin(115200);
  Serial.setTimeout(20); // Voorkom dat parseFloat() 1000 ms wacht bij onvolledige invoer
  pinMode(sensorPin, INPUT); 
  pinMode(pwmPin, OUTPUT);
  digitalWrite(pwmPin, HIGH); // Veilig uit bij opstarten

  // PWM-frequentie op D9 naar 3.921 Hz (stil & betrouwbaar voor EL827 optocoupler)
  TCCR1B = (TCCR1B & 0b11111000) | 0x02;

  attachInterrupt(digitalPinToInterrupt(sensorPin), telPuls, FALLING);

  Serial.println("=== CRUISECONTROL (10-RPM STAPPEN + 3.9 kHz) GESTART ===");
  Serial.println("Voer gewenst toerental in (0 - 4000 RPM) of p/i/d waarde:");
}

void loop() {
  unsigned long huidigeTijd = millis();

  // 1. Live commando's uitlezen via Seriële Monitor
  if (Serial.available() > 0) {
    char eersteTeken = Serial.peek();
    
    if (eersteTeken == 'p' || eersteTeken == 'P') {
      Serial.read();
      Kp = Serial.parseFloat();
      Serial.print(">>> Nieuwe Kp: "); Serial.println(Kp, 4);
    } else if (eersteTeken == 'i' || eersteTeken == 'I') {
      Serial.read();
      Ki = Serial.parseFloat();
      integraal = 0;
      Serial.print(">>> Nieuwe Ki: "); Serial.println(Ki, 4);
    } else if (eersteTeken == 'd' || eersteTeken == 'D') {
      Serial.read();
      Kd = Serial.parseFloat();
      Serial.print(">>> Nieuwe Kd: "); Serial.println(Kd, 4);
    } else {
      float invoer = Serial.parseFloat();
      if (invoer >= 0 && invoer <= maxRPM) {
        ingesteldDoelRPM = invoer;
        if (ingesteldDoelRPM == 0) {
          huidigDoelRPM = 0;
          integraal = 0;
          vorigeFout = 0;
          for (int i = 0; i < aantalVakjes; i++) pulsGeschiedenis[i] = 0;
        }
        Serial.print(">>> Nieuw doel: "); Serial.print(ingesteldDoelRPM, 0); Serial.println(" RPM");
      } else {
        Serial.println("Ongeldige waarde! Voer een getal in tussen 0 en 4000.");
      }
    }
    while (Serial.available() > 0) Serial.read();
  }

  // 2. Schuivend venster (3000 ms) & PI-regelaar elke 100 ms
  if (huidigeTijd - laatsteRegelTijd >= regelInterval) {
    float dt = regelInterval / 1000.0;

    // Soft-start: verhoog doel met max 150 RPM per 100 ms
    if (huidigDoelRPM < ingesteldDoelRPM) {
      huidigDoelRPM = min(huidigDoelRPM + 150.0, ingesteldDoelRPM);
    } else if (huidigDoelRPM > ingesteldDoelRPM) {
      huidigDoelRPM = max(huidigDoelRPM - 150.0, ingesteldDoelRPM);
    }

    noInterrupts();
    unsigned long nieuwePulsen = pulsTeller;
    pulsTeller = 0;
    interrupts();

    // Sla de pulsen van de afgelopen 100 ms op in het schuivende venster
    pulsGeschiedenis[vakjeIndex] = nieuwePulsen;
    vakjeIndex = (vakjeIndex + 1) % aantalVakjes;

    // Tel alle pulsen over de afgelopen 3000 ms (30 x 100 ms) bij elkaar op
    unsigned long totaalPulsen3000ms = 0;
    for (int i = 0; i < aantalVakjes; i++) {
      totaalPulsen3000ms += pulsGeschiedenis[i];
    }

    // 1 puls in 3000 ms = (1 / 2) * (60000 / 3000) = 10 RPM!
    float totaalVensterMs = regelInterval * aantalVakjes;
    gemetenRPM = ((float)totaalPulsen3000ms / pulsenPerOmwenteling) * (60000.0 / totaalVensterMs);

    int pwmUitgang = 0;
    if (ingesteldDoelRPM > 0) {
      float fout = huidigDoelRPM - gemetenRPM;
      
      float P = Kp * fout;
      
      integraal += fout * dt;
      if (Ki > 0) {
        float maxIntegraal = 255.0 / Ki;
        integraal = constrain(integraal, -maxIntegraal, maxIntegraal);
      }
      float I = Ki * integraal;
      
      float afgeleide = (fout - vorigeFout) / dt;
      float D = Kd * afgeleide;
      vorigeFout = fout;

      float totaalPWM = P + I + D;
      pwmUitgang = constrain((int)totaalPWM, 0, 255);
    }

    analogWrite(pwmPin, 255 - pwmUitgang);

    Serial.print("Doel:"); Serial.print(huidigDoelRPM, 0);
    Serial.print(" Gemeten:"); Serial.print(gemetenRPM, 0);
    Serial.print(" PWM:"); Serial.println(pwmUitgang);

    laatsteRegelTijd = huidigeTijd;
  }
}