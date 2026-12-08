#define PIN_MQ2_PWR 16  // Changed to P16
#define PIN_MQ5_PWR 17  // Changed to P17
#define PIN_MQ2_AO  34
#define PIN_MQ5_AO  35
//1400 for MQ2 and 1000 for mq5 (certain)
//1000 for mq2 and 300 for mq5(when the butane is not emitted closely)
void setup() {
  Serial.begin(115200);
  pinMode(PIN_MQ2_PWR, OUTPUT);
  pinMode(PIN_MQ5_PWR, OUTPUT);
  
  // Force BOTH sensors ON continuously
  digitalWrite(PIN_MQ2_PWR, HIGH);
  digitalWrite(PIN_MQ5_PWR, HIGH);
  
  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);
  
  Serial.println("Sensors FORCED ON (P16 & P17).");
}

void loop() {
  Serial.print("MQ-2: ");
  Serial.print(analogRead(PIN_MQ2_AO));
  Serial.print(" | MQ-5: ");
  Serial.println(analogRead(PIN_MQ5_AO));
  delay(1000);
}
