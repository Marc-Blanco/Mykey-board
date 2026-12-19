
#include <Wire.h>
#include <Adafruit_MCP23017.h>

#define MIDI_BAUD 31250

// Pin map (Blue Pill)
static const uint8_t ROW_PINS[8] = { PA0, PA1, PA2, PA3, PA4, PA5, PA6, PA7 };
static const int ENC1_A = PA8, ENC1_B = PA9;
static const int ENC2_A = PB12, ENC2_B = PB13;
static const int BTN1 = PA10, BTN2 = PA11;

Adafruit_MCP23017 mcp;

// First note of the 8x8 matrix. Change to 36 (C2) for a bass layout, etc.
uint8_t NOTE_OFFSET = 48; // C3

// Key state / debouncing
bool keyState[64];
bool keyPrev[64];
unsigned long lastDebounce[64];
const unsigned long DEBOUNCE_MS = 8;

// MIDI channel (1..16)
const uint8_t MIDI_CHANNEL = 1;

void sendMIDI(uint8_t status, uint8_t d1, uint8_t d2) {
  Serial2.write(status | (MIDI_CHANNEL - 1));
  Serial2.write(d1 & 0x7F);
  Serial2.write(d2 & 0x7F);
  // Debug mirror over USB CDC
  Serial.print("MIDI ");
  Serial.print(status, HEX);
  Serial.print(" ");
  Serial.print(d1);
  Serial.print(" ");
  Serial.println(d2);
}

void noteOn(uint8_t note, uint8_t vel)  { sendMIDI(0x90, note, vel); }
void noteOff(uint8_t note)              { sendMIDI(0x80, note, 0x40); }

void scanMatrix() {
  for (uint8_t r = 0; r < 8; r++) {
    // Drive one row low, others high (Hi-Z would be better; simple is fine for proto)
    for (uint8_t i = 0; i < 8; i++) digitalWrite(ROW_PINS[i], HIGH);
    digitalWrite(ROW_PINS[r], LOW);
    delayMicroseconds(30); // settle

    uint16_t cols = mcp.readGPIOAB(); // GPA0..7 = COL0..7, active LOW through diode

    for (uint8_t c = 0; c < 8; c++) {
      uint8_t idx = r * 8 + c;
      bool pressed = !(cols & (1 << c));
      unsigned long now = millis();

      if (pressed != keyState[idx]) {
        lastDebounce[idx] = now;
        keyState[idx] = pressed;
      }
      if ((now - lastDebounce[idx]) > DEBOUNCE_MS && pressed != keyPrev[idx]) {
        keyPrev[idx] = pressed;
        uint8_t note = NOTE_OFFSET + idx;
        if (pressed) noteOn(note, 100);
        else noteOff(note);
      }
    }
  }
  // Release all rows
  for (uint8_t i = 0; i < 8; i++) digitalWrite(ROW_PINS[i], HIGH);
}

// Simple quadrature encoder, returns +1 / -1 steps
int8_t readEncoderStep(int pinA, int pinB, int8_t *state) {
  int a = digitalRead(pinA);
  int b = digitalRead(pinB);
  int8_t enc = (a << 1) | b;
  int8_t diff = *state - enc;
  *state = enc;
  // Gray-code table: 00->01->11->10 = CW
  static const int8_t TBL[16] = { 0, -1, +1, 0, +1, 0, 0, -1, -1, 0, 0, +1, 0, +1, -1, 0 };
  return TBL[(uint8_t)((*state << 2) | enc)];
}

void setup() {
  Serial.begin(115200);        // USB CDC debug
  Serial2.begin(MIDI_BAUD);    // DIN MIDI out (optional)

  for (uint8_t i = 0; i < 8; i++) {
    pinMode(ROW_PINS[i], OUTPUT);
    digitalWrite(ROW_PINS[i], HIGH);
  }
  pinMode(ENC1_A, INPUT_PULLUP); pinMode(ENC1_B, INPUT_PULLUP);
  pinMode(ENC2_A, INPUT_PULLUP); pinMode(ENC2_B, INPUT_PULLUP);
  pinMode(BTN1, INPUT_PULLUP);  pinMode(BTN2, INPUT_PULLUP);

  mcp.begin(0);        // MCP23017 address 0x20
  for (uint8_t i = 0; i < 8; i++) mcp.pinMode(i, INPUT_PULLUP);

  memset(keyState, 0, sizeof(keyState));
  memset(keyPrev, 0, sizeof(keyPrev));
}

int8_t enc1State = 0, enc2State = 0;
uint8_t volume = 100;   // CC7, encoder 1
uint8_t program = 0;    // PC,  encoder 2

void loop() {
  scanMatrix();

  // Encoder 1 -> CC7 volume
  int8_t s = readEncoderStep(ENC1_A, ENC1_B, &enc1State);
  if (s != 0) {
    volume = constrain(volume + s * 4, 0, 127);
    sendMIDI(0xB0, 7, volume);
  }
  // Encoder 2 -> Program change
  s = readEncoderStep(ENC2_A, ENC2_B, &enc2State);
  if (s != 0) {
    program = (program + 128 + s) % 128;
    sendMIDI(0xC0, program, 0);
  }
  // Buttons 1/2 -> octave up/down (adjust NOTE_OFFSET live)
  static bool b1 = false, b2 = false;
  if (!digitalRead(BTN1) && !b1) { b1 = true;  noteOff(NOTE_OFFSET); NOTE_OFFSET += 12; }
  if ( digitalRead(BTN1) &&  b1) { b1 = false; }
  if (!digitalRead(BTN2) && !b2) { b2 = true;  noteOff(NOTE_OFFSET); NOTE_OFFSET -= 12; }
  if ( digitalRead(BTN2) &&  b2) { b2 = false; }
}
