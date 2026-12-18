#include <Arduino.h>
#include <avr/interrupt.h>
#include <math.h>
#include <stdint.h>

// Sheet 4.2: Timer-driven ADC sampling of the knock signal (Arduino Uno)
// Flow: record samples in the timer ISR -> print the block as CSV -> analyze noise.
// ENGINE_SPEED_RPM must match the RPM setting of the engine simulation chip.

constexpr uint32_t SAMPLE_RATE_HZ = 5000UL;
constexpr uint16_t BLOCK_SAMPLE_COUNT = 400;
constexpr float ENGINE_SPEED_RPM = 3000.0f;
constexpr float QUIET_WINDOW_START_DEG = 140.0f;
constexpr float QUIET_WINDOW_END_DEG = 175.0f;

constexpr uint16_t TDC_FLAG_MASK = 0x8000;
constexpr uint16_t ADC_CODE_MASK = 0x03FF;

// These values are shared between the interrupt handlers and loop().
// Bit 15 marks a TDC event; bits 0..9 contain the ADC reading.
volatile uint16_t sampleBuffer[BLOCK_SAMPLE_COUNT];
volatile uint16_t samplesCaptured = 0;
volatile bool blockReady = false;
volatile uint8_t tdcMarkPending = 0;

void onTdcPulse()
{
   tdcMarkPending = 1;
}

ISR(TIMER1_COMPA_vect)
{
   // TODO (b): Set PB1 (pin 9) HIGH, toggle PB0 (pin 8), and read A1.
   // If tdcMarkPending is set, apply TDC_FLAG_MASK and clear the flag.
   uint16_t sampleWithTdcFlag = 0;

   sampleBuffer[samplesCaptured] = sampleWithTdcFlag;
   samplesCaptured++;

   if (samplesCaptured >= BLOCK_SAMPLE_COUNT)
   {
      TIMSK1 = 0;
      TCCR1B = 0;
      blockReady = true;
   }

   // TODO (b): Set PB1 (pin 9) LOW as the final ISR action.
}

void startSamplingTimer()
{
   noInterrupts();
   TCCR1A = 0;
   TCCR1B = 0;

   // TODO (a): Calculate OCR1A = F_CPU / 8 / SAMPLE_RATE_HZ - 1.
   OCR1A = 0x0C7F; // OCR1A = 3199 with prescaler = 1 gives 5KHz

   TCNT1 = 0;
   TIFR1 = _BV(OCF1A);   // Clear any pending compare-match flag.
   TIMSK1 = _BV(OCIE1A); // Enable the compare-match interrupt.

   // TODO (a): Set CTC mode and prescaler 8 to start Timer1.
   // Combine WGM12 and CS11 in TCCR1B.
   interrupts();
}

void setup()
{
   Serial.begin(115200);

   pinMode(8, OUTPUT); // Logic analyzer D0: sampling instants
   pinMode(9, OUTPUT); // Logic analyzer D1: ISR duration
   pinMode(2, INPUT);  // TDC output from the chip (INT0)

   attachInterrupt(digitalPinToInterrupt(2), onTdcPulse, RISING);
   Serial.println(F("# Sheet 4.2: Timer1 sampling of the knock signal"));
}

bool waitForSampleBlock()
{
   uint32_t timeoutCounter = 0;
   while (!blockReady && ++timeoutCounter < 3000000UL)
   {
      // The ISR fills the buffer; the timeout catches a timer that never starts.
   }
   return blockReady;
}

void printSampleBlockAsCsv()
{
   Serial.println(F("n,adc,tdc"));

   for (uint16_t sampleIndex = 0; sampleIndex < BLOCK_SAMPLE_COUNT; sampleIndex++)
   {
      uint16_t packedSample = sampleBuffer[sampleIndex];
      Serial.print(sampleIndex);
      Serial.print(',');
      Serial.print(packedSample & ADC_CODE_MASK);
      Serial.print(',');
      Serial.println(packedSample >> 15);
   }
}

void printBlockSummary(int potentiometerCode)
{
   Serial.print(F("# pot: code "));
   Serial.print(potentiometerCode);
   Serial.print(F(" = "));
   Serial.print(potentiometerCode * 5.0 / 1024.0, 3);
   Serial.println(F(" V"));

   const float samplesPerDegree = SAMPLE_RATE_HZ / (6.0f * ENGINE_SPEED_RPM);

   // TODO (c): Round the start index up (ceil) and the end index down (floor),
   // so every included sample lies within the specified crank-angle window.
   uint16_t quietStartOffset = 0; // TODO: ceilf(QUIET_WINDOW_START_DEG * samplesPerDegree)
   uint16_t quietEndOffset = 0;   // TODO: floorf(QUIET_WINDOW_END_DEG * samplesPerDegree)
   (void)samplesPerDegree;

   long sumOfQuietSamples = 0;
   float sumOfSquaredQuietSamples = 0.0f;
   uint16_t quietSampleCount = 0;

   for (uint16_t tdcSampleIndex = 0; tdcSampleIndex < BLOCK_SAMPLE_COUNT; tdcSampleIndex++)
   {
      if (!(sampleBuffer[tdcSampleIndex] & TDC_FLAG_MASK))
         continue;

      for (uint16_t sampleIndex = tdcSampleIndex + quietStartOffset;
           sampleIndex <= tdcSampleIndex + quietEndOffset && sampleIndex < BLOCK_SAMPLE_COUNT;
           sampleIndex++)
      {
         int adcCode = sampleBuffer[sampleIndex] & ADC_CODE_MASK;
         sumOfQuietSamples += adcCode;
         sumOfSquaredQuietSamples += (float)adcCode * adcCode;
         quietSampleCount++;
      }
   }

   if (quietSampleCount > 1)
   {
      float meanAdcCode = (float)sumOfQuietSamples / quietSampleCount;
      float variance = (sumOfSquaredQuietSamples - quietSampleCount * meanAdcCode * meanAdcCode) / (quietSampleCount - 1);
      if (variance < 0.0f)
         variance = 0.0f;
      float standardDeviation = sqrtf(variance);

      Serial.print(F("# quiet window samples "));
      Serial.print(quietStartOffset);
      Serial.print(F(".."));
      Serial.print(quietEndOffset);
      Serial.print(F(" after TDC, n = "));
      Serial.print(quietSampleCount);
      Serial.print(F(", mean = "));
      Serial.print(meanAdcCode, 2);
      Serial.print(F(" LSB, std = "));
      Serial.print(standardDeviation, 2);
      Serial.print(F(" LSB = "));
      Serial.print(standardDeviation * 5000.0 / 1024.0, 1);
      Serial.println(F(" mV"));
   }
}

void loop()
{
   // 1. Prepare a fresh sample block and start Timer1.
   samplesCaptured = 0;
   blockReady = false;
   tdcMarkPending = 0;
   startSamplingTimer();

   if (!waitForSampleBlock())
   {
      noInterrupts();
      TIMSK1 = 0;
      TCCR1B = 0;
      interrupts();
      Serial.println(F("# timeout: Timer1 not running"));
      delay(1000);
      return;
   }

   // 2. Read the slow auxiliary signal only after sampling has finished.
   int potentiometerCode = analogRead(A0);

   // 3. Print the captured block and then calculate its summary statistics.
   printSampleBlockAsCsv();
   printBlockSummary(potentiometerCode);

   delay(200);
}
